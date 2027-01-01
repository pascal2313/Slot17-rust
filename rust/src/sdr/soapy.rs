use std::mem::ManuallyDrop;
use std::time::Duration;

use num_complex::{Complex, Complex32};
use soapysdr::{Device, Direction, ErrorCode, Format, RxStream};
use tracing::{debug, info, warn};

use crate::config::{SdrConfig, SdrDriver};
use crate::sdr::usb_guard::{wait_for_usb_device_sysfs, LiveSessionGuard};
use crate::sdr::{
    convert_cs16_complex_to_cf32, convert_cu8_complex_to_cf32, count_cf32_clips, IqWireFormat,
    ReadBatch, SdrError, SdrSource, StreamInfo,
};

enum ActiveRxStream {
    Cu8 {
        stream: RxStream<Complex<u8>>,
        scratch: Vec<Complex<u8>>,
    },
    Cs16 {
        stream: RxStream<Complex<i16>>,
        scratch: Vec<Complex<i16>>,
    },
    Cf32 {
        stream: RxStream<Complex32>,
    },
}

impl ActiveRxStream {
    fn activate(&mut self) -> Result<(), soapysdr::Error> {
        match self {
            Self::Cu8 { stream, .. } => stream.activate(None),
            Self::Cs16 { stream, .. } => stream.activate(None),
            Self::Cf32 { stream } => stream.activate(None),
        }
    }

    fn deactivate(&mut self) {
        match self {
            Self::Cu8 { stream, .. } => {
                let _ = stream.deactivate(None);
            }
            Self::Cs16 { stream, .. } => {
                let _ = stream.deactivate(None);
            }
            Self::Cf32 { stream } => {
                let _ = stream.deactivate(None);
            }
        }
    }
}

/// Live SoapySDR receiver backend supporting **Nooelec RTL-SDR v5** (`driver=rtlsdr`)
/// and **Airspy Mini** (`driver=airspy`).
///
/// Design invariants from `Slot17-main`:
/// 1. Strictly **one** hardware session per process (`LiveSessionGuard`) and passive sysfs
///    pre-wait (`/sys/bus/usb/devices`) so USB endpoints are never probed before opening.
/// 2. Zero-alloc sample conversion from native `CU8` (RTL-SDR, 2 bytes/sample) or `CS16`
///    (Airspy Mini, 4 bytes/sample) directly into `Complex32` with inline ADC rail-clipping count.
/// 3. Airspy Mini retunes center frequency both before and *after* `stream.activate(None)`, and
///    skips `SoapySDRDevice_unmake` (`airspy_close()`) on exit to avoid `libairspy`'s
///    `free_transfers` race that can wedge the LPC4370 USB controller.
pub struct SoapySdrSource {
    _session_guard: LiveSessionGuard,
    driver: SdrDriver,
    info: StreamInfo,
    rx: ManuallyDrop<ActiveRxStream>,
    device: ManuallyDrop<Device>,
    dropped_events: u64,
}

impl SoapySdrSource {
    const READ_TIMEOUT_US: i64 = 250_000; // 250 ms read timeout for responsive clean shutdown
    const MAX_CONSECUTIVE_TIMEOUTS: usize = 12; // 12 * 250 ms = 3.0 s USB silence -> stall error
    const SCRATCH_SAMPLES: usize = 65_536;

    pub fn open(cfg: &SdrConfig) -> Result<Self, SdrError> {
        let driver = match cfg.driver {
            SdrDriver::Rtlsdr | SdrDriver::Airspy => cfg.driver,
            SdrDriver::File => {
                return Err(SdrError::Config(
                    "SoapySdrSource::open called with driver='file'".into(),
                ))
            }
        };

        // 1. Enforce strictly one live hardware session per process boot
        let session_guard = LiveSessionGuard::claim(driver)?;

        // 2. Passively wait for USB enumeration in Linux sysfs without opening device handles
        if cfg.usb_wait_timeout_s > 0 {
            wait_for_usb_device_sysfs(driver, Duration::from_secs(cfg.usb_wait_timeout_s))?;
        }

        // 3. Build SoapySDR filter string (`driver=rtlsdr` or `driver=airspy` + optional user args)
        let filter = if cfg.device_args.trim().is_empty() {
            format!("driver={}", driver.as_str())
        } else {
            format!("driver={},{}", driver.as_str(), cfg.device_args.trim())
        };

        let device = Device::new(filter.as_str()).map_err(|e| {
            SdrError::Hardware(format!("failed to open SoapySDR device ({filter}): {e}"))
        })?;

        let hw_key = device.hardware_key().unwrap_or_else(|_| driver.as_str().into());
        let ch = 0usize;

        // 4. Configure sample rate & initial center frequency
        device
            .set_sample_rate(Direction::Rx, ch, cfg.sample_rate_hz as f64)
            .map_err(|e| SdrError::Hardware(format!("set_sample_rate failed: {e}")))?;

        device
            .set_frequency(Direction::Rx, ch, cfg.center_freq_hz as f64, ())
            .map_err(|e| SdrError::Hardware(format!("set_frequency failed: {e}")))?;

        // Disable automatic gain control (manual gain is mandatory for stable TETRA burst floors)
        if device.has_gain_mode(Direction::Rx, ch).unwrap_or(false) {
            device
                .set_gain_mode(Direction::Rx, ch, false)
                .map_err(|e| SdrError::Hardware(format!("set_gain_mode(manual) failed: {e}")))?;
        }

        // 5. Apply receiver-specific gain, AGC, packing, and Bias-Tee settings
        match driver {
            SdrDriver::Rtlsdr => Self::configure_rtlsdr(&device, ch, cfg)?,
            SdrDriver::Airspy => Self::configure_airspy(&device, ch, cfg)?,
            SdrDriver::File => unreachable!(),
        }

        // Keep hardware PPM correction at 0.0 so our floating-point DSP channelizer & DDC apply
        // exact sub-Hz `cfg.ppm` without coarse tuner quantization or double-correction.
        if let Ok(freqs) = device.list_frequencies(Direction::Rx, ch) {
            if freqs.iter().any(|f| f == "CORR") {
                let _ = device.set_component_frequency(Direction::Rx, ch, "CORR", 0.0, ());
            }
        }

        // 6. Select leanest supported native stream format (`CU8` for RTL-SDR, `CS16` for Airspy)
        let supported = device.stream_formats(Direction::Rx, ch).unwrap_or_default();
        let (mut rx, wire_format) = Self::setup_best_stream(&device, driver, &supported)?;

        let mtu = match &rx {
            ActiveRxStream::Cu8 { stream, .. } => stream.mtu().unwrap_or(0),
            ActiveRxStream::Cs16 { stream, .. } => stream.mtu().unwrap_or(0),
            ActiveRxStream::Cf32 { stream } => stream.mtu().unwrap_or(0),
        };

        // 7. Activate RX stream (and re-assert frequency on Airspy Mini while streaming!)
        rx.activate()
            .map_err(|e| SdrError::Hardware(format!("failed to activate SoapySDR RX stream: {e}")))?;

        if driver == SdrDriver::Airspy {
            device
                .set_frequency(Direction::Rx, ch, cfg.center_freq_hz as f64, ())
                .map_err(|e| {
                    SdrError::Hardware(format!("Airspy post-activate set_frequency failed: {e}"))
                })?;
        }

        let actual_rate = device
            .sample_rate(Direction::Rx, ch)
            .map(|r| r.round() as u32)
            .unwrap_or(cfg.sample_rate_hz);
        let actual_freq = device
            .frequency(Direction::Rx, ch)
            .map(|f| f.round() as u64)
            .unwrap_or(cfg.center_freq_hz);

        info!(
            driver = driver.as_str(),
            hardware = %hw_key,
            wire_format = ?wire_format,
            mtu,
            sample_rate_hz = actual_rate,
            center_freq_hz = actual_freq,
            bias_tee = cfg.bias_tee,
            "Live SoapySDR stream active"
        );

        let info = StreamInfo {
            source_name: format!("soapy:{}:{hw_key}", driver.as_str()),
            center_freq_hz: actual_freq,
            sample_rate_hz: actual_rate,
            wire_format,
            is_narrowband: false,
            tuning_freq_hz: None,
        };

        Ok(Self {
            _session_guard: session_guard,
            driver,
            info,
            rx: ManuallyDrop::new(rx),
            device: ManuallyDrop::new(device),
            dropped_events: 0,
        })
    }

    fn configure_rtlsdr(device: &Device, ch: usize, cfg: &SdrConfig) -> Result<(), SdrError> {
        // Explicitly disable RTL2832U internal digital AGC (`rtlsdr_set_agc_mode(0)`)
        let _ = device.write_setting("digital_agc", "false");
        let _ = device.write_setting("biastee", if cfg.bias_tee { "true" } else { "false" });

        // SoapyRTLSDR exposes tuner gain either via "TUNER" element or overall chain gain
        let gains = device.list_gains(Direction::Rx, ch).unwrap_or_default();
        if gains.iter().any(|g| g == "TUNER") {
            device
                .set_gain_element(Direction::Rx, ch, "TUNER", cfg.rtlsdr_gain_db as f64)
                .map_err(|e| SdrError::Hardware(format!("RTL-SDR set TUNER gain failed: {e}")))?;
        } else {
            device
                .set_gain(Direction::Rx, ch, cfg.rtlsdr_gain_db as f64)
                .map_err(|e| SdrError::Hardware(format!("RTL-SDR set_gain failed: {e}")))?;
        }
        Ok(())
    }

    fn configure_airspy(device: &Device, ch: usize, cfg: &SdrConfig) -> Result<(), SdrError> {
        // Disable 12-bit packing & configure RF Bias-T
        let _ = device.write_setting("bitpack", "false");
        let _ = device.write_setting("biastee", if cfg.bias_tee { "true" } else { "false" });

        // Manual LNA (0..=14), MIX (0..=15), VGA (0..=15) stage gains (`Slot17-main` default 12/12/12)
        let gains = device.list_gains(Direction::Rx, ch).unwrap_or_default();
        for (name, val) in [
            ("LNA", cfg.airspy_lna_gain as f64),
            ("MIX", cfg.airspy_mixer_gain as f64),
            ("VGA", cfg.airspy_vga_gain as f64),
        ] {
            if gains.is_empty() || gains.iter().any(|g| g.eq_ignore_ascii_case(name)) {
                if let Err(e) = device.set_gain_element(Direction::Rx, ch, name, val) {
                    warn!(stage = name, value = val, error = %e, "Airspy gain element warning");
                }
            }
        }
        Ok(())
    }

    fn setup_best_stream(
        device: &Device,
        driver: SdrDriver,
        supported: &[Format],
    ) -> Result<(ActiveRxStream, IqWireFormat), SdrError> {
        // Prefer CU8 on RTL-SDR (2 B/sample, exact 8-bit clip tracking)
        if driver == SdrDriver::Rtlsdr && supported.contains(&Format::CU8) {
            if let Ok(stream) = device.rx_stream::<Complex<u8>>(&[0]) {
                return Ok((
                    ActiveRxStream::Cu8 {
                        stream,
                        scratch: vec![Complex::new(128, 128); Self::SCRATCH_SAMPLES],
                    },
                    IqWireFormat::Cu8,
                ));
            }
        }

        // Prefer CS16 on Airspy Mini (and fallback for RTL-SDR): 4 B/sample, zero driver float overhead
        if supported.is_empty() || supported.contains(&Format::CS16) {
            if let Ok(stream) = device.rx_stream::<Complex<i16>>(&[0]) {
                return Ok((
                    ActiveRxStream::Cs16 {
                        stream,
                        scratch: vec![Complex::new(0, 0); Self::SCRATCH_SAMPLES],
                    },
                    IqWireFormat::Cs16,
                ));
            }
        }

        // Universal fallback: CF32
        let stream = device
            .rx_stream::<Complex32>(&[0])
            .map_err(|e| SdrError::Hardware(format!("failed to create CF32 RX stream: {e}")))?;
        Ok((ActiveRxStream::Cf32 { stream }, IqWireFormat::Cf32))
    }
}

impl SdrSource for SoapySdrSource {
    fn info(&self) -> &StreamInfo {
        &self.info
    }

    fn read_samples(&mut self, out: &mut [Complex32]) -> Result<usize, SdrError> {
        Ok(self.read_batch(out)?.samples)
    }

    fn read_batch(&mut self, out: &mut [Complex32]) -> Result<ReadBatch, SdrError> {
        if out.is_empty() {
            return Ok(ReadBatch::default());
        }

        let mut dropped_now = 0u64;
        let mut timeouts = 0usize;

        loop {
            let read_res: Result<(usize, usize), soapysdr::Error> = match &mut *self.rx {
                ActiveRxStream::Cu8 { stream, scratch } => {
                    let cap = out.len().min(scratch.len());
                    let mut bufs = [&mut scratch[..cap]];
                    stream
                        .read(&mut bufs, Self::READ_TIMEOUT_US)
                        .map(|n| convert_cu8_complex_to_cf32(&scratch[..n], &mut out[..n]))
                }
                ActiveRxStream::Cs16 { stream, scratch } => {
                    let cap = out.len().min(scratch.len());
                    let mut bufs = [&mut scratch[..cap]];
                    stream
                        .read(&mut bufs, Self::READ_TIMEOUT_US)
                        .map(|n| convert_cs16_complex_to_cf32(&scratch[..n], &mut out[..n]))
                }
                ActiveRxStream::Cf32 { stream } => {
                    let mut bufs = [&mut *out];
                    stream.read(&mut bufs, Self::READ_TIMEOUT_US).map(|n| {
                        let c = count_cf32_clips(&out[..n]);
                        (n, c)
                    })
                }
            };

            match read_res {
                Ok((samples, clipped)) if samples > 0 => {
                    return Ok(ReadBatch {
                        samples,
                        clipped,
                        dropped_events: dropped_now,
                    });
                }
                Ok(_) => {
                    timeouts += 1;
                    if timeouts >= Self::MAX_CONSECUTIVE_TIMEOUTS {
                        return Err(SdrError::Hardware(
                            "USB SDR stream stalled (0 samples received for >= 3.0s)".into(),
                        ));
                    }
                }
                Err(err) if err.code == ErrorCode::Overflow => {
                    // USB buffer overflow: count discontinuity and immediately resume reading
                    // (NEVER restart or reopen the hardware stream!)
                    self.dropped_events += 1;
                    dropped_now += 1;
                    debug!(
                        cumulative_overflows = self.dropped_events,
                        "SoapySDR RX overflow reported"
                    );
                }
                Err(err) if err.code == ErrorCode::Timeout => {
                    timeouts += 1;
                    if timeouts >= Self::MAX_CONSECUTIVE_TIMEOUTS {
                        return Err(SdrError::Hardware(format!(
                            "USB SDR read timed out repeatedly (>= 3.0s silence): {err}"
                        )));
                    }
                }
                Err(err) => {
                    return Err(SdrError::Hardware(format!(
                        "unrecoverable SoapySDR stream error: {err}"
                    )));
                }
            }
        }
    }

    fn dropped_samples(&self) -> u64 {
        self.dropped_events
    }
}

impl Drop for SoapySdrSource {
    fn drop(&mut self) {
        // Always halt streaming (`airspy_stop_rx` / `rtlsdr_cancel_async`) first.
        self.rx.deactivate();

        if self.driver == SdrDriver::Airspy {
            // `Slot17-main` `receiver_airspy.py:98-108` hardware protection:
            // Give libairspy's USB transfer thread a brief moment to observe `stop_rx`,
            // and intentionally do NOT call `SoapySDRDevice_unmake` (`airspy_close()`)
            // because `close/free_transfers` after streaming can race and wedge the Airspy
            // USB controller until physical power is removed. Kernel exit cleans up USB FDs.
            std::thread::sleep(Duration::from_millis(50));
        } else {
            unsafe {
                ManuallyDrop::drop(&mut self.rx);
                ManuallyDrop::drop(&mut self.device);
            }
        }
    }
}
