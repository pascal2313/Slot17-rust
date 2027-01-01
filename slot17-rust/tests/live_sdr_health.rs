use std::f32::consts::PI;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::time::Duration;

use num_complex::{Complex, Complex32};
use slot17_rust::config::{DspConfig, SdrConfig, SdrDriver};
use slot17_rust::dsp::ddc::{convolve_real_same, PolyphaseResampler};
use slot17_rust::dsp::tetra::{
    design_rrc_taps, dibit_phase_rad, TrainingKind, RRC_ALPHA, RRC_SPAN_SYMBOLS,
};
use slot17_rust::sdr::health::StreamHealthMonitor;
use slot17_rust::sdr::runner::run_sdr_dsp_loop;
use slot17_rust::sdr::usb_guard::{
    scan_sysfs_for_vid_pid, LiveSessionGuard, AIRSPY_USB_IDS, RTLSDR_USB_IDS,
};
use slot17_rust::sdr::{
    convert_cs16_complex_to_cf32, convert_cu8_complex_to_cf32, IqWireFormat, ReadBatch, SdrError,
    SdrSource, StreamInfo,
};

/// Mock live SDR delivering pre-scripted `ReadBatch` chunks (normal, ADC-saturated, USB overflow)
/// through the exact same `run_sdr_dsp_loop` lock-free `rtrb` SPSC engine used by `SoapySdrSource`.
struct SimulatedLiveSdr {
    info: StreamInfo,
    batches: Vec<ReadBatchSpec>,
    cursor: usize,
}

struct ReadBatchSpec {
    samples: Vec<Complex32>,
    clipped: usize,
    dropped_events: u64,
}

impl SdrSource for SimulatedLiveSdr {
    fn info(&self) -> &StreamInfo {
        &self.info
    }

    fn read_samples(&mut self, out: &mut [Complex32]) -> Result<usize, SdrError> {
        Ok(self.read_batch(out)?.samples)
    }

    fn read_batch(&mut self, out: &mut [Complex32]) -> Result<ReadBatch, SdrError> {
        while self.cursor < self.batches.len() {
            let spec = &mut self.batches[self.cursor];
            if spec.samples.is_empty() && spec.dropped_events == 0 {
                self.cursor += 1;
                continue;
            }
            let take = spec.samples.len().min(out.len());
            out[..take].copy_from_slice(&spec.samples[..take]);
            spec.samples.drain(..take);

            let dropped = std::mem::replace(&mut spec.dropped_events, 0);
            let clipped = std::mem::replace(&mut spec.clipped, 0);
            if spec.samples.is_empty() {
                self.cursor += 1;
            }
            return Ok(ReadBatch {
                samples: take,
                clipped,
                dropped_events: dropped,
            });
        }
        Ok(ReadBatch::default()) // Clean end of stream
    }
}

fn make_wideband_cub_chunk(fs: u32, center_hz: u64, target_ch: u16, len: usize) -> Vec<Complex32> {
    let n_symbols = 103usize;
    let sps_gen = 10usize;
    let bits = TrainingKind::Cub.bits().as_bytes();
    let word_syms = bits.len() / 2;
    let centre = (n_symbols - word_syms) / 2;

    let mut dibits = vec![(0u8, 0u8); n_symbols];
    for (i, d) in dibits.iter_mut().enumerate() {
        *d = (((i * 5 + 1) & 1) as u8, (((i * 11 + 3) >> 1) & 1) as u8);
    }
    for i in 0..word_syms {
        dibits[centre + i] = (bits[2 * i] - b'0', bits[2 * i + 1] - b'0');
    }
    dibits[0] = (1, 1);
    dibits[1] = (0, 0);
    dibits[n_symbols - 2] = (1, 1);
    dibits[n_symbols - 1] = (0, 0);

    let mut up = vec![Complex32::new(0.0, 0.0); n_symbols * sps_gen];
    let mut phase = 0.0f32;
    for (i, &(b0, b1)) in dibits.iter().enumerate() {
        phase += dibit_phase_rad(b0, b1);
        let (s, c) = phase.sin_cos();
        up[i * sps_gen] = Complex32::new(c, s);
    }

    let rrc = design_rrc_taps(sps_gen, RRC_SPAN_SYMBOLS, RRC_ALPHA);
    let mut shaped = Vec::new();
    convolve_real_same(&up, &rrc, &mut shaped);

    let resampler = PolyphaseResampler::new(fs as usize, 180_000, 10, 5.0);
    let mut burst_wb = Vec::new();
    resampler.process(&shaped, &mut burst_wb);

    let target_hz = 380_012_500.0 + (target_ch as f64) * 25_000.0;
    let offset_hz = target_hz - (center_hz as f64);

    // Deterministic low-level pseudo-noise background + strong CUB burst at t = 25 ms
    let mut out = Vec::with_capacity(len);
    let mut state = 0x1234_5678_9ABC_DEF0u64;
    for _ in 0..len {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        let nr = (((state >> 40) as i32 - (1 << 23)) as f32) * 1e-9;
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        let ni = (((state >> 40) as i32 - (1 << 23)) as f32) * 1e-9;
        out.push(Complex32::new(nr, ni));
    }

    let s0 = (0.025 * (fs as f32)) as usize;
    for (k, &b) in burst_wb.iter().enumerate() {
        if s0 + k >= out.len() {
            break;
        }
        let cyc = (((s0 + k) as f64) * offset_hz / (fs as f64)).rem_euclid(1.0) as f32;
        let (s, c) = (2.0 * PI * cyc).sin_cos();
        out[s0 + k] += Complex32::new(b.re * c - b.im * s, b.re * s + b.im * c) * 0.25;
    }
    out
}

#[test]
fn single_session_guard_blocks_airspy_and_rtlsdr_reopen() {
    let flag = AtomicBool::new(false);

    // Offline `File` driver never claims the hardware lock
    assert!(LiveSessionGuard::claim_with_flag(SdrDriver::File, &flag).is_ok());
    assert!(LiveSessionGuard::claim_with_flag(SdrDriver::File, &flag).is_ok());

    // First live hardware claim succeeds
    let first = LiveSessionGuard::claim_with_flag(SdrDriver::Airspy, &flag);
    assert!(first.is_ok());
    drop(first);

    // Even after dropping, reopening a live SDR in the same process MUST be refused!
    let reopen_airspy = LiveSessionGuard::claim_with_flag(SdrDriver::Airspy, &flag);
    assert!(reopen_airspy.is_err());
    let reopen_rtl = LiveSessionGuard::claim_with_flag(SdrDriver::Rtlsdr, &flag);
    assert!(reopen_rtl.is_err());
}

#[test]
fn passive_sysfs_usb_scanner_matches_airspy_and_rtlsdr_without_device_ioctls() {
    let root = std::env::temp_dir().join("slot17_fake_sysfs_usb");
    let _ = std::fs::remove_dir_all(&root);
    let dev_rtl = root.join("1-1.3");
    std::fs::create_dir_all(&dev_rtl).unwrap();
    std::fs::write(dev_rtl.join("idVendor"), "0bda\n").unwrap();
    std::fs::write(dev_rtl.join("idProduct"), "2838\n").unwrap();

    assert!(scan_sysfs_for_vid_pid(&root, RTLSDR_USB_IDS));
    assert!(!scan_sysfs_for_vid_pid(&root, AIRSPY_USB_IDS));

    let dev_airspy = root.join("1-1.4");
    std::fs::create_dir_all(&dev_airspy).unwrap();
    std::fs::write(dev_airspy.join("idVendor"), "1d50\n").unwrap();
    std::fs::write(dev_airspy.join("idProduct"), "60a1\n").unwrap();

    assert!(scan_sysfs_for_vid_pid(&root, AIRSPY_USB_IDS));
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn cu8_and_cs16_rail_clipping_counters_are_exact() {
    let cu8_in = [
        Complex::new(128u8, 127u8), // normal
        Complex::new(0u8, 128u8),   // min I rail clip
        Complex::new(128u8, 255u8), // max Q rail clip
        Complex::new(200u8, 60u8),  // normal
    ];
    let mut out = [Complex32::new(0.0, 0.0); 4];
    let (n8, clip8) = convert_cu8_complex_to_cf32(&cu8_in, &mut out);
    assert_eq!(n8, 4);
    assert_eq!(clip8, 2);

    let cs16_in = [
        Complex::new(1200i16, -3400i16),   // normal
        Complex::new(32767i16, 0i16),      // +rail clip
        Complex::new(0i16, -32750i16),     // -rail clip
        Complex::new(32000i16, -32000i16), // strong but below 32700 rail
    ];
    let (n16, clip16) = convert_cs16_complex_to_cf32(&cs16_in, &mut out);
    assert_eq!(n16, 4);
    assert_eq!(clip16, 2);
}

#[test]
fn live_runner_recovers_cleanly_from_usb_overflow_and_reports_adc_saturation() {
    let fs = 2_560_000u32;
    let center_hz = 381_250_000u64;
    let target_ch = 30u16;

    // 100 ms window (`80 ms` hop + `20 ms` overlap = 256,000 samples per full window)
    let win_samples = 256_000usize;
    let clean_burst_win = make_wideband_cub_chunk(fs, center_hz, target_ch, win_samples + 32_000);
    let mut partial_before_drop = vec![Complex32::new(0.01, -0.01); 64_000];
    partial_before_drop[0] = Complex32::new(0.5, 0.5);

    let sim = SimulatedLiveSdr {
        info: StreamInfo {
            source_name: "sim:rtlsdr".into(),
            center_freq_hz: center_hz,
            sample_rate_hz: fs,
            wire_format: IqWireFormat::Cu8,
            is_narrowband: false,
            tuning_freq_hz: None,
        },
        batches: vec![
            // Batch 1: partial data followed by a simulated USB overflow + high ADC clipping (1.0%)
            ReadBatchSpec {
                samples: partial_before_drop,
                clipped: 0,
                dropped_events: 0,
            },
            ReadBatchSpec {
                samples: clean_burst_win,
                clipped: 800, // > 0.1% of 256,000 -> must trigger `adc_saturated = true`!
                dropped_events: 2,
            },
        ],
        cursor: 0,
    };

    let mut sdr_cfg = SdrConfig::default();
    sdr_cfg.driver = SdrDriver::File; // allows finite clean EOF in test while exercising full loop
    sdr_cfg.center_freq_hz = center_hz;
    sdr_cfg.sample_rate_hz = fs;

    let dsp_cfg = DspConfig {
        threshold_db: 8.0,
        window_hop_s: 0.080,
        window_overlap_s: 0.020,
        max_candidates_per_window: 6,
        max_bursts_per_candidate: 6,
        ..DspConfig::default()
    };

    // Zero startup grace (`Duration::ZERO`) -> drops must be recorded as `fault_drops`!
    let health = Arc::new(StreamHealthMonitor::new(Duration::ZERO));
    let stop = Arc::new(AtomicBool::new(false));

    let mut saturated_windows = 0usize;
    let mut detected_channels = Vec::new();

    let summary = run_sdr_dsp_loop(
        Box::new(sim),
        &sdr_cfg,
        &dsp_cfg,
        Arc::clone(&health),
        Arc::clone(&stop),
        |rep, evs| {
            if rep.adc_saturated {
                saturated_windows += 1;
            }
            for ev in evs {
                detected_channels.push((ev.tetra_channel, ev.training));
            }
        },
    )
    .expect("run simulated live SDR loop");

    assert_eq!(summary.fault_drops, 2, "overflows after grace must count as fault_drops");
    assert!(
        summary.discontinuities_handled >= 1,
        "DSP worker must observe discontinuity generation and discard partial window"
    );
    assert!(
        saturated_windows >= 1,
        "window with >0.1% clipped ADC samples must set adc_saturated = true"
    );
    assert!(
        detected_channels.contains(&(target_ch, Some(TrainingKind::Cub))),
        "valid TETRA CUB burst immediately after USB overflow recovery must be detected: got {detected_channels:?}"
    );
}
