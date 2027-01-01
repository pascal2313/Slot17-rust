pub mod file;
pub mod health;
pub mod runner;
#[cfg(feature = "soapy")]
pub mod soapy;
pub mod usb_guard;

use num_complex::{Complex, Complex32};
use thiserror::Error;

use crate::config::{SdrConfig, SdrDriver};

#[derive(Debug, Error)]
pub enum SdrError {
    #[error("I/O error reading IQ source: {0}")]
    Io(#[from] std::io::Error),
    #[error("metadata JSON error: {0}")]
    Metadata(#[from] serde_json::Error),
    #[error("unsupported or invalid IQ source configuration: {0}")]
    Config(String),
    #[error("hardware backend error: {0}")]
    Hardware(String),
}

/// Raw wire format delivered by an SDR or offline IQ file before `f32` conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IqWireFormat {
    /// Unsigned 8-bit interleaved I, Q (`0..=255`, `127.5` = zero; RTL-SDR native).
    Cu8,
    /// Signed 16-bit little-endian interleaved I, Q (`-32768..=32767`; Airspy / Slot17 `.iq`).
    Cs16,
    /// 32-bit IEEE float little-endian interleaved I, Q (`Complex32`; Slot17 `.c64`).
    Cf32,
}

/// Metadata describing an opened SDR stream or offline recording.
#[derive(Debug, Clone)]
pub struct StreamInfo {
    pub source_name: String,
    pub center_freq_hz: u64,
    pub sample_rate_hz: u32,
    pub wire_format: IqWireFormat,
    /// True when the input is already a single-channel narrowband recording (e.g. 75 kHz `.c64`).
    pub is_narrowband: bool,
    /// Optional target tuning frequency from a `.c64.json` sidecar.
    pub tuning_freq_hz: Option<u64>,
}

/// Result of a single zero-alloc `SdrSource::read_batch` call.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ReadBatch {
    /// Number of valid `Complex32` samples written to `out[..samples]`.
    pub samples: usize,
    /// Number of samples in this batch that hit the hardware ADC min/max rails.
    pub clipped: usize,
    /// Number of USB/driver overflow events detected immediately prior to or during this read.
    pub dropped_events: u64,
}

/// Unified SDR source trait for offline IQ files, Nooelec RTL-SDR v5, and Airspy Mini.
///
/// Converts raw wire samples directly into a caller-supplied `&mut [Complex32]` slice
/// scaled to `[-1.0, 1.0]` full-scale (`0 dBFS`) with **zero heap allocations** per read.
pub trait SdrSource: Send {
    fn info(&self) -> &StreamInfo;

    /// Fill up to `out.len()` complex `f32` samples.
    ///
    /// Returns `Ok(0)` on clean EOF (for offline files) or shutdown.
    fn read_samples(&mut self, out: &mut [Complex32]) -> Result<usize, SdrError>;

    /// Extended zero-alloc batch read returning sample count, ADC rail-clipping count,
    /// and any USB overflow discontinuity that occurred.
    fn read_batch(&mut self, out: &mut [Complex32]) -> Result<ReadBatch, SdrError> {
        let samples = self.read_samples(out)?;
        Ok(ReadBatch {
            samples,
            clipped: 0,
            dropped_events: 0,
        })
    }

    /// Cumulative dropped hardware events/samples reported by the driver (0 for offline files).
    fn dropped_samples(&self) -> u64 {
        0
    }
}

/// Factory opening the configured SDR source (`file`, `rtlsdr`, or `airspy`).
pub fn open_sdr_source(cfg: &SdrConfig) -> Result<Box<dyn SdrSource>, SdrError> {
    match cfg.driver {
        SdrDriver::File => Ok(Box::new(file::FileSdrSource::open(cfg)?)),
        SdrDriver::Rtlsdr | SdrDriver::Airspy => {
            #[cfg(feature = "soapy")]
            {
                Ok(Box::new(soapy::SoapySdrSource::open(cfg)?))
            }
            #[cfg(not(feature = "soapy"))]
            {
                Err(SdrError::Config(format!(
                    "live SDR driver '{}' requires Cargo feature 'soapy' \
                     (rebuild with `cargo build --release --features soapy`)",
                    cfg.driver.as_str()
                )))
            }
        }
    }
}

/// Fast, auto-vectorizable conversion of interleaved unsigned 8-bit RTL-SDR IQ bytes
/// (`0..=255`, zero = `127.5`) into normalized `[-1.0, 1.0]` `Complex32`, returning
/// `(samples_converted, clipped_samples)`.
#[inline]
pub fn convert_cu8_to_cf32_with_clip(raw_bytes: &[u8], out: &mut [Complex32]) -> (usize, usize) {
    let n = (raw_bytes.len() / 2).min(out.len());
    const SCALE: f32 = 1.0 / 127.5;
    let mut clipped = 0usize;
    for (pair, dst) in raw_bytes[..n * 2].chunks_exact(2).zip(out[..n].iter_mut()) {
        let bi = pair[0];
        let bq = pair[1];
        if bi == 0 || bi == 255 || bq == 0 || bq == 255 {
            clipped += 1;
        }
        dst.re = (bi as f32 - 127.5) * SCALE;
        dst.im = (bq as f32 - 127.5) * SCALE;
    }
    (n, clipped)
}

#[inline]
pub fn convert_cu8_to_cf32(raw_bytes: &[u8], out: &mut [Complex32]) -> usize {
    convert_cu8_to_cf32_with_clip(raw_bytes, out).0
}

/// Fast conversion of `SoapySDR` `Complex<u8>` (`CU8`) samples into `Complex32` + 8-bit clip count.
#[inline]
pub fn convert_cu8_complex_to_cf32(src: &[Complex<u8>], out: &mut [Complex32]) -> (usize, usize) {
    let n = src.len().min(out.len());
    const SCALE: f32 = 1.0 / 127.5;
    let mut clipped = 0usize;
    for (&c, dst) in src[..n].iter().zip(out[..n].iter_mut()) {
        if c.re == 0 || c.re == 255 || c.im == 0 || c.im == 255 {
            clipped += 1;
        }
        dst.re = (c.re as f32 - 127.5) * SCALE;
        dst.im = (c.im as f32 - 127.5) * SCALE;
    }
    (n, clipped)
}

/// Fast, auto-vectorizable conversion of little-endian interleaved `i16` IQ bytes
/// (`-32768..=32767`) into normalized `[-1.0, 1.0]` `Complex32`, returning
/// `(samples_converted, clipped_samples)`.
#[inline]
pub fn convert_cs16le_to_cf32_with_clip(raw_bytes: &[u8], out: &mut [Complex32]) -> (usize, usize) {
    let n = (raw_bytes.len() / 4).min(out.len());
    const SCALE: f32 = 1.0 / 32768.0;
    const RAIL_16: i16 = 32_700;
    let mut clipped = 0usize;
    for (quad, dst) in raw_bytes[..n * 4].chunks_exact(4).zip(out[..n].iter_mut()) {
        let i = i16::from_le_bytes([quad[0], quad[1]]);
        let q = i16::from_le_bytes([quad[2], quad[3]]);
        if i <= -RAIL_16 || i >= RAIL_16 || q <= -RAIL_16 || q >= RAIL_16 {
            clipped += 1;
        }
        dst.re = (i as f32) * SCALE;
        dst.im = (q as f32) * SCALE;
    }
    (n, clipped)
}

#[inline]
pub fn convert_cs16le_to_cf32(raw_bytes: &[u8], out: &mut [Complex32]) -> usize {
    convert_cs16le_to_cf32_with_clip(raw_bytes, out).0
}

/// Fast conversion of `SoapySDR` `Complex<i16>` (`CS16`) samples into `Complex32` + 16-bit clip count.
#[inline]
pub fn convert_cs16_complex_to_cf32(src: &[Complex<i16>], out: &mut [Complex32]) -> (usize, usize) {
    let n = src.len().min(out.len());
    const SCALE: f32 = 1.0 / 32768.0;
    const RAIL_16: i16 = 32_700;
    let mut clipped = 0usize;
    for (&c, dst) in src[..n].iter().zip(out[..n].iter_mut()) {
        if c.re <= -RAIL_16 || c.re >= RAIL_16 || c.im <= -RAIL_16 || c.im >= RAIL_16 {
            clipped += 1;
        }
        dst.re = (c.re as f32) * SCALE;
        dst.im = (c.im as f32) * SCALE;
    }
    (n, clipped)
}

/// Fast conversion of little-endian `complex64` (`f32` I, `f32` Q) bytes into `Complex32`.
#[inline]
pub fn convert_cf32le_to_cf32(raw_bytes: &[u8], out: &mut [Complex32]) -> usize {
    let n = (raw_bytes.len() / 8).min(out.len());
    for (oct, dst) in raw_bytes[..n * 8].chunks_exact(8).zip(out[..n].iter_mut()) {
        dst.re = f32::from_le_bytes([oct[0], oct[1], oct[2], oct[3]]);
        dst.im = f32::from_le_bytes([oct[4], oct[5], oct[6], oct[7]]);
    }
    n
}

/// Count rail-clipped samples (`|re| >= 0.996 || |im| >= 0.996`) in an already-float `CF32` slice.
#[inline]
pub fn count_cf32_clips(buf: &[Complex32]) -> usize {
    const RAIL_F32: f32 = 0.996;
    buf.iter()
        .filter(|c| c.re.abs() >= RAIL_F32 || c.im.abs() >= RAIL_F32)
        .count()
}
