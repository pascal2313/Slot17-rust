use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use num_complex::Complex32;
use serde::Deserialize;

use crate::config::{FileSampleFormat, SdrConfig};
use crate::sdr::{
    convert_cf32le_to_cf32, convert_cs16le_to_cf32_with_clip, convert_cu8_to_cf32_with_clip,
    count_cf32_clips, IqWireFormat, ReadBatch, SdrError, SdrSource, StreamInfo,
};

/// Optional Slot17 sidecar JSON metadata (`<file>.json` or `<stem>.json`).
#[derive(Debug, Default, Deserialize)]
struct SidecarMetadata {
    #[serde(default)]
    sample_rate_hz: Option<f64>,
    #[serde(default)]
    centre_hz: Option<f64>,
    #[serde(default)]
    tuning_hz: Option<f64>,
    #[serde(default)]
    format: Option<String>,
}

/// Offline IQ file reader supporting Slot17 `.iq` (`int16_iq_le`), `.c64` (`complex64_le`),
/// `.u8` / `.cu8` (RTL-SDR unsigned 8-bit), and optional sidecar `.json` metadata.
///
/// Uses a fixed pre-allocated byte scratch buffer so `read_samples` performs zero allocations.
pub struct FileSdrSource {
    reader: BufReader<File>,
    info: StreamInfo,
    raw_buf: Vec<u8>,
    realtime: bool,
    loop_playback: bool,
    next_tick: Option<Instant>,
}

impl FileSdrSource {
    const RAW_SCRATCH_BYTES: usize = 64 * 1024;

    pub fn open(sdr_cfg: &SdrConfig) -> Result<Self, SdrError> {
        Self::open_path(
            &sdr_cfg.file.path,
            sdr_cfg.file.format,
            sdr_cfg.center_freq_hz,
            sdr_cfg.sample_rate_hz,
            sdr_cfg.file.realtime,
            sdr_cfg.file.loop_playback,
        )
    }

    pub fn open_path(
        path: &Path,
        format_override: FileSampleFormat,
        fallback_center_hz: u64,
        fallback_rate_hz: u32,
        realtime: bool,
        loop_playback: bool,
    ) -> Result<Self, SdrError> {
        if path.as_os_str().is_empty() {
            return Err(SdrError::Config("sdr.file.path is empty".into()));
        }
        let file = File::open(path)?;
        let sidecar = Self::try_load_sidecar(path);

        let wire_format = match format_override {
            FileSampleFormat::Cu8 => IqWireFormat::Cu8,
            FileSampleFormat::Cs16 => IqWireFormat::Cs16,
            FileSampleFormat::Cf32 => IqWireFormat::Cf32,
            FileSampleFormat::Auto => Self::detect_wire_format(path, sidecar.as_ref())?,
        };

        let sample_rate_hz = sidecar
            .as_ref()
            .and_then(|m| m.sample_rate_hz)
            .map(|r| r.round() as u32)
            .unwrap_or(fallback_rate_hz);

        let center_freq_hz = sidecar
            .as_ref()
            .and_then(|m| m.centre_hz)
            .map(|c| c.round() as u64)
            .unwrap_or(fallback_center_hz);

        let tuning_freq_hz = sidecar
            .as_ref()
            .and_then(|m| m.tuning_hz)
            .map(|t| t.round() as u64);

        let is_narrowband = sample_rate_hz <= 250_000;

        let info = StreamInfo {
            source_name: format!("file:{}", path.display()),
            center_freq_hz,
            sample_rate_hz,
            wire_format,
            is_narrowband,
            tuning_freq_hz,
        };

        Ok(Self {
            reader: BufReader::with_capacity(Self::RAW_SCRATCH_BYTES, file),
            info,
            raw_buf: vec![0u8; Self::RAW_SCRATCH_BYTES],
            realtime,
            loop_playback,
            next_tick: None,
        })
    }

    fn try_load_sidecar(path: &Path) -> Option<SidecarMetadata> {
        // Slot17 uses `<name>.iq.json` / `<name>.c64.json` (Recorder) AND `<stem>.json` (capture.py / fixtures).
        let mut candidates = Vec::with_capacity(2);
        let mut appended = path.as_os_str().to_os_string();
        appended.push(".json");
        candidates.push(PathBuf::from(appended));
        candidates.push(path.with_extension("json"));

        for candidate in candidates {
            if let Ok(text) = std::fs::read_to_string(&candidate) {
                if let Ok(meta) = serde_json::from_str::<SidecarMetadata>(&text) {
                    return Some(meta);
                }
            }
        }
        None
    }

    fn detect_wire_format(
        path: &Path,
        sidecar: Option<&SidecarMetadata>,
    ) -> Result<IqWireFormat, SdrError> {
        if let Some(fmt) = sidecar.and_then(|s| s.format.as_deref()) {
            match fmt {
                "int16_iq_le" | "cs16" => return Ok(IqWireFormat::Cs16),
                "complex64_le" | "cf32" => return Ok(IqWireFormat::Cf32),
                "cu8" | "uint8_iq" => return Ok(IqWireFormat::Cu8),
                other => {
                    return Err(SdrError::Config(format!(
                        "unsupported sidecar IQ format '{other}'"
                    )))
                }
            }
        }

        match path
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| s.to_ascii_lowercase())
            .as_deref()
        {
            Some("iq") | Some("cs16") | Some("s16") => Ok(IqWireFormat::Cs16),
            Some("c64") | Some("cf32") | Some("fc32") => Ok(IqWireFormat::Cf32),
            Some("u8") | Some("cu8") | Some("raw") => Ok(IqWireFormat::Cu8),
            other => Err(SdrError::Config(format!(
                "cannot auto-detect IQ format from extension {:?}; set sdr.file.format explicitly",
                other
            ))),
        }
    }

    #[inline]
    fn bytes_per_sample(&self) -> usize {
        match self.info.wire_format {
            IqWireFormat::Cu8 => 2,
            IqWireFormat::Cs16 => 4,
            IqWireFormat::Cf32 => 8,
        }
    }
}

impl SdrSource for FileSdrSource {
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

        let bps = self.bytes_per_sample();
        let max_samples = (self.raw_buf.len() / bps).min(out.len());
        let want_bytes = max_samples * bps;

        let mut filled = 0usize;
        while filled < want_bytes {
            let n = self.reader.read(&mut self.raw_buf[filled..want_bytes])?;
            if n == 0 {
                if filled == 0 && self.loop_playback {
                    self.reader.seek(SeekFrom::Start(0))?;
                    continue;
                }
                break;
            }
            filled += n;
        }

        let whole_bytes = (filled / bps) * bps;
        if whole_bytes == 0 {
            return Ok(ReadBatch::default());
        }

        let (produced, clipped) = match self.info.wire_format {
            IqWireFormat::Cu8 => convert_cu8_to_cf32_with_clip(&self.raw_buf[..whole_bytes], out),
            IqWireFormat::Cs16 => {
                convert_cs16le_to_cf32_with_clip(&self.raw_buf[..whole_bytes], out)
            }
            IqWireFormat::Cf32 => {
                let n = convert_cf32le_to_cf32(&self.raw_buf[..whole_bytes], out);
                let c = count_cf32_clips(&out[..n]);
                (n, c)
            }
        };

        if self.realtime && produced > 0 {
            let chunk_dur =
                Duration::from_secs_f64(produced as f64 / self.info.sample_rate_hz as f64);
            let now = Instant::now();
            let target = match self.next_tick {
                Some(t) if t > now => {
                    std::thread::sleep(t - now);
                    t + chunk_dur
                }
                _ => now + chunk_dur,
            };
            self.next_tick = Some(target);
        }

        Ok(ReadBatch {
            samples: produced,
            clipped,
            dropped_events: 0,
        })
    }
}
