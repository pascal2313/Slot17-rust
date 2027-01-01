use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("failed to read config file {path}: {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("failed to parse TOML config: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("invalid configuration: {0}")]
    Validation(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SdrDriver {
    File,
    Rtlsdr,
    Airspy,
}

impl SdrDriver {
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::File => "file",
            Self::Rtlsdr => "rtlsdr",
            Self::Airspy => "airspy",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FileSampleFormat {
    Auto,
    Cu8,
    Cs16,
    Cf32,
}

impl Default for FileSampleFormat {
    fn default() -> Self {
        Self::Auto
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct AppConfig {
    pub sdr: SdrConfig,
    pub dsp: DspConfig,
    pub gpio: GpioConfig,
    pub ble: BleConfig,
    pub web: WebConfig,
    pub logger: LoggerConfig,
    pub recorder: RecorderConfig,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            sdr: SdrConfig::default(),
            dsp: DspConfig::default(),
            gpio: GpioConfig::default(),
            ble: BleConfig::default(),
            web: WebConfig::default(),
            logger: LoggerConfig::default(),
            recorder: RecorderConfig::default(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct SdrConfig {
    pub driver: SdrDriver,
    pub device_args: String,
    pub center_freq_hz: u64,
    pub sample_rate_hz: u32,
    pub ppm: f32,
    pub bias_tee: bool,
    pub usb_wait_timeout_s: u64,
    pub startup_grace_s: u64,
    pub rtlsdr_gain_db: f32,
    pub airspy_lna_gain: u8,
    pub airspy_mixer_gain: u8,
    pub airspy_vga_gain: u8,
    /// Automatically learn receiver PPM error during drives (Slot17 1.10.0 `autocal`) and reuse on next start.
    pub autocal_enabled: bool,
    /// Persistent JSON file storing learned PPM per receiver.
    pub autocal_file: PathBuf,
    pub file: FileSourceConfig,
}

impl Default for SdrConfig {
    fn default() -> Self {
        Self {
            driver: SdrDriver::File,
            device_args: String::new(),
            center_freq_hz: 382_500_000,
            sample_rate_hz: 6_000_000,
            ppm: 0.0,
            bias_tee: false,
            usb_wait_timeout_s: 15,
            startup_grace_s: 60,
            rtlsdr_gain_db: 29.7,
            airspy_lna_gain: 12,
            airspy_mixer_gain: 12,
            airspy_vga_gain: 12,
            autocal_enabled: true,
            autocal_file: PathBuf::from("/var/lib/slot17-rust/learned_ppm.json"),
            file: FileSourceConfig::default(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct FileSourceConfig {
    pub path: PathBuf,
    pub format: FileSampleFormat,
    pub realtime: bool,
    pub loop_playback: bool,
}

impl Default for FileSourceConfig {
    fn default() -> Self {
        Self {
            path: PathBuf::new(),
            format: FileSampleFormat::Auto,
            realtime: false,
            loop_playback: false,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct DspConfig {
    pub threshold_db: f32,
    pub window_hop_s: f32,
    pub window_overlap_s: f32,
    /// Most channels verified per window. The default covers the whole band; `confirm_budget_s` is
    /// what limits the work.
    pub max_candidates_per_window: usize,
    pub max_bursts_per_candidate: usize,
    /// Longest time spent on one window, in seconds, before unchecked candidates are given up (and
    /// counted). Never more than 80% of `window_hop_s`. `0` = no limit, for offline files.
    pub confirm_budget_s: f32,
    /// Enable 384.000 MHz Airspy internal clock-line suppression (`quiet_line`, Slot17 1.10.0) so L159 & L160 stay active.
    pub quiet_clock_line: bool,
    /// Enable detection of ~2 ms idle-radio linearisation pulses (`pulse.py`, Slot17 1.10.0: bar only, no sound).
    pub detect_pulses: bool,
    /// Optional lock-free atomic cell allowing live Web-UI `threshold_db` adjustments without restarting SDR.
    #[serde(skip)]
    pub live_threshold_bits: Option<std::sync::Arc<std::sync::atomic::AtomicU32>>,
    /// Optional live receiver correction updated by the runtime autocalibrator.
    #[serde(skip)]
    pub live_ppm_bits: Option<std::sync::Arc<std::sync::atomic::AtomicU32>>,
    /// Evidence recorder fed with raw IQ and inspected bursts.
    #[serde(skip)]
    pub recorder: Option<std::sync::Arc<crate::recorder::Recorder>>,
}

impl Default for DspConfig {
    fn default() -> Self {
        Self {
            threshold_db: 8.0,
            window_hop_s: 0.25,
            window_overlap_s: 0.064,
            max_candidates_per_window: 200,
            max_bursts_per_candidate: 16,
            confirm_budget_s: 0.18,
            quiet_clock_line: true,
            detect_pulses: true,
            live_threshold_bits: None,
            live_ppm_bits: None,
            recorder: None,
        }
    }
}

impl DspConfig {
    /// Time limit per window, or `None` when unlimited.
    pub fn confirm_budget(&self) -> Option<std::time::Duration> {
        (self.confirm_budget_s > 0.0).then(|| {
            std::time::Duration::from_secs_f32(self.confirm_budget_s.min(0.8 * self.window_hop_s))
        })
    }

    #[inline]
    pub fn effective_threshold_db(&self) -> f32 {
        if let Some(cell) = &self.live_threshold_bits {
            let v = f32::from_bits(cell.load(std::sync::atomic::Ordering::Relaxed));
            if v.is_finite() && v >= 1.0 {
                return v;
            }
        }
        self.threshold_db
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct GpioConfig {
    pub enabled: bool,
    pub chip: String,
    pub status_led_line: u32,
    pub burst_led_line: u32,
    pub buzzer_line: Option<u32>,
    pub buzzer_min_snr_db: f32,
    pub buzzer_cooldown_ms: u64,
    pub active_low: bool,
}

impl Default for GpioConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            chip: "/dev/gpiochip0".to_string(),
            status_led_line: 17,
            burst_led_line: 27,
            buzzer_line: None,
            buzzer_min_snr_db: 18.0,
            buzzer_cooldown_ms: 4_000,
            active_low: false,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct BleConfig {
    /// Advertise direct Bluetooth Low Energy GATT link to phone (no Wi-Fi hotspot needed).
    pub enabled: bool,
    /// BLE peripheral name shown in the Slot17 phone app picker.
    pub name: String,
    /// Optional explicit 27-char pairing code (`XXXX-XXXX-...`). If empty, loaded/generated at `pairing_code_file`.
    pub pairing_code: String,
    /// Path where an auto-generated 27-char pairing code is persisted across reboots.
    pub pairing_code_file: PathBuf,
}

impl Default for BleConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            name: "Slot17".to_string(),
            pairing_code: String::new(),
            pairing_code_file: PathBuf::from("/var/lib/slot17-rust/bluetooth_code.txt"),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct WebConfig {
    pub enabled: bool,
    pub bind: String,
    pub viewer_key: String,
}

impl Default for WebConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            bind: "0.0.0.0:5732".to_string(),
            viewer_key: String::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LoggerConfig {
    /// Enable temporary RAM (`tmpfs`) JSONL event logging (`events.jsonl`).
    pub enabled: bool,
    /// Directory where `events.jsonl` (and rotated `events.prev.jsonl`) are written.
    /// Defaults to `/run/slot17/logs` (`tmpfs` RAM disk managed by systemd `RuntimeDirectory=slot17`).
    pub dir: PathBuf,
    /// Maximum combined RAM footprint in megabytes for `events.jsonl` + `events.prev.jsonl`.
    pub max_mb: usize,
}

impl Default for LoggerConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            dir: PathBuf::from("/run/slot17/logs"),
            max_mb: 16,
        }
    }
}

/// Evidence recorder: rewind button, burst snippets and an event log that survives a power cut.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct RecorderConfig {
    pub enabled: bool,
    pub dir: PathBuf,
    /// Raw IQ kept in RAM: 24 MB per second at 6 MS/s. Shortened when memory is scarce.
    pub ring_s: f32,
    /// Seconds saved before and after a mark.
    pub pre_s: f32,
    pub post_s: f32,
    /// Strongest rejected bursts stored per window, next to every confirmed one.
    pub rejected_per_window: usize,
    /// Limit for the snippets of one session.
    pub max_snippet_mb: u32,
    /// Limit for the whole directory. The least important recordings make room for better ones.
    pub max_mb: u32,
    /// Disk space that is always left alone.
    pub min_free_mb: u32,
}

impl Default for RecorderConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            dir: PathBuf::from("/var/lib/slot17-rust/recordings"),
            ring_s: 60.0,
            pre_s: 30.0,
            post_s: 10.0,
            rejected_per_window: 4,
            max_snippet_mb: 2_000,
            max_mb: 28_000,
            min_free_mb: 4_000,
        }
    }
}

impl AppConfig {
    pub fn from_toml_file(path: &Path) -> Result<Self, ConfigError> {
        let raw = fs::read_to_string(path).map_err(|source| ConfigError::Io {
            path: path.to_path_buf(),
            source,
        })?;
        let cfg: Self = toml::from_str(&raw)?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.sdr.sample_rate_hz == 0 {
            return Err(ConfigError::Validation(
                "sdr.sample_rate_hz must be > 0".into(),
            ));
        }
        if !self.sdr.ppm.is_finite() || self.sdr.ppm.abs() > 100.0 {
            return Err(ConfigError::Validation(
                "sdr.ppm must be finite and within +/-100 ppm".into(),
            ));
        }
        if !self.dsp.threshold_db.is_finite() || self.dsp.threshold_db < 1.0 {
            return Err(ConfigError::Validation(
                "dsp.threshold_db must be finite and >= 1.0 dB".into(),
            ));
        }
        if !self.dsp.confirm_budget_s.is_finite() || self.dsp.confirm_budget_s < 0.0 {
            return Err(ConfigError::Validation(
                "dsp.confirm_budget_s must be finite and >= 0 (0 = no limit)".into(),
            ));
        }
        if self.dsp.window_hop_s <= 0.05 || self.dsp.window_hop_s > 5.0 {
            return Err(ConfigError::Validation(
                "dsp.window_hop_s must be in (0.05, 5.0]".into(),
            ));
        }
        if self.sdr.airspy_lna_gain > 14
            || self.sdr.airspy_mixer_gain > 15
            || self.sdr.airspy_vga_gain > 15
        {
            return Err(ConfigError::Validation(
                "airspy stage gains out of hardware bounds (lna<=14, mixer<=15, vga<=15)".into(),
            ));
        }
        if self.gpio.enabled && self.gpio.status_led_line == self.gpio.burst_led_line {
            return Err(ConfigError::Validation(
                "gpio.status_led_line and gpio.burst_led_line must use distinct GPIO lines".into(),
            ));
        }
        if let Some(buz) = self.gpio.buzzer_line {
            if self.gpio.enabled
                && (buz == self.gpio.status_led_line || buz == self.gpio.burst_led_line)
            {
                return Err(ConfigError::Validation(
                    "gpio.buzzer_line must be distinct from LED GPIO lines".into(),
                ));
            }
        }
        if self.ble.enabled && self.ble.name.trim().is_empty() {
            return Err(ConfigError::Validation(
                "ble.name must not be empty when ble.enabled = true".into(),
            ));
        }
        if self.logger.enabled && (self.logger.max_mb == 0 || self.logger.max_mb > 512) {
            return Err(ConfigError::Validation(
                "logger.max_mb must be in 1..=512".into(),
            ));
        }
        let rec = &self.recorder;
        let seconds_ok = [rec.ring_s, rec.pre_s, rec.post_s]
            .iter()
            .all(|s| s.is_finite() && (0.0..=170.0).contains(s));
        if rec.enabled && (!seconds_ok || rec.pre_s + rec.post_s > 170.0) {
            return Err(ConfigError::Validation(
                "recorder.ring_s and pre_s + post_s must be in 0..=170 seconds".into(),
            ));
        }
        Ok(())
    }
}
