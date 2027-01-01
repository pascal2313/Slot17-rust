use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;

use crate::dsp::tetra::MatchRule;
use crate::dsp::DetectionEvent;

const MIN_SAMPLES: usize = 20;
const MIN_CHANNELS: usize = 3;
const MAX_HISTORY: usize = 64;

#[derive(Debug, Error)]
pub enum AutoCalError {
    #[error("failed to read learned PPM file {path}: {source}")]
    Read {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("invalid learned PPM data: {0}")]
    Json(#[from] serde_json::Error),
    #[error("invalid learned PPM data: {0}")]
    Invalid(String),
    #[error("failed to write learned PPM file {path}: {source}")]
    Write {
        path: PathBuf,
        source: std::io::Error,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct CalibrationStore {
    schema_version: u8,
    receivers: BTreeMap<String, CalibrationRecord>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct CalibrationRecord {
    ppm: f32,
    sample_count: usize,
    channel_count: usize,
    updated_unix_s: u64,
}

#[derive(Debug, Clone, Copy)]
struct Observation {
    ppm: f32,
    channel: u16,
}

pub struct AutoCalibrator {
    path: PathBuf,
    receiver_key: String,
    loaded_ppm: Option<f32>,
    samples: Vec<Observation>,
    samples_since_save: usize,
}

impl AutoCalibrator {
    pub fn open(path: impl Into<PathBuf>, receiver_identity: &str) -> Result<Self, AutoCalError> {
        let path = path.into();
        let receiver_key = receiver_fingerprint(receiver_identity);
        let store = read_store(&path)?;
        if store.schema_version != 1 {
            return Err(AutoCalError::Invalid(format!(
                "unsupported schema version {}",
                store.schema_version
            )));
        }
        let loaded_ppm = match store.receivers.get(&receiver_key) {
            Some(record) if !record.ppm.is_finite() || record.ppm.abs() > 100.0 => {
                return Err(AutoCalError::Invalid(format!(
                    "receiver correction {} is outside +/-100 ppm",
                    record.ppm
                )))
            }
            Some(record) => Some(record.ppm),
            None => None,
        };
        Ok(Self {
            path,
            receiver_key,
            loaded_ppm,
            samples: Vec::with_capacity(MAX_HISTORY),
            samples_since_save: 0,
        })
    }

    pub fn loaded_ppm(&self) -> Option<f32> {
        self.loaded_ppm
    }

    /// Add one eligible strong match; returns a newly learned correction for immediate use.
    pub fn observe(
        &mut self,
        event: &DetectionEvent,
        current_ppm: f32,
    ) -> Result<Option<f32>, AutoCalError> {
        if event.is_pulse
            || event.snr_db < 15.0
            || event.rule != Some(MatchRule::Standard)
            || event.band_edge
            || event.air_channel
            || (190..=199).contains(&event.tetra_channel)
        {
            return Ok(None);
        }
        let (Some(carrier_hz), Some(noise_hz)) = (event.carrier_offset_hz, event.carrier_noise_hz)
        else {
            return Ok(None);
        };
        if !current_ppm.is_finite()
            || !carrier_hz.is_finite()
            || !noise_hz.is_finite()
            || noise_hz > 80.0
            || carrier_hz.abs() > 5_000.0
            || event.frequency_hz <= 1_000_000.0
        {
            return Ok(None);
        }

        let sample_ppm =
            current_ppm + (carrier_hz as f64 / event.frequency_hz) as f32 * 1_000_000.0;
        if !sample_ppm.is_finite() || sample_ppm.abs() > 100.0 {
            return Ok(None);
        }
        self.samples.push(Observation {
            ppm: sample_ppm,
            channel: event.tetra_channel,
        });
        self.samples_since_save += 1;
        if self.samples.len() > MAX_HISTORY {
            self.samples.remove(0);
        }

        let channels: BTreeSet<u16> = self.samples.iter().map(|sample| sample.channel).collect();
        if self.samples.len() < MIN_SAMPLES || channels.len() < MIN_CHANNELS {
            return Ok(None);
        }

        let mut values: Vec<f32> = self.samples.iter().map(|sample| sample.ppm).collect();
        values.sort_unstable_by(f32::total_cmp);
        let median = values[values.len() / 2];
        if self.samples_since_save < MIN_SAMPLES {
            return Ok(None);
        }
        if self
            .loaded_ppm
            .map_or(false, |previous| (previous - median).abs() < 0.02)
        {
            self.samples_since_save = 0;
            return Ok(None);
        }

        self.save(median, channels.len())?;
        self.samples_since_save = 0;
        self.loaded_ppm = Some(median);
        Ok(Some(median))
    }

    fn save(&self, ppm: f32, channel_count: usize) -> Result<(), AutoCalError> {
        let mut store = read_store(&self.path)?;
        store.receivers.insert(
            self.receiver_key.clone(),
            CalibrationRecord {
                ppm,
                sample_count: self.samples.len(),
                channel_count,
                updated_unix_s: SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_secs(),
            },
        );
        let parent = self.path.parent().unwrap_or_else(|| Path::new("."));
        fs::create_dir_all(parent).map_err(|source| AutoCalError::Write {
            path: parent.to_path_buf(),
            source,
        })?;
        let file_name = self
            .path
            .file_name()
            .and_then(|name| name.to_str())
            .unwrap_or("learned_ppm.json");
        let temp_path = parent.join(format!(".{file_name}.{}.tmp", std::process::id()));
        let result = (|| {
            let mut file = OpenOptions::new()
                .create(true)
                .truncate(true)
                .write(true)
                .open(&temp_path)?;
            serde_json::to_writer_pretty(&mut file, &store).map_err(std::io::Error::other)?;
            file.write_all(b"\n")?;
            file.sync_all()?;
            fs::rename(&temp_path, &self.path)?;
            Ok::<(), std::io::Error>(())
        })();
        if let Err(source) = result {
            let _ = fs::remove_file(&temp_path);
            return Err(AutoCalError::Write {
                path: self.path.clone(),
                source,
            });
        }
        Ok(())
    }
}

fn read_store(path: &Path) -> Result<CalibrationStore, AutoCalError> {
    match fs::read(path) {
        Ok(bytes) => Ok(serde_json::from_slice(&bytes)?),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(CalibrationStore {
            schema_version: 1,
            receivers: BTreeMap::new(),
        }),
        Err(source) => Err(AutoCalError::Read {
            path: path.to_path_buf(),
            source,
        }),
    }
}

pub fn receiver_fingerprint(identity: &str) -> String {
    let digest = Sha256::digest(identity.as_bytes());
    let mut result = String::with_capacity(digest.len() * 2);
    for byte in digest {
        use std::fmt::Write as _;
        let _ = write!(result, "{byte:02x}");
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::tetra::{MatchRule, TrainingKind};

    fn event(channel: u16, offset_hz: f32) -> DetectionEvent {
        DetectionEvent {
            window_id: 1,
            event_id: channel as u64,
            tetra_channel: channel,
            frequency_hz: 383_000_000.0,
            freq_mhz: 383.0,
            band_edge: false,
            air_channel: false,
            is_pulse: false,
            standby: None,
            training: Some(TrainingKind::Nub1),
            rule: Some(MatchRule::Standard),
            snr_db: 20.0,
            rssi_dbfs: -40.0,
            correlation: 0.9,
            modulation_coherence: 0.8,
            residual_offset_hz: offset_hz,
            carrier_offset_hz: Some(offset_hz),
            carrier_noise_hz: Some(4.0),
            duration_ms: 12.9,
            stream_time_s: 0.0,
            hits_60s: 1,
            call_like: false,
            coincident_impulse: false,
        }
    }

    #[test]
    fn learns_and_persists_only_after_twenty_strong_samples_on_three_channels() {
        let dir = std::env::temp_dir().join(format!(
            "slot17-autocal-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let path = dir.join("learned_ppm.json");
        let mut learner = AutoCalibrator::open(&path, "airspy-test").unwrap();
        let carrier_offset = 4.0 * 383.0;

        for i in 0..19 {
            assert_eq!(
                learner
                    .observe(&event(40 + (i % 3), carrier_offset), 0.0)
                    .unwrap(),
                None
            );
        }
        let learned = learner
            .observe(&event(40, carrier_offset), 0.0)
            .unwrap()
            .expect("calibration threshold reached");
        assert!((learned - 4.0).abs() < 0.02);

        let loaded = AutoCalibrator::open(&path, "airspy-test").unwrap();
        assert!((loaded.loaded_ppm().unwrap() - learned).abs() < 0.001);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn rejects_weak_coherent_pulse_and_air_band_observations() {
        let dir =
            std::env::temp_dir().join(format!("slot17-autocal-reject-{}", std::process::id()));
        let path = dir.join("learned_ppm.json");
        let mut learner = AutoCalibrator::open(&path, "receiver").unwrap();
        let mut weak = event(40, 1_500.0);
        weak.snr_db = 10.0;
        assert_eq!(learner.observe(&weak, 0.0).unwrap(), None);
        let mut pulse = event(40, 1_500.0);
        pulse.is_pulse = true;
        assert_eq!(learner.observe(&pulse, 0.0).unwrap(), None);
        let mut air = event(195, 1_500.0);
        air.air_channel = true;
        assert_eq!(learner.observe(&air, 0.0).unwrap(), None);
        assert!(!path.exists());
    }

    #[test]
    fn keeps_learning_after_the_recent_sample_window_is_full() {
        let dir = std::env::temp_dir().join(format!(
            "slot17-autocal-rolling-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let path = dir.join("learned_ppm.json");
        let mut learner = AutoCalibrator::open(&path, "receiver").unwrap();
        let four_ppm_offset = 4.0 * 383.0;

        for i in 0..20 {
            let result = learner
                .observe(&event(40 + (i % 3), four_ppm_offset), 0.0)
                .unwrap();
            if i == 19 {
                assert!((result.unwrap() - 4.0).abs() < 0.01);
            }
        }
        for i in 0..80 {
            learner.observe(&event(40 + (i % 3), 0.0), 4.0).unwrap();
        }

        let mut updated = None;
        for i in 0..40 {
            updated = learner
                .observe(&event(40 + (i % 3), four_ppm_offset), 4.0)
                .unwrap()
                .or(updated);
        }
        assert!(
            updated.map_or(false, |ppm| (ppm - 8.0).abs() < 0.01),
            "rolling calibration should persist a changed receiver correction"
        );
        let _ = fs::remove_dir_all(&dir);
    }
}
