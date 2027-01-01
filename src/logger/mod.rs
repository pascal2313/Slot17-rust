//! Temporary, bounded RAM (`tmpfs`) JSONL event logger (`events.jsonl`).
//!
//! Designed for zero impact on the real-time SDR/DSP threads and zero SD-card wear:
//! - Writes strictly to a dedicated background OS thread over a bounded non-blocking channel.
//! - Stores compact JSONL records in RAM (`/run/slot17/logs/events.jsonl` by default).
//! - Enforces a strict byte cap (`max_mb`, rotating `events.jsonl` -> `events.prev.jsonl`)
//!   so `tmpfs` memory usage can never grow unbounded even on a 512 MB Pi Zero 2 W.

use std::borrow::Cow;
use std::fs::{self, File, OpenOptions};
use std::io::{BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{mpsc, Arc};
use std::thread::{self, JoinHandle};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use tracing::{info, warn};

use crate::config::LoggerConfig;
use crate::dsp::DetectionEvent;

const ACTIVE_LOG_FILENAME: &str = "events.jsonl";
const PREV_LOG_FILENAME: &str = "events.prev.jsonl";
const QUEUE_CAPACITY: usize = 2_048;

/// Compact JSONL record written for every confirmed TETRA burst or user sighting mark.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoggedEventRecord {
    pub schema_version: u8,
    pub record_type: Cow<'static, str>,
    pub session_id: String,
    pub timestamp_ms: u64,
    pub stream_time_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub window_id: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub event_id: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub channel: Option<u16>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub freq_mhz: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub snr_db: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rssi_dbfs: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub noise_floor_dbfs: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub training: Option<Cow<'static, str>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rule: Option<Cow<'static, str>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub correlation: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub modulation_coherence: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub residual_offset_hz: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub carrier_offset_hz: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub carrier_noise_hz: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub duration_ms: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hits_60s: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub call_like: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coincident_impulse: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub band_edge: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub air_channel: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train_pulses: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train_s: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train_peak_db: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub trend: Option<Cow<'static, str>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radios: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub followed: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Live telemetry snapshot of the temporary RAM logger exposed to the Web-UI.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoggerStatusSnapshot {
    pub enabled: bool,
    pub path: String,
    pub written_events: u64,
    pub dropped_events: u64,
    pub active_bytes: u64,
    pub total_bytes: u64,
    pub max_bytes: u64,
    pub rotations: u64,
}

enum LoggerCommand {
    WriteLine(String),
    Clear,
    Shutdown,
}

struct SharedLoggerMetrics {
    enabled: bool,
    dir: PathBuf,
    active_path: PathBuf,
    prev_path: PathBuf,
    max_bytes: u64,
    written_events: AtomicU64,
    dropped_events: AtomicU64,
    active_bytes: AtomicU64,
    prev_bytes: AtomicU64,
    rotations: AtomicU64,
}

/// Non-blocking clonable handle passed to the DSP callback and WebHub.
#[derive(Clone)]
pub struct EventLoggerHandle {
    session_id: String,
    tx: Option<mpsc::SyncSender<LoggerCommand>>,
    metrics: Arc<SharedLoggerMetrics>,
}

impl EventLoggerHandle {
    pub fn disabled() -> Self {
        let dir = PathBuf::from("/run/slot17/logs");
        Self {
            session_id: String::new(),
            tx: None,
            metrics: Arc::new(SharedLoggerMetrics {
                enabled: false,
                active_path: dir.join(ACTIVE_LOG_FILENAME),
                prev_path: dir.join(PREV_LOG_FILENAME),
                dir,
                max_bytes: 0,
                written_events: AtomicU64::new(0),
                dropped_events: AtomicU64::new(0),
                active_bytes: AtomicU64::new(0),
                prev_bytes: AtomicU64::new(0),
                rotations: AtomicU64::new(0),
            }),
        }
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.metrics.enabled && self.tx.is_some()
    }

    #[inline]
    pub fn active_path(&self) -> &Path {
        &self.metrics.active_path
    }

    /// Queue a confirmed TETRA burst detection without blocking the DSP worker.
    pub fn log_detection(
        &self,
        ev: &DetectionEvent,
        noise_floor_dbfs: f32,
        timestamp_ms: u64,
    ) {
        let Some(tx) = &self.tx else { return };
        let rec = LoggedEventRecord {
            schema_version: 1,
            record_type: Cow::Borrowed(if ev.is_pulse {
                "tetra_pulse"
            } else {
                "tetra_detection"
            }),
            session_id: self.session_id.clone(),
            timestamp_ms,
            stream_time_s: (ev.stream_time_s * 1_000.0).round() / 1_000.0,
            window_id: Some(ev.window_id),
            event_id: Some(ev.event_id),
            channel: Some(ev.tetra_channel),
            freq_mhz: Some((ev.freq_mhz * 10_000.0).round() / 10_000.0),
            snr_db: Some((ev.snr_db * 10.0).round() / 10.0),
            rssi_dbfs: Some((ev.rssi_dbfs * 10.0).round() / 10.0),
            noise_floor_dbfs: Some((noise_floor_dbfs * 10.0).round() / 10.0),
            training: ev.training.map(|v| Cow::Borrowed(v.as_str())),
            rule: ev.rule.map(|v| Cow::Borrowed(v.as_str())),
            correlation: (!ev.is_pulse).then(|| (ev.correlation * 1_000.0).round() / 1_000.0),
            modulation_coherence: Some((ev.modulation_coherence * 1_000.0).round() / 1_000.0),
            residual_offset_hz: Some((ev.residual_offset_hz * 10.0).round() / 10.0),
            carrier_offset_hz: ev.carrier_offset_hz.map(|v| (v * 10.0).round() / 10.0),
            carrier_noise_hz: ev.carrier_noise_hz.map(|v| (v * 10.0).round() / 10.0),
            duration_ms: Some((ev.duration_ms * 100.0).round() / 100.0),
            hits_60s: Some(ev.hits_60s),
            call_like: Some(ev.call_like),
            coincident_impulse: Some(ev.coincident_impulse),
            band_edge: Some(ev.band_edge),
            air_channel: Some(ev.air_channel),
            train: ev.standby.as_ref().map(|info| info.train),
            train_pulses: ev.standby.as_ref().map(|info| info.train_pulses),
            train_s: ev.standby.as_ref().map(|info| info.train_s),
            train_peak_db: ev.standby.as_ref().and_then(|info| info.train_peak_db),
            trend: ev
                .standby
                .as_ref()
                .and_then(|info| info.trend)
                .map(|trend| Cow::Borrowed(trend.as_str())),
            radios: ev.standby.as_ref().map(|info| info.radios),
            followed: ev.standby.as_ref().map(|info| info.followed),
            label: None,
            note: None,
        };
        self.enqueue_record(&rec, tx);
    }

    /// Queue a user sighting mark (from phone BLE/HTTP `mark` action or Web-UI) into the same timeline.
    pub fn log_mark(
        &self,
        label: &str,
        note: Option<&str>,
        stream_time_s: f64,
        timestamp_ms: u64,
    ) {
        let Some(tx) = &self.tx else { return };
        let rec = LoggedEventRecord {
            schema_version: 1,
            record_type: Cow::Borrowed("user_mark"),
            session_id: self.session_id.clone(),
            timestamp_ms,
            stream_time_s: (stream_time_s * 1_000.0).round() / 1_000.0,
            window_id: None,
            event_id: None,
            channel: None,
            freq_mhz: None,
            snr_db: None,
            rssi_dbfs: None,
            noise_floor_dbfs: None,
            training: None,
            rule: None,
            correlation: None,
            modulation_coherence: None,
            residual_offset_hz: None,
            carrier_offset_hz: None,
            carrier_noise_hz: None,
            duration_ms: None,
            hits_60s: None,
            call_like: None,
            coincident_impulse: None,
            band_edge: None,
            air_channel: None,
            train: None,
            train_pulses: None,
            train_s: None,
            train_peak_db: None,
            trend: None,
            radios: None,
            followed: None,
            label: Some(label.to_string()),
            note: note.map(|s| s.to_string()),
        };
        self.enqueue_record(&rec, tx);
    }

    /// Request clearing the temporary RAM logs (`events.jsonl` and `events.prev.jsonl`).
    pub fn clear(&self) {
        if let Some(tx) = &self.tx {
            let _ = tx.try_send(LoggerCommand::Clear);
        }
    }

    fn enqueue_record(&self, rec: &LoggedEventRecord, tx: &mpsc::SyncSender<LoggerCommand>) {
        match serde_json::to_string(rec) {
            Ok(mut line) => {
                line.push('\n');
                if tx.try_send(LoggerCommand::WriteLine(line)).is_err() {
                    self.metrics.dropped_events.fetch_add(1, Ordering::Relaxed);
                }
            }
            Err(_) => {
                self.metrics.dropped_events.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    pub fn status_snapshot(&self) -> LoggerStatusSnapshot {
        let active = self.metrics.active_bytes.load(Ordering::Relaxed);
        let prev = self.metrics.prev_bytes.load(Ordering::Relaxed);
        LoggerStatusSnapshot {
            enabled: self.is_enabled(),
            path: self.metrics.active_path.display().to_string(),
            written_events: self.metrics.written_events.load(Ordering::Relaxed),
            dropped_events: self.metrics.dropped_events.load(Ordering::Relaxed),
            active_bytes: active,
            total_bytes: active.saturating_add(prev),
            max_bytes: self.metrics.max_bytes,
            rotations: self.metrics.rotations.load(Ordering::Relaxed),
        }
    }

    /// Read combined JSONL bytes (`events.prev.jsonl` + `events.jsonl`) in chronological order
    /// for quick HTTP download from the Pi before power-off.
    pub fn read_combined_jsonl(&self) -> std::io::Result<Vec<u8>> {
        if !self.metrics.enabled {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        if let Ok(mut prev) = File::open(&self.metrics.prev_path) {
            let _ = prev.read_to_end(&mut out);
        }
        if let Ok(mut active) = File::open(&self.metrics.active_path) {
            let _ = active.read_to_end(&mut out);
        }
        Ok(out)
    }

    #[allow(dead_code)]
    pub fn dir(&self) -> &Path {
        &self.metrics.dir
    }
}

/// Owns the background writer OS-thread and flushes remaining queued lines on clean shutdown.
pub struct EventLoggerWorker {
    handle: EventLoggerHandle,
    tx: Option<mpsc::SyncSender<LoggerCommand>>,
    thread: Option<JoinHandle<()>>,
}

impl EventLoggerWorker {
    pub fn start(cfg: &LoggerConfig, session_id: String) -> Self {
        if !cfg.enabled {
            return Self {
                handle: EventLoggerHandle::disabled(),
                tx: None,
                thread: None,
            };
        }

        let dir = cfg.dir.clone();
        if let Err(err) = fs::create_dir_all(&dir) {
            warn!(
                dir = %dir.display(),
                error = %err,
                "Failed to create temporary logger directory — continuing with event logger disabled"
            );
            return Self {
                handle: EventLoggerHandle::disabled(),
                tx: None,
                thread: None,
            };
        }

        let active_path = dir.join(ACTIVE_LOG_FILENAME);
        let prev_path = dir.join(PREV_LOG_FILENAME);
        let max_bytes = ((cfg.max_mb as u64).max(1)) * 1024 * 1024;
        // Keep active + prev together <= max_bytes (each half gets 50% budget)
        let per_file_limit = (max_bytes / 2).max(64 * 1024);

        let initial_active = fs::metadata(&active_path).map(|m| m.len()).unwrap_or(0);
        let initial_prev = fs::metadata(&prev_path).map(|m| m.len()).unwrap_or(0);

        let file = match OpenOptions::new()
            .create(true)
            .append(true)
            .open(&active_path)
        {
            Ok(f) => f,
            Err(err) => {
                warn!(
                    path = %active_path.display(),
                    error = %err,
                    "Failed to open events.jsonl — continuing with event logger disabled"
                );
                return Self {
                    handle: EventLoggerHandle::disabled(),
                    tx: None,
                    thread: None,
                };
            }
        };

        let metrics = Arc::new(SharedLoggerMetrics {
            enabled: true,
            dir: dir.clone(),
            active_path: active_path.clone(),
            prev_path: prev_path.clone(),
            max_bytes,
            written_events: AtomicU64::new(0),
            dropped_events: AtomicU64::new(0),
            active_bytes: AtomicU64::new(initial_active),
            prev_bytes: AtomicU64::new(initial_prev),
            rotations: AtomicU64::new(0),
        });

        let (tx, rx) = mpsc::sync_channel::<LoggerCommand>(QUEUE_CAPACITY);
        let metrics_w = Arc::clone(&metrics);
        let session_for_start = session_id.clone();

        let thread = thread::Builder::new()
            .name("event-logger".into())
            .spawn(move || {
                let mut writer = BufWriter::with_capacity(16 * 1024, file);
                let mut current_bytes = initial_active;

                // Write a compact session_start marker line
                let ts_ms = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_millis() as u64)
                    .unwrap_or(0);
                let start_line = format!(
                    "{{\"schema_version\":1,\"record_type\":\"session_start\",\"session_id\":\"{}\",\"timestamp_ms\":{}}}\n",
                    session_for_start, ts_ms
                );
                if writer.write_all(start_line.as_bytes()).is_ok() && writer.flush().is_ok() {
                    current_bytes += start_line.len() as u64;
                    metrics_w.active_bytes.store(current_bytes, Ordering::Relaxed);
                }

                while let Ok(cmd) = rx.recv() {
                    match cmd {
                        LoggerCommand::WriteLine(line) => {
                            let line_bytes = line.len() as u64;
                            if current_bytes.saturating_add(line_bytes) > per_file_limit {
                                let _ = writer.flush();
                                drop(writer);
                                let _ = fs::rename(&metrics_w.active_path, &metrics_w.prev_path);
                                let prev_len = fs::metadata(&metrics_w.prev_path)
                                    .map(|m| m.len())
                                    .unwrap_or(current_bytes);
                                metrics_w.prev_bytes.store(prev_len, Ordering::Relaxed);
                                metrics_w.rotations.fetch_add(1, Ordering::Relaxed);

                                match OpenOptions::new()
                                    .create(true)
                                    .write(true)
                                    .truncate(true)
                                    .open(&metrics_w.active_path)
                                {
                                    Ok(new_file) => {
                                        writer = BufWriter::with_capacity(16 * 1024, new_file);
                                        current_bytes = 0;
                                    }
                                    Err(err) => {
                                        warn!(error = %err, "Failed to reopen rotated events.jsonl");
                                        break;
                                    }
                                }
                            }

                            if writer.write_all(line.as_bytes()).is_ok() && writer.flush().is_ok() {
                                current_bytes += line_bytes;
                                metrics_w.active_bytes.store(current_bytes, Ordering::Relaxed);
                                metrics_w.written_events.fetch_add(1, Ordering::Relaxed);
                            } else {
                                metrics_w.dropped_events.fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        LoggerCommand::Clear => {
                            let _ = writer.flush();
                            drop(writer);
                            let _ = fs::remove_file(&metrics_w.prev_path);
                            metrics_w.prev_bytes.store(0, Ordering::Relaxed);
                            match OpenOptions::new()
                                .create(true)
                                .write(true)
                                .truncate(true)
                                .open(&metrics_w.active_path)
                            {
                                Ok(new_file) => {
                                    writer = BufWriter::with_capacity(16 * 1024, new_file);
                                    current_bytes = 0;
                                    metrics_w.active_bytes.store(0, Ordering::Relaxed);
                                    metrics_w.written_events.store(0, Ordering::Relaxed);
                                }
                                Err(err) => {
                                    warn!(error = %err, "Failed to clear events.jsonl");
                                    break;
                                }
                            }
                        }
                        LoggerCommand::Shutdown => {
                            let _ = writer.flush();
                            break;
                        }
                    }
                }
            })
            .ok();

        info!(
            path = %active_path.display(),
            max_mb = cfg.max_mb,
            "Temporary RAM JSONL TETRA event logger active (0 SD-card writes)"
        );

        let handle = EventLoggerHandle {
            session_id,
            tx: Some(tx.clone()),
            metrics,
        };

        Self {
            handle,
            tx: Some(tx),
            thread,
        }
    }

    #[inline]
    pub fn handle(&self) -> EventLoggerHandle {
        self.handle.clone()
    }
}

impl Drop for EventLoggerWorker {
    fn drop(&mut self) {
        if let Some(tx) = self.tx.take() {
            let _ = tx.send(LoggerCommand::Shutdown);
        }
        if let Some(jh) = self.thread.take() {
            let _ = jh.join();
        }
    }
}
