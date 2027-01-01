//! Local configuration and diagnostics UI with runtime controls and RAM-log access.
//!
//! Runs on a dedicated 1-thread (`current_thread`) Tokio background thread so network I/O
//! and JSON serialization never touch or block the real-time SDR / DSP OS-threads.

mod channels;
pub mod slot17_compat;
mod standby_sound;
pub mod telemetry;

use std::borrow::Cow;
use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use axum::extract::{Path as AxumPath, Query, Request, State};
use axum::http::{header, HeaderMap, StatusCode};
use axum::middleware::{self, Next};
use axum::response::{Html, IntoResponse, Redirect, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use tracing::{info, warn};

use crate::ble::frames::{BleChannelInput, BleMatchInput, BleStatusInput};
use crate::ble::{BleHub, BleRuntimeStatus};
use crate::config::WebConfig;
use crate::dsp::{DetectionEvent, WindowReport};
use crate::gpio::GpioHandle;
use crate::logger::{EventLoggerHandle, LoggerStatusSnapshot};
use crate::recorder::{Recorder, RecorderStatus};
use crate::sdr::health::StreamHealthMonitor;
use crate::web::slot17_compat::{
    Slot17DetectorBlock, Slot17DoctorBlock, Slot17MatchItem, Slot17OpRequest,
    Slot17OpStatus, Slot17PiHealthBlock, Slot17PiState, Slot17ServerMessage,
};
use crate::web::channels::ChannelBoard;
use crate::web::telemetry::HostTelemetrySampler;

const EMBEDDED_INDEX_HTML: &str = include_str!("index.html");
const EMBEDDED_ICON_180: &[u8] = include_bytes!("icon-180.png");
const EMBEDDED_ICON_512: &[u8] = include_bytes!("icon-512.png");
const EMBEDDED_MANIFEST_JSON: &str = r##"{"name":"Slot17","short_name":"Slot17","start_url":"/","scope":"/","display":"standalone","background_color":"#0b0e13","theme_color":"#0b0e13","icons":[{"src":"/icon-180.png","sizes":"180x180","type":"image/png"},{"src":"/icon-512.png","sizes":"512x512","type":"image/png","purpose":"any"}]}"##;
/// The Slot17 release whose phone feed this follows. The apps compare this number: under 1.12.0 (or a text such
/// as "Rust 0.1.0", which reads as 0) they switch every standby sound off.
const FEED_VERSION: &str = "1.13.0-rust";
const MAX_RECENT_MATCHES: usize = 40;
const MAX_OPS_HISTORY: usize = 16;

/// JSON payload used by the direct BLE feed for the Android Waze screen-edge overlay.
///
/// Includes both the minimal requested keys (`detected`, `rssi`, `timestamp`) and detailed
/// TETRA burst metadata (`channel`, `freq_mhz`, `snr_db`, `training`, `call_like`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WazeOverlayMessage {
    #[serde(rename = "type")]
    pub msg_type: Cow<'static, str>,
    pub detected: bool,
    /// Burst peak RSSI in dBFS (or current noise floor on heartbeat frames).
    pub rssi: f32,
    pub rssi_dbfs: f32,
    pub snr_db: f32,
    pub channel: Option<u16>,
    pub freq_mhz: Option<f64>,
    pub training: Option<String>,
    pub rule: Option<String>,
    pub call_like: bool,
    /// Unix epoch timestamp in milliseconds (`0` if Pi has no wall-clock sync yet, falls back to monotonic ms).
    pub timestamp: u64,
    pub timestamp_ms: u64,
}

impl WazeOverlayMessage {
    pub fn from_detection(ev: &DetectionEvent, ts_ms: u64) -> Self {
        Self {
            msg_type: Cow::Borrowed("detection"),
            detected: true,
            rssi: ev.rssi_dbfs,
            rssi_dbfs: ev.rssi_dbfs,
            snr_db: ev.snr_db,
            channel: Some(ev.tetra_channel),
            freq_mhz: Some(ev.freq_mhz),
            training: ev.training.map(|v| v.as_str().to_string()),
            rule: ev.rule.map(|v| v.as_str().to_string()),
            call_like: ev.call_like,
            timestamp: ts_ms,
            timestamp_ms: ts_ms,
        }
    }

    pub fn heartbeat(floor_dbfs: f32, ts_ms: u64) -> Self {
        Self {
            msg_type: Cow::Borrowed("heartbeat"),
            detected: false,
            rssi: floor_dbfs,
            rssi_dbfs: floor_dbfs,
            snr_db: 0.0,
            channel: None,
            freq_mhz: None,
            training: None,
            rule: None,
            call_like: false,
            timestamp: ts_ms,
            timestamp_ms: ts_ms,
        }
    }
}

#[derive(Debug, Clone)]
struct StoredDetection {
    id: String,
    channel: u16,
    freq_mhz: f64,
    snr_db: f32,
    rssi_dbfs: f32,
    training: &'static str,
    rule: &'static str,
    call_like: bool,
    hits_60s: usize,
    seen_at: Instant,
}

#[derive(Debug, Clone)]
struct StoredOp {
    id: String,
    kind: String,
    state: &'static str,
    detail: String,
    created_at: Instant,
}

struct MutableWebState {
    seq: u64,
    last_snapshot_at: Instant,
    last_ble_periodic_at: Option<Instant>,
    detector_running: bool,
    total_windows: u64,
    total_matches: u64,
    /// Candidate channels nobody looked at because the time ran out.
    total_unchecked: u64,
    total_partial: u64,
    noise_floor_dbfs: f32,
    adc_saturated: bool,
    dsp_cpu_pct: f32,
    recent_matches: VecDeque<StoredDetection>,
    channels: ChannelBoard,
    ops: VecDeque<StoredOp>,
    telemetry: HostTelemetrySampler,
}

/// Shared, non-blocking hub connecting the DSP loop, GPIO controller, BlueZ BLE GATT server, and Axum handlers.
pub struct WebHub {
    boot_id: String,
    session_id: String,
    source_label: String,
    center_freq_hz: u64,
    sample_rate_hz: u32,
    monitored_channels: usize,
    window_hop_s: f32,
    viewer_key: String,

    started_at: Instant,
    last_emitted_mono_us: AtomicU64,
    stop_flag: Arc<AtomicBool>,
    live_threshold_bits: Arc<AtomicU32>,
    health: Arc<StreamHealthMonitor>,
    gpio: GpioHandle,
    ble: Option<Arc<BleHub>>,
    logger: EventLoggerHandle,
    recorder: OnceLock<Arc<Recorder>>,

    inner: Mutex<MutableWebState>,
}

impl WebHub {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        source_label: String,
        center_freq_hz: u64,
        sample_rate_hz: u32,
        monitored_channels: usize,
        window_hop_s: f32,
        viewer_key: String,
        live_threshold_bits: Arc<AtomicU32>,
        stop_flag: Arc<AtomicBool>,
        health: Arc<StreamHealthMonitor>,
        gpio: GpioHandle,
    ) -> Arc<Self> {
        Self::new_with_ble(
            source_label,
            center_freq_hz,
            sample_rate_hz,
            monitored_channels,
            window_hop_s,
            viewer_key,
            live_threshold_bits,
            stop_flag,
            health,
            gpio,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_with_ble(
        source_label: String,
        center_freq_hz: u64,
        sample_rate_hz: u32,
        monitored_channels: usize,
        window_hop_s: f32,
        viewer_key: String,
        live_threshold_bits: Arc<AtomicU32>,
        stop_flag: Arc<AtomicBool>,
        health: Arc<StreamHealthMonitor>,
        gpio: GpioHandle,
        ble: Option<Arc<BleHub>>,
    ) -> Arc<Self> {
        let now_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0x5170_C0DE);
        let boot_id = format!("{:08x}", (now_ns ^ 0xA5A5_5A5A) as u32);
        let session_id = format!("s17-{boot_id}");
        let started_at = Instant::now();

        Self::new_full(
            source_label,
            center_freq_hz,
            sample_rate_hz,
            monitored_channels,
            window_hop_s,
            viewer_key,
            live_threshold_bits,
            stop_flag,
            health,
            gpio,
            ble,
            EventLoggerHandle::disabled(),
            boot_id,
            session_id,
            started_at,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_with_ble_and_logger(
        source_label: String,
        center_freq_hz: u64,
        sample_rate_hz: u32,
        monitored_channels: usize,
        window_hop_s: f32,
        viewer_key: String,
        live_threshold_bits: Arc<AtomicU32>,
        stop_flag: Arc<AtomicBool>,
        health: Arc<StreamHealthMonitor>,
        gpio: GpioHandle,
        ble: Option<Arc<BleHub>>,
        logger: EventLoggerHandle,
    ) -> Arc<Self> {
        let now_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0x5170_C0DE);
        let boot_id = format!("{:08x}", (now_ns ^ 0xA5A5_5A5A) as u32);
        let session_id = format!("s17-{boot_id}");
        let started_at = Instant::now();

        Self::new_full(
            source_label,
            center_freq_hz,
            sample_rate_hz,
            monitored_channels,
            window_hop_s,
            viewer_key,
            live_threshold_bits,
            stop_flag,
            health,
            gpio,
            ble,
            logger,
            boot_id,
            session_id,
            started_at,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn new_full(
        source_label: String,
        center_freq_hz: u64,
        sample_rate_hz: u32,
        monitored_channels: usize,
        window_hop_s: f32,
        viewer_key: String,
        live_threshold_bits: Arc<AtomicU32>,
        stop_flag: Arc<AtomicBool>,
        health: Arc<StreamHealthMonitor>,
        gpio: GpioHandle,
        ble: Option<Arc<BleHub>>,
        logger: EventLoggerHandle,
        boot_id: String,
        session_id: String,
        started_at: Instant,
    ) -> Arc<Self> {
        Arc::new(Self {
            boot_id,
            session_id,
            source_label,
            center_freq_hz,
            sample_rate_hz,
            monitored_channels,
            window_hop_s,
            viewer_key,
            started_at,
            last_emitted_mono_us: AtomicU64::new(1),
            stop_flag,
            live_threshold_bits,
            health,
            gpio,
            ble,
            logger,
            recorder: OnceLock::new(),
            inner: Mutex::new(MutableWebState {
                seq: 1,
                last_snapshot_at: started_at,
                last_ble_periodic_at: None,
                detector_running: true,
                total_windows: 0,
                total_matches: 0,
                total_unchecked: 0,
                total_partial: 0,
                noise_floor_dbfs: -90.0,
                adc_saturated: false,
                dsp_cpu_pct: 0.0,
                recent_matches: VecDeque::with_capacity(MAX_RECENT_MATCHES),
                channels: ChannelBoard::default(),
                ops: VecDeque::with_capacity(MAX_OPS_HISTORY),
                telemetry: HostTelemetrySampler::new(),
            }),
        })
    }

    /// Let marks from the web page and the phone save the rewind buffer.
    pub fn set_recorder(&self, recorder: Arc<Recorder>) {
        let _ = self.recorder.set(recorder);
    }

    /// Current timestamp in ms (Unix epoch if available, otherwise monotonic ms since start).
    #[inline]
    pub fn now_timestamp_ms(&self) -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .ok()
            .filter(|d| d.as_secs() > 1_700_000_000)
            .map(|d| d.as_millis() as u64)
            .unwrap_or_else(|| self.started_at.elapsed().as_millis() as u64)
    }

    /// Strictly increasing monotonic timestamp in seconds (`LinkTracker` requirement).
    pub fn next_strict_mono_s(&self) -> f64 {
        let raw_us = (self.started_at.elapsed().as_micros() as u64).max(1);
        loop {
            let prev = self.last_emitted_mono_us.load(Ordering::Acquire);
            let next = if raw_us > prev { raw_us } else { prev + 10 };
            if self
                .last_emitted_mono_us
                .compare_exchange_weak(prev, next, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                return (next as f64) * 1e-6;
            }
        }
    }

    /// Window & detection publisher called after each `250 ms` DSP window.
    ///
    /// Waits for the state lock (the web page holds it for well under a millisecond, the sample ring
    /// has ~1 s of room): skipping it when busy would lose the detection for the phone.
    pub fn publish_window(&self, rep: &WindowReport, events: &[DetectionEvent]) {
        let now = Instant::now();
        let ts_ms = self.now_timestamp_ms();
        let hop_us = ((self.window_hop_s as f64) * 1e6).max(1.0);
        let dsp_pct = ((rep.processing_time_us as f64 / hop_us) * 100.0) as f32;

        let mut ble_matches: Vec<BleMatchInput> = Vec::new();
        let mut waze_msgs: Vec<WazeOverlayMessage> = Vec::with_capacity(events.len());
        let mut do_ble_periodic = false;

        if let Ok(mut st) = self.inner.lock() {
            st.last_snapshot_at = now;
            st.total_windows = rep.window_id;
            st.total_unchecked += rep.candidates_found.saturating_sub(rep.candidates_checked) as u64;
            st.total_partial += rep.candidates_partial as u64;
            st.noise_floor_dbfs = rep.noise_floor_dbfs;
            st.adc_saturated = rep.adc_saturated;
            st.dsp_cpu_pct = 0.7 * st.dsp_cpu_pct + 0.3 * dsp_pct;

            if !events.is_empty() {
                for ev in events {
                    let match_id = format!("{}/{}", self.session_id, ev.event_id);
                    if ev.is_pulse {
                        st.channels.add_pulse(ev, match_id, now);
                        continue;
                    }
                    let item = StoredDetection {
                        id: match_id.clone(),
                        channel: ev.tetra_channel,
                        freq_mhz: ev.freq_mhz,
                        snr_db: ev.snr_db,
                        rssi_dbfs: ev.rssi_dbfs,
                        training: ev.training.map_or("pulse", |v| v.as_str()),
                        rule: ev.rule.map_or("pulse", |v| v.as_str()),
                        call_like: ev.call_like,
                        hits_60s: ev.hits_60s,
                        seen_at: now,
                    };
                    st.channels.add_match(item.clone());
                    st.total_matches += 1;
                    if st.recent_matches.len() == MAX_RECENT_MATCHES {
                        st.recent_matches.pop_back();
                    }
                    st.recent_matches.push_front(item);

                    if self.ble.is_some() {
                        ble_matches.push(BleMatchInput {
                            id: match_id,
                            ch: ev.tetra_channel,
                            strength_db: Some(ev.snr_db),
                            age_s: 0.0,
                            rule: ev.rule.map(|rule| rule.as_str().to_string()),
                        });
                    }
                }
                st.seq += 1;
            }

            if self.ble.is_some() {
                let due = st
                    .last_ble_periodic_at
                    .map_or(true, |last| now.duration_since(last) >= Duration::from_secs(2));
                if due || !events.is_empty() {
                    st.last_ble_periodic_at = Some(now);
                    do_ble_periodic = true;
                }
            }
        }

        // Push non-blocking WebSocket frames (and collect BLE Waze JSON frames)
        for ev in events {
            if ev.is_pulse {
                continue;
            }
            let wm = WazeOverlayMessage::from_detection(ev, ts_ms);
            waze_msgs.push(wm);
        }

        // Push direct Bluetooth Low Energy notifications (even when Wi-Fi / Web server is disabled!)
        if let Some(ble) = &self.ble {
            if !ble_matches.is_empty() {
                ble.publish_matches(&ble_matches, &waze_msgs);
            }
            if do_ble_periodic {
                let srv_msg = self.build_slot17_server_message();
                if let Some(pi_state) = srv_msg.state {
                    let status_in = BleStatusInput {
                        state: pi_state.detector.state.to_string(),
                        windows: pi_state.detector.windows.min(u32::MAX as u64) as u32,
                        hits: pi_state.detector.hits.min(u32::MAX as u64) as u32,
                        quiet_windows: 0,
                        quiet_alarm_windows: 0,
                        whole_band_windows: 0,
                        heartbeat_unchanged_s: 0.0,
                        floor_db: Some(pi_state.detector.floor_db),
                    };
                    let chan_in: Vec<BleChannelInput> = pi_state
                        .channels
                        .iter()
                        .map(|c| BleChannelInput {
                            id: format!("{}/ch{}", self.session_id, c.ch),
                            ch: c.ch,
                            freq_mhz: c.freq_mhz,
                            strength_db: c.strength_db,
                            age_s: c.age_s as f32,
                            hits_60s: c.hits_60s.min(u16::MAX as usize) as u16,
                            rising: false,
                            call: c.call,
                            approx_time: false,
                            standby: c.standby,
                            activity: c.activity.as_ref().map(|a| a.to_string()),
                        })
                        .collect();
                    let ops_val = serde_json::to_value(&srv_msg.ops).unwrap_or(serde_json::json!([]));
                    let hb = WazeOverlayMessage::heartbeat(pi_state.detector.floor_db, ts_ms);
                    ble.publish_periodic_state(&status_in, &chan_in, &pi_state, &ops_val, &hb);
                }
            }
        }
    }

    pub fn record_operation(&self, req: Slot17OpRequest) -> Slot17OpStatus {
        let mut st = self.inner.lock().unwrap();
        if let Some(existing) = st.ops.iter().find(|o| o.id == req.id) {
            return Slot17OpStatus {
                id: existing.id.clone(),
                kind: existing.kind.clone(),
                state: Cow::Borrowed(existing.state),
                detail: existing.detail.clone(),
                age_s: existing.created_at.elapsed().as_secs_f64(),
            };
        }

        let detail = match req.kind.as_str() {
            "mark" => {
                let lbl = req.label.as_deref().unwrap_or("sighting");
                info!(label = lbl, note = ?req.note, "Local user sighting mark recorded");
                self.logger.log_mark(
                    lbl,
                    req.note.as_deref(),
                    self.started_at.elapsed().as_secs_f64(),
                    self.now_timestamp_ms(),
                );
                match self.recorder.get() {
                    Some(rec) => rec.mark(lbl, req.note.as_deref()),
                    None => format!("Marked locally ({lbl})"),
                }
            }
            "doctor" => "Standalone Rust detector healthy".to_string(),
            other => format!("Completed {other}"),
        };

        if st.ops.len() == MAX_OPS_HISTORY {
            st.ops.pop_back();
        }
        st.ops.push_front(StoredOp {
            id: req.id.clone(),
            kind: req.kind.clone(),
            state: "done",
            detail: detail.clone(),
            created_at: Instant::now(),
        });
        st.seq += 1;

        Slot17OpStatus {
            id: req.id,
            kind: req.kind,
            state: Cow::Borrowed("done"),
            detail,
            age_s: 0.0,
        }
    }

    pub fn mark_stopped(&self) {
        if let Ok(mut st) = self.inner.lock() {
            st.detector_running = false;
            st.seq += 1;
        }
    }

    /// Build the exact `ServerMessage` JSON expected by the original Slot17 iOS/Android apps.
    pub fn build_slot17_server_message(&self) -> Slot17ServerMessage {
        let server_mono_s = self.next_strict_mono_s();
        let health_snap = self.health.snapshot(Duration::from_secs(3));
        let stopped = self.stop_flag.load(Ordering::Acquire);

        let mut st = self.inner.lock().unwrap();
        let host = st.telemetry.poll(Duration::from_secs(4));
        let snap_age_s = st.last_snapshot_at.elapsed().as_secs_f64();

        let channels = st.channels.rows(Instant::now());

        let matches: Vec<Slot17MatchItem> = st
            .recent_matches
            .iter()
            .take(20)
            .map(|m| Slot17MatchItem {
                id: m.id.clone(),
                ch: m.channel,
                strength_db: Some(m.snr_db),
                age_s: m.seen_at.elapsed().as_secs_f64(),
                call: m.call_like,
                rule: Cow::Borrowed(m.rule),
            })
            .collect();

        let mut reasons = Vec::new();
        if health_snap.fault_current {
            reasons.push(format!("{} USB sample drops", health_snap.fault_drops));
        }
        if st.adc_saturated {
            reasons.push("ADC input clipping (>=0.1%)".into());
        }
        if health_snap.stalled {
            reasons.push("USB receiver silent >=3s".into());
        }

        let det_state = if stopped || !st.detector_running {
            "stopped"
        } else if health_snap.stalled {
            "stale"
        } else if !reasons.is_empty() {
            "degraded"
        } else {
            "running"
        };

        let ops: Vec<Slot17OpStatus> = st
            .ops
            .iter()
            .map(|o| Slot17OpStatus {
                id: o.id.clone(),
                kind: o.kind.clone(),
                state: Cow::Borrowed(o.state),
                detail: o.detail.clone(),
                age_s: o.created_at.elapsed().as_secs_f64(),
            })
            .collect();

        let ble_snap = self.ble.as_ref().map(|b| b.status_snapshot());
        let log_snap = self.logger.status_snapshot();
        let mut doc_items: Vec<(String, Cow<'static, str>, String)> = Vec::with_capacity(5);
        doc_items.push((
            "Ontvanger (SDR)".into(),
            if health_snap.stalled {
                Cow::Borrowed("PROBLEM")
            } else {
                Cow::Borrowed("ok")
            },
            format!(
                "{} · {:.3} MHz @ {:.2} MS/s ({} kanalen)",
                self.source_label,
                (self.center_freq_hz as f64) * 1e-6,
                (self.sample_rate_hz as f64) * 1e-6,
                self.monitored_channels
            ),
        ));
        doc_items.push((
            "USB stream & ADC".into(),
            if health_snap.fault_current || st.adc_saturated {
                Cow::Borrowed("PROBLEM")
            } else if health_snap.fault_drops > 0 {
                Cow::Borrowed("note")
            } else {
                Cow::Borrowed("ok")
            },
            format!(
                "{} drops · {} · vloer {:.1} dBFS",
                health_snap.fault_drops,
                if st.adc_saturated { "ADC clipping (>=0.1%)" } else { "ADC headroom OK" },
                st.noise_floor_dbfs
            ),
        ));
        doc_items.push((
            "Real-time Rust DSP".into(),
            Cow::Borrowed("ok"),
            format!(
                "Zero-alloc f32 · DSP {:.1}% · Systeem CPU {:.1}%{}",
                st.dsp_cpu_pct,
                host.sys_cpu_pct,
                host.temp_c
                    .map(|t| format!(" · {:.1} °C", t))
                    .unwrap_or_default()
            ),
        ));
        if let Some(ref bt) = ble_snap {
            doc_items.push((
                "Bluetooth (Direct BLE)".into(),
                if bt.state == "error" {
                    Cow::Borrowed("PROBLEM")
                } else {
                    Cow::Borrowed("ok")
                },
                format!(
                    "{} ({}) · Code: {}",
                    bt.name, bt.state, bt.pairing_code
                ),
            ));
        }
        doc_items.push((
            "Tijdelijke RAM Log".into(),
            if log_snap.enabled {
                Cow::Borrowed("ok")
            } else {
                Cow::Borrowed("note")
            },
            if log_snap.enabled {
                format!(
                    "{} events ({:.1} KB / {} MB max) in {}",
                    log_snap.written_events,
                    (log_snap.total_bytes as f64) / 1024.0,
                    log_snap.max_bytes / (1024 * 1024),
                    log_snap.path
                )
            } else {
                "Uitgeschakeld".into()
            },
        ));

        Slot17ServerMessage {
            boot: self.boot_id.clone(),
            seq: st.seq,
            server_mono_s,
            server_age_s: 0.0,
            state: Some(Slot17PiState {
                v: 3,
                source: Cow::Borrowed("pi"),
                session: self.session_id.clone(),
                snapshot_age_s: snap_age_s,
                software: Cow::Borrowed(FEED_VERSION),
                features: vec![
                    Cow::Borrowed("mark"),
                    Cow::Borrowed("logs"),
                    Cow::Borrowed("doctor"),
                    Cow::Borrowed("bluetooth"),
                ],
                detector: Slot17DetectorBlock {
                    state: Cow::Borrowed(det_state),
                    reasons,
                    windows: st.total_windows,
                    hits: st.total_matches,
                    unchecked: st.total_unchecked,
                    partial: st.total_partial,
                    quiet_windows: None,
                    quiet_alarm_windows: None,
                    whole_band_windows: None,
                    window_s: self.window_hop_s,
                    input_peak_counts: None,
                    floor_db: st.noise_floor_dbfs,
                },
                channels,
                matches,
                pi: Slot17PiHealthBlock {
                    uptime_s: health_snap.uptime_s,
                    temp_c: host.temp_c,
                    load_1m: host.load_1m,
                    mem_free_mb: host.mem_free_mb,
                    session_s: health_snap.uptime_s,
                    dropped_samples: health_snap.fault_drops,
                    throttled: false,
                },
                bluetooth: ble_snap,
                doctor: Some(Slot17DoctorBlock {
                    age_s: 0.0,
                    items: doc_items,
                }),
            }),
            command: None,
            ops,
        }
    }
}

/// Build the local administration router. It exposes configuration and diagnostics only;
/// phone event feeds and overlay streaming are intentionally not served over HTTP.
pub fn build_router(hub: Arc<WebHub>) -> Router {
    let protected_api = Router::new()
        .route("/api/logs", get(handle_slot17_logs))
        .route("/api/logs/:name", get(handle_slot17_log_file))
        .route("/api/events.jsonl", get(handle_download_events_jsonl))
        .route("/api/ui-status", get(handle_ui_status))
        .route("/api/runtime", post(handle_runtime_control))
        .route_layer(middleware::from_fn_with_state(
            Arc::clone(&hub),
            require_viewer_cookie,
        ));

    Router::new()
        .route("/", get(handle_index))
        .route("/manifest.webmanifest", get(handle_manifest))
        .route("/icon-180.png", get(handle_icon_180))
        .route("/apple-touch-icon.png", get(handle_icon_180))
        .route("/icon-512.png", get(handle_icon_512))
        .route("/healthz", get(|| async { "ok\n" }))
        .route("/api/pi-on", get(handle_pi_on))
        .merge(protected_api)
        .with_state(hub)
}

/// Handle owning the single-threaded local Axum server background thread.
pub struct LocalWebServer {
    local_addr: SocketAddr,
    shutdown_tx: Option<tokio::sync::oneshot::Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl LocalWebServer {
    pub fn start(cfg: &WebConfig, hub: Arc<WebHub>) -> Result<Self, std::io::Error> {
        let std_listener = std::net::TcpListener::bind(&cfg.bind)?;
        std_listener.set_nonblocking(true)?;
        let local_addr = std_listener.local_addr()?;

        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
        let router = build_router(hub);

        let thread = thread::Builder::new()
            .name("axum-web".into())
            .spawn(move || {
                let rt = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .expect("build 1-thread tokio web runtime");

                rt.block_on(async move {
                    let listener = tokio::net::TcpListener::from_std(std_listener)
                        .expect("wrap nonblocking TcpListener");
                    let server = axum::serve(listener, router).with_graceful_shutdown(async move {
                        let _ = shutdown_rx.await;
                    });
                    if let Err(e) = server.await {
                        warn!(error = %e, "Local Axum web server exited with error");
                    }
                });
            })?;

        info!(
            addr = %local_addr,
            auth_enabled = !cfg.viewer_key.is_empty(),
            "Local Slot17 administration UI listening (configuration and diagnostics only)"
        );

        Ok(Self {
            local_addr,
            shutdown_tx: Some(shutdown_tx),
            thread: Some(thread),
        })
    }

    #[inline]
    pub const fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }
}

impl Drop for LocalWebServer {
    fn drop(&mut self) {
        if let Some(tx) = self.shutdown_tx.take() {
            let _ = tx.send(());
        }
        if let Some(jh) = self.thread.take() {
            let _ = jh.join();
        }
    }
}

// ---------------------------------------------------------------------------
// Auth & Route Handlers
// ---------------------------------------------------------------------------

#[derive(Debug, Default, Deserialize)]
struct KeyQuery {
    key: Option<String>,
}

fn extract_s17_cookie(headers: &HeaderMap) -> Option<&str> {
    for val in headers.get_all(header::COOKIE) {
        let Ok(s) = val.to_str() else { continue };
        for part in s.split(';') {
            let trimmed = part.trim();
            if let Some(k) = trimmed.strip_prefix("s17=") {
                return Some(k);
            }
        }
    }
    None
}

fn is_authorised(hub: &WebHub, headers: &HeaderMap, query_key: Option<&str>) -> bool {
    if hub.viewer_key.is_empty() {
        return true;
    }
    if extract_s17_cookie(headers) == Some(hub.viewer_key.as_str()) {
        return true;
    }
    if query_key == Some(hub.viewer_key.as_str()) {
        return true;
    }
    false
}

async fn require_viewer_cookie(
    State(hub): State<Arc<WebHub>>,
    Query(q): Query<KeyQuery>,
    req: Request,
    next: Next,
) -> Response {
    if is_authorised(&hub, req.headers(), q.key.as_deref()) {
        next.run(req).await
    } else {
        (
            StatusCode::UNAUTHORIZED,
            Json(serde_json::json!({"error": "unauthorised"})),
        )
            .into_response()
    }
}

async fn handle_index(
    State(hub): State<Arc<WebHub>>,
    Query(q): Query<KeyQuery>,
    headers: HeaderMap,
) -> Response {
    // Optional local admin-link onboarding: `GET /?key=<viewer_key>` sets an `s17` cookie -> 303 `/`.
    if let Some(provided) = q.key.as_deref() {
        if hub.viewer_key.is_empty() || provided == hub.viewer_key {
            let cookie = format!(
                "s17={provided}; Path=/; HttpOnly; SameSite=Strict; Max-Age=31536000"
            );
            return (
                [(header::SET_COOKIE, cookie)],
                Redirect::to("/"),
            )
                .into_response();
        }
    }

    if !is_authorised(&hub, &headers, None) {
        return (
            StatusCode::UNAUTHORIZED,
            Html("<h3>401 Unauthorised</h3><p>Open <code>/?key=YOUR_VIEWER_KEY</code></p>"),
        )
            .into_response();
    }

    Html(EMBEDDED_INDEX_HTML.replace(" nonce=\"__NONCE__\"", "")).into_response()
}

async fn handle_manifest() -> impl IntoResponse {
    (
        [(header::CONTENT_TYPE, "application/manifest+json; charset=utf-8")],
        EMBEDDED_MANIFEST_JSON,
    )
}

async fn handle_icon_180() -> impl IntoResponse {
    ([(header::CONTENT_TYPE, "image/png")], EMBEDDED_ICON_180)
}

async fn handle_icon_512() -> impl IntoResponse {
    ([(header::CONTENT_TYPE, "image/png")], EMBEDDED_ICON_512)
}

async fn handle_pi_on(State(hub): State<Arc<WebHub>>) -> &'static str {
    if hub.stop_flag.load(Ordering::Acquire) {
        "off\n"
    } else {
        "on\n"
    }
}

async fn handle_slot17_logs(State(hub): State<Arc<WebHub>>) -> Json<serde_json::Value> {
    let snap = hub.logger.status_snapshot();
    if snap.enabled {
        Json(serde_json::json!({
            "logs": [{
                "name": "events.jsonl",
                "path": snap.path,
                "size": snap.total_bytes,
                "bytes": snap.total_bytes,
                "age_s": 0.0,
                "written_events": snap.written_events,
                "rotations": snap.rotations
            }]
        }))
    } else {
        Json(serde_json::json!({ "logs": [] }))
    }
}

async fn handle_slot17_log_file(
    AxumPath(name): AxumPath<String>,
    State(hub): State<Arc<WebHub>>,
) -> Response {
    if name == "events.jsonl" || name == "slot17-events.jsonl" {
        handle_download_events_jsonl(State(hub)).await
    } else {
        (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "log not found" })),
        )
            .into_response()
    }
}

async fn handle_download_events_jsonl(State(hub): State<Arc<WebHub>>) -> Response {
    match hub.logger.read_combined_jsonl() {
        Ok(bytes) => (
            [
                (
                    header::CONTENT_TYPE,
                    "application/x-ndjson; charset=utf-8",
                ),
                (
                    header::CONTENT_DISPOSITION,
                    "attachment; filename=\"slot17-events.jsonl\"",
                ),
                (header::CACHE_CONTROL, "no-store"),
            ],
            bytes,
        )
            .into_response(),
        Err(err) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            Json(serde_json::json!({ "error": err.to_string() })),
        )
            .into_response(),
    }
}

// ---------------------------------------------------------------------------
// Embedded Web-UI Telemetry & Live Runtime Control Endpoints
// ---------------------------------------------------------------------------

#[derive(Serialize)]
struct UiDetectionRow {
    channel: u16,
    freq_mhz: f64,
    snr_db: f32,
    rssi_dbfs: f32,
    training: &'static str,
    rule: &'static str,
    call_like: bool,
    age_s: f64,
}

#[derive(Serialize)]
struct UiStatusResponse {
    state: &'static str,
    ws_live: bool,
    source: String,
    center_freq_hz: u64,
    sample_rate_hz: u32,
    monitored_channels: usize,
    threshold_db: f32,
    buzzer_muted: bool,
    noise_floor_dbfs: f32,
    adc_saturated: bool,
    fault_drops: u64,
    dsp_cpu_pct: f32,
    sys_cpu_pct: f32,
    temp_c: Option<f32>,
    mem_free_mb: f32,
    total_windows: u64,
    total_matches: u64,
    total_unchecked: u64,
    total_partial: u64,
    bluetooth: Option<BleRuntimeStatus>,
    logger: LoggerStatusSnapshot,
    recorder: Option<RecorderStatus>,
    recent_detections: Vec<UiDetectionRow>,
}

async fn handle_ui_status(State(hub): State<Arc<WebHub>>) -> Json<UiStatusResponse> {
    let health_snap = hub.health.snapshot(Duration::from_secs(3));
    let stopped = hub.stop_flag.load(Ordering::Acquire);
    let threshold_db = f32::from_bits(hub.live_threshold_bits.load(Ordering::Relaxed));
    let buzzer_muted = hub.gpio.is_buzzer_muted();

    let mut st = hub.inner.lock().unwrap();
    let host = st.telemetry.poll(Duration::from_secs(4));

    let state = if stopped || !st.detector_running {
        "stopped"
    } else if health_snap.stalled || health_snap.fault_current || st.adc_saturated {
        "degraded"
    } else {
        "running"
    };

    let recent_detections = st
        .recent_matches
        .iter()
        .take(25)
        .map(|m| UiDetectionRow {
            channel: m.channel,
            freq_mhz: m.freq_mhz,
            snr_db: m.snr_db,
            rssi_dbfs: m.rssi_dbfs,
            training: m.training,
            rule: m.rule,
            call_like: m.call_like,
            age_s: m.seen_at.elapsed().as_secs_f64(),
        })
        .collect();

    Json(UiStatusResponse {
        state,
        ws_live: !stopped,
        source: hub.source_label.clone(),
        center_freq_hz: hub.center_freq_hz,
        sample_rate_hz: hub.sample_rate_hz,
        monitored_channels: hub.monitored_channels,
        threshold_db,
        buzzer_muted,
        noise_floor_dbfs: st.noise_floor_dbfs,
        adc_saturated: st.adc_saturated,
        fault_drops: health_snap.fault_drops,
        dsp_cpu_pct: st.dsp_cpu_pct,
        sys_cpu_pct: host.sys_cpu_pct,
        temp_c: host.temp_c,
        mem_free_mb: host.mem_free_mb,
        total_windows: st.total_windows,
        total_matches: st.total_matches,
        total_unchecked: st.total_unchecked,
        total_partial: st.total_partial,
        bluetooth: hub.ble.as_ref().map(|b| b.status_snapshot()),
        logger: hub.logger.status_snapshot(),
        recorder: hub.recorder.get().map(|r| r.status()),
        recent_detections,
    })
}

#[derive(Debug, Default, Deserialize)]
struct RuntimeUpdateRequest {
    threshold_db: Option<f32>,
    buzzer_muted: Option<bool>,
    test_alert: Option<bool>,
    clear_logs: Option<bool>,
    save_recording: Option<String>,
}

async fn handle_runtime_control(
    State(hub): State<Arc<WebHub>>,
    Json(req): Json<RuntimeUpdateRequest>,
) -> Json<serde_json::Value> {
    if let Some(thr) = req.threshold_db {
        if thr.is_finite() && (3.0..=30.0).contains(&thr) {
            hub.live_threshold_bits
                .store(thr.to_bits(), Ordering::Relaxed);
            info!(threshold_db = thr, "Updated live DSP threshold_db");
        }
    }
    if let Some(muted) = req.buzzer_muted {
        hub.gpio.set_buzzer_muted(muted);
        info!(buzzer_muted = muted, "Updated GPIO buzzer mute state");
    }
    if req.test_alert == Some(true) {
        hub.gpio.notify_burst(36.0);
    }
    if req.clear_logs == Some(true) {
        hub.logger.clear();
        info!("Cleared temporary RAM events.jsonl log");
    }
    let message = req.save_recording.map(|label| {
        hub.logger.log_mark(
            &label,
            None,
            hub.started_at.elapsed().as_secs_f64(),
            hub.now_timestamp_ms(),
        );
        match hub.recorder.get() {
            Some(rec) => rec.mark(&label, None),
            None => "NOT saved: the recorder is off".to_string(),
        }
    });
    Json(serde_json::json!({ "ok": true, "message": message }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::GpioConfig;
    use crate::dsp::tetra::{MatchRule, TrainingKind};
    use crate::gpio::GpioWorker;

    #[test]
    fn a_detection_is_kept_while_the_web_page_holds_the_state() {
        let hub = WebHub::new(
            "test".into(),
            382_500_000,
            6_000_000,
            200,
            0.25,
            String::new(),
            Arc::new(AtomicU32::new(8.0f32.to_bits())),
            Arc::new(AtomicBool::new(false)),
            Arc::new(StreamHealthMonitor::new(Duration::from_secs(60))),
            GpioWorker::start(&GpioConfig::default()).handle(),
        );
        let event = DetectionEvent {
            window_id: 1,
            event_id: 1,
            tetra_channel: 112,
            frequency_hz: 382_812_500.0,
            freq_mhz: 382.8125,
            band_edge: false,
            air_channel: false,
            is_pulse: false,
            standby: None,
            training: Some(TrainingKind::Nub1),
            rule: Some(MatchRule::Standard),
            snr_db: 30.0,
            rssi_dbfs: -40.0,
            correlation: 0.95,
            modulation_coherence: 0.7,
            residual_offset_hz: 0.0,
            carrier_offset_hz: None,
            carrier_noise_hz: None,
            duration_ms: 13.0,
            stream_time_s: 1.0,
            hits_60s: 1,
            call_like: false,
            coincident_impulse: false,
        };
        let report = WindowReport {
            window_id: 1,
            stream_time_s: 0.9,
            monitored_channels: 200,
            candidates_found: 5,
            candidates_checked: 3,
            candidates_partial: 1,
            confirmed_matches: 1,
            noise_floor_dbfs: -80.0,
            clipped_fraction: 0.0,
            adc_saturated: false,
            processing_time_us: 1_000,
        };

        let (locked_tx, locked_rx) = std::sync::mpsc::channel();
        let holder = {
            let hub = Arc::clone(&hub);
            thread::spawn(move || {
                let _guard = hub.inner.lock().unwrap();
                locked_tx.send(()).unwrap();
                thread::sleep(Duration::from_millis(30));
            })
        };
        locked_rx.recv().unwrap();
        hub.publish_window(&report, &[event]);
        holder.join().unwrap();

        let detector = hub.build_slot17_server_message().state.unwrap().detector;
        assert_eq!(detector.hits, 1);
        assert_eq!(detector.unchecked, 2);
        assert_eq!(detector.partial, 1);

        // The apps read the version as numbers; under 1.12.0 they switch the standby sounds off.
        let software = hub.build_slot17_server_message().state.unwrap().software;
        assert!(software.starts_with("1.13."));
    }
}
