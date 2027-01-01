use std::borrow::Cow;

use serde::{Deserialize, Serialize};

use crate::ble::BleRuntimeStatus;

/// Internal status envelope used to build the direct BLE status frame.
///
/// Exact schema match for `ios/Slot17/Core/Protocol.swift` and `android/.../Protocol.kt` so the
/// original Slot17 mobile app connects directly to the Pi over local Wi-Fi/hotspot without any
/// external cloud/relay server.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17ServerMessage {
    pub boot: String,
    pub seq: u64,
    /// Must strictly increase on every emitted message (including 2s keepalives) for `LinkTracker`.
    pub server_mono_s: f64,
    pub server_age_s: f64,
    pub state: Option<Slot17PiState>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command: Option<Slot17CommandStatus>,
    pub ops: Vec<Slot17OpStatus>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17PiState {
    pub v: u8,
    pub source: Cow<'static, str>,
    pub session: String,
    pub snapshot_age_s: f64,
    pub software: Cow<'static, str>,
    pub features: Vec<Cow<'static, str>>,
    pub detector: Slot17DetectorBlock,
    pub channels: Vec<Slot17ChannelItem>,
    pub matches: Vec<Slot17MatchItem>,
    pub pi: Slot17PiHealthBlock,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bluetooth: Option<BleRuntimeStatus>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub doctor: Option<Slot17DoctorBlock>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17DoctorBlock {
    pub age_s: f64,
    pub items: Vec<(String, Cow<'static, str>, String)>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17DetectorBlock {
    /// `"running" | "starting" | "degraded" | "stale" | "stopped"`
    pub state: Cow<'static, str>,
    pub reasons: Vec<String>,
    pub windows: u64,
    pub hits: u64,
    pub unchecked: u64,
    pub partial: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub quiet_windows: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub quiet_alarm_windows: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub whole_band_windows: Option<u64>,
    pub window_s: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub input_peak_counts: Option<f32>,
    pub floor_db: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17ChannelItem {
    pub ch: u16,
    pub freq_mhz: f64,
    pub strength_db: Option<f32>,
    pub age_s: f64,
    pub hits_60s: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub activity: Option<Cow<'static, str>>,
    pub call: bool,
    #[serde(default)]
    pub rising: bool,
    #[serde(default)]
    pub standby: bool,
    #[serde(default)]
    pub radios: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub trend: Option<Cow<'static, str>>,
    #[serde(default)]
    pub pulses_60s: usize,
    #[serde(default)]
    pub since_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pulse_age_s: Option<f64>,
    /// Age of the last pulse of 50 dB or more that earned a mark (Slot17 1.13.0): the app's double pip.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub close_age_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pulse_id: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train_pulses: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub train_s: Option<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17MatchItem {
    pub id: String,
    pub ch: u16,
    pub strength_db: Option<f32>,
    pub age_s: f64,
    pub call: bool,
    pub rule: Cow<'static, str>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17PiHealthBlock {
    pub uptime_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub temp_c: Option<f32>,
    pub load_1m: f32,
    pub mem_free_mb: f32,
    pub session_s: f64,
    pub dropped_samples: u64,
    pub throttled: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17CommandRequest {
    pub action: String,
    #[serde(default)]
    pub note: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17CommandStatus {
    pub action: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub id: String,
    pub state: Cow<'static, str>,
    pub age_s: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17OpRequest {
    pub id: String,
    pub kind: String,
    #[serde(default)]
    pub label: Option<String>,
    #[serde(default)]
    pub note: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot17OpStatus {
    pub id: String,
    pub kind: String,
    pub state: Cow<'static, str>,
    pub detail: String,
    pub age_s: f64,
}

/// Default client alert config served on `GET /api/config` so both the original Slot17 Web-UI
/// (`page.html` reads `config.rules.*`) and mobile apps (`AlertEngine`) load standard alert rules.
pub fn default_slot17_app_config_json() -> serde_json::Value {
    const EMBEDDED_APP_CONFIG: &str = include_str!("app-config.json");
    let mut cfg_val: serde_json::Value =
        serde_json::from_str(EMBEDDED_APP_CONFIG).unwrap_or_else(|_| serde_json::json!({}));
    if let Some(obj) = cfg_val.as_object_mut() {
        obj.insert("urgentDb".into(), serde_json::json!(50.0));
        obj.insert("chimeDb".into(), serde_json::json!(35.0));
        obj.insert("quietChimeDb".into(), serde_json::json!(28.0));
        obj.insert("callDb".into(), serde_json::json!(18.0));
        obj.insert("staleDropSeconds".into(), serde_json::json!(10.0));
        obj.insert("aircraftSound".into(), serde_json::json!(true));
    }
    serde_json::json!({
        "version": "slot17rust02",
        "config": cfg_val
    })
}
