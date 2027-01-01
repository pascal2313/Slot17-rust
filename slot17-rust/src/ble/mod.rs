pub mod frames;
#[cfg(all(target_os = "linux", feature = "ble"))]
pub mod linux_bluez;

use std::collections::{HashSet, VecDeque};
use std::fs;
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use tokio::sync::broadcast;
use tracing::{info, warn};

use crate::ble::frames::{
    decode_control_frame, generate_random_pairing_code, key_from_pairing_code, key_id,
    BleChannelInput, BleFrameEncoder, BleMatchInput, BleStatusInput, DecodedControlFrame,
    PieceAssembler, ACTION_OFF, ACTION_OP, ACTION_RENAME, CONTROL_WINDOW, KEY_BYTES, OP_MAX_BYTES,
};
use crate::config::BleConfig;
use crate::web::slot17_compat::{Slot17OpRequest, Slot17PiState};
use crate::web::WazeOverlayMessage;

/// A phone that begins to listen gets the matches of this long (Slot17 1.13.0): the longest age an app still sounds for.
const RECENT_MATCHES_FOR: Duration = Duration::from_secs(10);
const MAX_RECENT_MATCHES: usize = 64;

/// Resolved 27-character pairing code + derived 32-byte HMAC-SHA256 link key.
#[derive(Debug, Clone)]
pub struct BleCredentials {
    pub pairing_code: String,
    pub key: [u8; KEY_BYTES],
    pub key_id: String,
}

impl BleCredentials {
    /// Load explicit `cfg.pairing_code`, or read from `cfg.pairing_code_file`, or generate and
    /// persist a new 27-character pairing code so reboots keep the same phone pairing.
    pub fn load_or_create(cfg: &BleConfig) -> Result<Self, String> {
        if !cfg.pairing_code.trim().is_empty() {
            let key = key_from_pairing_code(cfg.pairing_code.trim())
                .map_err(|e| format!("invalid ble.pairing_code in config: {e}"))?;
            let kid = key_id(&key);
            return Ok(Self {
                pairing_code: cfg.pairing_code.trim().to_string(),
                key,
                key_id: kid,
            });
        }

        if let Some(existing) = Self::try_read_file(&cfg.pairing_code_file) {
            if let Ok(key) = key_from_pairing_code(&existing) {
                let kid = key_id(&key);
                return Ok(Self {
                    pairing_code: existing,
                    key,
                    key_id: kid,
                });
            }
        }

        let code = generate_random_pairing_code()
            .map_err(|e| format!("failed to generate random BLE pairing code: {e}"))?;
        let key = key_from_pairing_code(&code).map_err(|e| e.to_string())?;
        let kid = key_id(&key);

        if !cfg.pairing_code_file.as_os_str().is_empty() {
            if let Err(e) = Self::persist_code_file(&cfg.pairing_code_file, &code) {
                warn!(
                    path = %cfg.pairing_code_file.display(),
                    error = %e,
                    "Could not persist BLE pairing code to disk (using ephemeral code for this run)"
                );
            } else {
                info!(
                    path = %cfg.pairing_code_file.display(),
                    key_id = %kid,
                    "Generated and saved persistent 27-char Bluetooth pairing code"
                );
            }
        }

        Ok(Self {
            pairing_code: code,
            key,
            key_id: kid,
        })
    }

    fn try_read_file(path: &Path) -> Option<String> {
        let raw = fs::read_to_string(path).ok()?;
        let line = raw
            .lines()
            .map(str::trim)
            .find(|l| !l.is_empty() && !l.starts_with('#'))?;
        Some(line.to_string())
    }

    fn persist_code_file(path: &Path, code: &str) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        fs::write(path, format!("{code}\n"))?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let _ = fs::set_permissions(path, fs::Permissions::from_mode(0o600));
        }
        Ok(())
    }
}

/// Live BLE link telemetry snapshot exposed to the Slot17 mobile app & embedded Web-UI.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BleRuntimeStatus {
    pub on: bool,
    /// `"off" | "starting" | "advertising" | "connected" | "error" | "unavailable"`
    pub state: String,
    pub name: String,
    pub key_id: String,
    pub pairing_code: String,
    pub subscribed: bool,
    pub frames: u64,
    pub matches: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mtu: Option<u16>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Action requested by an authenticated phone over the BLE `control` characteristic.
#[derive(Debug, Clone)]
pub enum PhoneControlEvent {
    SwitchBluetoothOff,
    Rename(String),
    Operation(Slot17OpRequest),
}

struct BleProtocolCore {
    encoder: BleFrameEncoder,
    name: String,
    key_id: String,
    pairing_code: String,
    state: String,
    subscribed_count: usize,
    mtu: Option<u16>,
    error: Option<String>,
    frames_sent: u64,
    matches_sent: u64,
    recent_matches: VecDeque<(Instant, BleMatchInput)>,
    last_status_frame: Vec<u8>,
    last_waze_json: Vec<u8>,
    used_counters: HashSet<u32>,
    op_assembler: PieceAssembler,
    started_at: Instant,
}

/// Thread-safe BLE protocol coordinator bridging `WebHub` / DSP detections and `bluer` BlueZ GATT.
pub struct BleHub {
    core: Mutex<BleProtocolCore>,
    frame_tx: broadcast::Sender<Vec<u8>>,
    waze_tx: broadcast::Sender<Vec<u8>>,
}

impl BleHub {
    pub fn new(cfg: &BleConfig, creds: &BleCredentials, boot_u32: u32) -> Arc<Self> {
        let mut encoder = BleFrameEncoder::new(creds.key, boot_u32);
        let init_status = encoder.encode_status(&BleStatusInput {
            state: "starting".into(),
            windows: 0,
            hits: 0,
            quiet_windows: 0,
            quiet_alarm_windows: 0,
            whole_band_windows: 0,
            heartbeat_unchanged_s: 0.0,
            floor_db: None,
        });
        let init_waze = serde_json::to_vec(&WazeOverlayMessage::heartbeat(-90.0, 0))
            .unwrap_or_else(|_| b"{}".to_vec());

        let (frame_tx, _) = broadcast::channel(256);
        let (waze_tx, _) = broadcast::channel(64);

        Arc::new(Self {
            core: Mutex::new(BleProtocolCore {
                encoder,
                name: cfg.name.clone(),
                key_id: creds.key_id.clone(),
                pairing_code: creds.pairing_code.clone(),
                state: if cfg.enabled {
                    "starting".into()
                } else {
                    "off".into()
                },
                subscribed_count: 0,
                mtu: None,
                error: None,
                frames_sent: 0,
                matches_sent: 0,
                recent_matches: VecDeque::with_capacity(MAX_RECENT_MATCHES),
                last_status_frame: init_status,
                last_waze_json: init_waze,
                used_counters: HashSet::with_capacity(64),
                op_assembler: PieceAssembler::new(4, OP_MAX_BYTES),
                started_at: Instant::now(),
            }),
            frame_tx,
            waze_tx,
        })
    }

    pub fn subscribe_frames(&self) -> broadcast::Receiver<Vec<u8>> {
        self.frame_tx.subscribe()
    }

    pub fn subscribe_waze_json(&self) -> broadcast::Receiver<Vec<u8>> {
        self.waze_tx.subscribe()
    }

    /// JSON payload returned when a phone reads the `INFO` (`f9cb0003-...`) characteristic.
    pub fn build_info_json_bytes(&self, mtu: Option<u16>) -> Vec<u8> {
        let mut c = self.core.lock().unwrap();
        if let Some(m) = mtu {
            c.mtu = Some(m);
        }
        serde_json::to_vec(&serde_json::json!({
            "v": frames::BLE_PROTOCOL_VERSION,
            "name": c.name,
            "key_id": c.key_id,
            "software": env!("CARGO_PKG_VERSION"),
            "boot": format!("{:08x}", c.encoder.boot()),
            "can": ["state", "ops", "files"],
        }))
        .unwrap_or_default()
    }

    pub fn latest_status_frame(&self) -> Vec<u8> {
        self.core.lock().unwrap().last_status_frame.clone()
    }

    pub fn latest_waze_json(&self) -> Vec<u8> {
        self.core.lock().unwrap().last_waze_json.clone()
    }

    pub fn set_link_state(&self, state: &str, err: Option<String>) {
        let mut c = self.core.lock().unwrap();
        c.state = state.to_string();
        c.error = err;
    }

    pub fn on_subscriber_change(&self, delta: isize) -> usize {
        let mut c = self.core.lock().unwrap();
        if delta > 0 {
            c.subscribed_count = c.subscribed_count.saturating_add(delta as usize);
        } else {
            c.subscribed_count = c.subscribed_count.saturating_sub((-delta) as usize);
        }
        if c.state != "error" && c.state != "off" {
            c.state = if c.subscribed_count > 0 {
                "connected".into()
            } else {
                "advertising".into()
            };
        }
        c.subscribed_count
    }

    pub fn status_snapshot(&self) -> BleRuntimeStatus {
        let c = self.core.lock().unwrap();
        let _ = c.started_at;
        BleRuntimeStatus {
            on: c.state != "off",
            state: c.state.clone(),
            name: c.name.clone(),
            key_id: c.key_id.clone(),
            pairing_code: c.pairing_code.clone(),
            subscribed: c.subscribed_count > 0,
            frames: c.frames_sent,
            matches: c.matches_sent,
            mtu: c.mtu,
            error: c.error.clone(),
        }
    }

    /// Push immediate signed `MATCHES` BLE frames + Waze JSON frame on confirmed TETRA detections.
    pub fn publish_matches(&self, matches: &[BleMatchInput], waze_msgs: &[WazeOverlayMessage]) {
        if matches.is_empty() && waze_msgs.is_empty() {
            return;
        }
        let mut frames_to_send = Vec::new();
        {
            let mut c = self.core.lock().unwrap();
            let now = Instant::now();
            for m in matches {
                if c.recent_matches.len() == MAX_RECENT_MATCHES {
                    c.recent_matches.pop_front();
                }
                c.recent_matches.push_back((now, m.clone()));
            }
            if c.subscribed_count > 0 && !matches.is_empty() {
                frames_to_send = c.encoder.encode_matches(matches);
                c.frames_sent += frames_to_send.len() as u64;
                c.matches_sent += matches.len() as u64;
            }
            if let Some(last_w) = waze_msgs.last() {
                if let Ok(bytes) = serde_json::to_vec(last_w) {
                    c.last_waze_json = bytes;
                }
            }
        }
        for f in frames_to_send {
            let _ = self.frame_tx.send(f);
        }
        for w in waze_msgs {
            if let Ok(bytes) = serde_json::to_vec(w) {
                let _ = self.waze_tx.send(bytes);
            }
        }
    }

    /// Send the matches of the last 10 s again, with their true age, for a phone that has just begun to listen: it
    /// missed what was sent before. An app plays a match once at most, so another phone hears nothing twice.
    pub fn resend_recent_matches(&self) {
        let frames = {
            let mut c = self.core.lock().unwrap();
            let now = Instant::now();
            let due: Vec<BleMatchInput> = c
                .recent_matches
                .iter()
                .filter_map(|(at, m)| {
                    let age_s = m.age_s + now.saturating_duration_since(*at).as_secs_f32();
                    (age_s <= RECENT_MATCHES_FOR.as_secs_f32()).then(|| BleMatchInput {
                        age_s,
                        ..m.clone()
                    })
                })
                .collect();
            if due.is_empty() {
                return;
            }
            let frames = c.encoder.encode_matches(&due);
            c.frames_sent += frames.len() as u64;
            frames
        };
        for f in frames {
            let _ = self.frame_tx.send(f);
        }
    }

    /// Push periodic (`2.0 s`) signed `STATUS`, `CHANNELS`, and raw-DEFLATE `STATE` frames.
    pub fn publish_periodic_state(
        &self,
        status_in: &BleStatusInput,
        channels_in: &[BleChannelInput],
        pi_state: &Slot17PiState,
        ops_json: &serde_json::Value,
        waze_hb: &WazeOverlayMessage,
    ) {
        let mut out_frames = Vec::new();
        let waze_bytes = serde_json::to_vec(waze_hb).unwrap_or_default();
        {
            let mut c = self.core.lock().unwrap();
            let status_frame = c.encoder.encode_status(status_in);
            c.last_status_frame = status_frame.clone();
            if !waze_bytes.is_empty() {
                c.last_waze_json = waze_bytes.clone();
            }

            if c.subscribed_count > 0 {
                out_frames.push(status_frame);
                out_frames.push(c.encoder.encode_channels(channels_in));
                let state_doc = serde_json::json!({
                    "v": 1,
                    "state": pi_state,
                    "ops": ops_json,
                });
                if let Ok(pieces) = c.encoder.encode_state_json(&state_doc) {
                    out_frames.extend(pieces);
                }
                c.frames_sent += out_frames.len() as u64;
            }
        }

        for f in out_frames {
            let _ = self.frame_tx.send(f);
        }
        if !waze_bytes.is_empty() {
            let _ = self.waze_tx.send(waze_bytes);
        }
    }

    /// Verify and process an incoming write on the `CONTROL` (`f9cb0004-...`) characteristic.
    pub fn handle_control_write(&self, data: &[u8]) -> Option<PhoneControlEvent> {
        let mut reply_frame: Option<Vec<u8>> = None;
        let mut event_out: Option<PhoneControlEvent> = None;

        {
            let mut c = self.core.lock().unwrap();
            let key = *c.encoder.key();
            let cur_boot = c.encoder.boot();
            let cur_counter = c.encoder.counter();

            match decode_control_frame(data, &key) {
                Err(e) => {
                    if c.subscribed_count > 0 {
                        reply_frame = Some(c.encoder.encode_reply(0, false, &format!("refused: {e}")));
                    }
                }
                Ok(decoded) => {
                    let (f_boot, f_counter, action_code) = match &decoded {
                        DecodedControlFrame::Off { boot, counter } => (*boot, *counter, ACTION_OFF),
                        DecodedControlFrame::Rename { boot, counter, .. } => {
                            (*boot, *counter, ACTION_RENAME)
                        }
                        DecodedControlFrame::OpPiece { boot, counter, .. } => {
                            (*boot, *counter, ACTION_OP)
                        }
                    };

                    let within_window = f_boot == cur_boot
                        && cur_counter >= f_counter
                        && (cur_counter - f_counter) <= CONTROL_WINDOW;

                    if !within_window {
                        if c.subscribed_count > 0 {
                            reply_frame = Some(c.encoder.encode_reply(
                                action_code,
                                false,
                                "refused: too old, or from before a restart",
                            ));
                        }
                    } else {
                        match decoded {
                            DecodedControlFrame::OpPiece {
                                message,
                                index,
                                count,
                                data: piece_data,
                                ..
                            } => match c.op_assembler.add(message, index, count, &piece_data) {
                                Err(e) => {
                                    reply_frame = Some(c.encoder.encode_reply(
                                        ACTION_OP,
                                        false,
                                        &format!("refused: {e}"),
                                    ));
                                }
                                Ok(None) => {}
                                Ok(Some(whole)) => {
                                    match serde_json::from_slice::<Slot17OpRequest>(&whole) {
                                        Ok(op) if op.id.len() == 32 => {
                                            event_out = Some(PhoneControlEvent::Operation(op));
                                        }
                                        _ => {
                                            reply_frame = Some(c.encoder.encode_reply(
                                                ACTION_OP,
                                                false,
                                                "refused: invalid operation JSON",
                                            ));
                                        }
                                    }
                                }
                            },
                            DecodedControlFrame::Off { counter, .. } => {
                                if c.used_counters.contains(&counter) {
                                    reply_frame = Some(c.encoder.encode_reply(
                                        ACTION_OFF,
                                        false,
                                        "refused: already used",
                                    ));
                                } else {
                                    c.used_counters
                                        .retain(|&n| cur_counter.saturating_sub(n) <= CONTROL_WINDOW);
                                    c.used_counters.insert(counter);
                                    reply_frame = Some(c.encoder.encode_reply(
                                        ACTION_OFF,
                                        true,
                                        "Bluetooth off",
                                    ));
                                    event_out = Some(PhoneControlEvent::SwitchBluetoothOff);
                                }
                            }
                            DecodedControlFrame::Rename { counter, name, .. } => {
                                let clean_name = name.trim().to_string();
                                if clean_name.is_empty() || clean_name.len() > 24 {
                                    reply_frame = Some(c.encoder.encode_reply(
                                        ACTION_RENAME,
                                        false,
                                        "refused: name must be 1..24 chars",
                                    ));
                                } else if c.used_counters.contains(&counter) {
                                    reply_frame = Some(c.encoder.encode_reply(
                                        ACTION_RENAME,
                                        false,
                                        "refused: already used",
                                    ));
                                } else {
                                    c.used_counters
                                        .retain(|&n| cur_counter.saturating_sub(n) <= CONTROL_WINDOW);
                                    c.used_counters.insert(counter);
                                    c.name = clean_name.clone();
                                    reply_frame = Some(c.encoder.encode_reply(
                                        ACTION_RENAME,
                                        true,
                                        &format!("Bluetooth name: {clean_name}"),
                                    ));
                                    event_out = Some(PhoneControlEvent::Rename(clean_name));
                                }
                            }
                        }
                    }
                }
            }
            if reply_frame.is_some() {
                c.frames_sent += 1;
            }
        }

        if let Some(rf) = reply_frame {
            let _ = self.frame_tx.send(rf);
        }
        event_out
    }
}

/// Owns the background BlueZ BLE GATT server thread on Linux.
pub struct BleWorker {
    shutdown_tx: Option<tokio::sync::oneshot::Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl BleWorker {
    pub fn start<F>(cfg: &BleConfig, ble_hub: Arc<BleHub>, on_control: F) -> Self
    where
        F: Fn(PhoneControlEvent) + Send + Sync + 'static,
    {
        if !cfg.enabled {
            ble_hub.set_link_state("off", None);
            return Self {
                shutdown_tx: None,
                thread: None,
            };
        }

        #[cfg(all(target_os = "linux", feature = "ble"))]
        {
            let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
            let name = cfg.name.clone();
            let cb = Arc::new(on_control);
            let thread = std::thread::Builder::new()
                .name("bluez-ble".into())
                .spawn(move || {
                    linux_bluez::run_bluez_peripheral(name, ble_hub, cb, shutdown_rx);
                })
                .ok();
            return Self {
                shutdown_tx: Some(shutdown_tx),
                thread,
            };
        }

        #[cfg(not(all(target_os = "linux", feature = "ble")))]
        {
            let _ = on_control;
            ble_hub.set_link_state(
                "unavailable",
                Some("BLE GATT server requires Linux with --features ble".into()),
            );
            Self {
                shutdown_tx: None,
                thread: None,
            }
        }
    }
}

impl Drop for BleWorker {
    fn drop(&mut self) {
        if let Some(tx) = self.shutdown_tx.take() {
            let _ = tx.send(());
        }
        if let Some(jh) = self.thread.take() {
            let _ = jh.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_phone_that_begins_to_listen_gets_the_matches_it_just_missed() {
        let code = generate_random_pairing_code().unwrap();
        let key = key_from_pairing_code(&code).unwrap();
        let creds = BleCredentials { pairing_code: code, key, key_id: key_id(&key) };
        let hub = BleHub::new(&BleConfig::default(), &creds, 7);
        let item = |id: &str, age_s: f32| BleMatchInput {
            id: id.into(),
            ch: 107,
            strength_db: Some(40.0),
            age_s,
            rule: Some("standard".into()),
        };
        // Nobody listens: one match of now, one that is already too old to sound.
        hub.publish_matches(&[item("a/1", 2.0), item("a/2", 11.0)], &[]);

        let mut rx = hub.subscribe_frames();
        assert!(rx.try_recv().is_err());
        hub.on_subscriber_change(1);
        hub.resend_recent_matches();
        let doc = frames::decode_pi_frame_to_json(&rx.try_recv().unwrap(), &key).unwrap();
        let found = doc["matches"].as_array().unwrap();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0]["ch"], 107);
        assert!(found[0]["age_s"].as_f64().unwrap() >= 2.0);
        assert!(rx.try_recv().is_err());
    }
}
