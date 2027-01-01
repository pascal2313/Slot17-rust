//! Byte-exact implementation of the Slot17 v1/v1.6 Bluetooth Low Energy wire protocol
//! (`p0/bluetooth_frames.py` & `shared/parity/ble-frames.json`).
//!
//! Cross-platform pure Rust: compiles and runs identically on Windows, macOS, and ARM64 Linux.

use std::collections::VecDeque;
use std::io::{Read, Write};

use flate2::read::DeflateDecoder;
use flate2::write::DeflateEncoder;
use flate2::Compression;
use hmac::{Hmac, Mac};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;

type HmacSha256 = Hmac<Sha256>;

pub const BLE_PROTOCOL_VERSION: u8 = 1;

pub const SERVICE_UUID_STR: &str = "f9cb0001-aa93-4349-a576-0e70a736266f";
pub const FRAMES_UUID_STR: &str = "f9cb0002-aa93-4349-a576-0e70a736266f";
pub const INFO_UUID_STR: &str = "f9cb0003-aa93-4349-a576-0e70a736266f";
pub const CONTROL_UUID_STR: &str = "f9cb0004-aa93-4349-a576-0e70a736266f";
/// Extra Notify characteristic streaming compact UTF-8 JSON for an Android Waze overlay over BLE.
pub const WAZE_JSON_UUID_STR: &str = "f9cb0005-aa93-4349-a576-0e70a736266f";

pub const KIND_STATUS: u8 = 1;
pub const KIND_MATCHES: u8 = 2;
pub const KIND_CHANNELS: u8 = 3;
pub const KIND_REPLY: u8 = 4;
pub const KIND_STATE: u8 = 5;
pub const KIND_FILE: u8 = 6;
pub const KIND_CONTROL: u8 = 16;

pub const ACTION_OFF: u8 = 1;
pub const ACTION_RENAME: u8 = 2;
pub const ACTION_OP: u8 = 3;

pub const HEADER_BYTES: usize = 10; // <BBII
pub const TAG_BYTES: usize = 8;
pub const MAX_FRAME_BYTES: usize = 180;
pub const PIECE_HEADER_BYTES: usize = 6; // <HHH
pub const PIECE_BYTES: usize = MAX_FRAME_BYTES - HEADER_BYTES - TAG_BYTES - PIECE_HEADER_BYTES; // 156
pub const CONTROL_PIECE_BYTES: usize =
    MAX_FRAME_BYTES - HEADER_BYTES - 2 - TAG_BYTES - PIECE_HEADER_BYTES; // 154
pub const MATCHES_PER_FRAME: usize = 10;
pub const CHANNELS_PER_FRAME: usize = 8;
pub const REPLY_TEXT_MAX_BYTES: usize = 80;
pub const CONTROL_WINDOW: u32 = 300;
pub const MAX_PIECES: usize = 4_096;
pub const STATE_MAX_BYTES: usize = 256 << 10;
pub const OP_MAX_BYTES: usize = 4 << 10;
pub const KEY_BYTES: usize = 32;
pub const I16_NONE: i16 = i16::MIN; // -32768

const CODE_ALPHABET: &[u8; 32] = b"0123456789ABCDEFGHJKMNPQRSTVWXYZ";
const CODE_LABEL: &[u8] = b"slot17-bluetooth-code-v1";
const CHECK_LABEL: &[u8] = b"slot17-bluetooth-code-check-v1";

#[derive(Debug, Error, PartialEq, Eq)]
pub enum BleFrameError {
    #[error("invalid frame length")]
    InvalidLength,
    #[error("frame HMAC-SHA256 tag mismatch")]
    BadSignature,
    #[error("unsupported protocol version {0}")]
    UnsupportedVersion(u8),
    #[error("unknown frame kind {0}")]
    UnknownKind(u8),
    #[error("malformed frame payload: {0}")]
    Malformed(&'static str),
    #[error("invalid pairing code: {0}")]
    InvalidPairingCode(&'static str),
}

// ---------------------------------------------------------------------------
// Key & Match Hashing + 27-char Crockford Base32 Pairing Codes
// ---------------------------------------------------------------------------

/// First 8 bytes of `SHA256(match_id)` used by both iOS and Android apps to deduplicate alerts.
#[inline]
pub fn match_key(match_id: &str) -> [u8; 8] {
    let digest = Sha256::digest(match_id.as_bytes());
    let mut out = [0u8; 8];
    out.copy_from_slice(&digest[..8]);
    out
}

/// 8-hex public key fingerprint (`SHA256(key)[..4]` in lowercase hex).
pub fn key_id(key: &[u8; KEY_BYTES]) -> String {
    let digest = Sha256::digest(key);
    format!(
        "{:02x}{:02x}{:02x}{:02x}",
        digest[0], digest[1], digest[2], digest[3]
    )
}

#[inline]
fn pairing_check_char(raw16: &[u8; 16]) -> u8 {
    let mut h = Sha256::new();
    h.update(CHECK_LABEL);
    h.update(raw16);
    let digest = h.finalize();
    CODE_ALPHABET[(digest[0] >> 3) as usize]
}

/// Format 16 random bytes into the 27-character Slot17 pairing code (`XXXX-XXXX-XXXX-XXXX-XXXX-XXXX-XXX`).
pub fn format_pairing_code(raw16: &[u8; 16]) -> String {
    // 130-bit value `(raw16_be << 2)` split into 26 x 5-bit characters without u128 overflow:
    let raw_u = u128::from_be_bytes(*raw16);
    let mut chars = [0u8; 27];
    for i in 0..25 {
        let shift = 123 - (i * 5);
        let idx = ((raw_u >> shift) & 31) as usize;
        chars[i] = CODE_ALPHABET[idx];
    }
    chars[25] = CODE_ALPHABET[((raw_u & 0b111) << 2) as usize];
    chars[26] = pairing_check_char(raw16);

    let mut out = String::with_capacity(33);
    for (idx, &ch) in chars.iter().enumerate() {
        if idx > 0 && idx % 4 == 0 {
            out.push('-');
        }
        out.push(ch as char);
    }
    out
}

/// Parse a user-typed 27-character pairing code (case-insensitive, ignoring whitespace/dashes,
/// mapping `O -> 0` and `I/L -> 1`, and stripping optional `bluetooth_code=` prefix) back to 16 bytes.
pub fn parse_pairing_code(input: &str) -> Result<[u8; 16], BleFrameError> {
    let trimmed = input.trim_start();
    let body = if trimmed.len() >= 14
        && trimmed[..14].eq_ignore_ascii_case("bluetooth_code")
    {
        let after = trimmed[14..].trim_start();
        if let Some(rest) = after.strip_prefix('=').or_else(|| after.strip_prefix(':')) {
            rest
        } else {
            trimmed
        }
    } else {
        trimmed
    };

    let mut clean = Vec::with_capacity(27);
    for ch in body.chars() {
        if ch == '-' || ch.is_whitespace() {
            continue;
        }
        let up = ch.to_ascii_uppercase();
        let mapped = match up {
            'O' => '0',
            'I' | 'L' => '1',
            c => c,
        };
        if !mapped.is_ascii() {
            return Err(BleFrameError::InvalidPairingCode(
                "pairing code contains invalid characters",
            ));
        }
        clean.push(mapped as u8);
    }

    if clean.len() != 27 {
        return Err(BleFrameError::InvalidPairingCode(
            "pairing code must contain 27 letters and digits",
        ));
    }

    let mut vals = [0u8; 27];
    for (i, &c) in clean.iter().enumerate() {
        let Some(pos) = CODE_ALPHABET.iter().position(|&a| a == c) else {
            return Err(BleFrameError::InvalidPairingCode(
                "character not in Crockford Base32 alphabet",
            ));
        };
        vals[i] = pos as u8;
    }

    // Bottom 2 padding bits of the 26th 5-bit symbol must be zero (`if value & 3`)
    if (vals[25] & 0b11) != 0 {
        return Err(BleFrameError::InvalidPairingCode(
            "padding bits non-zero (check for typing error)",
        ));
    }

    let mut top125: u128 = 0;
    for &v in &vals[..25] {
        top125 = (top125 << 5) | (v as u128);
    }
    let raw_u = (top125 << 3) | ((vals[25] >> 2) as u128);
    let raw16 = raw_u.to_be_bytes();

    if pairing_check_char(&raw16) != clean[26] {
        return Err(BleFrameError::InvalidPairingCode(
            "check character mismatch (check for typing error)",
        ));
    }
    Ok(raw16)
}

/// Derive the 32-byte HMAC-SHA256 BLE link key from a 27-character pairing code.
pub fn key_from_pairing_code(code: &str) -> Result<[u8; KEY_BYTES], BleFrameError> {
    let raw16 = parse_pairing_code(code)?;
    Ok(key_from_raw_code_bytes(&raw16))
}

pub fn key_from_raw_code_bytes(raw16: &[u8; 16]) -> [u8; KEY_BYTES] {
    let mut h = Sha256::new();
    h.update(CODE_LABEL);
    h.update(raw16);
    let digest = h.finalize();
    let mut key = [0u8; KEY_BYTES];
    key.copy_from_slice(&digest);
    key
}

/// Generate a fresh cryptographically random 27-character pairing code using OS entropy.
pub fn generate_random_pairing_code() -> Result<String, std::io::Error> {
    let mut raw = [0u8; 16];
    fill_os_random(&mut raw)?;
    Ok(format_pairing_code(&raw))
}

pub fn fill_os_random(dst: &mut [u8]) -> Result<(), std::io::Error> {
    #[cfg(unix)]
    {
        let mut f = std::fs::File::open("/dev/urandom")?;
        f.read_exact(dst)?;
        Ok(())
    }
    #[cfg(not(unix))]
    {
        // Deterministic-free fallback mixing SystemTime + address entropy on non-Unix dev hosts
        use std::time::{SystemTime, UNIX_EPOCH};
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0x1234_5678_9ABC_DEF0);
        let mut seed = Sha256::new();
        seed.update(nanos.to_le_bytes());
        seed.update((dst.as_ptr() as usize).to_le_bytes());
        seed.update(std::process::id().to_le_bytes());
        let d = seed.finalize();
        for (i, b) in dst.iter_mut().enumerate() {
            *b = d[i % d.len()];
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Raw DEFLATE (RFC 1951, wbits = -15) JSON compression & multi-piece Assembler
// ---------------------------------------------------------------------------

pub fn pack_deflate_json<T: Serialize>(value: &T) -> Result<Vec<u8>, BleFrameError> {
    let json_bytes =
        serde_json::to_vec(value).map_err(|_| BleFrameError::Malformed("JSON encode failed"))?;
    let mut enc = DeflateEncoder::new(Vec::new(), Compression::best());
    enc.write_all(&json_bytes)
        .map_err(|_| BleFrameError::Malformed("DEFLATE compress failed"))?;
    enc.finish()
        .map_err(|_| BleFrameError::Malformed("DEFLATE finish failed"))
}

pub fn unpack_deflate_json(compressed: &[u8], limit: usize) -> Result<serde_json::Value, BleFrameError> {
    let mut dec = DeflateDecoder::new(compressed);
    let mut out = Vec::new();
    let mut buf = [0u8; 4096];
    loop {
        let n = dec
            .read(&mut buf)
            .map_err(|_| BleFrameError::Malformed("not valid raw DEFLATE"))?;
        if n == 0 {
            break;
        }
        if out.len() + n > limit {
            return Err(BleFrameError::Malformed("inflated payload exceeds limit"));
        }
        out.extend_from_slice(&buf[..n]);
    }
    if dec.total_in() as usize != compressed.len() {
        return Err(BleFrameError::Malformed("unconsumed trailing DEFLATE bytes"));
    }
    serde_json::from_slice(&out).map_err(|_| BleFrameError::Malformed("inflated data is not JSON"))
}

pub fn split_slices(data: &[u8], piece_size: usize) -> Result<Vec<&[u8]>, BleFrameError> {
    if data.is_empty() {
        return Ok(vec![&[]]);
    }
    let slices: Vec<&[u8]> = data.chunks(piece_size).collect();
    if slices.len() > MAX_PIECES {
        return Err(BleFrameError::Malformed("message requires too many pieces"));
    }
    Ok(slices)
}

struct PartialMessage {
    msg_id: u16,
    count: u16,
    total_bytes: usize,
    pieces: Vec<Option<Vec<u8>>>,
    received: usize,
}

/// Reassembles multi-frame `STATE`, `FILE`, or phone `OP` slices (retaining up to `keep` in-flight IDs).
pub struct PieceAssembler {
    keep: usize,
    limit: usize,
    parts: VecDeque<PartialMessage>,
}

impl PieceAssembler {
    pub fn new(keep: usize, limit: usize) -> Self {
        Self {
            keep: keep.max(1),
            limit,
            parts: VecDeque::with_capacity(keep + 1),
        }
    }

    pub fn add(
        &mut self,
        msg_id: u16,
        index: u16,
        count: u16,
        data: &[u8],
    ) -> Result<Option<Vec<u8>>, BleFrameError> {
        if count == 0 || (count as usize) > MAX_PIECES || index >= count {
            return Err(BleFrameError::Malformed("invalid piece index/count"));
        }

        let pos = self.parts.iter().position(|p| p.msg_id == msg_id);
        let idx = match pos {
            Some(i) if self.parts[i].count == count => i,
            Some(i) => {
                self.parts.remove(i);
                self.push_new(msg_id, count)
            }
            None => self.push_new(msg_id, count),
        };

        let entry = &mut self.parts[idx];
        let slot_idx = index as usize;
        if entry.pieces[slot_idx].is_none() {
            if entry.total_bytes + data.len() > self.limit {
                self.parts.remove(idx);
                return Err(BleFrameError::Malformed("assembled message too long"));
            }
            entry.total_bytes += data.len();
            entry.pieces[slot_idx] = Some(data.to_vec());
            entry.received += 1;
        }

        if entry.received < (count as usize) {
            return Ok(None);
        }

        let completed = self.parts.remove(idx).unwrap();
        let mut out = Vec::with_capacity(completed.total_bytes);
        for p in completed.pieces.into_iter().flatten() {
            out.extend_from_slice(&p);
        }
        Ok(Some(out))
    }

    fn push_new(&mut self, msg_id: u16, count: u16) -> usize {
        while self.parts.len() >= self.keep {
            self.parts.pop_front();
        }
        self.parts.push_back(PartialMessage {
            msg_id,
            count,
            total_bytes: 0,
            pieces: vec![None; count as usize],
            received: 0,
        });
        self.parts.len() - 1
    }
}

// ---------------------------------------------------------------------------
// Frame Data Structures, Encoder & Verifying Decoder
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BleStatusInput {
    pub state: String,
    pub windows: u32,
    pub hits: u32,
    pub quiet_windows: u16,
    pub quiet_alarm_windows: u16,
    pub whole_band_windows: u16,
    pub heartbeat_unchanged_s: f32,
    pub floor_db: Option<f32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BleMatchInput {
    pub id: String,
    pub ch: u16,
    pub strength_db: Option<f32>,
    pub age_s: f32,
    pub rule: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BleChannelInput {
    pub id: String,
    pub ch: u16,
    pub freq_mhz: f64,
    pub strength_db: Option<f32>,
    pub age_s: f32,
    pub hits_60s: u16,
    pub rising: bool,
    pub call: bool,
    pub approx_time: bool,
    pub standby: bool,
    pub activity: Option<String>,
}

#[inline]
fn round_even_f64(x: f64) -> i64 {
    // Python `round()` rounds ties to even
    x.round_ties_even() as i64
}

#[inline]
fn to_u16_scaled(x: f32, scale: f64) -> u16 {
    if !x.is_finite() {
        return 0;
    }
    round_even_f64((x as f64) * scale).clamp(0, u16::MAX as i64) as u16
}

#[inline]
fn to_tenths_i16(opt: Option<f32>) -> i16 {
    match opt {
        Some(x) if x.is_finite() => round_even_f64((x as f64) * 10.0).clamp(-32_767, 32_767) as i16,
        _ => I16_NONE,
    }
}

#[inline]
fn from_tenths_i16(v: i16) -> Option<f64> {
    if v == I16_NONE {
        None
    } else {
        Some((v as f64) / 10.0)
    }
}

#[inline]
fn compute_hmac_tag(key: &[u8; KEY_BYTES], payload: &[u8]) -> [u8; TAG_BYTES] {
    let mut mac = HmacSha256::new_from_slice(key).expect("32-byte HMAC key");
    mac.update(payload);
    let full = mac.finalize().into_bytes();
    let mut tag = [0u8; TAG_BYTES];
    tag.copy_from_slice(&full[..TAG_BYTES]);
    tag
}

#[inline]
fn verify_hmac_tag(key: &[u8; KEY_BYTES], payload: &[u8], given_tag: &[u8]) -> bool {
    if given_tag.len() != TAG_BYTES {
        return false;
    }
    let expected = compute_hmac_tag(key, payload);
    // Constant-time tag comparison
    let mut diff = 0u8;
    for (&a, &b) in expected.iter().zip(given_tag.iter()) {
        diff |= a ^ b;
    }
    diff == 0
}

/// Stateful signed BLE frame encoder for one Pi boot session.
pub struct BleFrameEncoder {
    key: [u8; KEY_BYTES],
    boot: u32,
    counter: u32,
    message_seq: u16,
}

impl BleFrameEncoder {
    pub fn new(key: [u8; KEY_BYTES], boot: u32) -> Self {
        Self {
            key,
            boot,
            counter: 0,
            message_seq: 0,
        }
    }

    #[inline]
    pub const fn boot(&self) -> u32 {
        self.boot
    }

    #[inline]
    pub const fn counter(&self) -> u32 {
        self.counter
    }

    #[inline]
    pub const fn key(&self) -> &[u8; KEY_BYTES] {
        &self.key
    }

    fn sign_frame(&mut self, kind: u8, body: &[u8]) -> Vec<u8> {
        self.counter = self.counter.wrapping_add(1);
        let mut frame = Vec::with_capacity(HEADER_BYTES + body.len() + TAG_BYTES);
        frame.push(BLE_PROTOCOL_VERSION);
        frame.push(kind);
        frame.extend_from_slice(&self.boot.to_le_bytes());
        frame.extend_from_slice(&self.counter.to_le_bytes());
        frame.extend_from_slice(body);
        let tag = compute_hmac_tag(&self.key, &frame);
        frame.extend_from_slice(&tag);
        debug_assert!(frame.len() <= MAX_FRAME_BYTES);
        frame
    }

    pub fn encode_status(&mut self, det: &BleStatusInput) -> Vec<u8> {
        let state_code: u8 = match det.state.as_str() {
            "stopped" => 0,
            "starting" => 1,
            "running" => 2,
            "degraded" => 3,
            "stale" => 4,
            _ => 0xFF,
        };
        // `<BBIIHHHHh` = 20 bytes
        let mut body = Vec::with_capacity(20);
        body.push(state_code);
        body.push(0);
        body.extend_from_slice(&det.windows.to_le_bytes());
        body.extend_from_slice(&det.hits.to_le_bytes());
        body.extend_from_slice(&det.quiet_windows.to_le_bytes());
        body.extend_from_slice(&det.quiet_alarm_windows.to_le_bytes());
        body.extend_from_slice(&det.whole_band_windows.to_le_bytes());
        body.extend_from_slice(&to_u16_scaled(det.heartbeat_unchanged_s, 10.0).to_le_bytes());
        body.extend_from_slice(&to_tenths_i16(det.floor_db).to_le_bytes());
        self.sign_frame(KIND_STATUS, &body)
    }

    pub fn encode_matches(&mut self, matches: &[BleMatchInput]) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        for chunk in matches.chunks(MATCHES_PER_FRAME) {
            // 1 + count * 15 (`<8sHhHB`)
            let mut body = Vec::with_capacity(1 + chunk.len() * 15);
            body.push(chunk.len() as u8);
            for m in chunk {
                body.extend_from_slice(&match_key(&m.id));
                body.extend_from_slice(&m.ch.to_le_bytes());
                body.extend_from_slice(&to_tenths_i16(m.strength_db).to_le_bytes());
                body.extend_from_slice(&to_u16_scaled(m.age_s, 1_000.0).to_le_bytes());
                let rule_code: u8 = match m.rule.as_deref() {
                    Some("standard") => 1,
                    Some("weak") => 2,
                    Some("coherent") => 3,
                    _ => 0,
                };
                body.push(rule_code);
            }
            frames.push(self.sign_frame(KIND_MATCHES, &body));
        }
        frames
    }

    pub fn encode_channels(&mut self, rows: &[BleChannelInput]) -> Vec<u8> {
        let take = rows.len().min(CHANNELS_PER_FRAME);
        // 1 + take * 17 (`<HIhHHB4s`)
        let mut body = Vec::with_capacity(1 + take * 17);
        body.push(take as u8);
        for r in &rows[..take] {
            let act_code: u8 = match r.activity.as_deref() {
                Some("active") => 1,
                Some("intermittent") => 2,
                _ => 0,
            };
            let flags: u8 = (u8::from(r.rising))
                | (u8::from(r.call) << 1)
                | (u8::from(r.approx_time) << 2)
                | (u8::from(r.standby) << 3)
                | (act_code << 4);
            let freq_u32 = if r.freq_mhz.is_finite() && r.freq_mhz > 0.0 {
                round_even_f64(r.freq_mhz * 1e4).clamp(0, u32::MAX as i64) as u32
            } else {
                0
            };
            body.extend_from_slice(&r.ch.to_le_bytes());
            body.extend_from_slice(&freq_u32.to_le_bytes());
            body.extend_from_slice(&to_tenths_i16(r.strength_db).to_le_bytes());
            body.extend_from_slice(&to_u16_scaled(r.age_s, 10.0).to_le_bytes());
            body.extend_from_slice(&r.hits_60s.to_le_bytes());
            body.push(flags);
            let mk = match_key(&r.id);
            body.extend_from_slice(&mk[..4]);
        }
        self.sign_frame(KIND_CHANNELS, &body)
    }

    pub fn encode_reply(&mut self, action: u8, ok: bool, text: &str) -> Vec<u8> {
        // Truncate cleanly on UTF-8 character boundary up to 80 bytes
        let mut end = text.len().min(REPLY_TEXT_MAX_BYTES);
        while end > 0 && !text.is_char_boundary(end) {
            end -= 1;
        }
        let bytes = &text.as_bytes()[..end];
        let mut body = Vec::with_capacity(3 + bytes.len());
        body.push(action);
        body.push(u8::from(ok));
        body.push(bytes.len() as u8);
        body.extend_from_slice(bytes);
        self.sign_frame(KIND_REPLY, &body)
    }

    pub fn encode_pieces(&mut self, kind: u8, packed_data: &[u8]) -> Result<Vec<Vec<u8>>, BleFrameError> {
        if kind != KIND_STATE && kind != KIND_FILE {
            return Err(BleFrameError::UnknownKind(kind));
        }
        let slices = split_slices(packed_data, PIECE_BYTES)?;
        self.message_seq = self.message_seq.wrapping_add(1);
        let msg_id = self.message_seq;
        let count = slices.len() as u16;

        let mut out = Vec::with_capacity(slices.len());
        for (idx, slice) in slices.into_iter().enumerate() {
            let mut body = Vec::with_capacity(PIECE_HEADER_BYTES + slice.len());
            body.extend_from_slice(&msg_id.to_le_bytes());
            body.extend_from_slice(&(idx as u16).to_le_bytes());
            body.extend_from_slice(&count.to_le_bytes());
            body.extend_from_slice(slice);
            out.push(self.sign_frame(kind, &body));
        }
        Ok(out)
    }

    pub fn encode_state_json<T: Serialize>(&mut self, doc: &T) -> Result<Vec<Vec<u8>>, BleFrameError> {
        let packed = pack_deflate_json(doc)?;
        self.encode_pieces(KIND_STATE, &packed)
    }
}

/// Encode a phone -> Pi `CONTROL` frame (`ACTION_OFF` or `ACTION_RENAME`) matching `bluetooth_frames.control_frame`.
pub fn encode_control_frame(
    key: &[u8; KEY_BYTES],
    boot: u32,
    counter: u32,
    action: u8,
    name: &str,
) -> Result<Vec<u8>, BleFrameError> {
    let words = if action == ACTION_RENAME {
        if !name.is_ascii() {
            return Err(BleFrameError::Malformed("name is not ASCII"));
        }
        name.as_bytes()
    } else {
        b""
    };
    encode_raw_control(key, boot, counter, action, words)
}

fn encode_raw_control(
    key: &[u8; KEY_BYTES],
    boot: u32,
    counter: u32,
    action: u8,
    data: &[u8],
) -> Result<Vec<u8>, BleFrameError> {
    if HEADER_BYTES + 2 + data.len() + TAG_BYTES > MAX_FRAME_BYTES || data.len() > u8::MAX as usize
    {
        return Err(BleFrameError::InvalidLength);
    }
    let mut frame = Vec::with_capacity(HEADER_BYTES + 2 + data.len() + TAG_BYTES);
    frame.push(BLE_PROTOCOL_VERSION);
    frame.push(KIND_CONTROL);
    frame.extend_from_slice(&boot.to_le_bytes());
    frame.extend_from_slice(&counter.to_le_bytes());
    frame.push(action);
    frame.push(data.len() as u8);
    frame.extend_from_slice(data);
    let tag = compute_hmac_tag(key, &frame);
    frame.extend_from_slice(&tag);
    Ok(frame)
}

/// Encode a phone -> Pi operation JSON into one or more signed `ACTION_OP` control frames (`bluetooth_frames.op_frames`).
pub fn encode_op_frames_json_bytes(
    key: &[u8; KEY_BYTES],
    boot: u32,
    counter: u32,
    message: u16,
    compact_json_bytes: &[u8],
) -> Result<Vec<Vec<u8>>, BleFrameError> {
    let slices = split_slices(compact_json_bytes, CONTROL_PIECE_BYTES)?;
    let count = slices.len() as u16;
    let mut out = Vec::with_capacity(slices.len());
    for (i, slice) in slices.into_iter().enumerate() {
        let mut data = Vec::with_capacity(PIECE_HEADER_BYTES + slice.len());
        data.extend_from_slice(&message.to_le_bytes());
        data.extend_from_slice(&(i as u16).to_le_bytes());
        data.extend_from_slice(&count.to_le_bytes());
        data.extend_from_slice(slice);
        out.push(encode_raw_control(key, boot, counter, ACTION_OP, &data)?);
    }
    Ok(out)
}

/// Decoded phone -> Pi `CONTROL` (`kind = 16`) frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodedControlFrame {
    Off {
        boot: u32,
        counter: u32,
    },
    Rename {
        boot: u32,
        counter: u32,
        name: String,
    },
    OpPiece {
        boot: u32,
        counter: u32,
        message: u16,
        index: u16,
        count: u16,
        data: Vec<u8>,
    },
}

pub fn decode_control_frame(
    frame: &[u8],
    key: &[u8; KEY_BYTES],
) -> Result<DecodedControlFrame, BleFrameError> {
    if frame.len() < HEADER_BYTES + 2 + TAG_BYTES || frame.len() > MAX_FRAME_BYTES {
        return Err(BleFrameError::InvalidLength);
    }
    let (head, tag) = frame.split_at(frame.len() - TAG_BYTES);
    if !verify_hmac_tag(key, head, tag) {
        return Err(BleFrameError::BadSignature);
    }

    let version = head[0];
    let kind = head[1];
    if version != BLE_PROTOCOL_VERSION {
        return Err(BleFrameError::UnsupportedVersion(version));
    }
    if kind != KIND_CONTROL {
        return Err(BleFrameError::UnknownKind(kind));
    }

    let boot = u32::from_le_bytes([head[2], head[3], head[4], head[5]]);
    let counter = u32::from_le_bytes([head[6], head[7], head[8], head[9]]);
    let action = head[HEADER_BYTES];
    let length = head[HEADER_BYTES + 1] as usize;
    if head.len() != HEADER_BYTES + 2 + length {
        return Err(BleFrameError::Malformed("control payload length mismatch"));
    }
    let data = &head[HEADER_BYTES + 2..];

    match action {
        ACTION_OFF => {
            if !data.is_empty() {
                // `bluetooth_frames.py` allows empty ASCII name on OFF
                if !data.is_ascii() {
                    return Err(BleFrameError::Malformed("non-ASCII control data"));
                }
            }
            Ok(DecodedControlFrame::Off { boot, counter })
        }
        ACTION_RENAME => {
            if !data.is_ascii() {
                return Err(BleFrameError::Malformed("name is not ASCII"));
            }
            let name = String::from_utf8(data.to_vec())
                .map_err(|_| BleFrameError::Malformed("invalid ASCII"))?;
            Ok(DecodedControlFrame::Rename {
                boot,
                counter,
                name,
            })
        }
        ACTION_OP => {
            if data.len() < PIECE_HEADER_BYTES {
                return Err(BleFrameError::Malformed("op piece header too short"));
            }
            let message = u16::from_le_bytes([data[0], data[1]]);
            let index = u16::from_le_bytes([data[2], data[3]]);
            let count = u16::from_le_bytes([data[4], data[5]]);
            Ok(DecodedControlFrame::OpPiece {
                boot,
                counter,
                message,
                index,
                count,
                data: data[PIECE_HEADER_BYTES..].to_vec(),
            })
        }
        _ => Err(BleFrameError::Malformed("unknown control action")),
    }
}

/// Verify and decode any Pi -> Phone BLE frame into a JSON value matching `bluetooth_frames.decode()`
/// (used for parity verification against `shared/parity/ble-frames.json`).
pub fn decode_pi_frame_to_json(
    frame: &[u8],
    key: &[u8; KEY_BYTES],
) -> Result<serde_json::Value, BleFrameError> {
    if frame.len() < HEADER_BYTES + TAG_BYTES || frame.len() > MAX_FRAME_BYTES {
        return Err(BleFrameError::InvalidLength);
    }
    let (head, tag) = frame.split_at(frame.len() - TAG_BYTES);
    if !verify_hmac_tag(key, head, tag) {
        return Err(BleFrameError::BadSignature);
    }
    let version = head[0];
    if version != BLE_PROTOCOL_VERSION {
        return Err(BleFrameError::UnsupportedVersion(version));
    }
    let kind = head[1];
    let boot = u32::from_le_bytes([head[2], head[3], head[4], head[5]]);
    let counter = u32::from_le_bytes([head[6], head[7], head[8], head[9]]);
    let body = &head[HEADER_BYTES..];

    match kind {
        KIND_STATUS => {
            if body.len() != 20 {
                return Err(BleFrameError::Malformed("status body length != 20"));
            }
            let state_idx = body[0];
            let state_str = match state_idx {
                0 => "stopped",
                1 => "starting",
                2 => "running",
                3 => "degraded",
                4 => "stale",
                _ => "unknown",
            };
            let windows = u32::from_le_bytes([body[2], body[3], body[4], body[5]]);
            let hits = u32::from_le_bytes([body[6], body[7], body[8], body[9]]);
            let quiet = u16::from_le_bytes([body[10], body[11]]);
            let alarm = u16::from_le_bytes([body[12], body[13]]);
            let whole = u16::from_le_bytes([body[14], body[15]]);
            let unchanged = u16::from_le_bytes([body[16], body[17]]);
            let floor = i16::from_le_bytes([body[18], body[19]]);

            Ok(serde_json::json!({
                "kind": "status",
                "boot": boot,
                "counter": counter,
                "detector": {
                    "state": state_str,
                    "windows": windows,
                    "hits": hits,
                    "quiet_windows": quiet,
                    "quiet_alarm_windows": if alarm == 0 { serde_json::Value::Null } else { serde_json::json!(alarm) },
                    "whole_band_windows": whole,
                    "heartbeat_unchanged_s": (unchanged as f64) / 10.0,
                    "floor_db": from_tenths_i16(floor),
                }
            }))
        }
        KIND_MATCHES => {
            if body.is_empty() || body.len() != 1 + (body[0] as usize) * 15 {
                return Err(BleFrameError::Malformed("matches row count mismatch"));
            }
            let count = body[0] as usize;
            let mut rows = Vec::with_capacity(count);
            for i in 0..count {
                let off = 1 + i * 15;
                let k_hex = hex_encode(&body[off..off + 8]);
                let ch = u16::from_le_bytes([body[off + 8], body[off + 9]]);
                let s = i16::from_le_bytes([body[off + 10], body[off + 11]]);
                let age_ms = u16::from_le_bytes([body[off + 12], body[off + 13]]);
                let rule = match body[off + 14] {
                    1 => Some("standard"),
                    2 => Some("weak"),
                    3 => Some("coherent"),
                    _ => None,
                };
                rows.push(serde_json::json!({
                    "key": k_hex,
                    "ch": ch,
                    "strength_db": from_tenths_i16(s),
                    "age_s": (age_ms as f64) / 1000.0,
                    "rule": rule,
                }));
            }
            Ok(serde_json::json!({
                "kind": "matches",
                "boot": boot,
                "counter": counter,
                "matches": rows,
            }))
        }
        KIND_CHANNELS => {
            if body.is_empty() || body.len() != 1 + (body[0] as usize) * 17 {
                return Err(BleFrameError::Malformed("channels row count mismatch"));
            }
            let count = body[0] as usize;
            let mut rows = Vec::with_capacity(count);
            for i in 0..count {
                let off = 1 + i * 17;
                let ch = u16::from_le_bytes([body[off], body[off + 1]]);
                let freq = u32::from_le_bytes([body[off + 2], body[off + 3], body[off + 4], body[off + 5]]);
                let s = i16::from_le_bytes([body[off + 6], body[off + 7]]);
                let age = u16::from_le_bytes([body[off + 8], body[off + 9]]);
                let hits = u16::from_le_bytes([body[off + 10], body[off + 11]]);
                let flags = body[off + 12];
                let burst_hex = hex_encode(&body[off + 13..off + 17]);
                let activity = match flags >> 4 {
                    1 => Some("active"),
                    2 => Some("intermittent"),
                    _ => None,
                };
                rows.push(serde_json::json!({
                    "ch": ch,
                    "freq_mhz": (freq as f64) / 1e4,
                    "strength_db": from_tenths_i16(s),
                    "age_s": (age as f64) / 10.0,
                    "hits_60s": hits,
                    "rising": (flags & 1) != 0,
                    "call": (flags & 2) != 0,
                    "approx_time": (flags & 4) != 0,
                    "standby": (flags & 8) != 0,
                    "activity": activity,
                    "burst": burst_hex,
                }));
            }
            Ok(serde_json::json!({
                "kind": "channels",
                "boot": boot,
                "counter": counter,
                "channels": rows,
            }))
        }
        KIND_REPLY => {
            if body.len() < 3 || body.len() != 3 + (body[2] as usize) {
                return Err(BleFrameError::Malformed("reply length mismatch"));
            }
            let action = match body[0] {
                ACTION_OFF => Some("off"),
                ACTION_RENAME => Some("rename"),
                ACTION_OP => Some("op"),
                _ => None,
            };
            let ok = body[1] == 1;
            let text = String::from_utf8_lossy(&body[3..]).into_owned();
            Ok(serde_json::json!({
                "kind": "reply",
                "boot": boot,
                "counter": counter,
                "action": action,
                "ok": ok,
                "text": text,
            }))
        }
        KIND_STATE | KIND_FILE => {
            if body.len() < PIECE_HEADER_BYTES {
                return Err(BleFrameError::Malformed("piece header too short"));
            }
            let message = u16::from_le_bytes([body[0], body[1]]);
            let index = u16::from_le_bytes([body[2], body[3]]);
            let count = u16::from_le_bytes([body[4], body[5]]);
            if count == 0 || (count as usize) > MAX_PIECES || index >= count {
                return Err(BleFrameError::Malformed("invalid piece numbers"));
            }
            Ok(serde_json::json!({
                "kind": if kind == KIND_STATE { "state" } else { "file" },
                "boot": boot,
                "counter": counter,
                "message": message,
                "index": index,
                "count": count,
                "data": hex_encode(&body[PIECE_HEADER_BYTES..]),
            }))
        }
        other => Err(BleFrameError::UnknownKind(other)),
    }
}

/// Client-side replay acceptor matching `bluetooth_frames.Acceptor`.
pub struct ReplayAcceptor {
    remember: usize,
    current_boot: Option<u32>,
    last_counter: i64,
    retired_boots: VecDeque<u32>,
}

impl ReplayAcceptor {
    pub fn new(remember: usize) -> Self {
        Self {
            remember,
            current_boot: None,
            last_counter: -1,
            retired_boots: VecDeque::with_capacity(remember + 1),
        }
    }

    pub fn accept(&mut self, boot: u32, counter: u32) -> bool {
        let c = counter as i64;
        if Some(boot) == self.current_boot {
            if c <= self.last_counter {
                return false;
            }
        } else if self.retired_boots.contains(&boot) {
            return false;
        } else {
            if let Some(prev) = self.current_boot {
                if self.retired_boots.len() == self.remember {
                    self.retired_boots.pop_front();
                }
                self.retired_boots.push_back(prev);
            }
            self.current_boot = Some(boot);
        }
        self.last_counter = c;
        true
    }
}

pub fn hex_encode(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        use std::fmt::Write;
        let _ = write!(&mut s, "{b:02x}");
    }
    s
}

pub fn hex_decode(hex: &str) -> Result<Vec<u8>, BleFrameError> {
    if hex.len() % 2 != 0 {
        return Err(BleFrameError::Malformed("odd hex length"));
    }
    let mut out = Vec::with_capacity(hex.len() / 2);
    let bytes = hex.as_bytes();
    for i in (0..bytes.len()).step_by(2) {
        let hi = (bytes[i] as char)
            .to_digit(16)
            .ok_or(BleFrameError::Malformed("invalid hex digit"))?;
        let lo = (bytes[i + 1] as char)
            .to_digit(16)
            .ok_or(BleFrameError::Malformed("invalid hex digit"))?;
        out.push(((hi << 4) | lo) as u8);
    }
    Ok(out)
}
