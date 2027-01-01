//! Evidence recorder: keeps what is needed to check afterwards whether the detector missed something.
//!
//! - **Rewind button**: the last `ring_s` seconds of raw IQ live in RAM. A mark (web page or phone)
//!   saves `pre_s` before and `post_s` after it as a normal `.iq` file that this program can replay.
//! - **Snippets**: the 75 kHz signal of confirmed bursts and of the strongest rejected ones.
//! - **Event log**: detections, marks and a summary every 10 s, on disk, so it survives a power cut.
//!
//! The SDR reader and the DSP thread only copy memory or `try_send`; all disk I/O is on two threads
//! of its own. When the disk budget is used, the least useful recordings make room for better ones
//! (see `importance`); the event log itself is never deleted.

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use num_complex::Complex32;
use serde::Serialize;
use tracing::{info, warn};

use crate::config::RecorderConfig;
use crate::dsp::{DetectionEvent, WindowReport};

/// Slots of 80 ms at 6 MS/s: short enough that nobody waits long for a lock.
const SLOT_SAMPLES: u64 = 480_000;
const SNIPPET_QUEUE: usize = 256;
/// Longest single recording when the button is pressed again and again.
const MAX_CAPTURE_S: f64 = 180.0;
const SYNC_EVERY: Duration = Duration::from_secs(5);
/// Windows per summary line (10 s at the default hop).
const SUMMARY_WINDOWS: u32 = 40;

struct Slot {
    /// Stream position of the first sample, `u64::MAX` while unused.
    start: u64,
    len: usize,
    data: Vec<[i16; 2]>,
}

struct IqRing {
    slots: Vec<Mutex<Slot>>,
    head: AtomicU64,
}

impl IqRing {
    fn new(samples: u64) -> Self {
        let n = (samples.div_ceil(SLOT_SAMPLES) as usize).max(3);
        let slots = (0..n)
            .map(|_| {
                Mutex::new(Slot {
                    start: u64::MAX,
                    len: 0,
                    data: vec![[0, 0]; SLOT_SAMPLES as usize],
                })
            })
            .collect();
        Self {
            slots,
            head: AtomicU64::new(0),
        }
    }

    fn push(&self, mut samples: &[Complex32]) {
        let mut pos = self.head.load(Ordering::Relaxed);
        while !samples.is_empty() {
            let offset = (pos % SLOT_SAMPLES) as usize;
            let take = samples.len().min(SLOT_SAMPLES as usize - offset);
            {
                let mut slot = lock(&self.slots[self.index(pos)]);
                if offset == 0 {
                    slot.start = pos;
                }
                // `x / 32768` is exact in f32, so this restores the original 16-bit samples.
                for (dst, src) in slot.data[offset..offset + take].iter_mut().zip(samples) {
                    *dst = [(src.re * 32768.0) as i16, (src.im * 32768.0) as i16];
                }
                slot.len = offset + take;
            }
            pos += take as u64;
            samples = &samples[take..];
            self.head.store(pos, Ordering::Release);
        }
    }

    fn index(&self, pos: u64) -> usize {
        ((pos / SLOT_SAMPLES) % self.slots.len() as u64) as usize
    }

    /// Oldest position that will not be overwritten right away.
    fn oldest(&self) -> u64 {
        let first = self.head.load(Ordering::Acquire) / SLOT_SAMPLES;
        first.saturating_sub(self.slots.len() as u64 - 2) * SLOT_SAMPLES
    }

    /// Append `[pos, end of slot or limit)` to `out` as bytes; `false` when already overwritten.
    fn copy(&self, pos: u64, limit: u64, out: &mut Vec<u8>) -> bool {
        let slot = lock(&self.slots[self.index(pos)]);
        let start = pos / SLOT_SAMPLES * SLOT_SAMPLES;
        if slot.start != start {
            return false;
        }
        let stop = slot.len.min((limit - start) as usize);
        for [i, q] in &slot.data[(pos - start) as usize..stop] {
            let ([a, b], [c, d]) = (i.to_le_bytes(), q.to_le_bytes());
            out.extend_from_slice(&[a, b, c, d]);
        }
        true
    }
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[derive(Debug, Clone, Serialize)]
struct Mark {
    label: String,
    note: Option<String>,
    timestamp_ms: u64,
    stream_time_s: f64,
}

struct Capture {
    start: u64,
    end: u64,
    marks: Vec<Mark>,
}

/// 75 kHz signal around one inspected burst.
pub struct Snippet {
    pub window_id: u64,
    pub channel: u16,
    pub tuning_hz: f64,
    pub stream_time_s: f64,
    pub peak_snr_db: f32,
    pub accepted: bool,
    pub training: Option<&'static str>,
    pub correlation: Option<f32>,
    pub modulation_coherence: Option<f32>,
    pub residual_offset_hz: Option<f32>,
    pub samples: Vec<Complex32>,
}

#[derive(Serialize)]
struct SnippetLine {
    offset: u64,
    samples: usize,
    window_id: u64,
    stream_time_s: f64,
    channel: u16,
    tuning_hz: f64,
    snr_db: f32,
    accepted: bool,
    training: Option<&'static str>,
    correlation: Option<f32>,
    modulation_coherence: Option<f32>,
    residual_offset_hz: Option<f32>,
}

#[derive(Serialize)]
struct CaptureMeta<'a> {
    // Read back by `sdr::file` when the recording is replayed.
    format: &'static str,
    sample_rate_hz: u32,
    centre_hz: u64,
    // For whoever compares the replay with what was reported live.
    complete: bool,
    ppm: f32,
    threshold_db: f32,
    start_stream_s: f64,
    samples: u64,
    /// Seconds from the start of the file at which the receiver lost samples.
    gaps_s: Vec<f64>,
    /// Samples that could not be saved because the disk was too slow.
    lost_samples: u64,
    /// Bursts reported live during this recording.
    detections: usize,
    marks: &'a [Mark],
}

/// How much a recording is worth keeping, from what the user saw and what the detector reported.
///
/// 3: a vehicle that was missed. 2: a vehicle that was reported, or a false alarm. 1: unknown.
/// 0: nothing seen and nothing reported, and tests.
fn importance<'a>(labels: impl Iterator<Item = &'a str>, detections: usize) -> u8 {
    labels
        .map(|label| match (label, detections) {
            ("missed", _) | ("police" | "ambulance" | "fire", 0) => 3,
            ("police" | "ambulance" | "fire" | "reported", _) => 2,
            ("noise", 0) => 0,
            ("noise", _) => 2,
            (other, _) if other.starts_with("proef") || other.starts_with("test") => 0,
            _ => 1,
        })
        .max()
        .unwrap_or(1)
}

/// Files that belong together and are deleted together.
struct Removable {
    importance: u8,
    /// Milliseconds since 1970, from the file name.
    age_key: u64,
    bytes: u64,
    files: Vec<PathBuf>,
}

#[derive(Default)]
struct Summary {
    windows: u32,
    found: usize,
    checked: usize,
    partial: usize,
    matches: usize,
    pulses: usize,
    max_dsp_ms: f64,
    clipped: f32,
    drops: u64,
}

enum LogMsg {
    Line(serde_json::Value),
    Snippet(Snippet),
}

/// State shown on the web page.
#[derive(Debug, Clone, Default, Serialize)]
pub struct RecorderStatus {
    pub enabled: bool,
    pub saving: bool,
    pub buffered_s: f64,
    pub saved_files: u64,
    pub snippets: u64,
    pub skipped: u64,
    pub used_mb: u64,
    pub max_mb: u64,
    pub message: String,
}

pub struct Recorder {
    cfg: RecorderConfig,
    dir: PathBuf,
    session: String,
    sample_rate_hz: u32,
    center_freq_hz: u64,
    ring: IqRing,
    gaps: Mutex<Vec<u64>>,
    capture: Mutex<Option<Capture>>,
    /// The recording that is being written now; never deleted.
    current_file: Mutex<String>,
    recent_detections: Mutex<VecDeque<f64>>,
    live_ppm: Mutex<(f32, f32)>,
    summary: Mutex<Summary>,
    log_tx: Mutex<Option<mpsc::SyncSender<LogMsg>>>,
    /// A file is being written, including the final flush to disk.
    writing: AtomicBool,
    stop: AtomicBool,
    used_bytes: AtomicU64,
    saved_files: AtomicU64,
    snippets: AtomicU64,
    skipped: AtomicU64,
    message: Mutex<String>,
    threads: Mutex<Vec<JoinHandle<()>>>,
}

impl std::fmt::Debug for Recorder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Recorder").field("dir", &self.dir).finish()
    }
}

impl Recorder {
    pub fn start(
        cfg: &RecorderConfig,
        sample_rate_hz: u32,
        center_freq_hz: u64,
    ) -> std::io::Result<Arc<Self>> {
        fs::create_dir_all(&cfg.dir)?;
        let session = format!("{}", now_ms());
        let used: u64 = fs::read_dir(&cfg.dir)?
            .filter_map(|e| e.ok()?.metadata().ok())
            .map(|m| m.len())
            .sum();

        // Never take memory the system needs: a shorter rewind is better than a crash.
        let wanted_s = f64::from(cfg.ring_s.max(cfg.pre_s + 2.0));
        let bytes_per_s = f64::from(sample_rate_hz) * 4.0;
        let ring_s = match available_memory() {
            Some(free) => {
                let room_s = (free as f64 - 700e6).max(0.0) / bytes_per_s;
                if room_s < wanted_s {
                    warn!(wanted_s, room_s, "Little memory: shorter rewind buffer");
                }
                wanted_s.min(room_s).max(1.0)
            }
            None => wanted_s,
        };

        let (tx, rx) = mpsc::sync_channel(SNIPPET_QUEUE);
        let rec = Arc::new(Self {
            cfg: cfg.clone(),
            dir: cfg.dir.clone(),
            session,
            sample_rate_hz,
            center_freq_hz,
            ring: IqRing::new((ring_s * f64::from(sample_rate_hz)) as u64),
            gaps: Mutex::new(Vec::new()),
            capture: Mutex::new(None),
            current_file: Mutex::new(String::new()),
            recent_detections: Mutex::new(VecDeque::new()),
            live_ppm: Mutex::new((0.0, 0.0)),
            summary: Mutex::new(Summary::default()),
            log_tx: Mutex::new(Some(tx)),
            writing: AtomicBool::new(false),
            stop: AtomicBool::new(false),
            used_bytes: AtomicU64::new(used),
            saved_files: AtomicU64::new(0),
            snippets: AtomicU64::new(0),
            skipped: AtomicU64::new(0),
            message: Mutex::new("Ready".into()),
            threads: Mutex::new(Vec::new()),
        });

        let base = rec.dir.join(format!("log-{}", rec.session));
        let events = OpenOptions::new()
            .create(true)
            .append(true)
            .open(base.with_extension("jsonl"))?;
        let for_log = Arc::clone(&rec);
        let log_thread = thread::Builder::new()
            .name("rec-log".into())
            .spawn(move || for_log.run_log(rx, BufWriter::new(events), &base))?;
        let for_iq = Arc::clone(&rec);
        let iq_thread = thread::Builder::new()
            .name("rec-iq".into())
            .spawn(move || for_iq.run_iq())?;
        lock(&rec.threads).extend([log_thread, iq_thread]);

        rec.log(serde_json::json!({
            "type": "start", "timestamp_ms": now_ms(), "sample_rate_hz": sample_rate_hz,
            "center_freq_hz": center_freq_hz, "version": env!("CARGO_PKG_VERSION"),
        }));
        info!(dir = %rec.dir.display(), ring_s, "Evidence recorder active");
        Ok(rec)
    }

    // --- Called by the SDR reader thread -------------------------------------------------------

    pub fn push_iq(&self, samples: &[Complex32], gap_before: bool) {
        if gap_before {
            let head = self.ring.head.load(Ordering::Relaxed);
            let oldest = self.ring.oldest();
            let mut gaps = lock(&self.gaps);
            // Keep gaps that a running capture may still need.
            gaps.retain(|&g| g + (MAX_CAPTURE_S * f64::from(self.sample_rate_hz)) as u64 >= oldest);
            gaps.push(head);
        }
        self.ring.push(samples);
    }

    // --- Called by the DSP thread --------------------------------------------------------------

    pub fn rejected_per_window(&self) -> usize {
        self.cfg.rejected_per_window
    }

    pub fn push_snippet(&self, snippet: Snippet) {
        self.send(LogMsg::Snippet(snippet));
    }

    pub fn log_window(&self, rep: &WindowReport, events: &[DetectionEvent], ppm: f32, thr: f32, drops: u64) {
        *lock(&self.live_ppm) = (ppm, thr);
        let timestamp_ms = now_ms();
        for ev in events {
            if !ev.is_pulse {
                let mut recent = lock(&self.recent_detections);
                recent.push_back(ev.stream_time_s);
                while recent.front().map_or(false, |t| t + 2.0 * MAX_CAPTURE_S < ev.stream_time_s) {
                    recent.pop_front();
                }
            }
            self.log(serde_json::json!({
                "type": if ev.is_pulse { "pulse" } else { "detection" },
                "timestamp_ms": timestamp_ms, "event": ev,
            }));
        }
        let mut s = lock(&self.summary);
        s.windows += 1;
        s.found += rep.candidates_found;
        s.checked += rep.candidates_checked;
        s.partial += rep.candidates_partial;
        s.pulses += events.iter().filter(|e| e.is_pulse).count();
        s.matches += events.iter().filter(|e| !e.is_pulse).count();
        s.max_dsp_ms = s.max_dsp_ms.max(rep.processing_time_us as f64 / 1e3);
        s.clipped = s.clipped.max(rep.clipped_fraction);
        if s.windows >= SUMMARY_WINDOWS {
            let new_drops = drops.saturating_sub(s.drops);
            let done = std::mem::replace(&mut *s, Summary { drops, ..Summary::default() });
            drop(s);
            self.log(serde_json::json!({
                "type": "summary", "timestamp_ms": timestamp_ms, "stream_time_s": rep.stream_time_s,
                "windows": done.windows, "candidates": done.found, "checked": done.checked,
                "partial": done.partial, "detections": done.matches, "pulses": done.pulses,
                "max_dsp_ms": done.max_dsp_ms, "max_clipped": done.clipped, "drops": new_drops,
                "noise_floor_dbfs": rep.noise_floor_dbfs, "threshold_db": thr, "ppm": ppm,
            }));
        }
    }

    // --- Called by the web page and the phone link ---------------------------------------------

    /// Save the last `pre_s` and the next `post_s` seconds. Returns a line for the user.
    pub fn mark(&self, label: &str, note: Option<&str>) -> String {
        let fs = f64::from(self.sample_rate_hz);
        let now = self.ring.head.load(Ordering::Acquire);
        let mark = Mark {
            label: label.to_string(),
            note: note.map(str::to_string),
            timestamp_ms: now_ms(),
            stream_time_s: now as f64 / fs,
        };
        self.log(serde_json::json!({ "type": "mark", "mark": &mark }));

        let end = now + (f64::from(self.cfg.post_s) * fs) as u64;
        let mut capture = lock(&self.capture);
        let text = if let Some(active) = capture.as_mut() {
            active.end = end.min(active.start + (MAX_CAPTURE_S * fs) as u64).max(active.end);
            active.marks.push(mark);
            "Added to the recording that is being saved".to_string()
        } else {
            let start = now
                .saturating_sub((f64::from(self.cfg.pre_s) * fs) as u64)
                .max(self.ring.oldest());
            let detections = self.detections_between(start as f64 / fs, now as f64 / fs);
            let worth = importance(std::iter::once(label), detections);
            if let Some(problem) = self.make_room((end - start) * 4, worth) {
                problem
            } else {
                *capture = Some(Capture { start, end, marks: vec![mark] });
                format!(
                    "Saving {:.0} s before and {:.0} s after now",
                    (now - start) as f64 / fs,
                    self.cfg.post_s
                )
            }
        };
        drop(capture);
        info!(label, "{text}");
        self.say(&text);
        text
    }

    pub fn status(&self) -> RecorderStatus {
        let head = self.ring.head.load(Ordering::Relaxed);
        RecorderStatus {
            enabled: true,
            saving: lock(&self.capture).is_some() || self.writing.load(Ordering::Acquire),
            buffered_s: (head - self.ring.oldest()) as f64 / f64::from(self.sample_rate_hz),
            saved_files: self.saved_files.load(Ordering::Relaxed),
            snippets: self.snippets.load(Ordering::Relaxed),
            skipped: self.skipped.load(Ordering::Relaxed),
            used_mb: self.used_bytes.load(Ordering::Relaxed) >> 20,
            max_mb: u64::from(self.cfg.max_mb),
            message: lock(&self.message).clone(),
        }
    }

    /// Finish what is being written and stop both threads.
    pub fn shutdown(&self) {
        self.stop.store(true, Ordering::Release);
        lock(&self.log_tx).take();
        for t in std::mem::take(&mut *lock(&self.threads)) {
            let _ = t.join();
        }
    }

    // --- Internals -----------------------------------------------------------------------------

    fn say(&self, text: &str) {
        *lock(&self.message) = text.to_string();
    }

    fn log(&self, line: serde_json::Value) {
        self.send(LogMsg::Line(line));
    }

    fn send(&self, msg: LogMsg) {
        let sent = lock(&self.log_tx).as_ref().map(|tx| tx.try_send(msg).is_ok());
        if sent == Some(false) {
            self.skipped.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn no_room_for(&self, bytes: u64) -> Option<String> {
        self.shortage(bytes).map(|(_, problem)| problem)
    }

    /// Bytes that must be freed before `bytes` fit, and why.
    fn shortage(&self, bytes: u64) -> Option<(u64, String)> {
        let wanted = self.used_bytes.load(Ordering::Relaxed) + bytes;
        let over_budget = wanted.saturating_sub(u64::from(self.cfg.max_mb) << 20);
        let keep_free = u64::from(self.cfg.min_free_mb) << 20;
        let over_disk = free_disk(&self.dir)
            .map_or(0, |free| (bytes + keep_free).saturating_sub(free));
        if over_budget.max(over_disk) == 0 {
            None
        } else if over_budget >= over_disk {
            Some((over_budget, "NOT saved: the recording budget is full".into()))
        } else {
            Some((over_disk, "NOT saved: the disk is almost full".into()))
        }
    }

    fn detections_between(&self, from_s: f64, to_s: f64) -> usize {
        lock(&self.recent_detections)
            .iter()
            .filter(|&&t| t >= from_s && t < to_s)
            .count()
    }

    /// Delete the least important and then oldest files until `bytes` fit. Files that matter more
    /// than what they would make room for (`worth`) stay. Returns the problem when it cannot fit.
    fn make_room(&self, bytes: u64, worth: u8) -> Option<String> {
        let (missing, problem) = self.shortage(bytes)?;
        let mut old = self.removable();
        old.retain(|r| r.importance <= worth);
        if old.iter().map(|r| r.bytes).sum::<u64>() < missing {
            return Some(problem); // deleting would not help
        }
        old.sort_by_key(|r| (r.importance, r.age_key));
        for item in old {
            let problem = self.no_room_for(bytes)?;
            for file in &item.files {
                if let Err(error) = fs::remove_file(file) {
                    warn!(%error, file = %file.display(), "Could not delete an old recording");
                    return Some(problem);
                }
            }
            let _ = self
                .used_bytes
                .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |u| {
                    Some(u.saturating_sub(item.bytes))
                });
            let name = item.files[0].file_name().unwrap_or_default().to_string_lossy();
            info!(file = %name, importance = item.importance, "Deleted to make room");
            self.log(serde_json::json!({
                "type": "deleted", "timestamp_ms": now_ms(), "file": name,
                "importance": item.importance, "bytes": item.bytes,
            }));
        }
        self.no_room_for(bytes)
    }

    /// Recordings, and burst snippets of earlier sessions. Never event logs or foreign files.
    fn removable(&self) -> Vec<Removable> {
        let current = lock(&self.current_file).clone();
        let mut out = Vec::new();
        for entry in fs::read_dir(&self.dir).into_iter().flatten().flatten() {
            let path = entry.path();
            let name = entry.file_name().to_string_lossy().into_owned();
            let (key, partner, importance) =
                if let Some(key) = name.strip_prefix("iq-").and_then(|n| n.strip_suffix(".iq")) {
                    if name == current {
                        continue;
                    }
                    let meta = path.with_extension("iq.json");
                    let worth = stored_importance(&meta);
                    (key, meta, worth)
                } else if let Some(key) = name
                    .strip_prefix("log-")
                    .and_then(|n| n.strip_suffix(".snippets.c64"))
                {
                    if key == self.session {
                        continue;
                    }
                    (key, path.with_extension("jsonl"), 0)
                } else {
                    continue;
                };
            let Ok(age_key) = key.parse() else { continue };
            let mut files = vec![path];
            if partner.exists() {
                files.push(partner);
            }
            let bytes = files
                .iter()
                .filter_map(|f| Some(fs::metadata(f).ok()?.len()))
                .sum();
            out.push(Removable {
                importance,
                age_key,
                bytes,
                files,
            });
        }
        out
    }

    fn run_log(&self, rx: mpsc::Receiver<LogMsg>, mut events: BufWriter<File>, base: &Path) {
        let snippet_limit = u64::from(self.cfg.max_snippet_mb) << 20;
        let mut snippets: Option<(BufWriter<File>, BufWriter<File>)> = None;
        let mut offset = 0u64;
        let mut room = true;
        let mut last_sync = Instant::now();
        loop {
            let msg = rx.recv_timeout(Duration::from_secs(1));
            let result = match msg {
                Ok(LogMsg::Line(line)) => {
                    let text = format!("{line}\n");
                    self.used_bytes.fetch_add(text.len() as u64, Ordering::Relaxed);
                    events.write_all(text.as_bytes())
                }
                Ok(LogMsg::Snippet(s)) => {
                    let bytes = (s.samples.len() * 8) as u64;
                    if !room || offset + bytes > snippet_limit {
                        self.skipped.fetch_add(1, Ordering::Relaxed);
                        Ok(())
                    } else {
                        self.write_snippet(&mut snippets, base, offset, &s).map(|()| offset += bytes)
                    }
                }
                Err(mpsc::RecvTimeoutError::Timeout) => Ok(()),
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            };
            if let Err(error) = result {
                warn!(%error, "Evidence log write failed");
                self.say("Log write failed; is the disk full?");
                room = false;
            }
            if last_sync.elapsed() >= SYNC_EVERY {
                last_sync = Instant::now();
                room = self.make_room(1 << 20, 0).is_none();
                sync(&mut events);
                if let Some((a, b)) = snippets.as_mut() {
                    sync(a);
                    sync(b);
                }
            }
        }
        sync(&mut events);
        if let Some((a, b)) = snippets.as_mut() {
            sync(a);
            sync(b);
        }
    }

    fn write_snippet(
        &self,
        files: &mut Option<(BufWriter<File>, BufWriter<File>)>,
        base: &Path,
        offset: u64,
        s: &Snippet,
    ) -> std::io::Result<()> {
        if files.is_none() {
            let signal = File::create(base.with_extension("snippets.c64"))?;
            let index = File::create(base.with_extension("snippets.jsonl"))?;
            *files = Some((BufWriter::with_capacity(1 << 18, signal), BufWriter::new(index)));
        }
        let Some((signal, index)) = files.as_mut() else {
            return Ok(());
        };
        for c in &s.samples {
            signal.write_all(&c.re.to_le_bytes())?;
            signal.write_all(&c.im.to_le_bytes())?;
        }
        let mut line = serde_json::to_string(&SnippetLine {
            offset,
            samples: s.samples.len(),
            window_id: s.window_id,
            stream_time_s: s.stream_time_s,
            channel: s.channel,
            tuning_hz: s.tuning_hz,
            snr_db: s.peak_snr_db,
            accepted: s.accepted,
            training: s.training,
            correlation: s.correlation,
            modulation_coherence: s.modulation_coherence,
            residual_offset_hz: s.residual_offset_hz,
        })?;
        line.push('\n');
        index.write_all(line.as_bytes())?;
        self.used_bytes
            .fetch_add((s.samples.len() * 8 + line.len()) as u64, Ordering::Relaxed);
        self.snippets.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    fn run_iq(&self) {
        loop {
            // Read before looking for work, so that a mark just before the stop is still saved.
            let stopping = self.stop.load(Ordering::Acquire);
            let start = lock(&self.capture).as_ref().map(|c| c.start);
            let Some(start) = start else {
                if stopping {
                    return;
                }
                thread::sleep(Duration::from_millis(100));
                continue;
            };
            self.writing.store(true, Ordering::Release);
            let text = match self.save_capture(start) {
                Ok((name, seconds)) => {
                    self.saved_files.fetch_add(1, Ordering::Relaxed);
                    format!("Saved {name} ({seconds:.0} s)")
                }
                Err(error) => {
                    lock(&self.capture).take();
                    format!("Saving failed: {error}")
                }
            };
            info!("{text}");
            self.say(&text);
            self.writing.store(false, Ordering::Release);
        }
    }

    fn save_capture(&self, start: u64) -> std::io::Result<(String, f64)> {
        let fs = f64::from(self.sample_rate_hz);
        let name = format!("iq-{}.iq", now_ms());
        let path = self.dir.join(&name);
        lock(&self.current_file).clone_from(&name);
        let mut file = File::create(&path)?;
        // Written first as well, so that a recording cut short by a power failure can be replayed.
        let marks = lock(&self.capture).as_ref().map(|c| c.marks.clone()).unwrap_or_default();
        self.write_meta(&path, false, start, 0, &[], 0, &marks)?;

        let mut pos = start;
        let mut written = 0u64;
        let mut lost = 0u64;
        // (position in the stream, position in the file) of every part without lost samples
        let mut parts = vec![(start, 0u64)];
        let mut unsynced = 0usize;
        let mut last_progress = Instant::now();
        let mut buf = Vec::with_capacity(SLOT_SAMPLES as usize * 4);
        let marks = loop {
            let end = {
                let mut capture = lock(&self.capture);
                let end = capture.as_ref().map_or(pos, |c| c.end);
                if pos >= end {
                    // Decided under the lock: a mark from now on starts a new recording.
                    break capture.take().map(|c| c.marks).unwrap_or_default();
                }
                end
            };
            let head = self.ring.head.load(Ordering::Acquire);
            let slot_end = (pos / SLOT_SAMPLES + 1) * SLOT_SAMPLES;
            let limit = slot_end.min(end);
            if head < limit {
                let stopping = self.stop.load(Ordering::Acquire);
                if !stopping && last_progress.elapsed() < Duration::from_secs(3) {
                    thread::sleep(Duration::from_millis(20));
                    continue;
                }
                // The receiver stopped: save what there is.
                if head > pos {
                    if let Some(c) = lock(&self.capture).as_mut() {
                        c.end = head;
                    }
                    continue;
                }
                break lock(&self.capture).take().map(|c| c.marks).unwrap_or_default();
            }
            buf.clear();
            if !self.ring.copy(pos, limit, &mut buf) {
                let next = self.ring.oldest().max(pos + 1);
                lost += next - pos;
                pos = next;
                parts.push((pos, written));
                continue;
            }
            file.write_all(&buf)?;
            self.used_bytes.fetch_add(buf.len() as u64, Ordering::Relaxed);
            written += (buf.len() / 4) as u64;
            pos = limit;
            last_progress = Instant::now();
            unsynced += buf.len();
            if unsynced > 48 << 20 {
                // Steady writing instead of one long stall at the end.
                file.sync_data()?;
                unsynced = 0;
            }
        };
        file.sync_all()?;

        let mut gaps: Vec<f64> = parts[1..].iter().map(|&(_, at)| at as f64 / fs).collect();
        for &g in lock(&self.gaps).iter().filter(|&&g| g >= start && g < pos) {
            if let Some(&(from, at)) = parts.iter().rev().find(|&&(from, _)| g >= from) {
                gaps.push((at + g - from) as f64 / fs);
            }
        }
        gaps.sort_unstable_by(f64::total_cmp);
        self.write_meta(&path, true, start, written, &gaps, lost, &marks)?;
        if lost > 0 {
            warn!(lost, "Disk too slow: part of the recording is missing");
        }
        Ok((name, written as f64 / fs))
    }

    #[allow(clippy::too_many_arguments)]
    fn write_meta(
        &self,
        iq: &Path,
        complete: bool,
        start: u64,
        samples: u64,
        gaps_s: &[f64],
        lost_samples: u64,
        marks: &[Mark],
    ) -> std::io::Result<()> {
        let (ppm, threshold_db) = *lock(&self.live_ppm);
        let start_s = start as f64 / f64::from(self.sample_rate_hz);
        let stop_s = start_s + (samples + lost_samples) as f64 / f64::from(self.sample_rate_hz);
        let text = serde_json::to_string_pretty(&CaptureMeta {
            format: "int16_iq_le",
            sample_rate_hz: self.sample_rate_hz,
            centre_hz: self.center_freq_hz,
            complete,
            ppm,
            threshold_db,
            start_stream_s: start_s,
            samples,
            gaps_s: gaps_s.to_vec(),
            lost_samples,
            detections: self.detections_between(start_s, stop_s),
            marks,
        })?;
        let mut file = File::create(iq.with_extension("iq.json"))?;
        file.write_all(text.as_bytes())?;
        file.sync_all()
    }
}

/// `importance` of a recording on disk; unreadable metadata counts as unknown.
fn stored_importance(meta: &Path) -> u8 {
    let Some(meta) = fs::read(meta)
        .ok()
        .and_then(|raw| serde_json::from_slice::<serde_json::Value>(&raw).ok())
    else {
        return 1;
    };
    let labels = meta["marks"].as_array().into_iter().flatten();
    importance(
        labels.filter_map(|m| m["label"].as_str()),
        meta["detections"].as_u64().unwrap_or(0) as usize,
    )
}

fn sync(w: &mut BufWriter<File>) {
    if let Err(error) = w.flush().and_then(|()| w.get_ref().sync_data()) {
        warn!(%error, "Evidence log sync failed");
    }
}

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as u64)
}

fn available_memory() -> Option<u64> {
    let text = fs::read_to_string("/proc/meminfo").ok()?;
    let line = text.lines().find(|l| l.starts_with("MemAvailable:"))?;
    let kb: u64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb * 1024)
}

#[cfg(unix)]
fn free_disk(dir: &Path) -> Option<u64> {
    use std::os::unix::ffi::OsStrExt;
    let path = std::ffi::CString::new(dir.as_os_str().as_bytes()).ok()?;
    let mut st = std::mem::MaybeUninit::<libc::statvfs>::uninit();
    // SAFETY: `path` is NUL-terminated and `st` is only read after the call succeeded.
    unsafe {
        if libc::statvfs(path.as_ptr(), st.as_mut_ptr()) != 0 {
            return None;
        }
        let st = st.assume_init();
        Some(st.f_bavail as u64 * st.f_frsize as u64)
    }
}

#[cfg(not(unix))]
fn free_disk(_dir: &Path) -> Option<u64> {
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("slot17-{name}-{}-{}", std::process::id(), now_ms()));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn config(dir: &Path) -> RecorderConfig {
        RecorderConfig {
            enabled: true,
            dir: dir.to_path_buf(),
            ring_s: 4.0,
            pre_s: 1.0,
            post_s: 0.5,
            min_free_mb: 0,
            ..RecorderConfig::default()
        }
    }

    const FS: u32 = 1_000_000;

    /// Every sample carries its own stream position.
    fn numbered(from: u64, n: usize) -> Vec<Complex32> {
        (from..from + n as u64)
            .map(|k| {
                let lo = (k & 0x7fff) as f32;
                let hi = -((k >> 15) as f32);
                Complex32::new(lo / 32768.0, hi / 32768.0)
            })
            .collect()
    }

    fn position(raw: &[u8]) -> u64 {
        let lo = i16::from_le_bytes([raw[0], raw[1]]) as i64;
        let hi = -(i16::from_le_bytes([raw[2], raw[3]]) as i64);
        ((hi << 15) | lo) as u64
    }

    fn files(dir: &Path, end: &str) -> Vec<PathBuf> {
        let mut v: Vec<_> = fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.to_string_lossy().ends_with(end))
            .collect();
        v.sort();
        v
    }

    fn wait_saved(rec: &Recorder, n: u64) {
        let t = Instant::now();
        while rec.status().saved_files < n {
            assert!(t.elapsed() < Duration::from_secs(20), "{:?}", rec.status());
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn a_mark_saves_the_exact_samples_before_and_after_it() {
        let dir = temp_dir("mark");
        let rec = Recorder::start(&config(&dir), FS, 382_500_000).unwrap();
        let chunk = 3_840;
        let mut pos = 0u64;
        let feed = |until: u64, pos: &mut u64| {
            while *pos < until {
                rec.push_iq(&numbered(*pos, chunk), false);
                *pos += chunk as u64;
            }
        };
        feed(6_000_000, &mut pos); // the ring has wrapped by now
        let marked_at = pos;
        rec.mark("police", Some("junction"));
        feed(marked_at + 200_000, &mut pos);
        rec.push_iq(&numbered(pos, chunk), true); // samples were lost before this chunk
        let gap_at = pos;
        pos += chunk as u64;
        feed(marked_at + 700_000, &mut pos);
        wait_saved(&rec, 1);
        rec.shutdown();

        let iq = files(&dir, ".iq");
        assert_eq!(iq.len(), 1);
        let raw = fs::read(&iq[0]).unwrap();
        assert_eq!(raw.len() / 4, 1_500_000);
        for (k, s) in raw.chunks_exact(4).enumerate() {
            assert_eq!(position(s), marked_at - 1_000_000 + k as u64);
        }
        let meta: serde_json::Value =
            serde_json::from_slice(&fs::read(&files(&dir, ".iq.json")[0]).unwrap()).unwrap();
        assert_eq!(meta["complete"], true);
        assert_eq!(meta["lost_samples"], 0);
        assert_eq!(meta["marks"][0]["label"], "police");
        let gap = meta["gaps_s"][0].as_f64().unwrap();
        assert!((gap - (gap_at + 1_000_000 - marked_at) as f64 / 1e6).abs() < 1e-9);

        // The file can be opened again by the detector.
        let src = crate::sdr::file::FileSdrSource::open_path(
            &iq[0],
            Default::default(),
            1,
            1,
            false,
            false,
        )
        .unwrap();
        use crate::sdr::SdrSource;
        assert_eq!(src.info().sample_rate_hz, FS);
        assert_eq!(src.info().center_freq_hz, 382_500_000);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_second_mark_extends_the_recording_and_a_stop_keeps_what_there_is() {
        let dir = temp_dir("extend");
        let rec = Recorder::start(&config(&dir), FS, 1).unwrap();
        rec.push_iq(&numbered(0, 2_000_000), false);
        rec.mark("a", None);
        rec.push_iq(&numbered(2_000_000, 300_000), false);
        rec.mark("b", None);
        rec.push_iq(&numbered(2_300_000, 400_000), false);
        rec.shutdown();
        let iq = files(&dir, ".iq");
        assert_eq!(iq.len(), 1);
        assert_eq!(fs::metadata(&iq[0]).unwrap().len() / 4, 1_700_000);
        let log = fs::read_to_string(&files(&dir, ".jsonl")[0]).unwrap();
        assert_eq!(log.matches("\"type\":\"mark\"").count(), 2);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_full_budget_refuses_to_save_and_says_so() {
        let dir = temp_dir("full");
        let cfg = RecorderConfig { max_mb: 1, ..config(&dir) };
        let rec = Recorder::start(&cfg, FS, 1).unwrap();
        rec.push_iq(&numbered(0, 2_000_000), false);
        assert!(rec.mark("a", None).starts_with("NOT saved"));
        assert!(!rec.status().saving);
        rec.shutdown();
        assert!(files(&dir, ".iq").is_empty());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn when_full_the_least_important_and_oldest_go_first() {
        let dir = temp_dir("evict");
        let plant = |key: u64, label: &str, detections: usize| {
            fs::write(dir.join(format!("iq-{key}.iq")), vec![0u8; 1 << 20]).unwrap();
            let meta = serde_json::json!({"marks": [{"label": label}], "detections": detections});
            fs::write(dir.join(format!("iq-{key}.iq.json")), meta.to_string()).unwrap();
        };
        plant(1, "missed", 0);
        plant(2, "police", 0);
        plant(3, "police", 4);
        plant(4, "noise", 2);
        plant(5, "unknown", 0);
        plant(6, "noise", 0);
        plant(7, "proef", 0);
        fs::write(dir.join("log-1.snippets.c64"), vec![0u8; 1 << 20]).unwrap();
        fs::write(dir.join("log-1.jsonl"), "events").unwrap();
        fs::write(dir.join("notes.iq"), "not ours").unwrap();
        let cfg = RecorderConfig { max_mb: 9, ..config(&dir) };
        let rec = Recorder::start(&cfg, FS, 1).unwrap();
        let left = || -> Vec<u64> {
            let mut v: Vec<u64> = rec.removable().iter().map(|r| r.age_key).collect();
            v.sort_unstable();
            v
        };
        assert_eq!(left().len(), 8);

        // Room enough: nothing is touched.
        assert!(rec.make_room(100 << 10, 3).is_none());
        assert_eq!(left().len(), 8);
        // Old snippets, "saw nothing" and tests go first, then the unknown one.
        assert!(rec.make_room(4 << 20, 1).is_none());
        assert_eq!(left(), vec![1, 2, 3, 4]);
        assert!(!dir.join("iq-7.iq.json").exists());
        // An unknown recording never pushes out a vehicle.
        assert!(rec.make_room(6 << 20, 1).is_some());
        assert_eq!(left(), vec![1, 2, 3, 4]);
        // Nothing is deleted when that would not be enough.
        assert!(rec.make_room(20 << 20, 3).is_some());
        assert_eq!(left(), vec![1, 2, 3, 4]);
        // A missed vehicle does, starting with the vehicles that were reported.
        assert!(rec.make_room(6 << 20, 3).is_none());
        assert_eq!(left(), vec![1, 2]);
        assert!(rec.make_room(7 << 20, 3).is_none());
        assert_eq!(left(), vec![2]);
        rec.shutdown();
        assert!(dir.join("log-1.jsonl").exists() && dir.join("notes.iq").exists());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn snippets_are_stored_with_an_index() {
        let dir = temp_dir("snip");
        let rec = Recorder::start(&config(&dir), FS, 1).unwrap();
        for n in [100usize, 50] {
            rec.push_snippet(Snippet {
                window_id: 1,
                channel: 143,
                tuning_hz: 383.5875e6,
                stream_time_s: 1.0,
                peak_snr_db: 9.0,
                accepted: false,
                training: None,
                correlation: Some(0.8),
                modulation_coherence: None,
                residual_offset_hz: None,
                samples: numbered(0, n),
            });
        }
        rec.shutdown();
        let index = fs::read_to_string(&files(&dir, ".snippets.jsonl")[0]).unwrap();
        let second: serde_json::Value = serde_json::from_str(index.lines().nth(1).unwrap()).unwrap();
        assert_eq!(second["offset"], 800);
        assert_eq!(fs::metadata(&files(&dir, ".snippets.c64")[0]).unwrap().len(), 1_200);
        fs::remove_dir_all(dir).unwrap();
    }
}
