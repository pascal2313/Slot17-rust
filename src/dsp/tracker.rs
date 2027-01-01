use crate::dsp::channelizer::{EnergyCandidate, MAX_CANDIDATE_INTERVALS};
use crate::dsp::tetra::{TrainingKind, FRAME_S, TOTAL_TETRA_CHANNELS};

const COINCIDENT_WINDOW_S: f32 = 0.002; // 2.0 ms broadband impulse coincidence window
const ADJACENT_GUARD_CH: u16 = 2;
const HISTORY_RETENTION_S: f64 = 60.0;
const MAX_RING_TIMESTAMPS: usize = 64;

#[derive(Clone, Copy)]
struct ChannelHistoryRing {
    times_s: [f64; MAX_RING_TIMESTAMPS],
    is_nub: [bool; MAX_RING_TIMESTAMPS],
    head: usize,
    len: usize,
    last_confirmed_s: Option<f64>,
}

impl Default for ChannelHistoryRing {
    fn default() -> Self {
        Self {
            times_s: [0.0; MAX_RING_TIMESTAMPS],
            is_nub: [false; MAX_RING_TIMESTAMPS],
            head: 0,
            len: 0,
            last_confirmed_s: None,
        }
    }
}

impl ChannelHistoryRing {
    fn record_match(&mut self, t_mono_s: f64, kind: TrainingKind) {
        self.prune(t_mono_s);
        let write_idx = (self.head + self.len) % MAX_RING_TIMESTAMPS;
        if self.len == MAX_RING_TIMESTAMPS {
            self.head = (self.head + 1) % MAX_RING_TIMESTAMPS;
        } else {
            self.len += 1;
        }
        self.times_s[write_idx] = t_mono_s;
        self.is_nub[write_idx] = matches!(kind, TrainingKind::Nub1 | TrainingKind::Nub2);
        self.last_confirmed_s = Some(t_mono_s);
    }

    fn prune(&mut self, now_s: f64) {
        while self.len > 0 {
            let oldest = self.times_s[self.head];
            if now_s - oldest > HISTORY_RETENTION_S {
                self.head = (self.head + 1) % MAX_RING_TIMESTAMPS;
                self.len -= 1;
            } else {
                break;
            }
        }
    }

    fn hits_in_last_60s(&mut self, now_s: f64) -> usize {
        self.prune(now_s);
        self.len
    }

    /// True if `>= 3` confirmed Normal Uplink Bursts fall `1..=3` TDMA frames (`56.667 ms`) apart
    /// (`+/- 0.08` frames tolerance), matching `call_like` in `Slot17-main`.
    fn is_call_like(&self) -> bool {
        if self.len < 3 {
            return false;
        }
        let frame_s = FRAME_S as f64;
        let mut aligned_pairs = 0usize;
        let mut prev_nub_t: Option<f64> = None;

        for k in 0..self.len {
            let idx = (self.head + k) % MAX_RING_TIMESTAMPS;
            if !self.is_nub[idx] {
                continue;
            }
            let t = self.times_s[idx];
            if let Some(prev) = prev_nub_t {
                let frames = (t - prev) / frame_s;
                let nearest = frames.round();
                if (1.0..=3.0).contains(&nearest) && (frames - nearest).abs() <= 0.08 {
                    aligned_pairs += 1;
                    if aligned_pairs >= 2 {
                        return true;
                    }
                }
            }
            prev_nub_t = Some(t);
        }
        false
    }
}

/// Zero-alloc cross-window tracker for TDMA call periodicity, recent-channel prioritization,
/// and broadband ignition-impulse coincidence tagging (`p0/impulse.py`).
pub struct ChannelTracker {
    channels: Box<[ChannelHistoryRing; TOTAL_TETRA_CHANNELS]>,
    events_scratch: Vec<(f32, u16, usize, u8)>, // (start_s, tetra_ch, cand_idx, interval_idx)
    cluster_ch_scratch: Vec<u16>,
    cand_coincident_hits: Vec<usize>,
    /// Per candidate: which of its bursts took part in a broadband moment (bit = interval index).
    cand_shared_masks: Vec<u16>,
}

impl Default for ChannelTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl ChannelTracker {
    pub fn new() -> Self {
        Self {
            channels: Box::new([ChannelHistoryRing::default(); TOTAL_TETRA_CHANNELS]),
            events_scratch: Vec::with_capacity(TOTAL_TETRA_CHANNELS * MAX_CANDIDATE_INTERVALS),
            cluster_ch_scratch: Vec::with_capacity(TOTAL_TETRA_CHANNELS * MAX_CANDIDATE_INTERVALS),
            cand_coincident_hits: Vec::with_capacity(TOTAL_TETRA_CHANNELS),
            cand_shared_masks: Vec::with_capacity(TOTAL_TETRA_CHANNELS),
        }
    }

    #[inline]
    pub fn recently_confirmed(&self, tetra_channel: u16, now_mono_s: f64) -> bool {
        let Some(ring) = self.channels.get(tetra_channel as usize) else {
            return false;
        };
        ring.last_confirmed_s
            .map_or(false, |last| now_mono_s - last <= HISTORY_RETENTION_S)
    }

    /// Record a confirmed burst and return `(hits_60s, call_like)`.
    pub fn record_confirmed(
        &mut self,
        tetra_channel: u16,
        t_mono_s: f64,
        kind: TrainingKind,
    ) -> (usize, bool) {
        let idx = (tetra_channel as usize).min(TOTAL_TETRA_CHANNELS - 1);
        let ring = &mut self.channels[idx];
        ring.record_match(t_mono_s, kind);
        let hits = ring.hits_in_last_60s(t_mono_s);
        let call_like = ring.is_call_like();
        (hits, call_like)
    }

    /// Bursts of candidate `cand_idx` that took part in a broadband moment, as found by the latest
    /// `flag_coincident_impulses` call (bit = interval index).
    #[inline]
    pub fn shared_burst_mask(&self, cand_idx: usize) -> u16 {
        self.cand_shared_masks.get(cand_idx).copied().unwrap_or(0)
    }

    /// Flag candidates whose bursts predominantly coincide within `2.0 ms` across `>= 4`
    /// non-adjacent channel groups or `> 5` contiguous channels (automobile ignition spikes).
    ///
    /// Matches `p0/impulse.py`: deprioritizes broadband noise spikes without blindly rejecting them.
    pub fn flag_coincident_impulses(
        &mut self,
        candidates: &[EnergyCandidate],
        out_coincident_flags: &mut Vec<bool>,
    ) {
        out_coincident_flags.clear();
        out_coincident_flags.resize(candidates.len(), false);
        self.cand_shared_masks.clear();
        self.cand_shared_masks.resize(candidates.len(), 0);
        if candidates.len() < 4 {
            return;
        }

        self.events_scratch.clear();
        for (c_idx, cand) in candidates.iter().enumerate() {
            for (i_idx, &(start_s, _)) in cand.intervals().iter().enumerate() {
                self.events_scratch
                    .push((start_s, cand.tetra_channel, c_idx, i_idx as u8));
            }
        }
        if self.events_scratch.len() < 4 {
            return;
        }

        self.events_scratch
            .sort_unstable_by(|a, b| a.0.total_cmp(&b.0));

        self.cand_coincident_hits.clear();
        self.cand_coincident_hits.resize(candidates.len(), 0);

        let n = self.events_scratch.len();
        let mut i = 0usize;
        while i < n {
            let t0 = self.events_scratch[i].0;
            let mut j = i + 1;
            while j < n && (self.events_scratch[j].0 - t0) <= COINCIDENT_WINDOW_S {
                j += 1;
            }

            if j - i >= 4 {
                self.cluster_ch_scratch.clear();
                for k in i..j {
                    self.cluster_ch_scratch.push(self.events_scratch[k].1);
                }
                self.cluster_ch_scratch.sort_unstable();
                self.cluster_ch_scratch.dedup();

                if self.cluster_ch_scratch.len() >= 4 && is_broadband_cluster(&self.cluster_ch_scratch)
                {
                    // Mark participating bursts (deduplicated per candidate within this cluster)
                    for k in i..j {
                        let (_, _, c_idx, i_idx) = self.events_scratch[k];
                        self.cand_coincident_hits[c_idx] += 1;
                        self.cand_shared_masks[c_idx] |= 1u16 << i_idx;
                    }
                    i = j;
                    continue;
                }
            }
            i += 1;
        }

        for (c_idx, cand) in candidates.iter().enumerate() {
            let total = cand.num_intervals.max(1);
            let coinc = self.cand_coincident_hits[c_idx].min(total);
            if coinc * 2 >= total {
                out_coincident_flags[c_idx] = true;
            }
        }
    }
}

/// True if sorted unique channel list forms `>= 4` separated groups (`gap > ADJACENT_GUARD_CH`)
/// or a single contiguous swath `> 5` channels wide (`p0/impulse.py`).
#[inline]
fn is_broadband_cluster(sorted_channels: &[u16]) -> bool {
    if sorted_channels.len() < 4 {
        return false;
    }
    let mut non_adj_groups = 1usize;
    let mut current_run = 1usize;
    let mut max_run = 1usize;

    for pair in sorted_channels.windows(2) {
        let diff = pair[1].saturating_sub(pair[0]);
        if diff > ADJACENT_GUARD_CH {
            non_adj_groups += 1;
            current_run = 1;
        } else if diff == 1 {
            current_run += 1;
            if current_run > max_run {
                max_run = current_run;
            }
        }
    }
    non_adj_groups >= 4 || max_run > 5
}
