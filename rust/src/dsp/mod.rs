pub mod channelizer;
pub mod correlator;
pub mod ddc;
pub mod pulse;
pub mod simd;
pub mod standby;
pub mod tetra;
pub mod tracker;

use std::time::Instant;

use num_complex::Complex32;
use serde::{Deserialize, Serialize};

use crate::config::DspConfig;
use crate::dsp::channelizer::{
    Channelizer, EnergyCandidate, PulseCandidate, MAX_CANDIDATE_INTERVALS,
};
use crate::dsp::correlator::{BurstCorrelator, BurstEvidence};
use crate::dsp::ddc::DdcExtractor;
use crate::dsp::pulse::inspect_idle_pulse_near;
use crate::dsp::standby::{DuePulse, StandbyInfo, StandbyTracker};
use crate::dsp::tetra::{MatchRule, TrainingKind, CHANNEL_FS, TOTAL_TETRA_CHANNELS};
use crate::dsp::tracker::ChannelTracker;
use crate::recorder::Snippet;
use tracing::warn;

/// Confirmed public ETSI TETRA training-sequence match event.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetectionEvent {
    pub window_id: u64,
    pub event_id: u64,
    pub tetra_channel: u16,
    pub frequency_hz: f64,
    pub freq_mhz: f64,
    pub band_edge: bool,
    pub air_channel: bool,
    pub is_pulse: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standby: Option<StandbyInfo>,
    pub training: Option<TrainingKind>,
    pub rule: Option<MatchRule>,
    /// Peak burst SNR in dB above the channel's 25th-percentile noise floor (Slot17 `strength_db`).
    pub snr_db: f32,
    /// Approximate burst peak RSSI relative to full-scale (`0 dBFS`).
    pub rssi_dbfs: f32,
    pub correlation: f32,
    pub modulation_coherence: f32,
    pub residual_offset_hz: f32,
    pub carrier_offset_hz: Option<f32>,
    pub carrier_noise_hz: Option<f32>,
    pub duration_ms: f32,
    /// Monotonic stream timestamp in seconds since session start.
    pub stream_time_s: f64,
    pub hits_60s: usize,
    pub call_like: bool,
    pub coincident_impulse: bool,
}

/// Telemetry summary produced after each `250 ms` analysis window.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WindowReport {
    pub window_id: u64,
    pub stream_time_s: f64,
    pub monitored_channels: usize,
    pub candidates_found: usize,
    pub candidates_checked: usize,
    /// Channels without a match of which not every burst could be looked at.
    #[serde(default)]
    pub candidates_partial: usize,
    pub confirmed_matches: usize,
    pub noise_floor_dbfs: f32,
    /// Fraction of raw ADC samples in this window hitting min/max converter rails (`0.0..=1.0`).
    pub clipped_fraction: f32,
    /// True when `clipped_fraction >= 0.001` (`>= 0.1%`), indicating RF gain is too high.
    pub adc_saturated: bool,
    pub processing_time_us: u64,
}

/// Everything the per-window checks share.
struct WindowCtx {
    slice_len: usize,
    n_frames: usize,
    window_id: u64,
    win_start_s: f64,
    /// `None`: no time limit (offline files).
    deadline: Option<Instant>,
}

impl WindowCtx {
    #[inline]
    fn out_of_time(&self) -> bool {
        self.deadline.map_or(false, |deadline| Instant::now() >= deadline)
    }
}

/// Order in which the burst regions of one candidate channel are inspected.
#[derive(Clone, Copy)]
struct CheckPlan {
    cand_idx: usize,
    /// Interval indices: bursts at a moment of their own first, then strongest first.
    order: [u8; MAX_CANDIDATE_INTERVALS],
    regions: usize,
    clean: usize,
    tested: usize,
    confirmed: bool,
    deprioritized: bool,
}

/// Complete, pre-allocated `f32` TETRA detection pipeline.
///
/// Streaming samples are accumulated into overlapping windows (`250 ms` hop + `64 ms` overlap)
/// so bursts straddling a boundary are never split or double-counted (`own = [1.5ms, 251.5ms)`).
pub struct DspPipeline {
    cfg: DspConfig,
    sample_rate_hz: u32,
    center_freq_hz: u64,
    remove_dc: bool,

    hop_samples: usize,
    overlap_samples: usize,
    window_samples: usize,

    // Pre-allocated sliding window buffer & scratch storage
    window_buf: Vec<Complex32>,
    fill_pos: usize,
    total_samples_pushed: u64,
    window_id: u64,
    /// The next window does not continue an earlier one (start, or after a sample gap).
    fresh_start: bool,
    next_event_id: u64,

    channelizer: Channelizer,
    ddc: DdcExtractor,
    correlator: BurstCorrelator,
    tracker: ChannelTracker,

    candidates_buf: Vec<EnergyCandidate>,
    coincident_flags: Vec<bool>,
    priority_order: Vec<usize>,
    check_plans: Vec<CheckPlan>,
    pulse_candidates_buf: Vec<PulseCandidate>,
    due_pulse_buf: Vec<DuePulse>,
    standby_tracker: StandbyTracker,
    candidate_75k_buf: Vec<Complex32>,
    detections_buf: Vec<DetectionEvent>,
    /// Rejected bursts already sent to the recorder in this window.
    rejected_stored: usize,
}

impl DspPipeline {
    /// Create and pre-allocate the entire wideband DSP pipeline.
    pub fn new(
        sample_rate_hz: u32,
        center_freq_hz: u64,
        ppm: f32,
        remove_dc: bool,
        cfg: DspConfig,
    ) -> Result<Self, String> {
        let hop_samples = ((cfg.window_hop_s as f64) * (sample_rate_hz as f64)).round() as usize;
        let overlap_samples =
            ((cfg.window_overlap_s as f64) * (sample_rate_hz as f64)).round() as usize;
        let window_samples = hop_samples + overlap_samples;

        // Maximum candidate slice length: 62 ms burst + +/- 6 ms pad = 74 ms
        let max_cand_wideband = ((0.080 * (sample_rate_hz as f64)).ceil() as usize).max(4096);
        let max_cand_75k = ((0.080 * (CHANNEL_FS as f64)).ceil() as usize).max(1024);

        let mut channelizer =
            Channelizer::new(sample_rate_hz, center_freq_hz, ppm, window_samples + 4096)?;
        channelizer.set_quiet_clock_line(cfg.quiet_clock_line);
        let ddc = DdcExtractor::new(sample_rate_hz, max_cand_wideband);
        let correlator = BurstCorrelator::with_capacity(max_cand_75k);
        let tracker = ChannelTracker::new();

        Ok(Self {
            cfg,
            sample_rate_hz,
            center_freq_hz,
            remove_dc,
            hop_samples,
            overlap_samples,
            window_samples,
            window_buf: vec![Complex32::new(0.0, 0.0); window_samples],
            fill_pos: 0,
            total_samples_pushed: 0,
            window_id: 0,
            fresh_start: true,
            next_event_id: 1,
            channelizer,
            ddc,
            correlator,
            tracker,
            candidates_buf: Vec::with_capacity(TOTAL_TETRA_CHANNELS),
            coincident_flags: Vec::with_capacity(TOTAL_TETRA_CHANNELS),
            priority_order: Vec::with_capacity(TOTAL_TETRA_CHANNELS),
            check_plans: Vec::with_capacity(TOTAL_TETRA_CHANNELS),
            pulse_candidates_buf: Vec::with_capacity(48),
            due_pulse_buf: Vec::with_capacity(256),
            standby_tracker: StandbyTracker::default(),
            candidate_75k_buf: Vec::with_capacity(max_cand_75k),
            detections_buf: Vec::with_capacity(64),
            rejected_stored: 0,
        })
    }

    #[inline]
    pub const fn hop_samples(&self) -> usize {
        self.hop_samples
    }

    #[inline]
    pub fn monitored_channels(&self) -> usize {
        self.channelizer.slots().len()
    }

    #[inline]
    pub fn correlator_mut(&mut self) -> &mut BurstCorrelator {
        &mut self.correlator
    }

    /// Reset sliding window continuity after a hardware USB sample drop.
    pub fn notify_discontinuity(&mut self) {
        self.fill_pos = 0;
        self.fresh_start = true;
    }

    /// Push arbitrary-sized IQ chunks from the lock-free SPSC ringbuffer.
    /// Triggers `on_window` every `hop_samples` (`250 ms`) with zero allocations in the hot path.
    pub fn push_samples<F>(&mut self, mut samples: &[Complex32], mut on_window: F)
    where
        F: FnMut(&WindowReport, &[DetectionEvent]),
    {

        while !samples.is_empty() {
            let need = self.window_samples - self.fill_pos;
            let take = samples.len().min(need);
            self.window_buf[self.fill_pos..self.fill_pos + take]
                .copy_from_slice(&samples[..take]);
            self.fill_pos += take;
            self.total_samples_pushed += take as u64;
            samples = &samples[take..];

            if self.fill_pos == self.window_samples {
                let win_start_sample = self
                    .total_samples_pushed
                    .saturating_sub(self.window_samples as u64);
                let is_first = std::mem::replace(&mut self.fresh_start, false);
                let mut dets = std::mem::take(&mut self.detections_buf);
                let report =
                    self.analyse_slice(self.window_samples, win_start_sample, is_first, &mut dets);
                on_window(&report, &dets);
                self.detections_buf = dets;

                // Slide last `overlap_samples` (`64 ms`) to the front of `window_buf`
                if self.overlap_samples > 0 {
                    self.window_buf.copy_within(
                        self.window_samples - self.overlap_samples..self.window_samples,
                        0,
                    );
                }
                self.fill_pos = self.overlap_samples;
            }
        }
    }

    /// Flush any remaining partial offline file buffer at EOF if it holds at least `40 ms`.
    pub fn flush_eof<F>(&mut self, mut on_window: F)
    where
        F: FnMut(&WindowReport, &[DetectionEvent]),
    {
        let min_eof_samples = (0.040 * (self.sample_rate_hz as f64)) as usize;
        let fresh_samples = if self.fresh_start {
            self.fill_pos
        } else {
            self.fill_pos.saturating_sub(self.overlap_samples)
        };
        if fresh_samples == 0 || self.fill_pos < min_eof_samples {
            return;
        }

        let active_len = self.fill_pos;
        let win_start_sample = self
            .total_samples_pushed
            .saturating_sub(active_len as u64);
        let mut dets = std::mem::take(&mut self.detections_buf);
        let report = self.analyse_slice(active_len, win_start_sample, self.fresh_start, &mut dets);
        on_window(&report, &dets);
        self.detections_buf = dets;
        self.fill_pos = 0;
        self.fresh_start = true;
    }

    /// Analyse whatever was received before a sample gap instead of throwing it away.
    /// Call this *before* `notify_discontinuity`; it does nothing for less than `40 ms` of signal.
    pub fn flush_before_gap<F>(&mut self, on_window: F)
    where
        F: FnMut(&WindowReport, &[DetectionEvent]),
    {
        self.flush_eof(on_window);
    }

    fn analyse_slice(
        &mut self,
        slice_len: usize,
        win_start_sample: u64,
        is_first_window: bool,
        detections_out: &mut Vec<DetectionEvent>,
    ) -> WindowReport {
        let t_start = Instant::now();
        detections_out.clear();

        self.window_id += 1;
        let current_win_id = self.window_id;
        let fs_f64 = self.sample_rate_hz as f64;
        let fs_f32 = self.sample_rate_hz as f32;
        let win_start_s = (win_start_sample as f64) / fs_f64;

        // `own` deduplication window: every moment belongs to exactly one window
        // (`[0.0, 0.2515)` on a fresh start, `[0.0015, 0.2515)` thereafter at default settings).
        // A cut-short last window owns everything up to its end.
        let overlap_s = self.cfg.window_overlap_s;
        let hop_s = self.cfg.window_hop_s;
        let own_range = if overlap_s > 0.010 {
            let guard_lo = (overlap_s - 0.0625).max(0.0015);
            let lo = if is_first_window { 0.0 } else { guard_lo };
            let hi = if slice_len == self.window_samples {
                (guard_lo + hop_s).min(overlap_s + hop_s)
            } else {
                slice_len as f32 / fs_f32
            };
            Some((lo, hi))
        } else {
            None
        };

        if let Some(ppm_bits) = &self.cfg.live_ppm_bits {
            let ppm = f32::from_bits(ppm_bits.load(std::sync::atomic::Ordering::Relaxed));
            if ppm.to_bits() != self.channelizer.ppm().to_bits() {
                let delta_ppm = ppm - self.channelizer.ppm();
                if let Err(error) = self.channelizer.set_ppm(ppm) {
                    warn!(ppm, %error, "Ignoring invalid live PPM update");
                } else {
                    self.standby_tracker.adjust_ppm(delta_ppm);
                }
            }
        }

        // Stage 1: Block-FFT channelization & P25 energy gate
        let threshold_db = self.cfg.effective_threshold_db();
        let (n_frames, floor_dbfs) = self.channelizer.scan_window(
            &self.window_buf[..slice_len],
            threshold_db,
            own_range,
            self.remove_dc,
            &mut self.candidates_buf,
        );

        let ctx = WindowCtx {
            slice_len,
            n_frames,
            window_id: current_win_id,
            win_start_s,
            // Never spend so long on one window that the next one cannot keep up.
            deadline: self
                .cfg
                .confirm_budget()
                .map(|budget| t_start + budget),
        };

        // Real bursts first, then idle-radio pulses with the time that is left.
        self.rejected_stored = 0;
        let candidates_found = self.candidates_buf.len();
        let (candidates_checked, candidates_partial) = if candidates_found > 0 {
            self.check_bursts(&ctx, detections_out)
        } else {
            (0, 0)
        };
        if self.cfg.detect_pulses {
            self.check_pulses(&ctx, own_range, detections_out);
        }

        WindowReport {
            window_id: current_win_id,
            stream_time_s: win_start_s,
            monitored_channels: self.channelizer.slots().len(),
            candidates_found,
            candidates_checked,
            candidates_partial,
            confirmed_matches: detections_out.len(),
            noise_floor_dbfs: floor_dbfs,
            clipped_fraction: 0.0,
            adc_saturated: false,
            processing_time_us: t_start.elapsed().as_micros() as u64,
        }
    }

    /// Verify burst candidates in rounds, one region of every channel per round, so one busy
    /// channel can never use up the time of another (`pipeline.py:evaluate_candidates`).
    ///
    /// Within a channel the strongest burst goes first. Channels that light up together with many
    /// others (ignition noise) come last: a lower priority, never a rejection.
    /// Returns `(channels looked at, channels only partly looked at without a match)`.
    fn check_bursts(
        &mut self,
        ctx: &WindowCtx,
        detections_out: &mut Vec<DetectionEvent>,
    ) -> (usize, usize) {
        // Tag broadband impulse coincidence (`p0/impulse.py`) & prioritize candidates
        self.tracker
            .flag_coincident_impulses(&self.candidates_buf, &mut self.coincident_flags);

        let win_start_s = ctx.win_start_s;
        self.priority_order.clear();
        self.priority_order.extend(0..self.candidates_buf.len());
        self.priority_order.sort_unstable_by(|&a, &b| {
            let rec_a = self
                .tracker
                .recently_confirmed(self.candidates_buf[a].tetra_channel, win_start_s);
            let rec_b = self
                .tracker
                .recently_confirmed(self.candidates_buf[b].tetra_channel, win_start_s);
            rec_b
                .cmp(&rec_a)
                .then_with(|| self.coincident_flags[a].cmp(&self.coincident_flags[b]))
                .then_with(|| {
                    self.candidates_buf[b]
                        .peak_snr_db
                        .total_cmp(&self.candidates_buf[a].peak_snr_db)
                })
        });

        let check_limit = self
            .candidates_buf
            .len()
            .min(self.cfg.max_candidates_per_window.max(1));
        let max_regions = self.cfg.max_bursts_per_candidate.max(1);
        self.check_plans.clear();
        for &cand_idx in &self.priority_order[..check_limit] {
            let cand = &self.candidates_buf[cand_idx];
            let coincident = self.coincident_flags[cand_idx];
            let shared_mask = if coincident {
                self.tracker.shared_burst_mask(cand_idx)
            } else {
                0
            };
            let is_shared = |i: u8| (shared_mask >> i) & 1 == 1;

            let mut peaks = [0.0f32; MAX_CANDIDATE_INTERVALS];
            let mut order = [0u8; MAX_CANDIDATE_INTERVALS];
            for (i, &(start_s, stop_s)) in cand.intervals().iter().enumerate() {
                order[i] = i as u8;
                peaks[i] = self
                    .channelizer
                    .measure_interval_strength(
                        cand.slot_index,
                        ctx.n_frames,
                        cand.floor_power,
                        start_s,
                        stop_s,
                    )
                    .0;
            }
            order[..cand.num_intervals].sort_unstable_by(|&a, &b| {
                is_shared(a)
                    .cmp(&is_shared(b))
                    .then_with(|| peaks[b as usize].total_cmp(&peaks[a as usize]))
            });

            let regions = cand.num_intervals.min(max_regions);
            let clean = order[..regions].iter().filter(|&&i| !is_shared(i)).count();
            self.check_plans.push(CheckPlan {
                cand_idx,
                order,
                regions,
                clean,
                tested: 0,
                confirmed: false,
                deprioritized: coincident
                    && !self
                        .tracker
                        .recently_confirmed(cand.tetra_channel, win_start_s),
            });
        }

        // Tier 0: ordinary channels. Tier 1: bursts at a moment of their own on channels that also
        // took part in a broadband moment. Tier 2: the broadband moment itself.
        let mut checked_any = false;
        'tiers: for tier in 0..3usize {
            for step in 0..MAX_CANDIDATE_INTERVALS {
                for plan_idx in 0..self.check_plans.len() {
                    let plan = self.check_plans[plan_idx];
                    if plan.confirmed || plan.deprioritized != (tier > 0) {
                        continue;
                    }
                    let position = step + if tier == 2 { plan.clean } else { 0 };
                    let limit = if tier == 1 { plan.clean } else { plan.regions };
                    if position >= limit {
                        continue;
                    }
                    if checked_any && ctx.out_of_time() {
                        break 'tiers;
                    }
                    checked_any = true;

                    let cand = self.candidates_buf[plan.cand_idx];
                    let interval = cand.intervals_s[plan.order[position] as usize];
                    let event = self.check_region(ctx, &cand, interval);
                    self.check_plans[plan_idx].tested += 1;
                    if let Some(mut event) = event {
                        self.check_plans[plan_idx].confirmed = true;
                        event.coincident_impulse = self.coincident_flags[plan.cand_idx];
                        detections_out.push(event);
                    }
                }
            }
        }

        let checked = self.check_plans.iter().filter(|p| p.tested > 0).count();
        let partial = self
            .check_plans
            .iter()
            .filter(|p| {
                let available = self.candidates_buf[p.cand_idx].num_intervals;
                p.tested > 0 && !p.confirmed && p.tested < available
            })
            .count();
        (checked, partial)
    }

    /// Inspect one burst region of one channel; returns the event when it holds a training pattern.
    fn check_region(
        &mut self,
        ctx: &WindowCtx,
        cand: &EnergyCandidate,
        (burst_start_s, burst_stop_s): (f32, f32),
    ) -> Option<DetectionEvent> {
        const PAD_S: f32 = 0.006; // +/- 6 ms pad around candidate region (`confirmation.py:14`)
        let fs_f32 = self.sample_rate_hz as f32;
        let lo_sample =
            (((burst_start_s - PAD_S).max(0.0) * fs_f32) as usize).min(ctx.slice_len);
        let hi_sample = (((burst_stop_s + PAD_S) * fs_f32).ceil() as usize).min(ctx.slice_len);
        if hi_sample <= lo_sample + 64 {
            return None;
        }
        let region_start_s = lo_sample as f32 / fs_f32;

        // Stage 2: 2-stage DDC -> 75 kHz narrowband slice
        self.ddc.extract_75k(
            &self.window_buf[lo_sample..hi_sample],
            self.center_freq_hz as f64,
            cand.tuning_hz,
            &mut self.candidate_75k_buf,
        );

        // Stage 3: Envelope segmentation + 144 kHz RRC + pi/4-DQPSK correlator
        let to_75k = |t_s: f32| ((t_s - region_start_s).max(0.0) * CHANNEL_FS) as usize;
        let hint = (to_75k(burst_start_s), to_75k(burst_stop_s));
        let phy = self.correlator.analyse_region_75k(
            &self.candidate_75k_buf,
            self.cfg.max_bursts_per_candidate,
            Some(hint),
        );
        self.store_snippet(ctx, cand, region_start_s, phy.best_match.as_ref());
        let ev = phy.best_match.filter(|e| e.accepted)?;
        let (training, rule) = (ev.training?, ev.rule?);

        let matched_start_s = region_start_s + (ev.start_sample as f32 / CHANNEL_FS);
        let matched_stop_s = region_start_s + (ev.stop_sample as f32 / CHANNEL_FS);
        let (snr_db, rssi_dbfs) = self.channelizer.measure_interval_strength(
            cand.slot_index,
            ctx.n_frames,
            cand.floor_power,
            matched_start_s,
            matched_stop_s,
        );
        let stream_time_s = ctx.win_start_s + matched_start_s as f64;
        let (hits_60s, call_like) =
            self.tracker
                .record_confirmed(cand.tetra_channel, stream_time_s, training);
        let event_id = self.next_event_id;
        self.next_event_id += 1;

        Some(DetectionEvent {
            window_id: ctx.window_id,
            event_id,
            tetra_channel: cand.tetra_channel,
            frequency_hz: cand.frequency_hz,
            freq_mhz: cand.frequency_hz * 1e-6,
            band_edge: cand.band_edge,
            air_channel: cand.air_channel,
            is_pulse: false,
            standby: None,
            training: Some(training),
            rule: Some(rule),
            snr_db,
            rssi_dbfs,
            correlation: ev.correlation,
            modulation_coherence: ev.modulation_coherence,
            residual_offset_hz: ev.residual_offset_hz,
            carrier_offset_hz: ev.carrier_hz,
            carrier_noise_hz: ev.carrier_noise_hz,
            duration_ms: ev.duration_ms,
            stream_time_s,
            hits_60s,
            call_like,
            coincident_impulse: false,
        })
    }

    /// Hand the signal of an inspected burst to the evidence recorder, when there is one.
    fn store_snippet(
        &mut self,
        ctx: &WindowCtx,
        cand: &EnergyCandidate,
        region_start_s: f32,
        best: Option<&BurstEvidence>,
    ) {
        let Some(recorder) = &self.cfg.recorder else {
            return;
        };
        let accepted = best.map_or(false, |e| e.accepted);
        if !accepted {
            if self.rejected_stored >= recorder.rejected_per_window() {
                return;
            }
            self.rejected_stored += 1;
        }
        recorder.push_snippet(Snippet {
            window_id: ctx.window_id,
            channel: cand.tetra_channel,
            tuning_hz: cand.tuning_hz,
            stream_time_s: ctx.win_start_s + f64::from(region_start_s),
            peak_snr_db: cand.peak_snr_db,
            accepted,
            training: best.and_then(|e| e.training).map(|t| t.as_str()),
            correlation: best.map(|e| e.correlation),
            modulation_coherence: best.map(|e| e.modulation_coherence),
            residual_offset_hz: best.map(|e| e.residual_offset_hz),
            samples: self.candidate_75k_buf.clone(),
        });
    }

    /// Look for ~2 ms idle-radio pulses, strongest first.
    fn check_pulses(
        &mut self,
        ctx: &WindowCtx,
        own_range: Option<(f32, f32)>,
        detections_out: &mut Vec<DetectionEvent>,
    ) {
        /// Always checked, as in the original; more only while there is time left.
        const MIN_PULSE_CHECKS: usize = 6;
        const MAX_PULSE_CHECKS: usize = 24;

        let slice_len = ctx.slice_len;
        let win_start_s = ctx.win_start_s;
        let fs_f32 = self.sample_rate_hz as f32;
        let pulse_own_range = own_range
            .map(|(lo, hi)| ((if lo > 0.0 { lo + 0.004 } else { lo }), hi + 0.004));
        let (due_start_s, due_stop_s) =
            pulse_own_range.unwrap_or((0.0, slice_len as f32 / fs_f32));
        self.standby_tracker.due(
            win_start_s + due_start_s as f64,
            win_start_s + due_stop_s as f64,
            &mut self.due_pulse_buf,
        );
        self.channelizer.find_pulse_candidates(
            ctx.n_frames,
            own_range,
            win_start_s,
            &self.due_pulse_buf,
            &mut self.pulse_candidates_buf,
        );

        let mut checked_pulses = 0;
        for pulse_idx in 0..self.pulse_candidates_buf.len() {
            if checked_pulses >= MAX_PULSE_CHECKS
                || (checked_pulses >= MIN_PULSE_CHECKS && ctx.out_of_time())
            {
                break;
            }
            let pulse = self.pulse_candidates_buf[pulse_idx];
            let pulse_middle = (pulse.start_s + pulse.stop_s) * 0.5;
            let duplicate_candidate = self.pulse_candidates_buf[..pulse_idx].iter().any(|prior| {
                prior.tetra_channel == pulse.tetra_channel
                    && ((prior.start_s + prior.stop_s) * 0.5 - pulse_middle).abs() < 0.003
            });
            if duplicate_candidate {
                continue;
            }
            checked_pulses += 1;
            let pad_s = 0.005f32;
            let lo_sample = (((pulse.start_s - pad_s).max(0.0) * fs_f32) as usize).min(slice_len);
            let hi_sample = (((pulse.stop_s + pad_s) * fs_f32).ceil() as usize).min(slice_len);
            if hi_sample <= lo_sample + 64 {
                continue;
            }
            self.ddc.extract_75k(
                &self.window_buf[lo_sample..hi_sample],
                self.center_freq_hz as f64,
                pulse.tuning_hz,
                &mut self.candidate_75k_buf,
            );
            let due = pulse.followed_train_id.and_then(|train_id| {
                self.due_pulse_buf
                    .iter()
                    .find(|due| due.train_id == train_id && due.channel == pulse.tetra_channel)
            });
            let expected_tone_hz = due.and_then(|due| due.tone_hz).unwrap_or(-2_250.0);
            let tone_search_hz = if due.and_then(|due| due.tone_hz).is_some() {
                250.0
            } else {
                3_500.0
            };
            let Some(measurement) = inspect_idle_pulse_near(
                &self.candidate_75k_buf,
                expected_tone_hz,
                tone_search_hz,
            ) else {
                continue;
            };
            let matched_start_s =
                (lo_sample as f32 / fs_f32) + (measurement.start_sample as f32 / CHANNEL_FS);
            let matched_stop_s =
                (lo_sample as f32 / fs_f32) + (measurement.stop_sample as f32 / CHANNEL_FS);
            let middle_s = (matched_start_s + matched_stop_s) * 0.5;
            if pulse_own_range.map_or(false, |(lo, hi)| middle_s < lo || middle_s >= hi) {
                continue;
            }
            if detections_out.iter().any(|event| {
                event.is_pulse
                    && event.tetra_channel == pulse.tetra_channel
                    && (event.stream_time_s - (win_start_s + middle_s as f64)).abs() < 0.003
            }) {
                continue;
            }
            let followed = due.map_or(false, |due| {
                due.tone_hz
                    .map_or(true, |tone| (measurement.offset_hz - tone).abs() <= 250.0)
            });
            let standby = self.standby_tracker.add(
                pulse.tetra_channel,
                win_start_s + middle_s as f64,
                pulse.peak_snr_db,
                measurement.offset_hz,
                followed,
            );
            let (_, rssi_dbfs) = self.channelizer.measure_interval_strength(
                pulse.slot_index,
                ctx.n_frames,
                pulse.floor_power,
                matched_start_s,
                matched_stop_s,
            );
            let event_id = self.next_event_id;
            self.next_event_id += 1;
            detections_out.push(DetectionEvent {
                window_id: ctx.window_id,
                event_id,
                tetra_channel: pulse.tetra_channel,
                frequency_hz: pulse.frequency_hz,
                freq_mhz: pulse.frequency_hz * 1e-6,
                band_edge: self.channelizer.slots()[pulse.slot_index].band_edge,
                air_channel: self.channelizer.slots()[pulse.slot_index].air_channel,
                is_pulse: true,
                standby: Some(standby),
                training: None,
                rule: None,
                snr_db: pulse.peak_snr_db,
                rssi_dbfs,
                correlation: 0.0,
                modulation_coherence: measurement.purity,
                residual_offset_hz: measurement.offset_hz,
                carrier_offset_hz: None,
                carrier_noise_hz: None,
                duration_ms: measurement.duration_ms,
                stream_time_s: win_start_s + middle_s as f64,
                hits_60s: 0,
                call_like: false,
                coincident_impulse: false,
            });
        }
    }
}
