use std::f32::consts::PI;

use num_complex::Complex32;
use serde::{Deserialize, Serialize};

use crate::dsp::ddc::{convolve_real_same, PolyphaseResampler};
use crate::dsp::simd::dot_complex;
use crate::dsp::tetra::{
    matching_rule, MatchRule, TetraTables, TrainingKind, CHANNEL_FS, COHERENT_NUM_FREQS,
    MIN_COHERENCE, NUB_TAIL_OFFSETS, PHY_FS, SLOT_S, SPS, SYMBOL_RATE,
};

const BURST_MIN_SNR_DB: f32 = 3.0;
const FLOOR_MARGIN_DB: f32 = 3.0;
const MIN_FRAGMENT_MS: f32 = 2.0;
const MAX_SLICED_BURSTS: usize = 12;

/// Physical-layer inspection result for a single burst envelope.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BurstEvidence {
    pub accepted: bool,
    pub training: Option<TrainingKind>,
    pub rule: Option<MatchRule>,
    pub start_sample: usize,
    pub stop_sample: usize,
    pub duration_ms: f32,
    pub correlation: f32,
    pub modulation_coherence: f32,
    pub symbol_errors: Option<usize>,
    pub residual_offset_hz: f32,
    /// Whole-burst decision-directed carrier frequency offset in Hz (`phy.carrier_frequency`), used by `autocal`.
    pub carrier_hz: Option<f32>,
    /// Half-vs-half carrier frequency consistency in Hz (`|slope_first - slope_second| / 4`).
    pub carrier_noise_hz: Option<f32>,
    /// Mean narrowband baseband power `mean(|bb|^2)` over `[start_sample..stop_sample)` for strongest-burst picking.
    pub mean_power: f32,
    pub second_look: bool,
    pub tail_symbols_checked: usize,
    pub tail_symbol_errors: Option<usize>,
    pub coherent_correlation: Option<f32>,
    pub coherent_training: Option<TrainingKind>,
    pub nub_training_match: bool,
    pub nub_tail_rejected: bool,
}

impl BurstEvidence {
    #[inline]
    fn empty(start: usize, stop: usize, duration_ms: f32) -> Self {
        Self {
            accepted: false,
            training: None,
            rule: None,
            start_sample: start,
            stop_sample: stop,
            duration_ms,
            correlation: 0.0,
            modulation_coherence: 0.0,
            symbol_errors: None,
            residual_offset_hz: 0.0,
            carrier_hz: None,
            carrier_noise_hz: None,
            mean_power: 0.0,
            second_look: false,
            tail_symbols_checked: 0,
            tail_symbol_errors: None,
            coherent_correlation: None,
            coherent_training: None,
            nub_training_match: false,
            nub_tail_rejected: false,
        }
    }
}

/// Summary of PHY verification across all segmented envelopes in a candidate snippet.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CandidatePhyResult {
    pub accepted: bool,
    pub matched_bursts: usize,
    pub tested_bursts: usize,
    pub nub_training_matches: usize,
    pub nub_tail_rejections: usize,
    pub best_match: Option<BurstEvidence>,
}

#[derive(Clone, Copy)]
struct CoherentCandidate {
    correlation: f32,
    training: TrainingKind,
    freq_hz: f32,
    tail_errors: Option<usize>,
    coherence: f32,
    phase: usize,
}

/// Zero-alloc `f32` TETRA training-sequence recognizer.
///
/// Implements matched RRC filtering, 8-phase symbol timing search, modulation-coherence
/// pre-gating (`|mean(d^4)| >= 0.15`), branchless quadrant differential correlation,
/// mandatory 3-symbol `NUB_TAIL` verification, and 21-frequency coherent fallback.
pub struct BurstCorrelator {
    tables: TetraTables,
    resample_75k_to_144k: PolyphaseResampler,
    // Pre-allocated scratch buffers (0 heap allocations in hot loop)
    power_buf: Vec<f32>,
    smooth_buf: Vec<f32>,
    pct_scratch: Vec<f32>,
    raw_edges: Vec<(usize, usize)>,
    sliced_edges: Vec<(usize, usize)>,
    retry_edges: Vec<(usize, usize)>,
    up_144k_buf: Vec<Complex32>,
    rrc_buf: Vec<Complex32>,
    z_buf: Vec<Complex32>,
    best_z_buf: Vec<Complex32>,
    coh_z_buf: Vec<Complex32>,
    theta_buf: Vec<f64>,
    weight_buf: Vec<f64>,
    d_buf: Vec<Complex32>,
    means_buf: Vec<Complex32>,
    z_norm_prefix: Vec<f32>,
}

impl Default for BurstCorrelator {
    fn default() -> Self {
        Self::new()
    }
}

impl BurstCorrelator {
    pub fn new() -> Self {
        Self::with_capacity(8_192)
    }

    pub fn with_capacity(max_75k_samples: usize) -> Self {
        let tables = TetraTables::new();
        let resample_75k_to_144k =
            PolyphaseResampler::new(PHY_FS as usize, CHANNEL_FS as usize, 10, 5.0);
        let max_144k = (max_75k_samples * 2) + 256;

        Self {
            tables,
            resample_75k_to_144k,
            power_buf: Vec::with_capacity(max_75k_samples),
            smooth_buf: Vec::with_capacity(max_75k_samples),
            pct_scratch: Vec::with_capacity(max_75k_samples),
            raw_edges: Vec::with_capacity(32),
            sliced_edges: Vec::with_capacity(32),
            retry_edges: Vec::with_capacity(16),
            up_144k_buf: Vec::with_capacity(max_144k),
            rrc_buf: Vec::with_capacity(max_144k),
            z_buf: Vec::with_capacity(512),
            best_z_buf: Vec::with_capacity(512),
            coh_z_buf: Vec::with_capacity(512),
            theta_buf: Vec::with_capacity(512),
            weight_buf: Vec::with_capacity(512),
            d_buf: Vec::with_capacity(512),
            means_buf: Vec::with_capacity(64),
            z_norm_prefix: Vec::with_capacity(513),
        }
    }

    #[inline]
    pub fn tables(&self) -> &TetraTables {
        &self.tables
    }

    /// Segment burst `(start, stop)` sample intervals in a `75 kHz` complex baseband slice
    /// using an $O(N)$ sliding-sum `1.0 ms` power smoother and $O(N)$ P25 / P99.9 thresholds.
    ///
    /// Matches `examine.find_bursts` + `tetra_gen.burst_edges` in `Slot17-main` without sorting.
    pub fn find_bursts_75k(&mut self, bb: &[Complex32], out_edges: &mut Vec<(usize, usize)>) {
        self.find_bursts_at_rate(bb, CHANNEL_FS, out_edges);
    }

    pub fn find_bursts_at_rate(
        &mut self,
        bb: &[Complex32],
        fs: f32,
        out_edges: &mut Vec<(usize, usize)>,
    ) {
        out_edges.clear();
        let n = bb.len();
        if n == 0 {
            return;
        }

        // Instantaneous power |x|^2
        self.power_buf.clear();
        for &c in bb {
            self.power_buf.push(c.re * c.re + c.im * c.im);
        }

        // O(N) centered 1.0 ms moving-average smoothing (matching `np.convolve(..., mode="same")`)
        let w = ((0.001 * fs) as usize).max(1);
        let inv_w = 1.0 / (w as f32);
        let half_left = w / 2;
        self.smooth_buf.clear();

        // Maintain running sum over `[lo .. hi)` where `lo = i - half_left`, `hi = lo + w` clamped to `0..n`
        let mut cur_lo = 0usize;
        let mut cur_hi = 0usize;
        let mut running_sum = 0.0f64; // f64 accumulator prevents sliding-sum drift on long slices

        for i in 0..n {
            let target_lo = i.saturating_sub(half_left);
            let target_hi = (i + w - half_left).min(n);

            while cur_hi < target_hi {
                running_sum += self.power_buf[cur_hi] as f64;
                cur_hi += 1;
            }
            while cur_lo < target_lo {
                running_sum -= self.power_buf[cur_lo] as f64;
                cur_lo += 1;
            }
            self.smooth_buf.push((running_sum as f32) * inv_w);
        }

        // O(N) 25th percentile floor and 99.9th percentile robust peak
        self.pct_scratch.clear();
        self.pct_scratch.extend_from_slice(&self.smooth_buf);
        let floor = percentile_in_place(&mut self.pct_scratch, 0.25);
        let peak = percentile_in_place(&mut self.pct_scratch, 0.999);

        let min_snr_lin = 10.0f32.powf(BURST_MIN_SNR_DB * 0.1);
        if peak <= floor * min_snr_lin {
            return;
        }

        let floor_margin_lin = 10.0f32.powf(FLOOR_MARGIN_DB * 0.1);
        let thr = (floor + 0.25 * (peak - floor)).max(floor * floor_margin_lin);
        let min_samples = ((MIN_FRAGMENT_MS * 1e-3 * fs).ceil() as usize).max(1);

        // Edge detection matching `np.diff((p > thr).astype(int8))`
        let mut in_burst = self.smooth_buf[0] > thr;
        let mut start_idx: Option<usize> = None;
        for i in 1..n {
            let now_on = self.smooth_buf[i] > thr;
            if !in_burst && now_on {
                // Rising edge between i-1 and i (`np.diff` index `i - 1`)
                start_idx = Some(i - 1);
            } else if in_burst && !now_on {
                // Falling edge at `i - 1`
                if let Some(s) = start_idx.take() {
                    let stop = i - 1;
                    if stop > s && (stop - s) >= min_samples {
                        out_edges.push((s, stop));
                    }
                }
            }
            in_burst = now_on;
        }
    }

    /// Segment bursts automatically and inspect up to `max_bursts` envelopes in a `75 kHz` slice.
    pub fn analyse_75k(&mut self, bb_75k: &[Complex32], max_bursts: usize) -> CandidatePhyResult {
        let mut edges = std::mem::take(&mut self.raw_edges);
        self.find_bursts_75k(bb_75k, &mut edges);
        let res = self.analyse_intervals_75k(bb_75k, &edges, max_bursts);
        self.raw_edges = edges;
        res
    }

    /// `analyse_75k`, plus one more look when none of the envelopes found in the slice matched:
    /// the candidate's own interval as the wideband power grid saw it (`hint`, in samples).
    /// Port of `confirmation.py:_look_at_interval` (Slot17 1.12.0), same limits and same rules.
    pub fn analyse_region_75k(
        &mut self,
        bb_75k: &[Complex32],
        max_bursts: usize,
        hint: Option<(usize, usize)>,
    ) -> CandidatePhyResult {
        let mut res = self.analyse_75k(bb_75k, max_bursts);
        if res.accepted {
            return res;
        }
        let Some((start, stop)) = hint else {
            return res;
        };
        if start >= stop || stop > bb_75k.len() {
            return res;
        }
        let duration_s = (stop - start) as f32 / CHANNEL_FS;
        if !(0.0039..=0.0161).contains(&duration_s) {
            return res;
        }
        let mut ev = self.inspect_burst_75k(bb_75k, start, stop);
        res.tested_bursts += 1;
        if ev.accepted {
            ev.second_look = true;
            res.accepted = true;
            res.matched_bursts = 1;
            res.best_match = Some(ev);
        }
        res
    }

    /// Inspect explicit `(start, stop)` sample intervals in a `75 kHz` slice.
    /// Matches `phy.analyse(bb, 75_000, starts, stops, max_bursts)` including contiguous
    /// multi-slot slicing (`22 ms < dur <= 62 ms` split into up to four `255`-symbol slots).
    pub fn analyse_intervals_75k(
        &mut self,
        bb_75k: &[Complex32],
        intervals: &[(usize, usize)],
        max_bursts: usize,
    ) -> CandidatePhyResult {
        let fs = CHANNEL_FS;
        let slot_samples = SLOT_S * fs;
        let min_slot_samples = (0.003 * fs) as usize;

        self.sliced_edges.clear();
        for &(a, b) in intervals {
            if a >= b || b > bb_75k.len() {
                continue;
            }
            let dur_s = (b - a) as f32 / fs;
            if dur_s > 0.022 && dur_s <= 0.062 {
                for k in 0..4 {
                    let lo = a + ((k as f32) * slot_samples) as usize;
                    let hi = (a + (((k + 1) as f32) * slot_samples) as usize).min(b);
                    if hi > lo && (hi - lo) >= min_slot_samples {
                        self.sliced_edges.push((lo, hi));
                    }
                }
            } else {
                self.sliced_edges.push((a, b));
            }
        }

        let cap = max_bursts.clamp(1, MAX_SLICED_BURSTS);
        let total_pairs = self.sliced_edges.len();
        let mut out = CandidatePhyResult::default();
        if total_pairs == 0 {
            return out;
        }

        // Track examined pairs for `second_look` fading-burst recovery
        self.retry_edges.clear();
        let mut prev_idx: Option<usize> = None;
        let steps = total_pairs.min(cap);
        for step in 0..steps {
            let idx = if total_pairs <= cap || steps <= 1 {
                step
            } else {
                (step * (total_pairs - 1)) / (steps - 1)
            };
            if prev_idx == Some(idx) {
                continue;
            }
            prev_idx = Some(idx);

            let (a, b) = self.sliced_edges[idx];
            self.retry_edges.push((a, b));
            let ev = self.inspect_burst_75k(bb_75k, a, b);
            out.tested_bursts += 1;
            if ev.nub_training_match {
                out.nub_training_matches += 1;
            }
            if ev.nub_tail_rejected {
                out.nub_tail_rejections += 1;
            }
            if ev.accepted {
                out.accepted = true;
                out.matched_bursts += 1;
                // Slot17 1.10.0 (`confirmation.py:98`): pick the STRONGEST matched burst (`mean_power`)!
                let replace = match &out.best_match {
                    None => true,
                    Some(prev) => ev.mean_power > prev.mean_power,
                };
                if replace {
                    out.best_match = Some(ev);
                }
            }
        }

        // Slot17 1.10.0 (`phy.py:second_look`): when a fading burst dipped below the envelope threshold,
        // its detected envelope is cut short so the training sequence isn't centered. Retry up to 4
        // standard-length windows (5.8 ms CUB / 12.9 ms NUB) anchored to either edge of strong fragments.
        if !out.accepted && !self.retry_edges.is_empty() {
            let candidates = self.build_second_look_windows(bb_75k);
            for &(a, b) in &candidates {
                let mut ev = self.inspect_burst_75k(bb_75k, a, b);
                out.tested_bursts += 1;
                if ev.nub_training_match {
                    out.nub_training_matches += 1;
                }
                if ev.nub_tail_rejected {
                    out.nub_tail_rejections += 1;
                }
                if ev.accepted {
                    ev.second_look = true;
                    out.accepted = true;
                    out.matched_bursts += 1;
                    out.best_match = Some(ev);
                    break;
                }
            }
        }

        out
    }

    /// Inspect a single burst `[start..stop)` inside a `75_000 Hz` baseband buffer.
    /// Zero heap allocations.
    pub fn inspect_burst_75k(
        &mut self,
        bb_75k: &[Complex32],
        start: usize,
        stop: usize,
    ) -> BurstEvidence {
        let fs = CHANNEL_FS;
        if start >= stop || stop > bb_75k.len() {
            return BurstEvidence::empty(start, stop, 0.0);
        }

        let duration_s = (stop - start) as f32 / fs;
        let duration_ms = duration_s * 1000.0;
        let mut best = BurstEvidence::empty(start, stop, duration_ms);

        if !(0.003..=0.022).contains(&duration_s) {
            return best;
        }

        // +/- 1 ms filter context pad (`ceil(75_000 * 0.001) = 75` samples)
        let pad = (fs * 0.001).ceil() as usize;
        let lo = start.saturating_sub(pad);
        let hi = (stop + pad).min(bb_75k.len());

        // Resample 75 kHz -> 144 kHz (exact 48/25 polyphase FIR) & convolve with 65-tap RRC
        self.resample_75k_to_144k
            .process(&bb_75k[lo..hi], &mut self.up_144k_buf);
        if self.up_144k_buf.is_empty()
            || !self
                .up_144k_buf
                .iter()
                .all(|c| c.re.is_finite() && c.im.is_finite())
        {
            return best;
        }
        convolve_real_same(&self.up_144k_buf, &self.tables.rrc_taps_8, &mut self.rrc_buf);

        let a = ((start - lo) as f32) * (PHY_FS / fs);
        let b = ((stop - lo) as f32) * (PHY_FS / fs);
        let trim = (2 * SPS) as f32; // 16 samples trimmed inside both edges
        let valid_lo = a + trim;
        let valid_hi = b - trim;

        let kinds: &[TrainingKind] = if duration_s < 0.009 {
            &[TrainingKind::Cub]
        } else {
            &[TrainingKind::Nub1, TrainingKind::Nub2]
        };

        let mut best_coh: Option<CoherentCandidate> = None;
        let mut nub_training_match = false;
        let y_len = self.rrc_buf.len();
        self.best_z_buf.clear();
        self.coh_z_buf.clear();

        for phase in 0..SPS {
            if phase >= y_len {
                break;
            }
            let n_times = (y_len - 1 - phase) / SPS + 1;

            // Gather valid symbol samples `z` for this timing phase
            self.z_buf.clear();
            let mut base_idx: Option<usize> = None;
            for k in 0..n_times {
                let t_sample = phase + k * SPS;
                let tf = t_sample as f32;
                if tf >= valid_lo && tf < valid_hi {
                    if base_idx.is_none() {
                        base_idx = Some(k);
                    }
                    self.z_buf.push(self.rrc_buf[t_sample]);
                }
            }

            if self.z_buf.len() < 35 {
                continue;
            }
            let base = base_idx.unwrap_or(0) as isize;

            // Unit-normalized differential steps `d[k]` and modulation coherence `|mean(d^4)|` in 1 pass
            self.d_buf.clear();
            let mut d4_sum_re = 0.0f32;
            let mut d4_sum_im = 0.0f32;
            for pair in self.z_buf.windows(2) {
                let z0 = pair[0];
                let z1 = pair[1];
                // z1 * conj(z0)
                let raw_re = z1.re * z0.re + z1.im * z0.im;
                let raw_im = z1.im * z0.re - z1.re * z0.im;
                let mag = (raw_re * raw_re + raw_im * raw_im).sqrt().max(1e-20);
                let inv_mag = 1.0 / mag;
                let u_re = raw_re * inv_mag;
                let u_im = raw_im * inv_mag;
                self.d_buf.push(Complex32::new(u_re, u_im));

                // u^2 and u^4 without trig
                let u2_re = u_re * u_re - u_im * u_im;
                let u2_im = 2.0 * u_re * u_im;
                let u4_re = u2_re * u2_re - u2_im * u2_im;
                let u4_im = 2.0 * u2_re * u2_im;
                d4_sum_re += u4_re;
                d4_sum_im += u4_im;
            }

            let d_len = self.d_buf.len();
            let inv_d_len = 1.0 / (d_len as f32);
            let coherence = ((d4_sum_re * inv_d_len).powi(2) + (d4_sum_im * inv_d_len).powi(2)).sqrt();
            if coherence < MIN_COHERENCE {
                continue;
            }

            // Prefix energy sum of `|z|^2` for O(1) window energy normalization in coherent search
            self.z_norm_prefix.clear();
            self.z_norm_prefix.push(0.0);
            let mut e_acc = 0.0f32;
            for &zv in &self.z_buf {
                e_acc += zv.re * zv.re + zv.im * zv.im;
                self.z_norm_prefix.push(e_acc);
            }

            for &kind in kinds {
                let t_len = kind.diff_len();
                if d_len < t_len {
                    continue;
                }
                let middle = ((d_len - t_len) as f32) * 0.5;
                let lower = ((middle - 12.0) as isize).max(0) as usize;
                let upper = ((middle + 13.0) as usize).min(d_len - t_len + 1);
                if upper <= lower {
                    continue;
                }

                // 1) Coherent search over `[lower..upper)` x 21 carrier frequencies. It is only a
                // fallback for a burst the differential rules reject, and an accepted `best` can
                // never become rejected again, so skipping it then cannot change the decision.
                let coherent = if best.accepted {
                    None
                } else {
                    self.eval_coherent_word(kind, lower, upper)
                };
                if let Some((c_corr, c_pos, c_freq_idx)) = coherent {
                    let is_better_coh = match best_coh {
                        None => true,
                        Some(prev) => c_corr > prev.correlation,
                    };
                    if is_better_coh {
                        let c_tail = if kind != TrainingKind::Cub {
                            self.check_nub_tails(
                                phase,
                                n_times,
                                base + (c_pos as isize),
                                self.tables.coherent_step_rot[c_freq_idx],
                            )
                        } else {
                            None
                        };
                        self.coh_z_buf.clear();
                        self.coh_z_buf.extend_from_slice(&self.z_buf);
                        best_coh = Some(CoherentCandidate {
                            correlation: c_corr,
                            training: kind,
                            freq_hz: self.tables.coherent_freqs_hz[c_freq_idx],
                            tail_errors: c_tail,
                            coherence,
                            phase,
                        });
                    }
                }

                // 2) Differential sliding correlation over `[lower..upper)`
                let t_conj = self.tables.diff_conj(kind);
                let inv_t_len = 1.0 / (t_len as f32);
                self.means_buf.clear();

                let mut top1: Option<(usize, f32)> = None;
                let mut top2: Option<(usize, f32)> = None;

                for (ix, pos) in (lower..upper).enumerate() {
                    let seg = &self.d_buf[pos..pos + t_len];
                    let mut sum_re = 0.0f32;
                    let mut sum_im = 0.0f32;
                    for (&dv, &tc) in seg.iter().zip(t_conj.iter()) {
                        sum_re += dv.re * tc.re - dv.im * tc.im;
                        sum_im += dv.re * tc.im + dv.im * tc.re;
                    }
                    let mean_c = Complex32::new(sum_re * inv_t_len, sum_im * inv_t_len);
                    let mag = (mean_c.re * mean_c.re + mean_c.im * mean_c.im).sqrt();
                    self.means_buf.push(mean_c);

                    match top1 {
                        None => top1 = Some((ix, mag)),
                        Some((_, m1)) if mag >= m1 => {
                            top2 = top1;
                            top1 = Some((ix, mag));
                        }
                        _ => {
                            if top2.map_or(true, |(_, m2)| mag > m2) {
                                top2 = Some((ix, mag));
                            }
                        }
                    }
                }

                // Inspect up to top 2 correlation peaks (in ascending order like `argsort[-2:]`)
                let mut candidates_ix = [None, None];
                let mut n_cand = 0usize;
                if let Some((ix2, _)) = top2 {
                    candidates_ix[n_cand] = Some(ix2);
                    n_cand += 1;
                }
                if let Some((ix1, _)) = top1 {
                    candidates_ix[n_cand] = Some(ix1);
                    n_cand += 1;
                }

                for &opt_ix in &candidates_ix[..n_cand] {
                    let Some(ix) = opt_ix else { continue };
                    let mean_c = self.means_buf[ix];
                    let corr = (mean_c.re * mean_c.re + mean_c.im * mean_c.im).sqrt();
                    let inv_corr = 1.0 / corr.max(1e-20);
                    // Conjugated unit mean rotation `exp(-j * angle(mean_c))`
                    let rot_conj = Complex32::new(mean_c.re * inv_corr, -mean_c.im * inv_corr);

                    // Branchless quadrant symbol-error count & worst angle without per-symbol `atan2`
                    let pos = lower + ix;
                    let seg = &self.d_buf[pos..pos + t_len];
                    let mut errors = 0usize;
                    let mut min_re = 1.0f32;
                    for (&dv, &tc) in seg.iter().zip(t_conj.iter()) {
                        // res = dv * tc
                        let res_re = dv.re * tc.re - dv.im * tc.im;
                        let res_im = dv.re * tc.im + dv.im * tc.re;
                        // w = res * rot_conj (unit vector)
                        let w_re = res_re * rot_conj.re - res_im * rot_conj.im;
                        let w_im = res_re * rot_conj.im + res_im * rot_conj.re;
                        if w_re < w_im.abs() {
                            errors += 1;
                        }
                        if w_re < min_re {
                            min_re = w_re;
                        }
                    }

                    let worst_deg = min_re.clamp(-1.0, 1.0).acos().to_degrees();
                    let rule = matching_rule(kind, coherence, corr, errors, worst_deg);
                    let mut accepted = rule.is_some();
                    let mut tail_errors: Option<usize> = None;

                    if kind != TrainingKind::Cub && accepted {
                        nub_training_match = true;
                        tail_errors =
                            self.check_nub_tails(phase, n_times, base + (pos as isize), rot_conj);
                        accepted = tail_errors == Some(0);
                    }

                    let score = corr * coherence;
                    let best_score = best.correlation * best.modulation_coherence;
                    let outranks = (accepted && !best.accepted)
                        || (accepted == best.accepted && score > best_score);

                    if outranks {
                        let residual_offset_hz =
                            mean_c.im.atan2(mean_c.re) * SYMBOL_RATE / (2.0 * PI);
                        self.best_z_buf.clear();
                        self.best_z_buf.extend_from_slice(&self.z_buf);
                        best = BurstEvidence {
                            accepted,
                            training: Some(kind),
                            rule: if accepted { rule } else { None },
                            start_sample: start,
                            stop_sample: stop,
                            duration_ms,
                            correlation: corr,
                            modulation_coherence: coherence,
                            symbol_errors: Some(errors),
                            residual_offset_hz,
                            carrier_hz: None,
                            carrier_noise_hz: None,
                            mean_power: 0.0,
                            second_look: false,
                            tail_symbols_checked: if tail_errors.is_some() { 3 } else { 0 },
                            tail_symbol_errors: tail_errors,
                            coherent_correlation: None,
                            coherent_training: None,
                            nub_training_match,
                            nub_tail_rejected: false,
                        };
                    }
                }
            }
        }

        // Coherent fallback rule: promotes ONLY if standard/weak rules rejected AND NUB tails pass
        if let Some(coh) = best_coh {
            let _ = coh.phase;
            if !best.accepted
                && coh.correlation >= coh.training.coherent_limit()
                && (coh.training == TrainingKind::Cub || coh.tail_errors == Some(0))
            {
                self.best_z_buf.clear();
                self.best_z_buf.extend_from_slice(&self.coh_z_buf);
                best = BurstEvidence {
                    accepted: true,
                    training: Some(coh.training),
                    rule: Some(MatchRule::Coherent),
                    start_sample: start,
                    stop_sample: stop,
                    duration_ms,
                    correlation: coh.correlation,
                    modulation_coherence: coh.coherence,
                    symbol_errors: None,
                    residual_offset_hz: coh.freq_hz,
                    carrier_hz: None,
                    carrier_noise_hz: None,
                    mean_power: 0.0,
                    second_look: false,
                    tail_symbols_checked: if coh.tail_errors.is_some() { 3 } else { 0 },
                    tail_symbol_errors: coh.tail_errors,
                    coherent_correlation: Some(coh.correlation),
                    coherent_training: Some(coh.training),
                    nub_training_match,
                    nub_tail_rejected: false,
                };
            } else {
                best.coherent_correlation = Some(coh.correlation);
                best.coherent_training = Some(coh.training);
            }
        }

        if best.accepted {
            // Mean narrowband power for strongest-burst selection (`confirmation.py:_power`)
            let slice = &bb_75k[start..stop];
            if !slice.is_empty() {
                let sum_p: f32 = slice.iter().map(|c| c.re * c.re + c.im * c.im).sum();
                best.mean_power = sum_p / (slice.len() as f32);
            }
            // High-precision whole-burst carrier frequency estimate (`phy.py:carrier_frequency`, ~1-2 Hz accuracy)
            if let Some((c_hz, noise_hz)) = self.estimate_carrier_frequency() {
                best.carrier_hz = Some(c_hz);
                best.carrier_noise_hz = Some(noise_hz);
            }
        }

        best.nub_training_match = nub_training_match;
        best.nub_tail_rejected = nub_training_match && !best.accepted;
        best
    }

    /// Zero-alloc port of `phy.py:second_look` (Slot17 1.10.0):
    /// Build up to 4 candidate `(start, stop)` windows at standard burst lengths (`5.8 ms` CUB, `12.9 ms` NUB)
    /// anchored at either edge of fragments standing >= 10 dB above the 10th-percentile quiet level.
    fn build_second_look_windows(&mut self, bb_75k: &[Complex32]) -> [(usize, usize); 4] {
        let mut out = [(0usize, 0usize); 4];
        let n = bb_75k.len();
        if n == 0 || self.retry_edges.is_empty() {
            return out;
        }

        self.power_buf.clear();
        for &c in bb_75k {
            self.power_buf.push(c.re * c.re + c.im * c.im);
        }

        let w = ((0.0005 * CHANNEL_FS) as usize).max(1);
        let inv_w = 1.0 / (w as f32);
        let half_left = w / 2;
        self.smooth_buf.clear();
        let mut cur_lo = 0usize;
        let mut cur_hi = 0usize;
        let mut run_sum = 0.0f64;
        for i in 0..n {
            let t_lo = i.saturating_sub(half_left);
            let t_hi = (i + w - half_left).min(n);
            while cur_hi < t_hi {
                run_sum += self.power_buf[cur_hi] as f64;
                cur_hi += 1;
            }
            while cur_lo < t_lo {
                run_sum -= self.power_buf[cur_lo] as f64;
                cur_lo += 1;
            }
            self.smooth_buf.push((run_sum as f32) * inv_w);
        }

        self.pct_scratch.clear();
        self.pct_scratch.extend_from_slice(&self.smooth_buf);
        let quiet = percentile_in_place(&mut self.pct_scratch, 0.10);
        let retry_thr = quiet * 10.0; // 10^(10 dB / 10) = 10.0

        // Sort `retry_edges` in-place by peak smoothed power descending
        let smooth = &self.smooth_buf;
        self.retry_edges.sort_unstable_by(|&(a1, b1), &(a2, b2)| {
            let p1 = smooth[a1.min(n)..b1.min(n)]
                .iter()
                .copied()
                .fold(0.0f32, f32::max);
            let p2 = smooth[a2.min(n)..b2.min(n)]
                .iter()
                .copied()
                .fold(0.0f32, f32::max);
            p2.total_cmp(&p1)
        });

        let guard = (0.0004 * CHANNEL_FS) as usize;
        let full_specs = [
            ((0.0058 * CHANNEL_FS) as usize, 0.35f32), // CUB 5.8 ms
            ((0.0129 * CHANNEL_FS) as usize, 0.60f32), // NUB 12.9 ms
        ];

        let mut count = 0usize;
        'outer: for &(a, b) in &self.retry_edges {
            if b <= a || b > n {
                continue;
            }
            let max_p = self.smooth_buf[a..b].iter().copied().fold(0.0f32, f32::max);
            if max_p < retry_thr {
                continue;
            }
            let frag_len = b - a;
            for &(full_n, min_frac) in &full_specs {
                let min_len = ((full_n as f32) * min_frac) as usize;
                if frag_len >= full_n.saturating_sub(guard) || frag_len < min_len {
                    continue;
                }
                if a + full_n <= n {
                    out[count] = (a, a + full_n);
                    count += 1;
                    if count == 4 {
                        break 'outer;
                    }
                }
                if b >= full_n {
                    out[count] = (b - full_n, b);
                    count += 1;
                    if count == 4 {
                        break 'outer;
                    }
                }
            }
        }
        out
    }

    /// Zero-alloc port of `phy.py:carrier_frequency` (Slot17 1.10.0):
    /// Decision-directed pi/4-DQPSK phase stripping + power-weighted linear regression over `best_z_buf`.
    /// Returns `Some((carrier_hz, carrier_noise_hz))` with ~1-2 Hz accuracy for bursts >= 15 dB SNR.
    fn estimate_carrier_frequency(&mut self) -> Option<(f32, f32)> {
        let z_all = &self.best_z_buf;
        if z_all.len() < 40 {
            return None;
        }

        self.pct_scratch.clear();
        for &c in z_all {
            let amp = (c.re * c.re + c.im * c.im).sqrt();
            if !amp.is_finite() {
                return None;
            }
            if amp > 0.0 {
                self.pct_scratch.push(amp);
            }
        }
        if self.pct_scratch.is_empty() {
            return None;
        }
        let med_amp = percentile_in_place(&mut self.pct_scratch, 0.50);
        let core_thr = 0.5 * med_amp;

        let first_core = z_all
            .iter()
            .position(|c| (c.re * c.re + c.im * c.im).sqrt() >= core_thr)?;
        let last_core = z_all
            .iter()
            .rposition(|c| (c.re * c.re + c.im * c.im).sqrt() >= core_thr)?;
        if last_core + 1 < first_core + 40 {
            return None;
        }

        let z = &z_all[first_core..=last_core];
        let m = z.len();

        // Initial 4th-power carrier slope w0 in [-pi/4, +pi/4)
        let mut u4_re = 0.0f64;
        let mut u4_im = 0.0f64;
        for pair in z.windows(2) {
            let z0 = pair[0];
            let z1 = pair[1];
            let dr = (z1.re as f64) * (z0.re as f64) + (z1.im as f64) * (z0.im as f64);
            let di = (z1.im as f64) * (z0.re as f64) - (z1.re as f64) * (z0.im as f64);
            let mag = (dr * dr + di * di).sqrt().max(1e-20);
            let ur = dr / mag;
            let ui = di / mag;
            let u2r = ur * ur - ui * ui;
            let u2i = 2.0 * ur * ui;
            u4_re += u2r * u2r - u2i * u2i;
            u4_im += 2.0 * u2r * u2i;
        }
        let pi64 = std::f64::consts::PI;
        let raw_w0 = (u4_im.atan2(u4_re) - pi64) * 0.25;
        let half_pi = pi64 * 0.5;
        let mut w0 = (raw_w0 + pi64 * 0.25).rem_euclid(half_pi) - pi64 * 0.25;

        self.weight_buf.clear();
        for &c in z {
            self.weight_buf
                .push((c.re as f64) * (c.re as f64) + (c.im as f64) * (c.im as f64));
        }

        let phases = [
            pi64 * 0.25,
            pi64 * 0.75,
            -pi64 * 0.25,
            -pi64 * 0.75,
        ];

        self.theta_buf.resize(m, 0.0);
        for _ in 0..2 {
            let (sw, cw) = (-w0).sin_cos();
            let mut cum_dec = 0.0f64;
            let z0 = z[0];
            let mut prev_theta = (z0.im as f64).atan2(z0.re as f64);
            self.theta_buf[0] = prev_theta;

            for i in 0..(m - 1) {
                let a = z[i];
                let b = z[i + 1];
                let dr = (b.re as f64) * (a.re as f64) + (b.im as f64) * (a.im as f64);
                let di = (b.im as f64) * (a.re as f64) - (b.re as f64) * (a.im as f64);
                let mag = (dr * dr + di * di).sqrt().max(1e-20);
                let ur = dr / mag;
                let ui = di / mag;
                let rr = ur * cw - ui * sw;
                let ri = ur * sw + ui * cw;
                let ang = ri.atan2(rr);

                let mut best_p = phases[0];
                let mut best_dist = f64::INFINITY;
                for &p in &phases {
                    let diff = (ang - p + pi64).rem_euclid(2.0 * pi64) - pi64;
                    let ad = diff.abs();
                    if ad < best_dist {
                        best_dist = ad;
                        best_p = p;
                    }
                }
                cum_dec += best_p;

                let (sd, cd) = (-cum_dec).sin_cos();
                let zr = (b.re as f64) * cd - (b.im as f64) * sd;
                let zi = (b.re as f64) * sd + (b.im as f64) * cd;
                let raw_ang = zi.atan2(zr);
                // Phase unwrap relative to previous unwrapped phase
                let delta = (raw_ang - prev_theta + pi64).rem_euclid(2.0 * pi64) - pi64;
                let unwrapped = prev_theta + delta;
                self.theta_buf[i + 1] = unwrapped;
                prev_theta = unwrapped;
            }

            w0 = weighted_line_slope(0, m, &self.theta_buf, &self.weight_buf);
        }

        let h = m / 2;
        if h < 8 {
            return None;
        }
        let s1 = weighted_line_slope(0, h, &self.theta_buf, &self.weight_buf);
        let s2 = weighted_line_slope(h, m, &self.theta_buf, &self.weight_buf);
        let half_diff = s1 - s2;
        if !w0.is_finite() || !half_diff.is_finite() {
            return None;
        }

        let rad_to_hz = (SYMBOL_RATE as f64) / (2.0 * pi64);
        let carrier_hz = (w0 * rad_to_hz) as f32;
        let carrier_noise_hz = ((half_diff * rad_to_hz).abs() * 0.25) as f32;
        Some((carrier_hz, carrier_noise_hz))
    }

    /// Evaluate normalized coherent inner product over `positions [lower..upper)` x 21 freqs.
    /// Returns `(best_corr, best_pos, best_freq_idx)`.
    fn eval_coherent_word(
        &self,
        kind: TrainingKind,
        lower: usize,
        upper: usize,
    ) -> Option<(f32, usize, usize)> {
        let n = kind.coherent_len();
        let z_len = self.z_buf.len();
        if z_len < n {
            return None;
        }
        let capped_upper = upper.min(z_len - n + 1);
        if capped_upper <= lower {
            return None;
        }

        let sqrt_n = (n as f32).sqrt();
        let mut best_corr = -1.0f32;
        let mut best_pos = lower;
        let mut best_f = 0usize;

        for pos in lower..capped_upper {
            let energy = (self.z_norm_prefix[pos + n] - self.z_norm_prefix[pos]).max(0.0);
            let den = (energy.sqrt() * sqrt_n).max(1e-20);
            let inv_den = 1.0 / den;
            let zs = &self.z_buf[pos..pos + n];

            for f_idx in 0..COHERENT_NUM_FREQS {
                let ref_row: &[Complex32] = match kind {
                    TrainingKind::Cub => &self.tables.cub_coh_ref[f_idx],
                    TrainingKind::Nub1 => &self.tables.nub1_coh_ref[f_idx],
                    TrainingKind::Nub2 => &self.tables.nub2_coh_ref[f_idx],
                };
                let corr = dot_complex::<4>(zs, ref_row).norm_sqr().sqrt() * inv_den;
                if corr > best_corr {
                    best_corr = corr;
                    best_pos = pos;
                    best_f = f_idx;
                }
            }
        }

        if best_corr >= 0.0 {
            Some((best_corr, best_pos, best_f))
        } else {
            None
        }
    }

    /// Check the 3 ETSI §9.4.4.3.5 NUB tail transitions at symbol offsets `[-109, +119, +120]`
    /// using branchless quadrant comparison (`|angle| > pi/4 <=> w.re < |w.im|`).
    ///
    /// Returns `Some(tail_errors)` when all 3 tail symbol pairs lie inside `rrc_buf` with
    /// non-zero amplitude (`|tail| > 1e-20`), or `None` if unavailable/unusable.
    #[inline]
    fn check_nub_tails(
        &self,
        phase: usize,
        n_times: usize,
        abs_train_pos: isize,
        rot_conj: Complex32,
    ) -> Option<usize> {
        let min_idx = abs_train_pos + NUB_TAIL_OFFSETS[0];
        let max_idx = abs_train_pos + NUB_TAIL_OFFSETS[2];
        if min_idx < 0 || (max_idx + 1) >= (n_times as isize) {
            return None;
        }

        let mut tail_errors = 0usize;
        for (j, &off) in NUB_TAIL_OFFSETS.iter().enumerate() {
            let k = (abs_train_pos + off) as usize;
            let y0 = self.rrc_buf[phase + k * SPS];
            let y1 = self.rrc_buf[phase + (k + 1) * SPS];
            // tail = y1 * conj(y0)
            let t_re = y1.re * y0.re + y1.im * y0.im;
            let t_im = y1.im * y0.re - y1.re * y0.im;
            if (t_re * t_re + t_im * t_im) <= 1e-40 {
                return None;
            }
            // derot = tail * nub_tail_conj[j] * rot_conj
            let tc = self.tables.nub_tail_conj[j];
            let a_re = t_re * tc.re - t_im * tc.im;
            let a_im = t_re * tc.im + t_im * tc.re;
            let w_re = a_re * rot_conj.re - a_im * rot_conj.im;
            let w_im = a_re * rot_conj.im + a_im * rot_conj.re;
            if w_re < w_im.abs() {
                tail_errors += 1;
            }
        }
        Some(tail_errors)
    }
}

/// $O(N)$ linear-time linear-interpolated percentile (`q in [0.0, 1.0]`) using
/// `select_nth_unstable_by` without full $O(N \log N)$ sorting or allocation.
#[inline]
pub fn percentile_in_place(buf: &mut [f32], q: f32) -> f32 {
    let n = buf.len();
    if n == 0 {
        return 0.0;
    }
    if n == 1 {
        return buf[0];
    }
    let pos = q.clamp(0.0, 1.0) * ((n - 1) as f32);
    let lo_idx = (pos.floor() as usize).min(n - 1);
    let hi_idx = (pos.ceil() as usize).min(n - 1);
    let frac = pos - (lo_idx as f32);

    let cmp = |a: &f32, b: &f32| a.total_cmp(b);
    let (_, &mut lo_val, right) = buf.select_nth_unstable_by(lo_idx, cmp);
    if hi_idx == lo_idx || right.is_empty() {
        return lo_val;
    }
    // `hi_idx == lo_idx + 1` is simply the minimum element of `right` (`O(n - lo_idx)` scan!)
    let hi_val = right
        .iter()
        .copied()
        .min_by(|a, b| a.total_cmp(b))
        .unwrap_or(lo_val);
    lo_val + frac * (hi_val - lo_val)
}

#[inline]
fn weighted_line_slope(start: usize, end: usize, theta: &[f64], weight: &[f64]) -> f64 {
    let mut w_sum = 0.0f64;
    let mut wk_sum = 0.0f64;
    let mut wt_sum = 0.0f64;
    for k in start..end {
        let w = weight[k];
        let kf = k as f64;
        w_sum += w;
        wk_sum += w * kf;
        wt_sum += w * theta[k];
    }
    if w_sum <= 1e-30 {
        return 0.0;
    }
    let km = wk_sum / w_sum;
    let tm = wt_sum / w_sum;
    let mut num = 0.0f64;
    let mut den = 0.0f64;
    for k in start..end {
        let w = weight[k];
        let dk = (k as f64) - km;
        num += w * dk * (theta[k] - tm);
        den += w * dk * dk;
    }
    if den <= 1e-30 {
        0.0
    } else {
        num / den
    }
}
