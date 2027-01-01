use std::f64::consts::PI;
use std::sync::Arc;

use num_complex::Complex32;
use rustfft::{Fft, FftPlanner};

use crate::dsp::correlator::percentile_in_place;
use crate::dsp::standby::DuePulse;
use crate::dsp::tetra::{
    is_air_channel, is_blacklisted_spur, raster_base_hz, CHANNEL_SPACING_HZ,
    SPUR_LINE_HZ, SPUR_PRESENT_RATIO, SPUR_REACH_HZ, TOTAL_TETRA_CHANNELS,
};

/// Minimum burst duration (`4.0 ms` at 6 MS/s, rounded gracefully for 0.80 ms RTL columns).
pub const MIN_BURST_S: f32 = 4.0e-3;
/// Maximum contiguous burst envelope duration (`4 * SLOT_S + 2 ms = 58.67 ms`).
pub const MAX_BURST_S: f32 = 4.0 * (255.0 / 18_000.0) + 0.002;
/// Minimum occupied channel bandwidth (`4.6 kHz`) to reject pure tones & narrowband clock spurs.
pub const MIN_OCCUPANCY_HZ: f32 = 4_600.0;

/// Metadata for one monitored 25 kHz TETRA channel mapped onto our FFT bin grid.
#[derive(Debug, Clone)]
pub struct ChannelSlot {
    /// ETSI TETRA channel index (`0..200`).
    pub tetra_channel: u16,
    /// True physical raster frequency in Hz (`base + ch * 25_000`).
    pub frequency_hz: f64,
    /// Uncorrected receiver tuning frequency in Hz (`frequency_hz * (1 + ppm * 1e-6)`).
    pub tuning_hz: f64,
    /// Contiguous wrapped FFT bin indices (`8` or `10` bins) summed for this channel.
    pub bins: Vec<usize>,
    /// Bitmask of fine bins (`0..bins_per_channel`) within `SPUR_REACH_HZ` (`6.9 kHz`) of `384.000 MHz`.
    pub spur_hit_mask: u16,
    pub spur_hit_count: u8,
    pub band_edge: bool,
    pub air_channel: bool,
    pub spur_masked: bool,
}

/// Maximum burst intervals stored inline per candidate without heap allocation.
pub const MAX_CANDIDATE_INTERVALS: usize = 16;

/// Candidate RF channel hit found by Stage 1 energy + occupancy gating.
/// Pure inline value struct (`Copy`) so finding candidates performs **zero heap allocations**.
#[derive(Debug, Clone, Copy)]
pub struct EnergyCandidate {
    pub slot_index: usize,
    pub tetra_channel: u16,
    pub frequency_hz: f64,
    pub tuning_hz: f64,
    pub band_edge: bool,
    pub air_channel: bool,
    pub floor_power: f32,
    pub peak_snr_db: f32,
    /// Approximate peak RSSI in dBFS (`0 dBFS` = unit full-scale IQ input).
    pub peak_rssi_dbfs: f32,
    pub occupied_bw_hz: f32,
    /// Inline `(start_s, stop_s)` burst runs within the analysed window (`0..num_intervals`).
    pub intervals_s: [(f32, f32); MAX_CANDIDATE_INTERVALS],
    pub num_intervals: usize,
}

/// Short, narrowband pulse candidate around the expected idle-radio tone offset.
#[derive(Debug, Clone, Copy)]
pub struct PulseCandidate {
    pub slot_index: usize,
    pub tetra_channel: u16,
    pub frequency_hz: f64,
    pub tuning_hz: f64,
    pub start_s: f32,
    pub stop_s: f32,
    pub floor_power: f32,
    pub peak_snr_db: f32,
    pub followed_train_id: Option<u64>,
}

impl EnergyCandidate {
    #[inline]
    pub fn intervals(&self) -> &[(f32, f32)] {
        &self.intervals_s[..self.num_intervals]
    }
}

/// Streaming zero-alloc `f32` oversampled block-FFT channelizer.
///
/// Supports both:
/// - **Airspy Mini** (`6.0 MS/s` -> `1920`-pt FFT, `8` bins/ch, `0.64 ms` frames, all **200 channels**;
///   or `3.0 MS/s` -> `960`-pt FFT, **100 channels**)
/// - **Single Nooelec RTL-SDR v5** (`2.56 MS/s` -> `1024`-pt FFT, `10` bins/ch, `0.80 ms` frames, **100 channels**;
///   `2.88 MS/s` -> `1152`-pt FFT; `2.40 MS/s` -> `768`-pt FFT)
pub struct Channelizer {
    sample_rate_hz: u32,
    center_freq_hz: u64,
    ppm: f32,
    n_fft: usize,
    bins_per_channel: usize,
    pair_frames: usize,
    frame_s: f32,
    min_burst_s: f32,
    slots: Vec<ChannelSlot>,

    // Preplanned `rustfft` + zero-alloc scratch buffers
    fft: Arc<dyn Fft<f32>>,
    fft_buf: Vec<Complex32>,
    fft_scratch: Vec<Complex32>,
    /// Precomputed Hann window (or complex `Hann * exp(-j*2*pi*f_ppm*n/fs)` when `ppm != 0`).
    hann_real: Vec<f32>,
    hann_osc: Option<Vec<Complex32>>,
    /// Power normalizer mapping summed bin energy to full-scale `dBFS`.
    power_to_fs_scale: f32,

    // Per-window pre-allocated matrices (0 heap allocations in `process_window`)
    max_frames: usize,
    /// Channel power matrix `[num_slots * max_frames]` (row-major by slot for contiguous P25!).
    chan_power: Vec<f32>,
    /// Per-slot P25 noise floor from the latest `scan_window` call (`[num_slots]`).
    slot_floors: Vec<f32>,
    /// Fine-bin power storage `[num_slots * max_frames * bins_per_channel]` for lazy P90 occupancy.
    fine_power: Vec<f32>,
    pair_bin_acc: Vec<f32>,
    pct_scratch: Vec<f32>,
    pct_scratch_b: Vec<f32>,
    mean_fine_scratch: Vec<f32>,
    runs_scratch: Vec<(usize, usize)>,
    quiet_clock_line: bool,
}

impl Channelizer {
    pub fn new(
        sample_rate_hz: u32,
        center_freq_hz: u64,
        ppm: f32,
        max_window_samples: usize,
    ) -> Result<Self, String> {
        // Pick oversampling factor (`8` -> 3.125 kHz bins, or `10` -> 2.500 kHz bins) so every
        // 25 kHz TETRA channel (+12.5 kHz raster offset) lands on an exact integer FFT bin!
        let bins_per_channel = if (sample_rate_hz as u64 * 8) % 25_000 == 0 {
            let n8 = ((sample_rate_hz as u64 * 8) / 25_000) as usize;
            let fine = sample_rate_hz as f64 / n8 as f64;
            let base = raster_base_hz(center_freq_hz);
            let off_bins = (base - center_freq_hz as f64) / fine;
            if (off_bins - off_bins.round()).abs() < 1e-4 {
                8
            } else if (sample_rate_hz as u64 * 10) % 25_000 == 0 {
                10
            } else {
                8
            }
        } else if (sample_rate_hz as u64 * 10) % 25_000 == 0 {
            10
        } else {
            return Err(format!(
                "sample rate {sample_rate_hz} Hz does not divide 25 kHz into 8 or 10 exact FFT bins \
                 (supported rates: 6_000_000, 3_000_000, 2_880_000, 2_560_000, 2_400_000 Hz)"
            ));
        };

        let n_fft = ((sample_rate_hz as u64 * bins_per_channel as u64) / 25_000) as usize;
        let pair_frames = 2usize;
        let frame_s = (pair_frames * n_fft) as f32 / (sample_rate_hz as f32);

        // Match `rtl_split.py` 0.80 ms column protection (at 0.80 ms frames, require >= 4.48 ms = 6 cols)
        let joined_frame_s = (2.0 * 1920.0) / 6_000_000.0; // 0.64 ms
        let min_burst_s = if frame_s > 0.0007 {
            ((MIN_BURST_S / joined_frame_s - 1e-6).ceil()) * joined_frame_s
        } else {
            MIN_BURST_S
        };

        // Usable alias-free span: 5.0 MHz at 6 MS/s, ~97.65625% at 2.56 MS/s (2.5 MHz = 100 channels)
        let usable_hz = match sample_rate_hz {
            6_000_000 => 5_000_000.0,
            3_000_000 => 2_500_000.0,
            2_880_000 | 2_560_000 => 2_500_000.0,
            2_400_000 => 2_200_000.0,
            other => (other as f64) * 0.85,
        };

        let base_hz = raster_base_hz(center_freq_hz);
        let center_f = center_freq_hz as f64;
        let fine_hz = (sample_rate_hz as f64) / (n_fft as f64);
        // Where the 384.000 MHz clock spur lands on the PPM-shifted channel grid (`channelize.py:quiet_line`)
        let spur_line_on_grid_hz = SPUR_LINE_HZ / (1.0 + (ppm as f64) * 1e-6);

        let mut slots = Vec::with_capacity(TOTAL_TETRA_CHANNELS);
        for ch in 0..TOTAL_TETRA_CHANNELS {
            let f_hz = base_hz + (ch as f64) * CHANNEL_SPACING_HZ;
            let rel_hz = f_hz - center_f;
            if rel_hz.abs() > usable_hz * 0.5 + 1.0 {
                continue;
            }

            let center_bin_f = rel_hz / fine_hz;
            let center_bin_i = center_bin_f.round() as isize;
            let start_bin_i = center_bin_i - (bins_per_channel as isize / 2);
            let mut bins = Vec::with_capacity(bins_per_channel);
            let mut spur_hit_mask = 0u16;
            let mut spur_hit_count = 0u8;
            for b in 0..bins_per_channel {
                let wrapped = (start_bin_i + b as isize).rem_euclid(n_fft as isize) as usize;
                bins.push(wrapped);
                let bin_offset_hz =
                    (f_hz - spur_line_on_grid_hz) + ((b as isize - (bins_per_channel as isize / 2)) as f64) * fine_hz;
                if bin_offset_hz.abs() <= SPUR_REACH_HZ {
                    spur_hit_mask |= 1u16 << b;
                    spur_hit_count += 1;
                }
            }
            if (spur_hit_count as usize) > bins_per_channel / 2 {
                spur_hit_mask = 0;
                spur_hit_count = 0;
            }

            let tuning_hz = f_hz * (1.0 + (ppm as f64) * 1e-6);
            slots.push(ChannelSlot {
                tetra_channel: ch as u16,
                frequency_hz: f_hz,
                tuning_hz,
                bins,
                spur_hit_mask,
                spur_hit_count,
                band_edge: ch < 3 || ch > 195,
                air_channel: is_air_channel(f_hz),
                spur_masked: is_blacklisted_spur(f_hz),
            });
        }

        if slots.is_empty() {
            return Err(format!(
                "no TETRA channels fall within {:.2} MHz around {:.4} MHz",
                usable_hz * 1e-6,
                center_f * 1e-6
            ));
        }

        let mut planner = FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n_fft);
        let scratch_len = fft.get_inplace_scratch_len();

        // Symmetric Hann window matching `np.hanning(n_fft)`: `0.5 - 0.5 * cos(2*pi*n / (N - 1))`
        let denom = ((n_fft - 1).max(1)) as f64;
        let mut hann_real = Vec::with_capacity(n_fft);
        let mut win_coherent_sum = 0.0f64;
        for i in 0..n_fft {
            let w = 0.5 - 0.5 * (2.0 * PI * (i as f64) / denom).cos();
            win_coherent_sum += w;
            hann_real.push(w as f32);
        }
        // Full-scale unit-amplitude complex tone produces peak |FFT|^2 = win_coherent_sum^2
        let power_to_fs_scale = 1.0 / ((win_coherent_sum * win_coherent_sum).max(1.0) as f32);

        let hann_osc = if ppm.abs() > 1e-6 {
            let offset_hz = center_f * (ppm as f64) * 1e-6;
            let mut osc = Vec::with_capacity(n_fft);
            for (i, &w) in hann_real.iter().enumerate() {
                let ang = -2.0 * PI * offset_hz * (i as f64) / (sample_rate_hz as f64);
                let (s, c) = ang.sin_cos();
                osc.push(Complex32::new(w * (c as f32), w * (s as f32)));
            }
            Some(osc)
        } else {
            None
        };

        let samples_per_col = pair_frames * n_fft;
        let max_frames = (max_window_samples / samples_per_col).max(16) + 4;
        let n_slots = slots.len();

        Ok(Self {
            sample_rate_hz,
            center_freq_hz,
            ppm,
            n_fft,
            bins_per_channel,
            pair_frames,
            frame_s,
            min_burst_s,
            slots,
            fft,
            fft_buf: vec![Complex32::new(0.0, 0.0); n_fft],
            fft_scratch: vec![Complex32::new(0.0, 0.0); scratch_len],
            hann_real,
            hann_osc,
            power_to_fs_scale,
            max_frames,
            chan_power: vec![0.0f32; n_slots * max_frames],
            slot_floors: vec![1e-20f32; n_slots],
            fine_power: vec![0.0f32; n_slots * max_frames * bins_per_channel],
            pair_bin_acc: vec![0.0f32; n_fft],
            pct_scratch: Vec::with_capacity(max_frames),
            pct_scratch_b: Vec::with_capacity(max_frames),
            mean_fine_scratch: vec![0.0f32; bins_per_channel],
            runs_scratch: Vec::with_capacity(64),
            quiet_clock_line: true,
        })
    }

    #[inline]
    pub fn set_quiet_clock_line(&mut self, enabled: bool) {
        self.quiet_clock_line = enabled;
    }

    /// Apply a newly learned receiver correction to the digital tuning grid.
    pub fn set_ppm(&mut self, ppm: f32) -> Result<(), String> {
        if !ppm.is_finite() || ppm.abs() > 100.0 {
            return Err(format!("invalid receiver PPM correction {ppm}"));
        }
        if (ppm - self.ppm).abs() < 1e-4 {
            return Ok(());
        }

        self.ppm = ppm;
        let ppm_scale = 1.0 + (ppm as f64) * 1e-6;
        let spur_line_hz = SPUR_LINE_HZ / ppm_scale;
        let fine_hz = (self.sample_rate_hz as f64) / (self.n_fft as f64);
        for slot in &mut self.slots {
            slot.tuning_hz = slot.frequency_hz * ppm_scale;
            let mut mask = 0u16;
            let mut count = 0u8;
            for b in 0..self.bins_per_channel {
                let offset_hz = (slot.frequency_hz - spur_line_hz)
                    + ((b as isize - (self.bins_per_channel as isize / 2)) as f64) * fine_hz;
                if offset_hz.abs() <= SPUR_REACH_HZ {
                    mask |= 1u16 << b;
                    count += 1;
                }
            }
            if count as usize > self.bins_per_channel / 2 {
                mask = 0;
                count = 0;
            }
            slot.spur_hit_mask = mask;
            slot.spur_hit_count = count;
        }

        self.hann_osc = if ppm.abs() > 1e-6 {
            let offset_hz = (self.center_freq_hz as f64) * (ppm as f64) * 1e-6;
            Some(
                self.hann_real
                    .iter()
                    .enumerate()
                    .map(|(i, &window)| {
                        let angle =
                            -2.0 * PI * offset_hz * (i as f64) / (self.sample_rate_hz as f64);
                        let (sin, cos) = angle.sin_cos();
                        Complex32::new(window * (cos as f32), window * (sin as f32))
                    })
                    .collect(),
            )
        } else {
            None
        };
        Ok(())
    }

    #[inline]
    pub const fn max_frames(&self) -> usize {
        self.max_frames
    }

    #[inline]
    pub fn chan_power_matrix(&self) -> &[f32] {
        &self.chan_power
    }

    #[inline]
    pub fn slot_floors(&self) -> &[f32] {
        &self.slot_floors
    }

    #[inline]
    pub fn slots(&self) -> &[ChannelSlot] {
        &self.slots
    }

    #[inline]
    pub const fn n_fft(&self) -> usize {
        self.n_fft
    }

    #[inline]
    pub const fn frame_s(&self) -> f32 {
        self.frame_s
    }

    #[inline]
    pub const fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    #[inline]
    pub const fn center_freq_hz(&self) -> u64 {
        self.center_freq_hz
    }

    #[inline]
    pub const fn ppm(&self) -> f32 {
        self.ppm
    }

    /// Estimate mean DC offset over up to 16 evenly spaced `n_fft` stretches (exact `rtl_split.py:177`
    /// zero-on-raster-bins property so on-raster TETRA carriers never bias the DC estimate).
    fn estimate_window_dc(&self, iq: &[Complex32]) -> Complex32 {
        let total = iq.len();
        if total < self.n_fft {
            return Complex32::new(0.0, 0.0);
        }
        const DC_BLOCKS: usize = 16;
        let blocks = (total / self.n_fft).min(DC_BLOCKS).max(1);
        let span = total - self.n_fft;
        let mut sum_re = 0.0f64;
        let mut sum_im = 0.0f64;
        let mut count = 0usize;

        for b in 0..blocks {
            let start = if blocks <= 1 {
                0
            } else {
                (b * span) / (blocks - 1)
            };
            for &s in &iq[start..start + self.n_fft] {
                sum_re += s.re as f64;
                sum_im += s.im as f64;
            }
            count += self.n_fft;
        }
        let inv = 1.0 / (count as f64);
        Complex32::new((sum_re * inv) as f32, (sum_im * inv) as f32)
    }

    /// Run Stage 1 block-FFT channelization, P25 noise-floor estimation, burst-duration
    /// gating (`[4.0 ms, 58.67 ms]`), own-window filtering, and lazy P90 occupancy checks.
    ///
    /// Writes candidates into pre-allocated `out_candidates` and returns `(num_frames, median_floor_dbfs)`.
    /// Performs **zero heap allocations** for all windows `<= max_window_samples` (apart from small
    /// candidate interval vectors when a genuine RF burst occurs).
    pub fn scan_window(
        &mut self,
        iq: &[Complex32],
        threshold_db: f32,
        own_range_s: Option<(f32, f32)>,
        remove_dc: bool,
        out_candidates: &mut Vec<EnergyCandidate>,
    ) -> (usize, f32) {
        out_candidates.clear();
        let step_samples = self.pair_frames * self.n_fft;
        let n_frames = (iq.len() / step_samples).min(self.max_frames);
        if n_frames == 0 {
            return (0, -120.0);
        }

        let dc = if remove_dc {
            self.estimate_window_dc(iq)
        } else {
            Complex32::new(0.0, 0.0)
        };

        let inv_pair = 1.0 / (self.pair_frames as f32);
        let n_slots = self.slots.len();
        let bpc = self.bins_per_channel;
        let max_f = self.max_frames;

        // 1) Stream L1-cache-sized `pair_frames * n_fft` blocks through rustfft
        for col in 0..n_frames {
            self.pair_bin_acc.fill(0.0);
            let col_base = col * step_samples;

            for sub in 0..self.pair_frames {
                let src = &iq[col_base + sub * self.n_fft..col_base + (sub + 1) * self.n_fft];

                // Fused DC-subtract + Hann window (+ optional PPM oscillator) in 1 SIMD pass
                if let Some(osc) = &self.hann_osc {
                    for ((dst, &s), &w_osc) in
                        self.fft_buf.iter_mut().zip(src.iter()).zip(osc.iter())
                    {
                        let sr = s.re - dc.re;
                        let si = s.im - dc.im;
                        dst.re = sr * w_osc.re - si * w_osc.im;
                        dst.im = sr * w_osc.im + si * w_osc.re;
                    }
                } else {
                    for ((dst, &s), &w) in self
                        .fft_buf
                        .iter_mut()
                        .zip(src.iter())
                        .zip(self.hann_real.iter())
                    {
                        dst.re = (s.re - dc.re) * w;
                        dst.im = (s.im - dc.im) * w;
                    }
                }

                self.fft
                    .process_with_scratch(&mut self.fft_buf, &mut self.fft_scratch);

                for (acc, c) in self.pair_bin_acc.iter_mut().zip(self.fft_buf.iter()) {
                    *acc += (c.re * c.re + c.im * c.im) * inv_pair;
                }
            }

            // Sum each monitored channel's `bins_per_channel` fine bins into contiguous row storage
            for slot_idx in 0..n_slots {
                let bins = &self.slots[slot_idx].bins;
                let fine_base = (slot_idx * max_f + col) * bpc;
                let mut ch_sum = 0.0f32;
                for (o, &bin_idx) in bins.iter().enumerate() {
                    let p = self.pair_bin_acc[bin_idx];
                    self.fine_power[fine_base + o] = p;
                    ch_sum += p;
                }
                self.chan_power[slot_idx * max_f + col] = ch_sum;
            }
        }

        // 1b) Slot17 1.10.0 `quiet_line`: remove steady 384.000 MHz Airspy internal clock line
        // from L159 & L160 fine bins when those bins sit >= 4.0x above the rest of the channel all window long.
        if self.quiet_clock_line && n_frames >= 4 {
            self.apply_quiet_clock_line(n_frames);
        }

        // 2) Per-channel P25 noise floor & energy run gate
        let thr_mult = 10.0f32.powf(threshold_db * 0.1);
        let mut floor_sum = 0.0f32;
        let mut floor_count = 0usize;

        for slot_idx in 0..n_slots {
            if self.slots[slot_idx].spur_masked {
                continue;
            }
            let row_start = slot_idx * max_f;
            let row = &self.chan_power[row_start..row_start + n_frames];

            self.pct_scratch.clear();
            self.pct_scratch.extend_from_slice(row);
            let floor = percentile_in_place(&mut self.pct_scratch, 0.25);
            self.slot_floors[slot_idx] = floor;
            floor_sum += floor;
            floor_count += 1;

            let gate_thr = floor * thr_mult;

            // Fast check: any frame above threshold before scanning runs
            let mut max_p = 0.0f32;
            for &p in row {
                if p > max_p {
                    max_p = p;
                }
            }
            if max_p <= gate_thr {
                continue;
            }

            // Find contiguous runs `p > gate_thr` keeping `dur in [min_burst_s, MAX_BURST_S]` and `own`
            self.runs_scratch.clear();
            let mut run_start: Option<usize> = None;
            for (c_idx, &p) in row.iter().enumerate() {
                if p > gate_thr {
                    if run_start.is_none() {
                        run_start = Some(c_idx);
                    }
                } else if let Some(s) = run_start.take() {
                    self.runs_scratch.push((s, c_idx));
                }
            }
            if let Some(s) = run_start.take() {
                self.runs_scratch.push((s, n_frames));
            }

            let mut valid_intervals = [(0.0f32, 0.0f32); MAX_CANDIDATE_INTERVALS];
            let mut num_intervals = 0usize;
            for &(rs, re) in &self.runs_scratch {
                let start_s = (rs as f32) * self.frame_s;
                let dur_s = ((re - rs) as f32) * self.frame_s;
                if dur_s < self.min_burst_s || dur_s > MAX_BURST_S {
                    continue;
                }
                if let Some((own_lo, own_hi)) = own_range_s {
                    if start_s < own_lo || start_s >= own_hi {
                        continue;
                    }
                }
                if num_intervals < MAX_CANDIDATE_INTERVALS {
                    valid_intervals[num_intervals] = (start_s, start_s + dur_s);
                    num_intervals += 1;
                }
            }
            if num_intervals == 0 {
                continue;
            }

            // Lazy occupied-bandwidth gate (`>= 4600 Hz`) ONLY evaluated on candidate channels!
            let occ_hz = self.compute_channel_occupancy_hz(slot_idx, n_frames);
            if occ_hz.is_finite() && occ_hz < MIN_OCCUPANCY_HZ {
                continue;
            }

            let peak_snr_db = 10.0 * (max_p / floor.max(1e-30)).log10();
            let peak_rssi_dbfs = 10.0 * ((max_p * self.power_to_fs_scale).max(1e-20)).log10();
            let slot = &self.slots[slot_idx];

            out_candidates.push(EnergyCandidate {
                slot_index: slot_idx,
                tetra_channel: slot.tetra_channel,
                frequency_hz: slot.frequency_hz,
                tuning_hz: slot.tuning_hz,
                band_edge: slot.band_edge,
                air_channel: slot.air_channel,
                floor_power: floor,
                peak_snr_db,
                peak_rssi_dbfs,
                occupied_bw_hz: occ_hz,
                intervals_s: valid_intervals,
                num_intervals,
            });
        }

        let mean_floor = if floor_count > 0 {
            floor_sum / (floor_count as f32)
        } else {
            1e-20
        };
        let floor_dbfs = 10.0 * ((mean_floor * self.power_to_fs_scale).max(1e-20)).log10();

        (n_frames, floor_dbfs)
    }

    /// Recompute reliable peak SNR (dB above channel P25 floor) and RSSI (dBFS) over the
    /// exact matched burst interval `[start_s, stop_s)` (matching `pipeline.attribute_match`).
    pub fn measure_interval_strength(
        &self,
        slot_index: usize,
        n_frames: usize,
        floor_power: f32,
        start_s: f32,
        stop_s: f32,
    ) -> (f32, f32) {
        let lo = ((start_s / self.frame_s).floor().max(0.0) as usize).min(n_frames.saturating_sub(1));
        let hi = (((stop_s / self.frame_s).ceil() as usize).max(lo + 1)).min(n_frames);
        let row_base = slot_index * self.max_frames;
        let mut max_p = 0.0f32;
        for &p in &self.chan_power[row_base + lo..row_base + hi] {
            if p > max_p {
                max_p = p;
            }
        }
        let snr_db = 10.0 * (max_p / floor_power.max(1e-30)).log10();
        let rssi_dbfs = 10.0 * ((max_p * self.power_to_fs_scale).max(1e-20)).log10();
        (snr_db, rssi_dbfs)
    }

    /// Find short, strong tone-like runs before the standard 4 ms burst-duration gate.
    pub fn find_pulse_candidates(
        &mut self,
        n_frames: usize,
        own_range_s: Option<(f32, f32)>,
        win_start_s: f64,
        due: &[DuePulse],
        out: &mut Vec<PulseCandidate>,
    ) {
        const EXPECTED_OFFSET_HZ: f64 = -2_250.0;
        const SEARCH_HALF_WIDTH_HZ: f64 = 3_500.0;
        const MIN_GATE_DB: f32 = 10.0;
        const FOLLOW_GATE_DB: f32 = 9.0;
        const MIN_RUN_S: f32 = 0.0012;
        const MAX_RUN_S: f32 = 0.0040;
        const MAX_PULSE_CANDIDATES: usize = 48;

        out.clear();
        if n_frames == 0 || self.bins_per_channel == 0 {
            return;
        }
        let bpc = self.bins_per_channel;
        let fine_hz = CHANNEL_SPACING_HZ / (bpc as f64);
        let max_f = self.max_frames;

        for (slot_index, slot) in self.slots.iter().enumerate() {
            if slot.spur_masked {
                continue;
            }
            let channel_floor = self.slot_floors[slot_index].max(1e-30);
            let row_base = slot_index * max_f;
            for bin in 0..bpc {
                let offset_hz = (bin as isize - (bpc as isize / 2)) as f64 * fine_hz;
                let known_tone = due
                    .iter()
                    .filter(|item| item.channel == slot.tetra_channel)
                    .filter_map(|item| item.tone_hz)
                    .filter(|tone| (offset_hz - *tone as f64).abs() <= fine_hz * 0.75)
                    .next();
                let in_blind_search =
                    (offset_hz - EXPECTED_OFFSET_HZ).abs() <= SEARCH_HALF_WIDTH_HZ + fine_hz * 0.5;
                if known_tone.is_none() && !in_blind_search {
                    continue;
                }

                self.pct_scratch.clear();
                self.pct_scratch.extend((0..n_frames).map(|col| {
                    self.fine_power[(slot_index * max_f + col) * bpc + bin]
                }));
                let bin_floor = percentile_in_place(&mut self.pct_scratch, 0.25).max(1e-30);
                let normal_threshold = bin_floor * 10.0f32.powf(MIN_GATE_DB * 0.1);
                let follow_threshold = bin_floor * 10.0f32.powf(FOLLOW_GATE_DB * 0.1);
                let mut run_start: Option<usize> = None;
                for col in 0..=n_frames {
                    let fine_power = if col < n_frames {
                        self.fine_power[(slot_index * max_f + col) * bpc + bin]
                    } else {
                        0.0
                    };
                    let relative_s = col as f32 * self.frame_s;
                    let due_here = due.iter().any(|item| {
                        item.channel == slot.tetra_channel
                            && item.tone_hz.map_or(true, |tone| {
                                (offset_hz - tone as f64).abs() <= fine_hz * 0.75
                            })
                            && (relative_s - (item.at_s - win_start_s) as f32).abs() <= 0.0045
                    });
                    let threshold = if due_here {
                        follow_threshold
                    } else {
                        normal_threshold
                    };
                    if fine_power >= threshold {
                        if run_start.is_none() {
                            run_start = Some(col);
                        }
                    } else if let Some(start) = run_start.take() {
                        let duration_s = (col - start) as f32 * self.frame_s;
                        let start_s = start as f32 * self.frame_s;
                        let stop_s = col as f32 * self.frame_s;
                        if !(MIN_RUN_S..=MAX_RUN_S).contains(&duration_s) {
                            continue;
                        }
                        if own_range_s.map_or(false, |(lo, hi)| {
                            stop_s < lo - 0.0045 || start_s >= hi + 0.0045
                        }) {
                            continue;
                        }
                        let middle_s = (start_s + stop_s) * 0.5;
                        let followed_train_id = due
                            .iter()
                            .filter(|item| {
                                let expected = item.at_s - win_start_s;
                                item.channel == slot.tetra_channel
                                    && (middle_s as f64 - expected).abs() <= 0.0025
                                    && item.tone_hz.map_or(true, |tone| {
                                        (tone as f64 - offset_hz).abs() <= fine_hz * 0.75
                                    })
                            })
                            .min_by(|a, b| {
                                let a_dt = (a.at_s - win_start_s - middle_s as f64).abs();
                                let b_dt = (b.at_s - win_start_s - middle_s as f64).abs();
                                a_dt.total_cmp(&b_dt)
                            })
                            .map(|item| item.train_id);
                        let pulse_peak = self.chan_power[row_base + (start..col).max_by(|a, b| {
                            self.chan_power[row_base + *a]
                                .total_cmp(&self.chan_power[row_base + *b])
                        }).unwrap_or(start)];
                        let candidate = PulseCandidate {
                            slot_index,
                            tetra_channel: slot.tetra_channel,
                            frequency_hz: slot.frequency_hz,
                            tuning_hz: slot.tuning_hz,
                            start_s,
                            stop_s,
                            floor_power: channel_floor,
                            peak_snr_db: 10.0 * (pulse_peak.max(channel_floor) / channel_floor).log10(),
                            followed_train_id,
                        };
                        if out.len() < MAX_PULSE_CANDIDATES {
                            out.push(candidate);
                        } else if let Some((weakest_idx, weakest)) = out
                            .iter()
                            .enumerate()
                            .min_by(|(_, a), (_, b)| a.peak_snr_db.total_cmp(&b.peak_snr_db))
                        {
                            if candidate.peak_snr_db > weakest.peak_snr_db {
                                out[weakest_idx] = candidate;
                            }
                        }
                    }
                }
            }
        }
        out.sort_unstable_by(|a, b| b.peak_snr_db.total_cmp(&a.peak_snr_db));
        out.truncate(MAX_PULSE_CANDIDATES);
    }

    /// Compute occupied bandwidth over the channel's top-10% busiest frames (`_occupancy_hz`).
    fn compute_channel_occupancy_hz(&mut self, slot_idx: usize, n_frames: usize) -> f32 {
        let bpc = self.bins_per_channel;
        let fine_hz = (CHANNEL_SPACING_HZ as f32) / (bpc as f32);
        if n_frames < 4 {
            return (bpc as f32) * fine_hz;
        }

        let row_start = slot_idx * self.max_frames;
        self.pct_scratch.clear();
        self.pct_scratch
            .extend_from_slice(&self.chan_power[row_start..row_start + n_frames]);
        let p90 = percentile_in_place(&mut self.pct_scratch, 0.90);

        self.mean_fine_scratch.fill(0.0);
        let mut busy_count = 0usize;
        for col in 0..n_frames {
            if self.chan_power[row_start + col] > p90 {
                let fine_base = (slot_idx * self.max_frames + col) * bpc;
                for o in 0..bpc {
                    self.mean_fine_scratch[o] += self.fine_power[fine_base + o];
                }
                busy_count += 1;
            }
        }
        if busy_count == 0 {
            return (bpc as f32) * fine_hz;
        }

        let inv_busy = 1.0 / (busy_count as f32);
        let mut ped = f32::INFINITY;
        for v in &mut self.mean_fine_scratch {
            *v *= inv_busy;
            if *v < ped {
                ped = *v;
            }
        }

        let mut peak = 1e-30f32;
        for v in &mut self.mean_fine_scratch {
            *v = (*v - ped).max(0.0);
            if *v > peak {
                peak = *v;
            }
        }

        let half_peak = 0.5 * peak;
        let occupied_bins = self
            .mean_fine_scratch
            .iter()
            .filter(|&&v| v > half_peak)
            .count();
        (occupied_bins as f32) * fine_hz
    }

    /// Zero-alloc port of `channelize.py:quiet_line` (Slot17 1.10.0):
    /// Replaces fine bins touched by the `384.000 MHz` Airspy clock harmonic with the mean of the
    /// channel's untouched bins in every frame, *only* when the P25 of `max(hit_bins)` exceeds
    /// `4.0 * P25(mean(rest_bins))` across the whole window.
    fn apply_quiet_clock_line(&mut self, n_frames: usize) {
        let bpc = self.bins_per_channel;
        let max_f = self.max_frames;
        let n_slots = self.slots.len();

        for slot_idx in 0..n_slots {
            let hit_mask = self.slots[slot_idx].spur_hit_mask;
            let hit_cnt = self.slots[slot_idx].spur_hit_count as usize;
            if hit_mask == 0 || hit_cnt == 0 || hit_cnt >= bpc {
                continue;
            }
            let rest_cnt = (bpc - hit_cnt) as f32;
            let inv_rest = 1.0 / rest_cnt;

            self.pct_scratch.clear();
            self.pct_scratch_b.clear();

            for col in 0..n_frames {
                let fine_base = (slot_idx * max_f + col) * bpc;
                let mut max_hit = 0.0f32;
                let mut rest_sum = 0.0f32;
                for o in 0..bpc {
                    let v = self.fine_power[fine_base + o];
                    if (hit_mask & (1u16 << o)) != 0 {
                        if v > max_hit {
                            max_hit = v;
                        }
                    } else {
                        rest_sum += v;
                    }
                }
                self.pct_scratch.push(max_hit);
                self.pct_scratch_b.push(rest_sum * inv_rest);
            }

            let p25_hit = percentile_in_place(&mut self.pct_scratch, 0.25);
            let p25_rest = percentile_in_place(&mut self.pct_scratch_b, 0.25);

            if p25_hit > SPUR_PRESENT_RATIO * p25_rest {
                let row_start = slot_idx * max_f;
                for col in 0..n_frames {
                    let fine_base = (slot_idx * max_f + col) * bpc;
                    let mut rest_sum = 0.0f32;
                    for o in 0..bpc {
                        if (hit_mask & (1u16 << o)) == 0 {
                            rest_sum += self.fine_power[fine_base + o];
                        }
                    }
                    let rest_mean = rest_sum * inv_rest;
                    let mut new_ch_sum = rest_sum;
                    for o in 0..bpc {
                        if (hit_mask & (1u16 << o)) != 0 {
                            self.fine_power[fine_base + o] = rest_mean;
                            new_ch_sum += rest_mean;
                        }
                    }
                    self.chan_power[row_start + col] = new_ch_sum;
                }
            }
        }
    }
}
