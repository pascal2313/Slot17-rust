use std::f64::consts::PI;

use num_complex::Complex32;

use crate::dsp::simd::{dot_complex, dot_real, dot_real_reversed};
use crate::dsp::tetra::{CHANNEL_FS, PHY_FS};

/// Greatest common divisor for rational polyphase resampling ratios.
#[inline]
pub const fn gcd_usize(mut a: usize, mut b: usize) -> usize {
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a
}

/// Modified Bessel function of the first kind $I_0(x)$ for Kaiser FIR design (startup only).
pub fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0f64;
    let mut term = 1.0f64;
    let half_x_sq = 0.25 * x * x;
    for k in 1..40 {
        term *= half_x_sq / ((k as f64) * (k as f64));
        sum += term;
        if term < sum * 1e-15 {
            break;
        }
    }
    sum
}

/// Design a unit-DC-gain low-pass FIR filter using a Kaiser window, matching
/// `scipy.signal.firwin(num_taps, cutoff_norm, window=("kaiser", beta))`
/// where `cutoff_norm` is normalized to Nyquist (`1.0` = $f_s / 2$).
pub fn design_kaiser_lowpass(num_taps: usize, cutoff_norm: f64, beta: f64) -> Vec<f32> {
    assert!(num_taps % 2 == 1 && num_taps >= 3);
    let half = (num_taps - 1) / 2;
    let half_f = half as f64;
    let inv_i0_beta = 1.0 / bessel_i0(beta);
    let mut taps = vec![0.0f64; num_taps];

    for (i, slot) in taps.iter_mut().enumerate() {
        let m = (i as isize - half as isize) as f64;
        let sinc_arg = cutoff_norm * m;
        let sinc = if sinc_arg.abs() < 1e-12 {
            1.0
        } else {
            (PI * sinc_arg).sin() / (PI * sinc_arg)
        };
        let ratio = if half > 0 { m / half_f } else { 0.0 };
        let win_arg = (1.0 - ratio * ratio).max(0.0).sqrt();
        let win = bessel_i0(beta * win_arg) * inv_i0_beta;
        *slot = cutoff_norm * sinc * win;
    }

    let sum: f64 = taps.iter().sum();
    taps.into_iter().map(|v| (v / sum) as f32).collect()
}

/// Zero-alloc `f32` rational polyphase FIR resampler (`up / down`).
///
/// Pre-decomposes the prototype FIR into `up` contiguous time-reversed phase banks so
/// every output sample is a forward, contiguous `f32` × `Complex32` dot product that
/// LLVM auto-vectorizes cleanly to ARM NEON / AVX2.
#[derive(Debug, Clone)]
pub struct PolyphaseResampler {
    up: usize,
    down: usize,
    half: isize,
    /// Flattened time-reversed taps per phase (`phase * stride .. phase * stride + len`).
    rev_taps: Vec<f32>,
    phase_offsets: Vec<usize>,
    phase_lens: Vec<usize>,
}

impl PolyphaseResampler {
    /// Build a polyphase resampler matching `scipy.signal.resample_poly(x, up, down)`.
    pub fn new(up_raw: usize, down_raw: usize, half_mult: usize, kaiser_beta: f64) -> Self {
        let g = gcd_usize(up_raw, down_raw);
        let up = up_raw / g;
        let down = down_raw / g;
        if up == 1 && down == 1 {
            return Self {
                up: 1,
                down: 1,
                half: 0,
                rev_taps: vec![1.0],
                phase_offsets: vec![0],
                phase_lens: vec![1],
            };
        }

        let max_rate = up.max(down);
        let num_taps = 2 * half_mult * max_rate + 1;
        let mut proto = design_kaiser_lowpass(num_taps, 1.0 / (max_rate as f64), kaiser_beta);
        for h in &mut proto {
            *h *= up as f32;
        }
        Self::from_prototype(up, down, &proto)
    }

    /// Build a polyphase resampler from an explicit odd-length FIR prototype.
    pub fn from_prototype(up: usize, down: usize, proto: &[f32]) -> Self {
        assert!(proto.len() % 2 == 1);
        let half = ((proto.len() - 1) / 2) as isize;
        let mut rev_taps = Vec::with_capacity(proto.len());
        let mut phase_offsets = Vec::with_capacity(up);
        let mut phase_lens = Vec::with_capacity(up);

        for p in 0..up {
            let start = rev_taps.len();
            let count = if p < proto.len() {
                (proto.len() - 1 - p) / up + 1
            } else {
                0
            };
            // Store reversed so `rev_taps[s] = proto[p + (count - 1 - s) * up]`,
            // allowing forward traversal over `input[i0 + 1 - count ..= i0]`.
            for s in 0..count {
                let r = count - 1 - s;
                rev_taps.push(proto[p + r * up]);
            }
            phase_offsets.push(start);
            phase_lens.push(count);
        }

        Self {
            up,
            down,
            half,
            rev_taps,
            phase_offsets,
            phase_lens,
        }
    }

    #[inline]
    pub const fn output_len(&self, input_len: usize) -> usize {
        if input_len == 0 {
            0
        } else {
            (input_len * self.up + self.down - 1) / self.down
        }
    }

    /// Resample `input` into pre-allocated `out`, returning the number of written samples.
    /// Zero heap allocations.
    pub fn process(&self, input: &[Complex32], out: &mut Vec<Complex32>) -> usize {
        let out_n = self.output_len(input.len());
        out.clear();
        if out_n == 0 {
            return 0;
        }
        if self.up == 1 && self.down == 1 {
            out.extend_from_slice(input);
            return out_n;
        }

        let in_len = input.len() as isize;
        let up_i = self.up as isize;
        let down_i = self.down as isize;

        for m in 0..out_n {
            let k = (m as isize) * down_i + self.half;
            let p = k.rem_euclid(up_i) as usize;
            let i0 = k.div_euclid(up_i);
            let len = self.phase_lens[p];
            if len == 0 {
                out.push(Complex32::new(0.0, 0.0));
                continue;
            }
            let taps = &self.rev_taps[self.phase_offsets[p]..self.phase_offsets[p] + len];
            let first_in = i0 + 1 - (len as isize);
            let last_in_excl = i0 + 1;

            // Clamp valid overlap `[lo_in .. hi_in)` into `[0 .. in_len)`
            let lo_in = first_in.max(0);
            let hi_in = last_in_excl.min(in_len);
            if lo_in >= hi_in {
                out.push(Complex32::new(0.0, 0.0));
                continue;
            }

            let tap_start = (lo_in - first_in) as usize;
            let span = (hi_in - lo_in) as usize;
            let x_slice = &input[lo_in as usize..lo_in as usize + span];
            let h_slice = &taps[tap_start..tap_start + span];

            out.push(dot_real::<8>(x_slice, h_slice));
        }

        out_n
    }
}

/// Real-tap symmetric FIR convolution (`mode = "same"`), zero-alloc into `out`.
/// Used for the 65-tap unit-energy RRC matched filter at `144 kHz`.
pub fn convolve_real_same(input: &[Complex32], taps: &[f32], out: &mut Vec<Complex32>) {
    out.clear();
    if input.is_empty() || taps.is_empty() {
        return;
    }
    let n = input.len() as isize;
    let m = taps.len() as isize;
    let half = (m - 1) / 2;

    // symmetric taps (like RRC) satisfy taps[j] == taps[m - 1 - j], so forward dot product is exact!
    for i in 0..n {
        let first_in = i - half;
        let last_in_excl = first_in + m;
        let lo_in = first_in.max(0);
        let hi_in = last_in_excl.min(n);
        let tap_start = (lo_in - first_in) as usize;
        let span = (hi_in - lo_in) as usize;

        let x_slice = &input[lo_in as usize..lo_in as usize + span];
        // For general (even asymmetric) taps, `y[i] = sum_k x[k] * taps[i - k + half]`,
        // so the taps run backwards from `m - 1 - tap_start`.
        let tap_end = (m as usize) - tap_start;
        out.push(dot_real_reversed::<8>(x_slice, &taps[tap_end - span..tap_end]));
    }
}

/// Two-stage Digital Down-Converter (DDC) extracting a `75 kHz` narrowband candidate slice
/// from a wideband IQ window (`6.0 MS/s`, `3.0 MS/s`, `2.56 MS/s`, `2.88 MS/s`, `2.4 MS/s`),
/// plus `75 kHz -> 144 kHz` polyphase resampling for the PHY correlator.
///
/// Matches `examine.tune` / `examine.tune_rational` in `Slot17-main`:
/// - Stage 1 shifts a 31-tap Kaiser ($\beta = 6.0$, `200 kHz` cutoff) FIR onto the target channel
///   so **no full-rate `sin_cos` oscillator** runs at `6 MS/s`, decimating by `8` (or `4` for RTL-SDR)
///   and applying residual fine phase rotation at the decimated rate using `f64` mod-1.0 cycles.
/// - Stage 2 runs a precomputed rational polyphase FIR to exact `75_000 Hz`.
/// - All buffers are pre-allocated once; `extract_75k` performs **zero heap allocations**.
pub struct DdcExtractor {
    input_fs: f64,
    stage1_down: usize,
    stage1_proto: [f32; Self::STAGE1_TAPS],
    stage1_shifted_rev: [Complex32; Self::STAGE1_TAPS],
    stage2: PolyphaseResampler,
    to_phy_144k: PolyphaseResampler,
    stage1_buf: Vec<Complex32>,
}

impl DdcExtractor {
    pub const STAGE1_TAPS: usize = 31;
    pub const STAGE1_CUTOFF_HZ: f64 = 200_000.0;

    pub fn new(sample_rate_hz: u32, max_candidate_samples: usize) -> Self {
        let fs = sample_rate_hz as f64;
        // Choose Stage 1 decimation factor so intermediate rate sits around 600..750 kHz:
        // - 6.0 MS/s -> ÷8 = 750 kHz (then ÷10 -> 75 kHz)
        // - 3.0 MS/s -> ÷4 = 750 kHz (then ÷10 -> 75 kHz)
        // - 2.88 MS/s -> ÷4 = 720 kHz (then 5/48 -> 75 kHz)
        // - 2.56 MS/s -> ÷4 = 640 kHz (then 15/128 -> 75 kHz)
        // - 2.40 MS/s -> ÷4 = 600 kHz (then ÷8 -> 75 kHz)
        let stage1_down = if sample_rate_hz >= 4_800_000 && sample_rate_hz % 8 == 0 {
            8
        } else if sample_rate_hz >= 1_600_000 && sample_rate_hz % 4 == 0 {
            4
        } else {
            1
        };

        let mut stage1_proto = [0.0f32; Self::STAGE1_TAPS];
        let cutoff_norm = (Self::STAGE1_CUTOFF_HZ / (0.5 * fs)).min(0.95);
        let taps_vec = design_kaiser_lowpass(Self::STAGE1_TAPS, cutoff_norm, 6.0);
        stage1_proto.copy_from_slice(&taps_vec);

        let inter_rate = (sample_rate_hz / stage1_down as u32) as usize;
        let out_rate = CHANNEL_FS as usize;
        let stage2 = PolyphaseResampler::new(out_rate, inter_rate, 10, 5.0);

        // 75_000 Hz -> 144_000 Hz = exact ratio 48 / 25
        let to_phy_144k = PolyphaseResampler::new(PHY_FS as usize, CHANNEL_FS as usize, 10, 5.0);

        let stage1_cap = (max_candidate_samples + stage1_down) / stage1_down + 16;

        Self {
            input_fs: fs,
            stage1_down,
            stage1_proto,
            stage1_shifted_rev: [Complex32::new(0.0, 0.0); Self::STAGE1_TAPS],
            stage2,
            to_phy_144k,
            stage1_buf: Vec::with_capacity(stage1_cap),
        }
    }

    #[inline]
    pub fn phy_resampler(&self) -> &PolyphaseResampler {
        &self.to_phy_144k
    }

    /// Shift `target_hz` (relative to `center_hz`) to baseband and decimate to `75_000 Hz`
    /// into pre-allocated `out_75k`. Zero heap allocations.
    pub fn extract_75k(
        &mut self,
        iq_slice: &[Complex32],
        center_hz: f64,
        target_hz: f64,
        out_75k: &mut Vec<Complex32>,
    ) -> usize {
        out_75k.clear();
        if iq_slice.is_empty() {
            return 0;
        }

        // Cycles per input sample in f64 so modulo-1.0 reduction has zero float32 phase drift.
        let df = (target_hz - center_hz) / self.input_fs;
        let half = ((Self::STAGE1_TAPS - 1) / 2) as isize;

        // Pre-modulate the 31 real taps onto the target channel and store time-reversed
        // for forward dot-product convolution:
        // In examine._first_stage: `taps[k] = h[k] * exp(+2j * pi * df * (k - half))`,
        // convolved (`upfirdn`) against `shifted = x[half:]`, so output `m` at center `c = m * down1`
        // computes `sum_{j=0..31} x[c - half + j] * taps[30 - j]`.
        for j in 0..Self::STAGE1_TAPS {
            let k = Self::STAGE1_TAPS - 1 - j;
            let rel = (k as isize - half) as f64;
            let phase = 2.0 * PI * df * rel;
            let (s, c) = phase.sin_cos();
            let h = self.stage1_proto[k];
            self.stage1_shifted_rev[j] = Complex32::new(h * (c as f32), h * (s as f32));
        }

        let n = iq_slice.len();
        let down1 = self.stage1_down;
        let n_stage1 = (n + down1 - 1) / down1;
        self.stage1_buf.clear();

        const PHASOR_RESYNC: usize = 64;
        let df_down = df * (down1 as f64);
        let (step_s, step_c) = (-2.0 * PI * df_down).sin_cos();
        let (mut rot_s, mut rot_c) = (0.0f64, 1.0f64);
        let n_i = n as isize;
        let taps_len_i = Self::STAGE1_TAPS as isize;

        for m in 0..n_stage1 {
            let center = (m * down1) as isize;
            let first = center - half;
            let last_excl = first + taps_len_i;

            let lo = first.max(0);
            let hi = last_excl.min(n_i);

            let mut acc = Complex32::new(0.0, 0.0);
            if lo < hi {
                let tap_off = (lo - first) as usize;
                let span = (hi - lo) as usize;
                let xs = &iq_slice[lo as usize..lo as usize + span];
                let ts = &self.stage1_shifted_rev[tap_off..tap_off + span];
                acc = dot_complex::<8>(xs, ts);
            }

            // Residual fine carrier rotation at the decimated rate. The f64 phasor is recomputed
            // exactly every `PHASOR_RESYNC` outputs, so its rounding error stays far below f32.
            if m % PHASOR_RESYNC == 0 {
                let frac_cycle = (df_down * (m as f64)).rem_euclid(1.0);
                (rot_s, rot_c) = (-2.0 * PI * frac_cycle).sin_cos();
            }
            self.stage1_buf
                .push(acc * Complex32::new(rot_c as f32, rot_s as f32));
            (rot_c, rot_s) = (
                rot_c * step_c - rot_s * step_s,
                rot_c * step_s + rot_s * step_c,
            );
        }

        self.stage2.process(&self.stage1_buf, out_75k)
    }
}
