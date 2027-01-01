use std::f32::consts::{FRAC_1_SQRT_2, PI};

use num_complex::Complex32;
use serde::{Deserialize, Serialize};

/// TETRA symbol rate (18 ksym/s, ETSI EN 300 392-2).
pub const SYMBOL_RATE: f32 = 18_000.0;
/// Samples per symbol in the matched-filter timing search (8 phases -> 144 kHz).
pub const SPS: usize = 8;
/// Matched-filter baseband rate (`18_000 * 8 = 144_000 Hz`).
pub const PHY_FS: f32 = (SYMBOL_RATE as usize * SPS) as f32;
/// Intermediate narrowband channel rate (`75_000 Hz`, matching Slot17 `.c64` snippets).
pub const CHANNEL_FS: f32 = 75_000.0;
/// TETRA channel spacing (`25 kHz`).
pub const CHANNEL_SPACING_HZ: f64 = 25_000.0;
/// Root-Raised-Cosine rolloff factor ($\alpha = 0.35$).
pub const RRC_ALPHA: f32 = 0.35;
/// Root-Raised-Cosine filter span in symbols (`8 * 8 + 1 = 65` taps).
pub const RRC_SPAN_SYMBOLS: usize = 8;
/// Exact TETRA slot duration (`255 / 18_000 = 14.166667 ms`).
pub const SLOT_S: f32 = 255.0 / SYMBOL_RATE;
/// Exact TETRA TDMA 4-slot frame duration (`56.666668 ms`).
pub const FRAME_S: f32 = 4.0 * SLOT_S;

/// Uplink channel 0 center frequency (`380.0125 MHz`).
pub const BASE_UPLINK_HZ: f64 = 380_012_500.0;
/// Downlink channel 0 center frequency (`390.0125 MHz`).
pub const BASE_DOWNLINK_HZ: f64 = 390_012_500.0;
/// Total channels in a 5 MHz TETRA band (`0..200`).
pub const TOTAL_TETRA_CHANNELS: usize = 200;

/// Known internal receiver clock harmonic spur (`8 * 48 MHz = 384.000 MHz`).
/// Since Slot17 1.10.0, channels L159 (`383.9875 MHz`) and L160 (`384.0125 MHz`) are NO LONGER
/// blacklisted; instead, `Channelizer::quiet_clock_line()` excises the narrow 384.000 MHz line
/// in fine FFT bins when present (`SPUR_PRESENT = 4.0x`) so real TETRA traffic on L159/L160 is heard!
pub const SPUR_LINE_HZ: f64 = 384_000_000.0;
pub const SPUR_REACH_HZ: f64 = 6_900.0;
pub const SPUR_PRESENT_RATIO: f32 = 4.0;
pub const SPUR_BLACKLIST_HZ: [f64; 0] = [];
pub const SPUR_GUARD_HZ: f64 = 6_000.0;

/// Air-ground-air emergency channels (`384.750 - 385.000 MHz`, channels 190..=199).
pub const AIR_BAND_LOW_HZ: f64 = 384_750_000.0;
pub const AIR_BAND_HIGH_HZ: f64 = 385_000_000.0;

// --- ETSI EN 300 392-2 V3.2.1 §9.4.4.3.2/3/5 public training sequences ---
pub const CUB_BITS: &str = "100111010000111010011101000011"; // 30 bits -> 15 diff symbols
pub const NUB1_BITS: &str = "1101000011101001110100"; // 22 bits -> 11 diff symbols
pub const NUB2_BITS: &str = "0111101001000011011110"; // 22 bits -> 11 diff symbols

/// Symbol offsets relative to training start for ETSI §9.4.4.3.5 NUB tail transitions (`11, 00`).
pub const NUB_TAIL_OFFSETS: [isize; 3] = [-109, 119, 120];

// --- PHY acceptance thresholds (identical to Slot17 p0/phy.py) ---
pub const MIN_COHERENCE: f32 = 0.15;
pub const STANDARD_COHERENCE: f32 = 0.35;
pub const WEAK_CUB_COHERENCE: f32 = 0.30;
pub const WEAK_CUB_CLEAN_COHERENCE: f32 = 0.20;
pub const WEAK_CUB_CLEAN_CORR: f32 = 0.90;
pub const WEAK_CUB_CLEAN_MAX_DEG: f32 = 35.0;
pub const WEAK_NUB_COHERENCE: f32 = 0.15;

pub const COHERENT_NUM_FREQS: usize = 21; // -1500..=+1500 Hz in 150 Hz steps

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum TrainingKind {
    Cub,
    Nub1,
    Nub2,
}

impl TrainingKind {
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Cub => "cub",
            Self::Nub1 => "nub1",
            Self::Nub2 => "nub2",
        }
    }

    #[inline]
    pub const fn diff_len(self) -> usize {
        match self {
            Self::Cub => 15,
            Self::Nub1 | Self::Nub2 => 11,
        }
    }

    #[inline]
    pub const fn coherent_len(self) -> usize {
        self.diff_len() + 1
    }

    #[inline]
    pub const fn word_limits(self) -> (f32, usize) {
        match self {
            Self::Cub => (0.82, 1),
            Self::Nub1 | Self::Nub2 => (0.88, 0),
        }
    }

    #[inline]
    pub const fn coherent_limit(self) -> f32 {
        match self {
            Self::Cub => 0.899,
            Self::Nub1 | Self::Nub2 => 0.88,
        }
    }

    #[inline]
    pub const fn bits(self) -> &'static str {
        match self {
            Self::Cub => CUB_BITS,
            Self::Nub1 => NUB1_BITS,
            Self::Nub2 => NUB2_BITS,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MatchRule {
    Standard,
    Weak,
    Coherent,
}

impl MatchRule {
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Standard => "standard",
            Self::Weak => "weak",
            Self::Coherent => "coherent",
        }
    }
}

/// Evaluate acceptance rule for a differential training hypothesis (before NUB tail check).
#[inline]
pub fn matching_rule(
    kind: TrainingKind,
    coherence: f32,
    corr: f32,
    errors: usize,
    worst_deg: f32,
) -> Option<MatchRule> {
    let (limit, allowed) = kind.word_limits();
    let word_ok = corr >= limit && errors <= allowed;
    if word_ok && coherence >= STANDARD_COHERENCE {
        return Some(MatchRule::Standard);
    }
    match kind {
        TrainingKind::Cub => {
            if word_ok && coherence >= WEAK_CUB_COHERENCE {
                return Some(MatchRule::Weak);
            }
            if coherence >= WEAK_CUB_CLEAN_COHERENCE
                && corr >= WEAK_CUB_CLEAN_CORR
                && errors == 0
                && worst_deg <= WEAK_CUB_CLEAN_MAX_DEG
            {
                return Some(MatchRule::Weak);
            }
            None
        }
        TrainingKind::Nub1 | TrainingKind::Nub2 => {
            if word_ok && coherence >= WEAK_NUB_COHERENCE {
                Some(MatchRule::Weak)
            } else {
                None
            }
        }
    }
}

/// Map dibit `(b0, b1)` (`0..=1` each) to its $\pi/4$-DQPSK phase change in radians.
#[inline]
pub fn dibit_phase_rad(b0: u8, b1: u8) -> f32 {
    match ((b0 & 1) << 1) | (b1 & 1) {
        0b00 => PI * 0.25,
        0b01 => PI * 0.75,
        0b10 => -PI * 0.25,
        _ => -PI * 0.75,
    }
}

/// Map dibit `(b0, b1)` directly to its exact unit complex step $e^{j\Delta\phi}$.
#[inline]
pub const fn dibit_step(b0: u8, b1: u8) -> Complex32 {
    match ((b0 & 1) << 1) | (b1 & 1) {
        0b00 => Complex32::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2),
        0b01 => Complex32::new(-FRAC_1_SQRT_2, FRAC_1_SQRT_2),
        0b10 => Complex32::new(FRAC_1_SQRT_2, -FRAC_1_SQRT_2),
        _ => Complex32::new(-FRAC_1_SQRT_2, -FRAC_1_SQRT_2),
    }
}

/// Precomputed `f32` templates for differential, tail, and coherent recognition,
/// plus the 65-tap unit-energy Root-Raised-Cosine matched filter.
#[derive(Debug, Clone)]
pub struct TetraTables {
    /// Unit-energy RRC filter taps (`65` taps at `SPS = 8`, $\alpha = 0.35$).
    pub rrc_taps_8: Vec<f32>,
    /// Conjugated differential training templates $\overline{t[m]}$.
    pub cub_diff_conj: [Complex32; 15],
    pub nub1_diff_conj: [Complex32; 11],
    pub nub2_diff_conj: [Complex32; 11],
    /// Conjugated expected NUB tail transitions (`[PHASE[0], PHASE[3], PHASE[0]]^*`).
    pub nub_tail_conj: [Complex32; 3],
    /// Coherent frequency grid (`-1500.0 ..= +1500.0 Hz`, step `150.0 Hz`).
    pub coherent_freqs_hz: [f32; COHERENT_NUM_FREQS],
    /// Conjugated & frequency-rotated coherent references `[freq_idx][sym_idx]`.
    pub cub_coh_ref: [[Complex32; 16]; COHERENT_NUM_FREQS],
    pub nub1_coh_ref: [[Complex32; 12]; COHERENT_NUM_FREQS],
    pub nub2_coh_ref: [[Complex32; 12]; COHERENT_NUM_FREQS],
    /// Per-frequency single-symbol rotation $e^{-j 2\pi f / R_{\text{sym}}}$ for coherent tail checks.
    pub coherent_step_rot: [Complex32; COHERENT_NUM_FREQS],
}

impl Default for TetraTables {
    fn default() -> Self {
        Self::new()
    }
}

impl TetraTables {
    pub fn new() -> Self {
        let rrc_taps_8 = design_rrc_taps(SPS, RRC_SPAN_SYMBOLS, RRC_ALPHA);

        let cub_t = parse_template::<15>(CUB_BITS);
        let nub1_t = parse_template::<11>(NUB1_BITS);
        let nub2_t = parse_template::<11>(NUB2_BITS);

        let cub_diff_conj = cub_t.map(|c| c.conj());
        let nub1_diff_conj = nub1_t.map(|c| c.conj());
        let nub2_diff_conj = nub2_t.map(|c| c.conj());

        let nub_tail_conj = [
            dibit_step(0, 0).conj(),
            dibit_step(1, 1).conj(),
            dibit_step(0, 0).conj(),
        ];

        let mut coherent_freqs_hz = [0.0f32; COHERENT_NUM_FREQS];
        let mut coherent_step_rot = [Complex32::new(1.0, 0.0); COHERENT_NUM_FREQS];
        for (idx, f_slot) in coherent_freqs_hz.iter_mut().enumerate() {
            let f = -1500.0 + (idx as f32) * 150.0;
            *f_slot = f;
            let ang = -2.0 * PI * f / SYMBOL_RATE;
            let (s, c) = ang.sin_cos();
            coherent_step_rot[idx] = Complex32::new(c, s);
        }

        let cub_coh_ref = build_coherent_ref::<15, 16>(&cub_t, &coherent_freqs_hz);
        let nub1_coh_ref = build_coherent_ref::<11, 12>(&nub1_t, &coherent_freqs_hz);
        let nub2_coh_ref = build_coherent_ref::<11, 12>(&nub2_t, &coherent_freqs_hz);

        Self {
            rrc_taps_8,
            cub_diff_conj,
            nub1_diff_conj,
            nub2_diff_conj,
            nub_tail_conj,
            coherent_freqs_hz,
            cub_coh_ref,
            nub1_coh_ref,
            nub2_coh_ref,
            coherent_step_rot,
        }
    }

    #[inline]
    pub fn diff_conj(&self, kind: TrainingKind) -> &[Complex32] {
        match kind {
            TrainingKind::Cub => &self.cub_diff_conj,
            TrainingKind::Nub1 => &self.nub1_diff_conj,
            TrainingKind::Nub2 => &self.nub2_diff_conj,
        }
    }
}

fn parse_template<const N: usize>(bits: &str) -> [Complex32; N] {
    let bytes = bits.as_bytes();
    assert_eq!(bytes.len(), N * 2);
    let mut out = [Complex32::new(0.0, 0.0); N];
    for i in 0..N {
        let b0 = bytes[2 * i] - b'0';
        let b1 = bytes[2 * i + 1] - b'0';
        out[i] = dibit_step(b0, b1);
    }
    out
}

fn build_coherent_ref<const N: usize, const M: usize>(
    diff_t: &[Complex32; N],
    freqs: &[f32; COHERENT_NUM_FREQS],
) -> [[Complex32; M]; COHERENT_NUM_FREQS] {
    assert_eq!(M, N + 1);
    // Cumulative symbol reference r[0] = 1, r[k+1] = r[k] * diff_t[k] (in f64 for clean table init)
    let mut r_angle = [0.0f64; M];
    let mut acc = 0.0f64;
    for k in 0..N {
        acc += (diff_t[k].im as f64).atan2(diff_t[k].re as f64);
        r_angle[k + 1] = acc;
    }

    let mut table = [[Complex32::new(0.0, 0.0); M]; COHERENT_NUM_FREQS];
    for (f_idx, &f_hz) in freqs.iter().enumerate() {
        for k in 0..M {
            // conj(r[k]) * exp(-2j * pi * f * k / SYMBOL_RATE)
            let total_phase =
                -r_angle[k] - 2.0 * std::f64::consts::PI * (f_hz as f64) * (k as f64) / 18_000.0;
            let (s, c) = total_phase.sin_cos();
            table[f_idx][k] = Complex32::new(c as f32, s as f32);
        }
    }
    table
}

/// Design a unit-energy Root-Raised-Cosine FIR impulse response ($\sum h_i^2 = 1$).
/// Matches `tetra_gen.rrc_taps(sps, span_symbols, alpha)` in `Slot17-main`.
pub fn design_rrc_taps(sps: usize, span_symbols: usize, alpha: f32) -> Vec<f32> {
    let half = (span_symbols * sps) as isize / 2;
    let len = (2 * half + 1) as usize;
    let mut taps = vec![0.0f64; len];
    let a = alpha as f64;
    let pi = std::f64::consts::PI;

    for (idx, slot) in taps.iter_mut().enumerate() {
        let n = idx as isize - half;
        let ti = (n as f64) / (sps as f64);
        *slot = if ti.abs() < 1e-12 {
            1.0 - a + 4.0 * a / pi
        } else if (ti.abs() - 1.0 / (4.0 * a)).abs() < 1e-12 {
            (a / std::f64::consts::SQRT_2)
                * ((1.0 + 2.0 / pi) * (pi / (4.0 * a)).sin()
                    + (1.0 - 2.0 / pi) * (pi / (4.0 * a)).cos())
        } else {
            let num =
                (pi * ti * (1.0 - a)).sin() + 4.0 * a * ti * (pi * ti * (1.0 + a)).cos();
            let den = pi * ti * (1.0 - (4.0 * a * ti).powi(2));
            num / den
        };
    }

    let norm = taps.iter().map(|v| v * v).sum::<f64>().sqrt();
    taps.into_iter().map(|v| (v / norm) as f32).collect()
}

/// Return the ETSI TETRA raster base (`380.0125 MHz` uplink or `390.0125 MHz` downlink).
#[inline]
pub fn raster_base_hz(center_freq_hz: u64) -> f64 {
    if center_freq_hz > 387_000_000 {
        BASE_DOWNLINK_HZ
    } else {
        BASE_UPLINK_HZ
    }
}

/// True if `freq_hz` sits on a known internal receiver clock spur.
#[inline]
pub fn is_blacklisted_spur(freq_hz: f64) -> bool {
    SPUR_BLACKLIST_HZ
        .iter()
        .any(|&spur| (freq_hz - spur).abs() < SPUR_GUARD_HZ)
}

/// True if `freq_hz` lies in the ECC/DEC/(06)05 air-ground-air sub-band (`384.75 - 385.00 MHz`).
#[inline]
pub fn is_air_channel(freq_hz: f64) -> bool {
    (AIR_BAND_LOW_HZ..AIR_BAND_HIGH_HZ).contains(&freq_hz)
}
