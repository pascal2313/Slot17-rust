use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::f32::consts::PI;
use std::sync::atomic::{AtomicUsize, Ordering};

use num_complex::Complex32;
use slot17_rust::config::{DspConfig, FileSampleFormat};
use slot17_rust::dsp::channelizer::{Channelizer, EnergyCandidate};
use slot17_rust::dsp::correlator::BurstCorrelator;
use slot17_rust::dsp::ddc::{convolve_real_same, DdcExtractor, PolyphaseResampler};
use slot17_rust::dsp::tetra::{
    design_rrc_taps, dibit_phase_rad, matching_rule, MatchRule, TrainingKind, CHANNEL_FS, FRAME_S,
    RRC_ALPHA, RRC_SPAN_SYMBOLS, SLOT_S, SYMBOL_RATE,
};
use slot17_rust::dsp::DspPipeline;
use slot17_rust::sdr::file::FileSdrSource;
use slot17_rust::sdr::SdrSource;

// ---------------------------------------------------------------------------
// Custom Counting Global Allocator to prove ZERO heap allocations in hot loops
// ---------------------------------------------------------------------------
struct CountingAlloc;

thread_local! {
    static TRACK_THIS_THREAD: Cell<bool> = const { Cell::new(false) };
}
static ALLOC_COUNT: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let count_it = TRACK_THIS_THREAD.try_with(|c| c.get()).unwrap_or(false);
        if count_it {
            ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL: CountingAlloc = CountingAlloc;

// ---------------------------------------------------------------------------
// Deterministic PRNG (SplitMix64 + Box-Muller Gaussian) for reproducible DSP tests
// ---------------------------------------------------------------------------
struct TestRng(u64);

impl TestRng {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(0x9E37_79B9_7F4A_7C15))
    }

    fn next_u64(&mut self) -> u64 {
        let mut z = self.0;
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn next_bit(&mut self) -> u8 {
        (self.next_u64() & 1) as u8
    }

    fn next_f32_open01(&mut self) -> f32 {
        (((self.next_u64() >> 40) as f32) + 0.5) / ((1u32 << 24) as f32)
    }

    /// Unit-variance complex Gaussian sample (`E[|z|^2] = 1.0`).
    fn next_cgauss(&mut self) -> Complex32 {
        let u1 = self.next_f32_open01();
        let u2 = self.next_f32_open01();
        let r = (-2.0 * u1.ln()).sqrt() * std::f32::consts::FRAC_1_SQRT_2;
        let theta = 2.0 * PI * u2;
        let (s, c) = theta.sin_cos();
        Complex32::new(r * c, r * s)
    }
}

/// Rust port of `p0/tetra_gen.py`: generates an RRC-shaped $\pi/4$-DQPSK burst at `180 kHz`
/// (`sps = 10`) with linear 4-symbol power ramps and resamples it to target `fs`.
fn synth_tetra_burst(
    n_symbols: usize,
    training: Option<TrainingKind>,
    rng: &mut TestRng,
    out_fs: u32,
) -> Vec<Complex32> {
    let mut dibits: Vec<(u8, u8)> = (0..n_symbols)
        .map(|_| (rng.next_bit(), rng.next_bit()))
        .collect();

    if let Some(kind) = training {
        let bits = kind.bits().as_bytes();
        let word_syms = bits.len() / 2;
        let centre = (n_symbols - word_syms) / 2;
        for i in 0..word_syms {
            dibits[centre + i] = (bits[2 * i] - b'0', bits[2 * i + 1] - b'0');
        }
        // ETSI EN 300 392-2 §9.4.4.3.5 leading & trailing tail dibits: `11, 00`
        dibits[0] = (1, 1);
        dibits[1] = (0, 0);
        dibits[n_symbols - 2] = (1, 1);
        dibits[n_symbols - 1] = (0, 0);
    }

    let sps_gen = 10usize; // 180 kHz generation grid (divides cleanly into 75 kHz & 6 MS/s)
    let mut up = vec![Complex32::new(0.0, 0.0); n_symbols * sps_gen];
    let mut phase = 0.0f32;
    for (i, &(b0, b1)) in dibits.iter().enumerate() {
        phase += dibit_phase_rad(b0, b1);
        let (s, c) = phase.sin_cos();
        up[i * sps_gen] = Complex32::new(c, s);
    }

    let rrc = design_rrc_taps(sps_gen, RRC_SPAN_SYMBOLS, RRC_ALPHA);
    let mut shaped = Vec::with_capacity(up.len());
    convolve_real_same(&up, &rrc, &mut shaped);

    // 4-symbol edge-padded linear power ramps
    let ramp = 4 * sps_gen;
    let first = *shaped.first().unwrap();
    let last = *shaped.last().unwrap();
    let mut ramped = Vec::with_capacity(shaped.len() + 2 * ramp);
    ramped.extend(std::iter::repeat_n(first, ramp));
    ramped.extend_from_slice(&shaped);
    ramped.extend(std::iter::repeat_n(last, ramp));

    for i in 0..ramp {
        let w = (i as f32) / ((ramp - 1).max(1) as f32);
        ramped[i] *= w;
        let rev = ramped.len() - 1 - i;
        ramped[rev] *= w;
    }

    // Resample from 180_000 Hz -> out_fs and normalize to unit RMS
    let resampler = PolyphaseResampler::new(out_fs as usize, 180_000, 10, 5.0);
    let mut out = Vec::new();
    resampler.process(&ramped, &mut out);

    let mean_p = out.iter().map(|c| c.norm_sqr()).sum::<f32>() / (out.len().max(1) as f32);
    let inv_rms = 1.0 / mean_p.sqrt().max(1e-12);
    for c in &mut out {
        *c *= inv_rms;
    }
    out
}

/// Build a `100 ms` `75 kHz` test snippet with one burst at `t = 35 ms`, optional frequency
/// offset, and calibrated AWGN SNR defined over occupied bandwidth `18_000 * 1.35 = 24_300 Hz`.
fn make_75k_fixture(
    is_cub: bool,
    training: Option<TrainingKind>,
    snr_db: f32,
    freq_offset_hz: f32,
    seed: u64,
) -> Vec<Complex32> {
    let fs = 75_000u32;
    let total = 7_500usize; // 100 ms
    let mut rng = TestRng::new(seed);
    let n_syms = if is_cub { 103 } else { 231 };
    let burst = synth_tetra_burst(n_syms, training, &mut rng, fs);

    let mut noise_rng = TestRng::new(seed.wrapping_add(1_000_000));
    let mut iq: Vec<Complex32> = (0..total).map(|_| noise_rng.next_cgauss()).collect();

    let snr_bw = SYMBOL_RATE * (1.0 + RRC_ALPHA); // 24_300 Hz
    let scale = (10.0f32.powf(snr_db * 0.1) * (snr_bw / (fs as f32))).sqrt();
    let start = (0.035 * (fs as f32)) as usize;

    for (k, &b) in burst.iter().enumerate() {
        if start + k >= total {
            break;
        }
        let ang = 2.0 * PI * freq_offset_hz * (k as f32) / (fs as f32);
        let (s, c) = ang.sin_cos();
        let rot = Complex32::new(b.re * c - b.im * s, b.re * s + b.im * c);
        iq[start + k] += rot * scale;
    }
    iq
}

#[test]
fn matching_rule_boundary_table_matches_slot17_phy_py() {
    use MatchRule::{Standard, Weak};
    use TrainingKind::{Cub, Nub1, Nub2};

    let cases = [
        (Cub, 0.36, 0.83, 1, 80.0, Some(Standard)),
        (Cub, 0.31, 0.83, 1, 80.0, Some(Weak)),
        (Cub, 0.29, 0.83, 1, 80.0, None),
        (Cub, 0.21, 0.91, 0, 34.0, Some(Weak)),
        (Cub, 0.21, 0.91, 0, 36.0, None),
        (Cub, 0.21, 0.89, 0, 20.0, None),
        (Cub, 0.19, 0.99, 0, 5.0, None),
        (Cub, 0.90, 0.81, 0, 5.0, None),
        (Cub, 0.90, 0.99, 2, 50.0, None),
        (Nub1, 0.36, 0.89, 0, 40.0, Some(Standard)),
        (Nub2, 0.16, 0.89, 0, 40.0, Some(Weak)),
        (Nub1, 0.14, 0.99, 0, 5.0, None),
        (Nub1, 0.90, 0.87, 0, 5.0, None),
        (Nub2, 0.90, 0.99, 1, 50.0, None),
    ];

    for (kind, coh, corr, errs, worst, expected) in cases {
        assert_eq!(
            matching_rule(kind, coh, corr, errs, worst),
            expected,
            "failed on ({kind:?}, {coh}, {corr}, {errs}, {worst})"
        );
    }
}

#[test]
fn single_short_bursts_cub_nub1_nub2_and_frequency_offsets() {
    let mut correlator = BurstCorrelator::new();

    for (is_cub, kind) in [
        (true, TrainingKind::Cub),
        (false, TrainingKind::Nub1),
        (false, TrainingKind::Nub2),
    ] {
        for snr in [10.0, 16.0, 25.0] {
            let mut found = 0usize;
            for seed in 0..12 {
                let iq = make_75k_fixture(is_cub, Some(kind), snr, 0.0, seed + 10);
                let res = correlator.analyse_75k(&iq, 6);
                if res.accepted {
                    found += 1;
                    assert_eq!(res.best_match.unwrap().training, Some(kind));
                }
            }
            assert!(
                found >= 10,
                "expected >=10/12 detections for {kind:?} at {snr} dB, got {found}"
            );
        }
    }

    // Residual carrier frequency offsets up to +/- 1200 Hz
    for offset in [-1200.0, 600.0, 1200.0] {
        let iq = make_75k_fixture(true, Some(TrainingKind::Cub), 16.0, offset, 77);
        let res = correlator.analyse_75k(&iq, 6);
        assert!(res.accepted, "failed CUB recognition at {offset} Hz offset");
    }

    // Contiguous 4-slot merged envelope (> 22 ms sliced into 4 x 255-symbol slots)
    let fs = CHANNEL_FS as u32;
    let mut rng = TestRng::new(22);
    let slot_samples = (SLOT_S * CHANNEL_FS).round() as usize;
    let mut merged = vec![Complex32::new(0.0, 0.0); 9_000];
    for k in 0..4 {
        let b = synth_tetra_burst(231, Some(TrainingKind::Nub1), &mut rng, fs);
        let start = 1500 + k * slot_samples;
        for (i, &v) in b.iter().enumerate() {
            if start + i < merged.len() {
                merged[start + i] += v;
            }
        }
    }
    for s in &mut merged {
        *s += rng.next_cgauss() * 0.02;
    }
    let res =
        correlator.analyse_intervals_75k(&merged, &[(1500, 1500 + 4 * slot_samples)], 12);
    assert!(res.accepted, "contiguous 4-slot NUB allocation must be sliced and matched");
}

#[test]
fn untrained_dqpsk_time_reversed_and_cw_tones_produce_zero_false_matches() {
    let mut correlator = BurstCorrelator::new();

    // 1) 50 strong untrained CUB & 50 strong untrained NUB bursts -> 0 false matches
    for seed in 0..50 {
        let cub_untrained = make_75k_fixture(true, None, 25.0, 0.0, 500 + seed);
        assert!(
            !correlator.analyse_75k(&cub_untrained, 6).accepted,
            "false CUB match on untrained DQPSK seed {seed}"
        );

        let nub_untrained = make_75k_fixture(false, None, 25.0, 0.0, 900 + seed);
        assert!(
            !correlator.analyse_75k(&nub_untrained, 6).accepted,
            "false NUB match on untrained DQPSK seed {seed}"
        );
    }

    // 2) Time-reversed genuine trained bursts -> 0 false matches
    for seed in 0..25 {
        let mut rev = make_75k_fixture(false, Some(TrainingKind::Nub1), 20.0, 0.0, 1400 + seed);
        rev.reverse();
        assert!(
            !correlator.analyse_75k(&rev, 6).accepted,
            "false match on time-reversed NUB1 burst seed {seed}"
        );
    }

    // 3) Pure CW tone burst -> 0 false matches
    let mut cw = vec![Complex32::new(0.0, 0.0); 7_500];
    let mut rng = TestRng::new(3333);
    for (i, slot) in cw.iter_mut().enumerate() {
        *slot = rng.next_cgauss();
        if (3000..4050).contains(&i) {
            let (s, c) = (2.0 * PI * 1800.0 * (i as f32) / CHANNEL_FS).sin_cos();
            *slot += Complex32::new(c * 20.0, s * 20.0);
        }
    }
    assert!(!correlator.analyse_75k(&cw, 6).accepted);
}

#[test]
fn wideband_airspy_6msps_and_3msps_file_end_to_end_pipeline() {
    // --- A) Airspy Mini mode: 6.0 MS/s, center 382.5 MHz (200 channels), 3 TDMA NUB1 bursts ---
    let fs_airspy = 6_000_000u32;
    let center_airspy = 382_500_000u64;
    let target_ch = 112u16; // 380.0125 + 112 * 0.025 = 382.8125 MHz (+312.5 kHz offset)
    let target_hz = 380_012_500.0 + (target_ch as f64) * 25_000.0;
    let offset_hz = target_hz - (center_airspy as f64);

    let dur_s = 0.32f32;
    let total_samples = ((dur_s as f64) * (fs_airspy as f64)) as usize;
    let mut rng = TestRng::new(4242);
    let mut wideband: Vec<Complex32> = (0..total_samples)
        .map(|_| rng.next_cgauss() * 0.03)
        .collect();

    let snr_bw = (SYMBOL_RATE * (1.0 + RRC_ALPHA)) as f64;
    let noise_p = 0.03f64 * 0.03f64;
    let burst_scale = (noise_p * 10.0f64.powf(20.0 / 10.0) * (snr_bw / fs_airspy as f64)).sqrt() as f32;

    // Inject 3 TDMA-spaced NUB1 bursts (56.667 ms apart -> should trigger `call_like = true` on 3rd!)
    for frame_k in 0..3 {
        let burst = synth_tetra_burst(231, Some(TrainingKind::Nub1), &mut rng, fs_airspy);
        let t0_s = 0.030 + (frame_k as f32) * FRAME_S;
        let s0 = (t0_s * (fs_airspy as f32)).round() as usize;
        for (i, &b) in burst.iter().enumerate() {
            let idx = s0 + i;
            if idx >= total_samples {
                break;
            }
            let cyc = ((idx as f64) * offset_hz / (fs_airspy as f64)).rem_euclid(1.0) as f32;
            let (s, c) = (2.0 * PI * cyc).sin_cos();
            let upmixed = Complex32::new(b.re * c - b.im * s, b.re * s + b.im * c);
            wideband[idx] += upmixed * burst_scale;
        }
    }

    // Also inject a narrowband CW spur on channel 50 (`381.2625 MHz`) to verify occupancy gate blocks it!
    let cw_offset_hz = (380_012_500.0 + 50.0 * 25_000.0) - (center_airspy as f64);
    let cw_start = (0.050 * fs_airspy as f32) as usize;
    let cw_stop = (0.065 * fs_airspy as f32) as usize;
    for idx in cw_start..cw_stop {
        let cyc = ((idx as f64) * cw_offset_hz / (fs_airspy as f64)).rem_euclid(1.0) as f32;
        let (s, c) = (2.0 * PI * cyc).sin_cos();
        wideband[idx] += Complex32::new(c * 0.05, s * 0.05);
    }

    let mut pipeline = DspPipeline::new(
        fs_airspy,
        center_airspy,
        0.0,
        DspConfig {
            threshold_db: 8.0,
            window_hop_s: 0.12,
            window_overlap_s: 0.04,
            max_candidates_per_window: 8,
            max_bursts_per_candidate: 6,
            ..DspConfig::default()
        },
    )
    .expect("create 6 MS/s Airspy pipeline");
    assert_eq!(pipeline.monitored_channels(), 200);

    let mut matches = Vec::new();
    for chunk in wideband.chunks(3840) {
        pipeline.push_samples(chunk, |_rep, evs| {
            matches.extend_from_slice(evs);
        });
    }
    pipeline.flush_eof(|_rep, evs| matches.extend_from_slice(evs));

    assert!(
        !matches.is_empty(),
        "expected confirmed TETRA detections on channel 112"
    );
    assert!(
        matches.iter().all(|m| m.tetra_channel == target_ch),
        "CW confuser on ch 50 must not trigger a detection: got {matches:?}"
    );
    assert!(matches
        .iter()
        .all(|m| m.training == Some(TrainingKind::Nub1)));
    assert!(
        matches.iter().any(|m| m.snr_db > 14.0),
        "expected strong SNR report"
    );

    // --- B) Airspy Mini at 3.0 MS/s, read back from an int16 `.iq` file: 100 channels ---
    let fs_half = 3_000_000u32;
    let center_half = 381_250_000u64; // Covers channels 0..99 (380.0 - 382.5 MHz)
    let half_ch = 42u16; // 380.0125 + 42 * 0.025 = 381.0625 MHz (-187.5 kHz)
    let half_offset = (380_012_500.0 + (half_ch as f64) * 25_000.0) - (center_half as f64);
    let n_half = (0.32 * (fs_half as f32)) as usize;

    let burst_half = synth_tetra_burst(103, Some(TrainingKind::Cub), &mut rng, fs_half);
    let mut raw_cs16 = Vec::with_capacity(n_half * 4);
    let b_start = (0.080 * (fs_half as f32)) as usize;

    for idx in 0..n_half {
        let mut s = rng.next_cgauss() * 0.03;
        if idx >= b_start && (idx - b_start) < burst_half.len() {
            let b = burst_half[idx - b_start];
            let cyc = ((idx as f64) * half_offset / (fs_half as f64)).rem_euclid(1.0) as f32;
            let (sn, cs) = (2.0 * PI * cyc).sin_cos();
            s += Complex32::new(b.re * cs - b.im * sn, b.re * sn + b.im * cs) * 0.25;
        }
        for v in [s.re, s.im] {
            let sample = (v * 32_768.0).round().clamp(-32_768.0, 32_767.0) as i16;
            raw_cs16.extend_from_slice(&sample.to_le_bytes());
        }
    }

    let tmp_path = std::env::temp_dir().join("slot17_phase1_airspy_3msps_test.iq");
    std::fs::write(&tmp_path, &raw_cs16).expect("write temp .iq");

    let mut file_src = FileSdrSource::open_path(
        &tmp_path,
        FileSampleFormat::Auto,
        center_half,
        fs_half,
        false,
        false,
    )
    .expect("open temp .iq");

    let mut half_pipe = DspPipeline::new(fs_half, center_half, 0.0, DspConfig::default())
        .expect("create 3 MS/s Airspy pipeline");
    assert_eq!(half_pipe.monitored_channels(), 100);

    let mut half_matches = Vec::new();
    let mut read_buf = vec![Complex32::new(0.0, 0.0); 4096];
    loop {
        let n = file_src.read_samples(&mut read_buf).expect("read .iq");
        if n == 0 {
            break;
        }
        half_pipe.push_samples(&read_buf[..n], |_rep, evs| {
            half_matches.extend_from_slice(evs);
        });
    }
    half_pipe.flush_eof(|_rep, evs| half_matches.extend_from_slice(evs));
    let _ = std::fs::remove_file(&tmp_path);

    assert_eq!(half_matches.len(), 1, "expected 1 CUB match at 3 MS/s");
    assert_eq!(half_matches[0].tetra_channel, half_ch);
    assert_eq!(half_matches[0].training, Some(TrainingKind::Cub));
}

#[test]
fn only_airspy_sample_rates_are_accepted() {
    for fs in [6_000_000u32, 3_000_000] {
        assert!(Channelizer::new(fs, 382_500_000, 0.0, 16_384).is_ok());
    }
    for fs in [2_400_000u32, 2_560_000, 2_880_000, 10_000_000] {
        assert!(Channelizer::new(fs, 382_500_000, 0.0, 16_384).is_err());
    }
}

#[test]
fn pipeline_reports_the_strongest_confirmed_burst_in_a_window() {
    let fs = 6_000_000u32;
    let center_hz = 382_500_000u64;
    let tetra_channel = 112u16;
    let channel_hz = 380_012_500.0 + (tetra_channel as f64) * 25_000.0;
    let offset_hz = channel_hz - (center_hz as f64);
    let total_samples = (0.314 * (fs as f64)) as usize;
    let mut rng = TestRng::new(0x51_07_16);
    let mut samples: Vec<Complex32> = (0..total_samples)
        .map(|_| rng.next_cgauss() * 0.01)
        .collect();

    for (start_s, amplitude) in [(0.035f32, 0.08f32), (0.145f32, 0.35f32)] {
        let burst = synth_tetra_burst(231, Some(TrainingKind::Nub1), &mut rng, fs);
        let start = (start_s * (fs as f32)) as usize;
        for (index, &sample) in burst.iter().enumerate() {
            let absolute = start + index;
            if absolute >= samples.len() {
                break;
            }
            let phase = std::f64::consts::TAU * (absolute as f64) * offset_hz / (fs as f64);
            let (sin, cos) = phase.sin_cos();
            samples[absolute] += Complex32::new(
                sample.re * cos as f32 - sample.im * sin as f32,
                sample.re * sin as f32 + sample.im * cos as f32,
            ) * amplitude;
        }
    }

    let mut pipeline =
        DspPipeline::new(fs, center_hz, 0.0, DspConfig::default()).expect("create pipeline");
    let mut detections = Vec::new();
    pipeline.push_samples(&samples, |_report, events| {
        detections.extend_from_slice(events);
    });
    pipeline.flush_eof(|_report, events| detections.extend_from_slice(events));

    assert_eq!(
        detections.len(),
        1,
        "one channel event should represent the strongest confirmed burst"
    );
    assert_eq!(detections[0].tetra_channel, tetra_channel);
    assert!(
        detections[0].stream_time_s > 0.13,
        "the stronger second burst should be selected, got {:?}",
        detections[0].stream_time_s
    );
    assert!(detections[0].snr_db > 15.0);
}

#[test]
fn quiet_clock_line_suppresses_spur_without_blacklisting_l159_or_l160() {
    let fs = 6_000_000u32;
    let center_hz = 382_500_000u64;
    let sample_count = (0.100 * (fs as f64)) as usize;
    let mut rng = TestRng::new(0x51_07_18);
    let mut samples: Vec<Complex32> = (0..sample_count)
        .map(|_| rng.next_cgauss() * 0.005)
        .collect();
    let spur_offset_hz = 384_000_000.0 - (center_hz as f64);
    for (index, sample) in samples.iter_mut().enumerate() {
        let phase = std::f64::consts::TAU * spur_offset_hz * (index as f64) / (fs as f64);
        let (sin, cos) = phase.sin_cos();
        *sample += Complex32::new(cos as f32, sin as f32) * 0.5;
    }

    let measure_channel_power = |channel, quiet_clock_line| {
        let mut channelizer =
            Channelizer::new(fs, center_hz, 0.0, sample_count).expect("create channelizer");
        channelizer.set_quiet_clock_line(quiet_clock_line);
        let mut candidates = Vec::<EnergyCandidate>::new();
        channelizer.scan_window(&samples, 8.0, None, &mut candidates);
        let slot_index = channelizer
            .slots()
            .iter()
            .position(|slot| slot.tetra_channel == channel)
            .expect("channel should remain monitored");
        assert!(!channelizer.slots()[slot_index].spur_masked);
        let row_start = slot_index * channelizer.max_frames();
        channelizer.chan_power_matrix()
            [row_start..row_start + sample_count / (2 * channelizer.n_fft())]
            .iter()
            .copied()
            .fold(0.0f32, f32::max)
    };

    for channel in [159u16, 160u16] {
        let unfiltered = measure_channel_power(channel, false);
        let filtered = measure_channel_power(channel, true);
        assert!(
            filtered < unfiltered * 0.01,
            "clock spur should be removed from L{channel}: filtered={filtered}, raw={unfiltered}"
        );
    }
}

#[test]
fn idle_radio_pulse_is_reported_while_receiver_frequency_is_learning() {
    let fs = 6_000_000u32;
    let center_hz = 382_500_000u64;
    let tetra_channel = 100u16;
    let channel_hz = 380_012_500.0 + (tetra_channel as f64) * 25_000.0;
    let tone_hz = channel_hz - (center_hz as f64) - 2_250.0 + 1_570.0;
    let sample_count = (0.314 * (fs as f64)) as usize;
    let pulse_len = (0.002 * (fs as f64)) as usize;
    let pulse_starts = [
        (0.100 * (fs as f64)) as usize,
        (0.114 * (fs as f64)) as usize,
    ];
    let mut rng = TestRng::new(0x51_07_17);
    let mut samples = Vec::with_capacity(sample_count);
    for index in 0..sample_count {
        let mut sample = rng.next_cgauss() * 0.005;
        if pulse_starts
            .iter()
            .any(|&start| (start..start + pulse_len).contains(&index))
        {
            let phase = std::f64::consts::TAU * tone_hz * (index as f64) / (fs as f64);
            let (sin, cos) = phase.sin_cos();
            sample += Complex32::new(cos as f32, sin as f32) * 0.0006;
        }
        samples.push(sample);
    }

    let run_pipeline = || {
        let cfg = DspConfig::default();
        let mut pipeline =
            DspPipeline::new(fs, center_hz, 0.0, cfg).expect("create pulse test pipeline");
        let mut events = Vec::new();
        pipeline.push_samples(&samples, |_report, detections| {
            events.extend_from_slice(detections);
        });
        pipeline.flush_eof(|_report, detections| events.extend_from_slice(detections));
        events
    };

    let events = run_pipeline();
    assert_eq!(
        events.len(),
        2,
        "both pulses on one channel should be found before calibration is saved"
    );
    for event in &events {
        assert_eq!(event.tetra_channel, tetra_channel);
        assert!(event.is_pulse);
        assert!(!event.call_like);
        assert!(event.training.is_none());
        assert!(event.rule.is_none());
        assert!(
            (1.0..=2.6).contains(&event.duration_ms),
            "unexpected pulse width: {} ms",
            event.duration_ms
        );
        assert!(
            event.snr_db < 15.0,
            "narrow pulse search should find pulses below the old 15 dB gate: {} dB",
            event.snr_db
        );
    }
    let delta_s = (events[1].stream_time_s - events[0].stream_time_s).abs();
    assert!((0.014 - delta_s).abs() < 0.001);
}

#[test]
fn hot_loop_dsp_stages_perform_strictly_zero_heap_allocations() {
    // Prepare pre-allocated DSP stages and buffers BEFORE enabling the allocation counter
    let fs = 6_000_000u32;
    let center = 382_500_000u64;
    let win_len = 1920 * 2 * 64; // 64 columns (~41 ms @ 6 MS/s)
    let mut rng = TestRng::new(999);
    let iq_win: Vec<Complex32> = (0..win_len).map(|_| rng.next_cgauss() * 0.02).collect();

    let snippet_75k = make_75k_fixture(false, Some(TrainingKind::Nub1), 18.0, 250.0, 123);

    let mut channelizer = Channelizer::new(fs, center, 1.5, win_len).unwrap();
    let mut candidates: Vec<EnergyCandidate> = Vec::with_capacity(16);
    let mut ddc = DdcExtractor::new(fs, 160_000);
    let mut out_75k: Vec<Complex32> = Vec::with_capacity(4_096);
    let mut correlator = BurstCorrelator::with_capacity(8_192);

    // Warm up once so all Vec capacities are settled
    let _ = channelizer.scan_window(&iq_win, 12.0, None, &mut candidates);
    let _ = ddc.extract_75k(&iq_win[..120_000], center as f64, 382_812_500.0, &mut out_75k);
    let _ = correlator.analyse_75k(&snippet_75k, 6);

    // Measure allocations ON THIS THREAD across repeated real-time hot-loop invocations
    ALLOC_COUNT.store(0, Ordering::SeqCst);
    TRACK_THIS_THREAD.with(|c| c.set(true));

    for _ in 0..5 {
        let _ = channelizer.scan_window(&iq_win, 12.0, None, &mut candidates);
        let _ = ddc.extract_75k(&iq_win[..120_000], center as f64, 382_812_500.0, &mut out_75k);
        let res = correlator.analyse_75k(&snippet_75k, 6);
        assert!(res.accepted);
    }

    TRACK_THIS_THREAD.with(|c| c.set(false));
    let allocs = ALLOC_COUNT.load(Ordering::SeqCst);
    assert_eq!(
        allocs, 0,
        "real-time DSP hot loop performed {allocs} heap allocations (must be strictly 0!)"
    );
}
