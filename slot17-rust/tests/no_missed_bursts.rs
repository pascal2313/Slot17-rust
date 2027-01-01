//! Regression tests for bursts that used to be skipped although they were received well enough.

use num_complex::Complex32;
use slot17_rust::config::DspConfig;
use slot17_rust::dsp::correlator::BurstCorrelator;
use slot17_rust::dsp::ddc::{convolve_real_same, PolyphaseResampler};
use slot17_rust::dsp::tetra::{
    design_rrc_taps, dibit_phase_rad, TrainingKind, RRC_ALPHA, RRC_SPAN_SYMBOLS,
};
use slot17_rust::dsp::{DetectionEvent, DspPipeline};

const FS: u32 = 6_000_000;
const CENTER_HZ: u64 = 382_500_000;

struct Rng(u64);

impl Rng {
    fn next_u32(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 32) as u32
    }

    /// Zero-mean noise with standard deviation `sigma` per axis (sum of 4 uniforms).
    fn noise(&mut self, sigma: f32) -> Complex32 {
        let mut axis = || {
            let sum: f32 = (0..4).map(|_| self.next_u32() as f32 / u32::MAX as f32 - 0.5).sum();
            sum * 1.732 * sigma
        };
        Complex32::new(axis(), axis())
    }
}

/// Unit-RMS burst of 231 symbols with the NUB1 training word, or with random symbols only.
fn nub_burst(rng: &mut Rng, fs: u32, trained: bool) -> Vec<Complex32> {
    const N: usize = 231;
    const SPS: usize = 10;
    let mut dibits: Vec<(u8, u8)> = (0..N)
        .map(|_| {
            let v = rng.next_u32();
            ((v & 1) as u8, ((v >> 1) & 1) as u8)
        })
        .collect();
    if trained {
        let bits = TrainingKind::Nub1.bits().as_bytes();
        let words = bits.len() / 2;
        for i in 0..words {
            dibits[(N - words) / 2 + i] = (bits[2 * i] - b'0', bits[2 * i + 1] - b'0');
        }
        dibits[0] = (1, 1);
        dibits[1] = (0, 0);
        dibits[N - 2] = (1, 1);
        dibits[N - 1] = (0, 0);
    }
    let mut up = vec![Complex32::new(0.0, 0.0); N * SPS];
    let mut phase = 0.0f32;
    for (i, &(b0, b1)) in dibits.iter().enumerate() {
        phase += dibit_phase_rad(b0, b1);
        up[i * SPS] = Complex32::from_polar(1.0, phase);
    }
    let mut shaped = Vec::new();
    convolve_real_same(&up, &design_rrc_taps(SPS, RRC_SPAN_SYMBOLS, RRC_ALPHA), &mut shaped);
    let mut out = Vec::new();
    PolyphaseResampler::new(fs as usize, 180_000, 10, 5.0).process(&shaped, &mut out);
    let rms = (out.iter().map(|c| c.norm_sqr()).sum::<f32>() / out.len() as f32).sqrt();
    out.iter_mut().for_each(|c| *c /= rms);
    out
}

fn add_burst(iq: &mut [Complex32], burst: &[Complex32], channel: u16, start_s: f64, amplitude: f32) {
    let offset_hz = 380_012_500.0 + f64::from(channel) * 25_000.0 - CENTER_HZ as f64;
    let start = (start_s * f64::from(FS)) as usize;
    for (k, &b) in burst.iter().enumerate() {
        let Some(slot) = iq.get_mut(start + k) else { break };
        let cycles = ((start + k) as f64 * offset_hz / f64::from(FS)).rem_euclid(1.0);
        *slot += b * Complex32::from_polar(amplitude, (std::f64::consts::TAU * cycles) as f32);
    }
}

fn noise(rng: &mut Rng, seconds: f64) -> Vec<Complex32> {
    (0..(seconds * f64::from(FS)) as usize)
        .map(|_| rng.noise(0.004))
        .collect()
}

fn unlimited() -> DspConfig {
    DspConfig {
        confirm_budget_s: 0.0,
        ..DspConfig::default()
    }
}

fn pipeline(cfg: DspConfig) -> DspPipeline {
    DspPipeline::new(FS, CENTER_HZ, 0.0, false, cfg).expect("pipeline")
}

fn channels(events: &[DetectionEvent]) -> Vec<u16> {
    let mut out: Vec<u16> = events
        .iter()
        .filter(|e| !e.is_pulse)
        .map(|e| e.tetra_channel)
        .collect();
    out.sort_unstable();
    out
}

/// 24 radios on separate channels in one window, some at the same moment.
fn busy_band() -> (Vec<Complex32>, Vec<u16>) {
    let mut rng = Rng(17);
    let mut iq = noise(&mut rng, 0.314);
    let active: Vec<u16> = (0..24).map(|i| 6 + i * 8).collect();
    for (i, &ch) in active.iter().enumerate() {
        let burst = nub_burst(&mut rng, FS, true);
        add_burst(&mut iq, &burst, ch, 0.020 + (i % 6) as f64 * 0.033, 0.02);
    }
    (iq, active)
}

#[test]
fn every_radio_in_a_busy_window_is_reported() {
    let (iq, active) = busy_band();
    let mut found = Vec::new();
    pipeline(unlimited()).push_samples(&iq, |report, events| {
        assert!(report.candidates_found >= active.len());
        assert_eq!(report.candidates_checked, report.candidates_found);
        found.extend_from_slice(events);
    });
    assert_eq!(channels(&found), active);
}

#[test]
fn running_out_of_time_is_counted_instead_of_hidden() {
    let (iq, _) = busy_band();
    let cfg = DspConfig {
        confirm_budget_s: 1e-9,
        ..DspConfig::default()
    };
    let mut reports = Vec::new();
    pipeline(cfg).push_samples(&iq, |report, _| reports.push(report.clone()));
    assert_eq!(reports.len(), 1);
    assert_eq!(reports[0].candidates_checked, 1, "at least one candidate is always checked");
    assert!(reports[0].candidates_found > reports[0].candidates_checked);
}

#[test]
fn a_trained_burst_after_many_untrained_ones_on_the_same_channel_is_found() {
    let mut rng = Rng(99);
    let mut iq = noise(&mut rng, 0.314);
    for i in 0..9 {
        // The only recognizable burst is the last and the weakest one.
        let trained = i == 8;
        let burst = nub_burst(&mut rng, FS, trained);
        let amplitude = if trained { 0.02 } else { 0.04 };
        add_burst(&mut iq, &burst, 112, 0.010 + f64::from(i) * 0.028, amplitude);
    }
    let mut found = Vec::new();
    pipeline(unlimited()).push_samples(&iq, |_, events| found.extend_from_slice(events));
    assert_eq!(channels(&found), vec![112]);
    assert!(found[0].stream_time_s > 0.22);
}

#[test]
fn a_burst_received_just_before_a_sample_gap_is_not_thrown_away() {
    let mut rng = Rng(5);
    let mut iq = noise(&mut rng, 0.150);
    let burst = nub_burst(&mut rng, FS, true);
    add_burst(&mut iq, &burst, 60, 0.060, 0.02);
    let mut pipe = pipeline(unlimited());
    let mut found = Vec::new();
    pipe.push_samples(&iq, |_, events| found.extend_from_slice(events));
    assert!(found.is_empty(), "the window is not full yet");
    pipe.flush_before_gap(|_, events| found.extend_from_slice(events));
    pipe.notify_discontinuity();
    assert_eq!(channels(&found), vec![60]);
}

#[test]
fn bursts_around_window_and_gap_borders_are_reported_exactly_once() {
    // One radio every 4 frames on its own channel, over 1.1 s, cut short by a gap at the end.
    let mut rng = Rng(8);
    let mut iq = noise(&mut rng, 1.1);
    let mut expected = Vec::new();
    for i in 0..38u16 {
        let burst = nub_burst(&mut rng, FS, true);
        add_burst(&mut iq, &burst, 4 + i * 5, 0.005 + f64::from(i) * 0.028, 0.02);
        expected.push(4 + i * 5);
    }
    let mut pipe = pipeline(unlimited());
    let mut found = Vec::new();
    for chunk in iq.chunks(3_840) {
        pipe.push_samples(chunk, |_, events| found.extend_from_slice(events));
    }
    pipe.flush_before_gap(|_, events| found.extend_from_slice(events));
    assert_eq!(channels(&found), expected);
}

#[test]
fn the_grid_interval_is_tried_when_no_envelope_is_found() {
    let mut correlator = BurstCorrelator::new();
    // The slice starts and ends inside the transmission, so there is no edge to find.
    for seed in 0..10 {
        let burst = nub_burst(&mut Rng(1_000 + seed), 75_000, true);
        let hint = Some((0, burst.len()));
        assert!(!correlator.analyse_region_75k(&burst, 16, None).accepted);
        assert!(correlator.analyse_region_75k(&burst, 16, hint).accepted, "seed {seed}");
    }
    // The extra look follows the same rules: no match without the training word.
    for seed in 0..200 {
        let burst = nub_burst(&mut Rng(5_000 + seed), 75_000, false);
        let hint = Some((0, burst.len()));
        assert!(!correlator.analyse_region_75k(&burst, 16, hint).accepted, "seed {seed}");
        let mut reversed = nub_burst(&mut Rng(9_000 + seed), 75_000, true);
        reversed.reverse();
        assert!(!correlator.analyse_region_75k(&reversed, 16, hint).accepted, "seed {seed}");
    }
}
