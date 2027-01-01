use std::f32::consts::PI;
use std::hint::black_box;

use criterion::{criterion_group, criterion_main, Criterion, Throughput};
use num_complex::Complex32;
use slot17_rust::dsp::channelizer::Channelizer;
use slot17_rust::dsp::correlator::BurstCorrelator;
use slot17_rust::dsp::ddc::{convolve_real_same, DdcExtractor, PolyphaseResampler};
use slot17_rust::dsp::tetra::{
    design_rrc_taps, dibit_phase_rad, TrainingKind, RRC_ALPHA, RRC_SPAN_SYMBOLS,
};

fn make_synthetic_75k_nub() -> Vec<Complex32> {
    let n_symbols = 231usize;
    let sps_gen = 10usize;
    let bits = TrainingKind::Nub1.bits().as_bytes();
    let word_syms = bits.len() / 2;
    let centre = (n_symbols - word_syms) / 2;

    let mut dibits = vec![(0u8, 1u8); n_symbols];
    for (i, slot) in dibits.iter_mut().enumerate() {
        *slot = (((i * 7 + 3) & 1) as u8, (((i * 13 + 1) >> 1) & 1) as u8);
    }
    for i in 0..word_syms {
        dibits[centre + i] = (bits[2 * i] - b'0', bits[2 * i + 1] - b'0');
    }
    dibits[0] = (1, 1);
    dibits[1] = (0, 0);
    dibits[n_symbols - 2] = (1, 1);
    dibits[n_symbols - 1] = (0, 0);

    let mut up = vec![Complex32::new(0.0, 0.0); n_symbols * sps_gen];
    let mut phase = 0.0f32;
    for (i, &(b0, b1)) in dibits.iter().enumerate() {
        phase += dibit_phase_rad(b0, b1);
        let (s, c) = phase.sin_cos();
        up[i * sps_gen] = Complex32::new(c, s);
    }

    let rrc = design_rrc_taps(sps_gen, RRC_SPAN_SYMBOLS, RRC_ALPHA);
    let mut shaped = Vec::new();
    convolve_real_same(&up, &rrc, &mut shaped);

    let resampler = PolyphaseResampler::new(75_000, 180_000, 10, 5.0);
    let mut burst_75k = Vec::new();
    resampler.process(&shaped, &mut burst_75k);

    // Embed into a 26 ms (1950-sample) 75 kHz candidate slice
    let mut slice = vec![Complex32::new(0.01, -0.01); 1_950];
    let start = 400;
    for (k, &v) in burst_75k.iter().enumerate() {
        if start + k < slice.len() {
            slice[start + k] += v;
        }
    }
    slice
}

fn bench_dsp(c: &mut Criterion) {
    let mut group = c.benchmark_group("slot17_dsp");

    // 1. Wideband Channelizer @ 6.0 MS/s (Airspy Mini, 200 channels, 50 ms chunk = 300,000 samples)
    let fs_airspy = 6_000_000u32;
    let n_airspy = 300_000usize; // 50 ms
    let iq_airspy: Vec<Complex32> = (0..n_airspy)
        .map(|i| {
            let a = (i as f32) * 0.013;
            Complex32::new(a.cos() * 0.02, a.sin() * 0.02)
        })
        .collect();
    let mut chan_airspy = Channelizer::new(fs_airspy, 382_500_000, 0.0, n_airspy + 4096).unwrap();
    let mut cands = Vec::with_capacity(32);

    group.throughput(Throughput::Elements(n_airspy as u64));
    group.bench_function("channelizer_6msps_200ch_50ms", |b| {
        b.iter(|| {
            chan_airspy.scan_window(
                black_box(&iq_airspy),
                10.0,
                None,
                false,
                &mut cands,
            )
        });
    });

    // 2. Wideband Channelizer @ 2.56 MS/s (Nooelec RTL-SDR v5, 100 channels, 50 ms chunk = 128,000 samples)
    let fs_rtl = 2_560_000u32;
    let n_rtl = 128_000usize; // 50 ms
    let iq_rtl: Vec<Complex32> = (0..n_rtl)
        .map(|i| {
            let a = (i as f32) * 0.017;
            Complex32::new(a.cos() * 0.02 + 0.05, a.sin() * 0.02 - 0.03)
        })
        .collect();
    let mut chan_rtl = Channelizer::new(fs_rtl, 381_250_000, 0.0, n_rtl + 4096).unwrap();

    group.throughput(Throughput::Elements(n_rtl as u64));
    group.bench_function("channelizer_2560ksps_100ch_50ms", |b| {
        b.iter(|| {
            chan_rtl.scan_window(black_box(&iq_rtl), 10.0, None, true, &mut cands)
        });
    });

    // 3. 2-stage DDC Extraction (26 ms candidate @ 6.0 MS/s = 156,000 samples -> 75 kHz)
    let cand_len = 156_000usize;
    let mut ddc = DdcExtractor::new(fs_airspy, cand_len + 1024);
    let mut out_75k = Vec::with_capacity(4096);
    group.throughput(Throughput::Elements(cand_len as u64));
    group.bench_function("ddc_extract_26ms_6msps_to_75k", |b| {
        b.iter(|| {
            ddc.extract_75k(
                black_box(&iq_airspy[..cand_len]),
                382_500_000.0,
                382_812_500.0,
                &mut out_75k,
            )
        });
    });

    // 4. TETRA PHY Correlator (75 kHz -> 144 kHz RRC + 8-phase pi/4-DQPSK diff + NUB tail + coherent)
    let snippet_75k = make_synthetic_75k_nub();
    let mut correlator = BurstCorrelator::with_capacity(4096);
    // Sanity check before benchmarking
    assert!(correlator.analyse_75k(&snippet_75k, 6).accepted);
    let _ = PI;

    group.throughput(Throughput::Elements(1));
    group.bench_function("correlator_single_nub_burst_75k", |b| {
        b.iter(|| black_box(correlator.analyse_75k(black_box(&snippet_75k), 6)));
    });

    group.finish();
}

criterion_group!(benches, bench_dsp);
criterion_main!(benches);
