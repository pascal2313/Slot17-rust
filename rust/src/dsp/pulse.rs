use num_complex::Complex32;

use crate::dsp::tetra::CHANNEL_FS;

const MIN_PULSE_MS: f32 = 1.0;
const MAX_PULSE_MS: f32 = 2.6;
const EXPECTED_OFFSET_HZ: f32 = -2_250.0;
const SEARCH_HALF_WIDTH_HZ: f32 = 500.0;
const SEARCH_STEP_HZ: f32 = 25.0;
const MIN_PURITY: f32 = 0.70;
const LOOK_DB: f32 = 13.0;

#[derive(Debug, Clone, Copy)]
pub struct PulseMeasurement {
    pub start_sample: usize,
    pub stop_sample: usize,
    pub duration_ms: f32,
    pub offset_hz: f32,
    pub purity: f32,
}

/// Verify an isolated idle-radio tone in a 75 kHz channelized slice.
pub fn inspect_idle_pulse(samples: &[Complex32]) -> Option<PulseMeasurement> {
    inspect_idle_pulse_near(samples, EXPECTED_OFFSET_HZ, SEARCH_HALF_WIDTH_HZ)
}

/// Verify an isolated tone near a learned pulse frequency, or search the receiver's full tuning-error range.
pub fn inspect_idle_pulse_near(
    samples: &[Complex32],
    expected_offset_hz: f32,
    search_half_width_hz: f32,
) -> Option<PulseMeasurement> {
    if samples.len() < (MIN_PULSE_MS * 1e-3 * CHANNEL_FS) as usize {
        return None;
    }
    if !expected_offset_hz.is_finite()
        || !search_half_width_hz.is_finite()
        || !(0.0..=5_000.0).contains(&search_half_width_hz)
    {
        return None;
    }

    let smooth_samples = (0.0002 * CHANNEL_FS).round() as usize;
    let half_smooth = (smooth_samples / 2).max(1);
    let mut peak_index = 0usize;
    let mut peak_power = 0.0f32;
    for index in 0..samples.len() {
        let start = index.saturating_sub(half_smooth);
        let stop = (index + half_smooth + 1).min(samples.len());
        let power = samples[start..stop]
            .iter()
            .map(|sample| sample.re * sample.re + sample.im * sample.im)
            .sum::<f32>()
            / (stop - start) as f32;
        if power > peak_power {
            peak_power = power;
            peak_index = index;
        }
    }
    if !peak_power.is_finite() || peak_power <= 0.0 {
        return None;
    }

    let quiet_span = ((0.001 * CHANNEL_FS) as usize).min(samples.len() / 4);
    let mut quiet_sum = 0.0f64;
    let mut quiet_count = 0usize;
    for sample in samples[..quiet_span]
        .iter()
        .chain(samples[samples.len() - quiet_span..].iter())
    {
        quiet_sum += f64::from(sample.re * sample.re + sample.im * sample.im);
        quiet_count += 1;
    }
    if quiet_count < 8 {
        return None;
    }
    let quiet_power = (quiet_sum / quiet_count as f64) as f32;
    let half_amplitude_power = quiet_power + (peak_power - quiet_power).max(0.0) * 0.25;
    let mut start = peak_index;
    while start > 0 {
        let lo = (start - 1).saturating_sub(half_smooth);
        let hi = (start + half_smooth).min(samples.len());
        let power = samples[lo..hi]
            .iter()
            .map(|sample| sample.re * sample.re + sample.im * sample.im)
            .sum::<f32>()
            / (hi - lo) as f32;
        if power < half_amplitude_power {
            break;
        }
        start -= 1;
    }
    let mut stop = peak_index + 1;
    while stop < samples.len() {
        let lo = stop.saturating_sub(half_smooth);
        let hi = (stop + half_smooth + 1).min(samples.len());
        let power = samples[lo..hi]
            .iter()
            .map(|sample| sample.re * sample.re + sample.im * sample.im)
            .sum::<f32>()
            / (hi - lo) as f32;
        if power < half_amplitude_power {
            break;
        }
        stop += 1;
    }
    let duration_ms = (stop - start) as f32 * 1_000.0 / CHANNEL_FS;
    if !(MIN_PULSE_MS..=MAX_PULSE_MS).contains(&duration_ms) {
        return None;
    }

    let pulse = &samples[start..stop];
    let total_power: f64 = pulse
        .iter()
        .map(|s| (s.re as f64) * (s.re as f64) + (s.im as f64) * (s.im as f64))
        .sum();
    if !total_power.is_finite() || total_power <= 0.0 {
        return None;
    }

    let mut best = (0.0f32, 0.0f32);
    let steps = (2.0 * search_half_width_hz / SEARCH_STEP_HZ).round() as usize;
    for step in 0..=steps {
        let frequency_hz =
            expected_offset_hz - search_half_width_hz + (step as f32) * SEARCH_STEP_HZ;
        let angle = -std::f64::consts::TAU * (frequency_hz as f64) / (CHANNEL_FS as f64);
        let (sin, cos) = angle.sin_cos();
        let rotation = Complex32::new(cos as f32, sin as f32);
        let mut oscillator = Complex32::new(1.0, 0.0);
        let mut sum = Complex32::new(0.0, 0.0);
        for &sample in pulse {
            sum.re += sample.re * oscillator.re - sample.im * oscillator.im;
            sum.im += sample.re * oscillator.im + sample.im * oscillator.re;
            oscillator = Complex32::new(
                oscillator.re * rotation.re - oscillator.im * rotation.im,
                oscillator.re * rotation.im + oscillator.im * rotation.re,
            );
        }
        let coherent_power = (sum.re as f64).powi(2) + (sum.im as f64).powi(2);
        let tone_power = coherent_power / (pulse.len() as f64).powi(2);
        let excess_power = (total_power / pulse.len() as f64 - f64::from(quiet_power)).max(1e-30);
        let purity = (tone_power / excess_power) as f32;
        if purity > best.0 {
            best = (purity, frequency_hz);
        }
    }

    let tone_power = best.0 as f64 * (total_power / pulse.len() as f64 - f64::from(quiet_power));
    let narrow_quiet = f64::from(quiet_power) * 500.0 / f64::from(CHANNEL_FS);
    let tone_db = 10.0 * (tone_power / narrow_quiet.max(1e-30)).log10();
    if best.0 < MIN_PURITY || tone_db < f64::from(LOOK_DB) {
        return None;
    }
    Some(PulseMeasurement {
        start_sample: start,
        stop_sample: stop,
        duration_ms,
        offset_hz: best.1,
        purity: best.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::TAU;

    #[test]
    fn recognizes_expected_idle_tone_and_rejects_wrong_width_or_frequency() {
        let mut pulse = vec![Complex32::new(0.0, 0.0); 300];
        for i in 60..210 {
            let phase = TAU * EXPECTED_OFFSET_HZ * (i as f32) / CHANNEL_FS;
            let (sin, cos) = phase.sin_cos();
            pulse[i] = Complex32::new(cos, sin);
        }
        let measurement = inspect_idle_pulse(&pulse).expect("expected a 2 ms tone pulse");
        assert!((measurement.duration_ms - 2.0).abs() < 0.1);
        assert!((measurement.offset_hz - EXPECTED_OFFSET_HZ).abs() <= SEARCH_STEP_HZ);
        assert!(measurement.purity >= MIN_PURITY);

        let mut wrong_frequency = vec![Complex32::new(0.0, 0.0); 300];
        for i in 60..210 {
            let phase = TAU * 1_000.0 * (i as f32) / CHANNEL_FS;
            let (sin, cos) = phase.sin_cos();
            wrong_frequency[i] = Complex32::new(cos, sin);
        }
        assert!(inspect_idle_pulse(&wrong_frequency).is_none());
    }
}
