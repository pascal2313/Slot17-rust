use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

pub const PERIOD_S: f64 = 4.08;
const MAX_SKIP: u32 = 3;
const MATCH_S: f64 = 0.0025;
const SAME_S: f64 = 0.004;
const TONE_HZ: f32 = 300.0;
const FORGET_S: f64 = MAX_SKIP as f64 * PERIOD_S + 0.6;
const TREND_DB: f32 = 6.0;
const TREND_S: f64 = 30.0;
const TREND_MIN: usize = 3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DuePulse {
    pub train_id: u64,
    pub channel: u16,
    pub at_s: f64,
    pub tone_hz: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StandbyTrend {
    Rising,
    Steady,
    Falling,
}

impl StandbyTrend {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Rising => "rising",
            Self::Steady => "steady",
            Self::Falling => "falling",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StandbyInfo {
    pub train: u64,
    pub train_pulses: u32,
    pub train_s: f32,
    pub train_peak_db: Option<f32>,
    pub trend: Option<StandbyTrend>,
    pub radios: usize,
    pub followed: bool,
}

#[derive(Debug)]
struct Train {
    id: u64,
    channel: u16,
    first_s: f64,
    last_s: f64,
    tone_hz: Option<f32>,
    pulses: u32,
    levels: VecDeque<(f64, f32)>,
    peak_db: Option<f32>,
}

impl Train {
    fn take(&mut self, at_s: f64, level_db: f32, tone_hz: Option<f32>) {
        self.last_s = self.last_s.max(at_s);
        if tone_hz.is_some() {
            self.tone_hz = tone_hz;
        }
        self.pulses += 1;
        self.levels.push_back((at_s, level_db));
        self.peak_db = Some(self.peak_db.map_or(level_db, |peak| peak.max(level_db)));
        while self
            .levels
            .front()
            .map_or(false, |(time, _)| at_s - time > TREND_S)
        {
            self.levels.pop_front();
        }
    }

    fn trend(&self) -> Option<StandbyTrend> {
        if self.levels.len() < TREND_MIN {
            return None;
        }
        let newest = self.levels.back()?.1;
        let min = self
            .levels
            .iter()
            .map(|(_, level)| *level)
            .fold(f32::INFINITY, f32::min);
        let max = self
            .levels
            .iter()
            .map(|(_, level)| *level)
            .fold(f32::NEG_INFINITY, f32::max);
        if newest - min >= TREND_DB && newest >= max - 1.0 {
            Some(StandbyTrend::Rising)
        } else if max - newest >= TREND_DB && newest <= min + 1.0 {
            Some(StandbyTrend::Falling)
        } else {
            Some(StandbyTrend::Steady)
        }
    }
}

#[derive(Debug, Default)]
pub struct StandbyTracker {
    trains: Vec<Train>,
    next_id: u64,
}

impl StandbyTracker {
    pub fn adjust_ppm(&mut self, delta_ppm: f32) {
        if !delta_ppm.is_finite() {
            return;
        }
        for train in &mut self.trains {
            if let Some(tone_hz) = train.tone_hz {
                let channel_hz = 380_012_500.0 + f64::from(train.channel) * 25_000.0;
                train.tone_hz = Some(tone_hz - (channel_hz * f64::from(delta_ppm) * 1e-6) as f32);
            }
        }
    }

    pub fn due(&mut self, start_s: f64, stop_s: f64, out: &mut Vec<DuePulse>) {
        self.forget(start_s);
        out.clear();
        for train in &self.trains {
            for skip in 1..=MAX_SKIP {
                let at_s = train.last_s + skip as f64 * PERIOD_S;
                if start_s <= at_s && at_s < stop_s {
                    out.push(DuePulse {
                        train_id: train.id,
                        channel: train.channel,
                        at_s,
                        tone_hz: train.tone_hz,
                    });
                    break;
                }
            }
        }
    }

    pub fn add(
        &mut self,
        channel: u16,
        at_s: f64,
        level_db: f32,
        tone_hz: f32,
        followed: bool,
    ) -> StandbyInfo {
        self.forget(at_s);
        let mut best: Option<(f64, usize)> = None;
        for (index, train) in self.trains.iter().enumerate() {
            if train.channel != channel {
                continue;
            }
            let dt = at_s - train.last_s;
            if dt.abs() < SAME_S {
                return self.describe(index, at_s, followed);
            }
            let periods = (dt / PERIOD_S).round();
            let offset = (dt - periods * PERIOD_S).abs();
            if !(1.0..=MAX_SKIP as f64).contains(&periods)
                || offset > MATCH_S
                || train
                    .tone_hz
                    .map_or(false, |known| (tone_hz - known).abs() > TONE_HZ)
            {
                continue;
            }
            if best.map_or(true, |(best_offset, _)| offset < best_offset) {
                best = Some((offset, index));
            }
        }

        let index = if let Some((_, index)) = best {
            index
        } else {
            self.next_id += 1;
            self.trains.push(Train {
                id: self.next_id,
                channel,
                first_s: at_s,
                last_s: at_s,
                tone_hz: Some(tone_hz),
                pulses: 0,
                levels: VecDeque::new(),
                peak_db: None,
            });
            self.trains.len() - 1
        };
        self.trains[index].take(at_s, level_db, Some(tone_hz));
        self.describe(index, at_s, followed)
    }

    fn forget(&mut self, now_s: f64) {
        self.trains
            .retain(|train| now_s - train.last_s <= FORGET_S);
    }

    fn radios(&self, channel: u16) -> usize {
        let mut live = false;
        let mut repeated = 0;
        for train in self.trains.iter().filter(|train| train.channel == channel) {
            live = true;
            if train.pulses >= 2 {
                repeated += 1;
            }
        }
        repeated.max(if live { 1 } else { 0 })
    }

    fn describe(&self, index: usize, at_s: f64, followed: bool) -> StandbyInfo {
        let train = &self.trains[index];
        StandbyInfo {
            train: train.id,
            train_pulses: train.pulses,
            train_s: (at_s - train.first_s).max(0.0) as f32,
            train_peak_db: train.peak_db,
            trend: train.trend(),
            radios: self.radios(train.channel),
            followed,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn groups_repeated_pulses_and_reports_followed_radio_trend() {
        let mut tracker = StandbyTracker::default();
        let first = tracker.add(44, 1.0, 20.0, -2_250.0, false);
        let due = {
            let mut out = Vec::new();
            tracker.due(5.0, 5.2, &mut out);
            out
        };
        assert_eq!(due.len(), 1);
        assert_eq!(due[0].train_id, first.train);
        assert!((due[0].at_s - 5.08).abs() < 1e-9);

        let second = tracker.add(44, 5.08, 27.0, -2_240.0, true);
        let third = tracker.add(44, 9.16, 34.0, -2_230.0, true);
        assert_eq!(second.train, first.train);
        assert_eq!(third.train_pulses, 3);
        assert_eq!(third.radios, 1);
        assert_eq!(third.trend, Some(StandbyTrend::Rising));
        assert!(third.followed);
        assert!((third.train_s - 8.16).abs() < 0.001);
    }

    #[test]
    fn keeps_two_radio_rhythms_separate_and_forgets_stale_trains() {
        let mut tracker = StandbyTracker::default();
        let a = tracker.add(91, 1.0, 20.0, -2_250.0, false);
        let b = tracker.add(91, 2.0, 20.0, -1_900.0, false);
        assert_ne!(a.train, b.train);
        tracker.add(91, 5.08, 20.0, -2_250.0, true);
        tracker.add(91, 6.08, 20.0, -1_900.0, true);
        assert_eq!(tracker.radios(91), 2);

        let mut due = Vec::new();
        tracker.due(20.0, 20.1, &mut due);
        assert!(due.is_empty());
        assert_eq!(tracker.radios(91), 0);
    }

    #[test]
    fn keeps_follow_tone_aligned_when_receiver_correction_changes() {
        let mut tracker = StandbyTracker::default();
        let first = tracker.add(100, 1.0, 20.0, -680.0, false);
        tracker.adjust_ppm(4.1);
        let mut due = Vec::new();
        tracker.due(5.0, 5.2, &mut due);
        assert_eq!(due[0].train_id, first.train);
        assert!((due[0].tone_hz.unwrap() + 2_250.0).abs() < 5.0);
    }
}
