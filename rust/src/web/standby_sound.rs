use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

pub(super) const STRONG_RADIO_DB: f32 = 25.0;
const FIRST_PIP_DB: f32 = 35.0;
const REPEAT_PIP_DB: f32 = 25.0;
const PRIOR_PULSE_DB: f32 = 20.0;
const PRIOR_PULSE_WINDOW: Duration = Duration::from_millis(12_250);
const CHANNEL_PIP_GAP: Duration = Duration::from_secs(60);
const GLOBAL_PIP_GAP: Duration = Duration::from_secs(12);
/// A radio very close (Slot17 1.13.0): a mark of its own, also for a radio already showing.
const CLOSE_DB: f32 = 50.0;
const CLOSE_CHANNEL_GAP: Duration = Duration::from_secs(60);
const CLOSE_GLOBAL_GAP: Duration = Duration::from_secs(12);
pub(super) const STANDBY_VISIBLE_FOR: Duration = Duration::from_secs(13);

/// What a pulse earns: a pip for a strong new radio, or the double pip for one very close.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum StandbyMark {
    New,
    Close,
}

#[derive(Debug, Default)]
pub(super) struct StandbySoundTracker {
    recent_by_train: HashMap<(u16, u64), VecDeque<(Instant, f32)>>,
    live_until: HashMap<u16, Instant>,
    last_by_channel: HashMap<u16, Instant>,
    last_any: Option<Instant>,
    last_close_by_channel: HashMap<u16, Instant>,
    last_close_any: Option<Instant>,
}

impl StandbySoundTracker {
    pub(super) fn observe(
        &mut self,
        channel: u16,
        train: u64,
        at: Instant,
        strength_db: f32,
        followed: bool,
    ) -> Option<StandbyMark> {
        if followed || !strength_db.is_finite() {
            return None;
        }

        let prior = {
            let pulses = self.recent_by_train.entry((channel, train)).or_default();
            while pulses.front().map_or(false, |(seen, _)| {
                at.saturating_duration_since(*seen) > PRIOR_PULSE_WINDOW
            }) {
                pulses.pop_front();
            }
            let prior = pulses
                .iter()
                .map(|(_, level)| *level)
                .fold(None, |best: Option<f32>, level| {
                    Some(best.map_or(level, |current| current.max(level)))
                });
            pulses.push_back((at, strength_db));
            prior
        };

        if self.recent_by_train.len() > 256 {
            self.recent_by_train.retain(|_, pulses| {
                pulses.back().map_or(false, |(seen, _)| {
                    at.saturating_duration_since(*seen) <= PRIOR_PULSE_WINDOW
                })
            });
        }

        let pip_candidate = strength_db >= FIRST_PIP_DB
            || (strength_db >= REPEAT_PIP_DB
                && prior.map_or(false, |level| level >= PRIOR_PULSE_DB));
        if !pip_candidate {
            return None;
        }

        let newly_present = self
            .live_until
            .get(&channel)
            .map_or(true, |until| at > *until);
        self.live_until.insert(channel, at + STANDBY_VISIBLE_FOR);
        let elapsed_since = |last: Option<&Instant>, gap: Duration| {
            last.map_or(true, |last| at.saturating_duration_since(*last) >= gap)
        };
        if strength_db >= CLOSE_DB
            && elapsed_since(self.last_close_by_channel.get(&channel), CLOSE_CHANNEL_GAP)
            && elapsed_since(self.last_close_any.as_ref(), CLOSE_GLOBAL_GAP)
        {
            // It counts as this channel's pip too, so no pip for a new radio follows within the minute.
            self.last_close_by_channel.insert(channel, at);
            self.last_close_any = Some(at);
            self.last_by_channel.insert(channel, at);
            self.last_any = Some(at);
            return Some(StandbyMark::Close);
        }
        if !newly_present
            || self.last_by_channel.get(&channel).map_or(false, |last| {
                at.saturating_duration_since(*last) < CHANNEL_PIP_GAP
            })
            || self.last_any.map_or(false, |last| {
                at.saturating_duration_since(last) < GLOBAL_PIP_GAP
            })
        {
            return None;
        }

        self.last_by_channel.insert(channel, at);
        self.last_any = Some(at);
        Some(StandbyMark::New)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(seconds: u64) -> Instant {
        Instant::now() + Duration::from_secs(seconds)
    }

    #[test]
    fn pip_requires_a_strong_new_radio_or_a_strong_repeat_after_a_prior_pulse() {
        let mut tracker = StandbySoundTracker::default();
        assert_eq!(tracker.observe(12, 1, at(0), 30.0, false), None);
        assert_eq!(tracker.observe(12, 1, at(4), 25.0, false), Some(StandbyMark::New));
        assert_eq!(tracker.observe(12, 1, at(8), 36.0, false), None);
        assert_eq!(tracker.observe(12, 1, at(65), 35.0, false), Some(StandbyMark::New));
    }

    #[test]
    fn suppresses_followed_pulses_and_enforces_global_gap() {
        let mut tracker = StandbySoundTracker::default();
        assert_eq!(tracker.observe(12, 1, at(0), 40.0, true), None);
        assert_eq!(tracker.observe(12, 1, at(1), 35.0, false), Some(StandbyMark::New));
        assert_eq!(tracker.observe(13, 2, at(2), 35.0, false), None);
        assert_eq!(tracker.observe(13, 2, at(16), 35.0, false), Some(StandbyMark::New));
    }

    #[test]
    fn a_very_close_radio_is_marked_even_when_already_showing() {
        let start = Instant::now();
        let at = |s| start + Duration::from_secs(s);
        let mut tracker = StandbySoundTracker::default();
        assert_eq!(tracker.observe(12, 1, at(0), 36.0, false), Some(StandbyMark::New));
        assert_eq!(tracker.observe(12, 1, at(4), 49.9, false), None);
        assert_eq!(tracker.observe(12, 1, at(8), 52.0, false), Some(StandbyMark::Close));
        // Another channel within 12 s, the same channel within the minute, then both again.
        assert_eq!(tracker.observe(13, 2, at(10), 55.0, false), None);
        assert_eq!(tracker.observe(13, 2, at(21), 55.0, false), Some(StandbyMark::Close));
        assert_eq!(tracker.observe(12, 1, at(60), 60.0, false), None);
        assert_eq!(tracker.observe(12, 1, at(69), 60.0, false), Some(StandbyMark::Close));
        assert_eq!(tracker.observe(14, 3, at(90), 60.0, true), None);
    }
}
