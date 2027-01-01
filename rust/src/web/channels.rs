//! The rows on the phone's screen: one per channel, from its matches and its idle radios' pulses.
//!
//! The two are kept apart (as in Slot17 1.12.0's `Channels`), so that a row whose pulse has passed
//! goes back to the match it had, or away, and never looks like a match itself.

use std::borrow::Cow;
use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

use super::slot17_compat::Slot17ChannelItem;
use super::standby_sound::{StandbyMark, StandbySoundTracker, STANDBY_VISIBLE_FOR, STRONG_RADIO_DB};
use super::StoredDetection;
use crate::dsp::standby::StandbyInfo;
use crate::dsp::DetectionEvent;

/// An idle radio shows from this level (Slot17 1.13.0; 25 dB before), silently: the sounds keep their own levels.
pub(super) const STANDBY_SHOW_DB: f32 = 10.0;
/// A channel with a match this recent shows the match, not an idle radio.
const IN_USE_FOR: Duration = Duration::from_secs(15);
/// A match keeps its row this long.
const HOLD: Duration = Duration::from_secs(60);
/// A standby row shows the loudest pulse of this long.
const LOUDEST_OF: Duration = Duration::from_secs(10);
const MAX_ROWS: usize = 8;
/// Age sent for a channel without a mark: older than any app looks at.
const NO_MARK_AGE_S: f64 = 999.0;

#[derive(Debug)]
struct StandbyRow {
    freq_mhz: f64,
    pulse_id: String,
    first_seen: Instant,
    seen_at: Instant,
    info: Option<StandbyInfo>,
    pulses: VecDeque<(Instant, f32)>,
    pip_at: Option<Instant>,
    close_at: Option<Instant>,
}

#[derive(Debug, Default)]
pub(super) struct ChannelBoard {
    matches: HashMap<u16, (Instant, StoredDetection)>,
    standby: HashMap<u16, StandbyRow>,
    sound: StandbySoundTracker,
}

fn within(now: Instant, at: Instant, span: Duration) -> bool {
    now.saturating_duration_since(at) <= span
}

impl ChannelBoard {
    pub(super) fn add_match(&mut self, item: StoredDetection) {
        let now = item.seen_at;
        let first = self
            .matches
            .get(&item.channel)
            .filter(|(_, old)| within(now, old.seen_at, HOLD))
            .map_or(now, |(first, _)| *first);
        self.matches.insert(item.channel, (first, item));
    }

    pub(super) fn add_pulse(&mut self, ev: &DetectionEvent, id: String, now: Instant) {
        let channel = ev.tetra_channel;
        let followed = ev.standby.as_ref().map_or(true, |info| info.followed);
        let mark = ev.standby.as_ref().and_then(|info| {
            self.sound
                .observe(channel, info.train, now, ev.snr_db, info.followed)
        });

        if followed || !(ev.snr_db >= STANDBY_SHOW_DB) {
            // Shows nothing by itself, but keeps the shown row's radio count and trend current.
            if let Some(row) = self.standby.get_mut(&channel) {
                if ev.standby.is_some() {
                    row.info = ev.standby.clone();
                }
            }
            return;
        }

        let row = self.standby.entry(channel).or_insert_with(|| StandbyRow {
            freq_mhz: ev.freq_mhz,
            pulse_id: String::new(),
            first_seen: now,
            seen_at: now,
            info: None,
            pulses: VecDeque::new(),
            pip_at: None,
            close_at: None,
        });
        row.seen_at = now;
        row.pulse_id = id;
        row.info = ev.standby.clone();
        row.pulses.push_back((now, ev.snr_db));
        while row.pulses.front().map_or(false, |(at, _)| !within(now, *at, HOLD)) {
            row.pulses.pop_front();
        }
        if mark.is_some() {
            row.pip_at = Some(now);
        }
        if mark == Some(StandbyMark::Close) {
            row.close_at = Some(now);
        }
    }

    /// The rows to show at `now`: newest first, idle radios under 25 dB after everything else.
    pub(super) fn rows(&mut self, now: Instant) -> Vec<Slot17ChannelItem> {
        self.matches.retain(|_, (_, m)| within(now, m.seen_at, HOLD));
        let matches = &self.matches;
        // A row whose pulse has passed stays only behind a match, for its pulse count and marks.
        self.standby.retain(|channel, row| {
            within(now, row.seen_at, STANDBY_VISIBLE_FOR)
                || (matches.contains_key(channel) && within(now, row.seen_at, HOLD))
        });

        let mut channels: Vec<u16> = self.matches.keys().copied().collect();
        channels.extend(self.standby.keys().filter(|ch| !self.matches.contains_key(ch)));
        let mut rows: Vec<Slot17ChannelItem> = channels
            .into_iter()
            .filter_map(|channel| self.row(channel, now))
            .collect();

        // With too many rows, a channel with a match goes before one with only an idle radio, and weak ones go first.
        let weak = |r: &Slot17ChannelItem| {
            r.standby && r.strength_db.unwrap_or(0.0) < STRONG_RADIO_DB
        };
        rows.sort_by(|a, b| {
            let (a_only, b_only) = (!self.matches.contains_key(&a.ch), !self.matches.contains_key(&b.ch));
            (a_only, weak(a))
                .cmp(&(b_only, weak(b)))
                .then(a.age_s.total_cmp(&b.age_s))
        });
        rows.truncate(MAX_ROWS);
        rows.sort_by(|a, b| weak(a).cmp(&weak(b)).then(a.age_s.total_cmp(&b.age_s)));
        rows
    }

    fn row(&self, channel: u16, now: Instant) -> Option<Slot17ChannelItem> {
        let age = |at: Instant| now.saturating_duration_since(at).as_secs_f64();
        let found = self.matches.get(&channel);
        let idle = self.standby.get(&channel);
        let present = idle.filter(|row| within(now, row.seen_at, STANDBY_VISIBLE_FOR));
        let shown_idle = present.filter(|row| {
            found.map_or(true, |(_, m)| {
                !within(now, m.seen_at, IN_USE_FOR) && row.seen_at >= m.seen_at
            })
        });

        let (freq_mhz, strength_db, seen_at) = match (shown_idle, found) {
            (Some(row), _) => {
                let loudest = row
                    .pulses
                    .iter()
                    .filter(|(at, _)| within(row.seen_at, *at, LOUDEST_OF))
                    .map(|(_, db)| *db)
                    .fold(f32::NEG_INFINITY, f32::max);
                (row.freq_mhz, loudest, row.seen_at)
            }
            (None, Some((_, m))) => (m.freq_mhz, m.snr_db, m.seen_at),
            (None, None) => return None,
        };
        let first_seen = match (found, idle) {
            (Some((first, _)), Some(row)) => (*first).min(row.first_seen),
            (Some((first, _)), None) => *first,
            (None, Some(row)) => row.first_seen,
            (None, None) => return None,
        };
        let hits_60s = found.map_or(1, |(_, m)| m.hits_60s.max(1));
        let call = found.map_or(false, |(_, m)| m.call_like);
        let info = present.and_then(|row| row.info.as_ref());

        Some(Slot17ChannelItem {
            ch: channel,
            freq_mhz,
            strength_db: Some(strength_db),
            age_s: age(seen_at),
            hits_60s,
            activity: shown_idle.is_none().then(|| {
                Cow::Borrowed(if call || hits_60s >= 4 { "active" } else { "intermittent" })
            }),
            call: call && shown_idle.is_none(),
            rising: false,
            standby: shown_idle.is_some(),
            radios: info.map_or(0, |info| info.radios),
            trend: info
                .and_then(|info| info.trend)
                .map(|trend| Cow::Borrowed(trend.as_str())),
            pulses_60s: idle.map_or(0, |row| {
                row.pulses.iter().filter(|(at, _)| within(now, *at, HOLD)).count()
            }),
            since_s: age(first_seen),
            // Both from the same `now`: the app takes the newest mark for a very close one when they are equal.
            pulse_age_s: Some(idle.and_then(|row| row.pip_at).map_or(NO_MARK_AGE_S, age)),
            close_age_s: Some(idle.and_then(|row| row.close_at).map_or(NO_MARK_AGE_S, age)),
            pulse_id: idle.map(|row| row.pulse_id.clone()),
            train: info.map(|info| info.train),
            train_pulses: info.map(|info| info.train_pulses),
            train_s: info.map(|info| info.train_s),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::tetra::{MatchRule, TrainingKind};

    fn pulse(channel: u16, snr_db: f32, followed: bool) -> DetectionEvent {
        DetectionEvent {
            window_id: 1,
            event_id: 1,
            tetra_channel: channel,
            frequency_hz: 382_812_500.0,
            freq_mhz: 382.8125,
            band_edge: false,
            air_channel: false,
            is_pulse: true,
            standby: Some(StandbyInfo {
                train: channel as u64,
                train_pulses: 1,
                train_s: 0.0,
                train_peak_db: None,
                trend: None,
                radios: 1,
                followed,
            }),
            training: None::<TrainingKind>,
            rule: None::<MatchRule>,
            snr_db,
            rssi_dbfs: -40.0,
            correlation: 0.0,
            modulation_coherence: 0.0,
            residual_offset_hz: 0.0,
            carrier_offset_hz: None,
            carrier_noise_hz: None,
            duration_ms: 2.0,
            stream_time_s: 1.0,
            hits_60s: 0,
            call_like: false,
            coincident_impulse: false,
        }
    }

    fn found(channel: u16, snr_db: f32, seen_at: Instant) -> StoredDetection {
        StoredDetection {
            id: "m".into(),
            channel,
            freq_mhz: 382.8125,
            snr_db,
            rssi_dbfs: -40.0,
            training: "nub1",
            rule: "standard",
            call_like: false,
            hits_60s: 1,
            seen_at,
        }
    }

    fn secs(s: u64) -> Duration {
        Duration::from_secs(s)
    }

    #[test]
    fn a_weak_idle_radio_shows_silently_after_every_match_and_goes_away() {
        let t = Instant::now();
        let mut board = ChannelBoard::default();
        board.add_match(found(107, 12.0, t));
        board.add_pulse(&pulse(20, 9.9, false), "p1".into(), t + secs(1));
        board.add_pulse(&pulse(21, 24.0, true), "p2".into(), t + secs(1));
        board.add_pulse(&pulse(22, 10.0, false), "p3".into(), t + secs(2));
        board.add_pulse(&pulse(23, 26.0, false), "p4".into(), t + secs(1));

        let rows = board.rows(t + secs(2));
        assert_eq!(rows.iter().map(|r| r.ch).collect::<Vec<_>>(), [23, 107, 22]);
        assert!(rows[2].standby && !rows[1].standby);
        assert_eq!(rows[2].pulse_age_s, Some(NO_MARK_AGE_S));
        assert_eq!(rows[2].close_age_s, Some(NO_MARK_AGE_S));

        // After 13 s the idle radios are gone, and never stand there as a match.
        let rows = board.rows(t + secs(16));
        assert_eq!(rows.iter().map(|r| r.ch).collect::<Vec<_>>(), [107]);
        assert!(board.rows(t + secs(61)).is_empty());
    }

    #[test]
    fn an_idle_radio_takes_the_row_only_when_the_match_is_past_and_gives_it_back() {
        let t = Instant::now();
        let mut board = ChannelBoard::default();
        board.add_match(found(107, 40.0, t));
        board.add_pulse(&pulse(107, 15.0, false), "p1".into(), t + secs(5));
        let row = &board.rows(t + secs(6))[0];
        assert_eq!((row.standby, row.strength_db, row.radios), (false, Some(40.0), 1));

        board.add_pulse(&pulse(107, 15.0, false), "p2".into(), t + secs(20));
        let row = &board.rows(t + secs(21))[0];
        assert_eq!((row.standby, row.strength_db), (true, Some(15.0)));

        let row = &board.rows(t + secs(34))[0];
        assert_eq!((row.standby, row.strength_db, row.radios), (false, Some(40.0), 0));
        assert_eq!(row.age_s, 34.0);
    }

    #[test]
    fn a_very_close_radio_gives_two_equal_ages_and_matches_go_first_when_full() {
        let t = Instant::now();
        let mut board = ChannelBoard::default();
        board.add_match(found(107, 12.0, t));
        for channel in 0..12 {
            board.add_pulse(&pulse(channel, 15.0, false), "p".into(), t + secs(1));
        }
        board.add_pulse(&pulse(50, 55.0, false), "p".into(), t + secs(1));
        let rows = board.rows(t + secs(2));
        assert_eq!(rows.len(), MAX_ROWS);
        assert_eq!((rows[0].ch, rows[1].ch), (50, 107));
        assert_eq!(rows[0].pulse_age_s, Some(1.0));
        assert_eq!(rows[0].close_age_s, rows[0].pulse_age_s);
    }
}
