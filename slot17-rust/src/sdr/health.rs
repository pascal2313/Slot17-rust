use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Fraction of ADC rail-clipped samples (`0.1%` = `0.001`) above which an analysis window
/// is flagged as `adc_saturated` (identical to `Slot17-main` `p0/pipeline.py:135`).
pub const ADC_SATURATION_FRACTION_THRESHOLD: f32 = 0.001;

/// Default USB stall threshold (`3.0 s` without samples) matching `receiver_rtlsdr.py:SILENT_S`.
pub const DEFAULT_USB_STALL_TIMEOUT: Duration = Duration::from_secs(3);

/// Lost samples make the detector "degraded" for this long after the last loss (Slot17 1.13.0), not for the rest of
/// the session. A loss that comes back after it had passed counts twice as long each time, up to the maximum;
/// after `FAULT_FORGET` without loss it starts at `FAULT_PAST` again.
const FAULT_PAST: Duration = Duration::from_secs(600);
const FAULT_PAST_MAX: Duration = Duration::from_secs(3600);
const FAULT_FORGET: Duration = Duration::from_secs(14_400);

/// Lock-free atomic telemetry & discontinuity bridge between the real-time SDR reader thread,
/// the DSP worker thread, and (in Phase 3) the GPIO LED / Web status reporters.
///
/// Every counter update is a single relaxed/release atomic instruction — zero mutexes,
/// zero heap allocations.
pub struct StreamHealthMonitor {
    started_at: Instant,
    startup_grace: Duration,
    /// Monotonically incremented whenever a USB overflow / sample gap occurs.
    discontinuity_gen: AtomicU64,
    /// Cumulative dropped hardware batches/samples during the initial startup grace period.
    startup_drops: AtomicU64,
    /// Cumulative dropped hardware batches/samples AFTER the startup grace period.
    fault_drops: AtomicU64,
    /// When samples were last lost after the grace period, and how long that counts (microseconds; 0 = never).
    /// Written only by the reader thread.
    last_fault_us: AtomicU64,
    fault_hold_us: AtomicU64,
    /// Cumulative samples delivered by the SDR reader thread.
    total_samples: AtomicU64,
    /// Cumulative samples hitting the ADC min/max rails (`0`/`255` on 8-bit, `>=32700` on 16-bit).
    clipped_samples: AtomicU64,
    /// Monotonic timestamp (microseconds since `started_at`) of the last received sample batch.
    last_rx_us: AtomicU64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealthSnapshot {
    pub uptime_s: f64,
    pub in_startup_grace: bool,
    pub discontinuity_gen: u64,
    pub startup_drops: u64,
    pub fault_drops: u64,
    /// Samples were lost recently enough to call the detector degraded now.
    pub fault_current: bool,
    pub total_samples: u64,
    pub clipped_samples: u64,
    pub since_last_rx_s: f64,
    pub stalled: bool,
}

impl StreamHealthMonitor {
    pub fn new(startup_grace: Duration) -> Self {
        Self {
            started_at: Instant::now(),
            startup_grace,
            discontinuity_gen: AtomicU64::new(0),
            startup_drops: AtomicU64::new(0),
            fault_drops: AtomicU64::new(0),
            last_fault_us: AtomicU64::new(0),
            fault_hold_us: AtomicU64::new(0),
            total_samples: AtomicU64::new(0),
            clipped_samples: AtomicU64::new(0),
            last_rx_us: AtomicU64::new(0),
        }
    }

    /// Record a successful batch of `samples` with `clipped` ADC rail hits.
    #[inline]
    pub fn record_rx_batch(&self, samples: usize, clipped: usize) {
        if samples == 0 {
            return;
        }
        self.total_samples
            .fetch_add(samples as u64, Ordering::Relaxed);
        if clipped > 0 {
            self.clipped_samples
                .fetch_add(clipped as u64, Ordering::Relaxed);
        }
        let now_us = self.started_at.elapsed().as_micros() as u64;
        self.last_rx_us.store(now_us, Ordering::Release);
    }

    /// Record a hardware USB overflow / sample-drop event (`dropped_count >= 1`).
    ///
    /// Increments `discontinuity_gen` (with `Release` ordering) so the DSP thread discards
    /// any window spanning the gap, and classifies the drop as `startup_drops` vs `fault_drops`.
    #[inline]
    pub fn record_drop(&self, dropped_count: u64) -> bool {
        let n = dropped_count.max(1);
        let in_grace = self.started_at.elapsed() < self.startup_grace;
        if in_grace {
            self.startup_drops.fetch_add(n, Ordering::Relaxed);
        } else {
            self.note_fault(self.started_at.elapsed().as_micros() as u64);
            self.fault_drops.fetch_add(n, Ordering::Relaxed);
        }
        self.discontinuity_gen.fetch_add(1, Ordering::Release);
        !in_grace
    }

    fn note_fault(&self, now_us: u64) {
        let hold = self.fault_hold_us.load(Ordering::Relaxed);
        let quiet = now_us.saturating_sub(self.last_fault_us.load(Ordering::Relaxed));
        let next = if hold == 0 || quiet >= FAULT_FORGET.as_micros() as u64 {
            FAULT_PAST.as_micros() as u64
        } else if quiet >= hold {
            (2 * hold).min(FAULT_PAST_MAX.as_micros() as u64)
        } else {
            hold
        };
        self.last_fault_us.store(now_us, Ordering::Relaxed);
        self.fault_hold_us.store(next, Ordering::Release);
    }

    fn fault_current_at(&self, now_us: u64) -> bool {
        let hold = self.fault_hold_us.load(Ordering::Acquire);
        hold > 0 && now_us.saturating_sub(self.last_fault_us.load(Ordering::Relaxed)) < hold
    }

    /// Whether samples were lost recently enough to call the detector degraded now.
    pub fn fault_current(&self) -> bool {
        self.fault_current_at(self.started_at.elapsed().as_micros() as u64)
    }

    #[inline]
    pub fn discontinuity_gen(&self) -> u64 {
        self.discontinuity_gen.load(Ordering::Acquire)
    }

    #[inline]
    pub fn total_drops(&self) -> u64 {
        self.startup_drops.load(Ordering::Relaxed) + self.fault_drops.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn fault_drops(&self) -> u64 {
        self.fault_drops.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn clipped_samples(&self) -> u64 {
        self.clipped_samples.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn total_samples(&self) -> u64 {
        self.total_samples.load(Ordering::Relaxed)
    }

    pub fn snapshot(&self, stall_timeout: Duration) -> HealthSnapshot {
        let elapsed = self.started_at.elapsed();
        let now_us = elapsed.as_micros() as u64;
        let last_us = self.last_rx_us.load(Ordering::Acquire);
        let since_rx_us = now_us.saturating_sub(last_us);
        let since_last_rx_s = (since_rx_us as f64) * 1e-6;
        let total = self.total_samples.load(Ordering::Relaxed);

        HealthSnapshot {
            uptime_s: elapsed.as_secs_f64(),
            in_startup_grace: elapsed < self.startup_grace,
            discontinuity_gen: self.discontinuity_gen.load(Ordering::Acquire),
            startup_drops: self.startup_drops.load(Ordering::Relaxed),
            fault_drops: self.fault_drops.load(Ordering::Relaxed),
            fault_current: self.fault_current_at(now_us),
            total_samples: total,
            clipped_samples: self.clipped_samples.load(Ordering::Relaxed),
            since_last_rx_s,
            stalled: total > 0 && Duration::from_micros(since_rx_us) >= stall_timeout,
        }
    }
}

/// Window-level delta tracker used on the DSP thread to compute exact per-window
/// ADC clipping fraction (`adc_saturated`) without extra passes over the float IQ buffer.
#[derive(Debug, Default, Clone, Copy)]
pub struct WindowClipTracker {
    prev_total: u64,
    prev_clipped: u64,
}

impl WindowClipTracker {
    /// Compute `(clipped_fraction, adc_saturated)` since the previous window boundary.
    #[inline]
    pub fn poll_window(&mut self, health: &StreamHealthMonitor) -> (f32, bool) {
        let cur_total = health.total_samples();
        let cur_clipped = health.clipped_samples();
        let d_total = cur_total.saturating_sub(self.prev_total);
        let d_clipped = cur_clipped.saturating_sub(self.prev_clipped);
        self.prev_total = cur_total;
        self.prev_clipped = cur_clipped;

        if d_total == 0 {
            return (0.0, false);
        }
        let frac = (d_clipped as f32) / (d_total as f32);
        (frac, frac >= ADC_SATURATION_FRACTION_THRESHOLD)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_loss_passes_and_counts_longer_when_it_comes_back() {
        let min = |m: u64| m * 60_000_000;
        let health = StreamHealthMonitor::new(Duration::ZERO);
        assert!(!health.fault_current_at(min(1)));
        health.note_fault(min(1));
        assert!(health.fault_current_at(min(10)));
        assert!(!health.fault_current_at(min(11)));
        // Back after it had passed: twenty minutes, then forty.
        health.note_fault(min(20));
        assert!(health.fault_current_at(min(39)));
        assert!(!health.fault_current_at(min(40)));
        // Again while it still counts: the time starts over, no longer.
        health.note_fault(min(39));
        assert!(health.fault_current_at(min(58)));
        assert!(!health.fault_current_at(min(59)));
        // Four quiet hours later it is a first loss again.
        health.note_fault(min(39 + 240));
        assert!(!health.fault_current_at(min(39 + 250)));
    }
}
