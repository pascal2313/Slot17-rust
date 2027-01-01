//! Non-blocking GPIO controller for Status-LED, SNR-scaled Burst-LED, and optional
//! standalone 3.3V Piezo-Buzzer via Linux `/dev/gpiochip*` (`gpiocdev`).
//!
//! All communication from the real-time DSP thread uses lock-free atomics (`0 ns` blocking,
//! `0` allocations) serviced by a lightweight `25 ms` background pattern thread.

pub mod linux_cdev;

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use tracing::info;

use crate::config::GpioConfig;

/// High-level detector health state displayed on the physical Status LED.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DetectorLedState {
    Stopped = 0,
    ListeningHealthy = 1,
    FaultOrDrops = 2,
}

impl DetectorLedState {
    #[inline]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::ListeningHealthy,
            2 => Self::FaultOrDrops,
            _ => Self::Stopped,
        }
    }
}

/// Instantaneous logical pin states (`true` = logically active; hardware active-low is handled by `gpiocdev`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PinOutputs {
    pub status_led: bool,
    pub burst_led: bool,
    pub buzzer: bool,
}

/// Low-level pin sink implemented by `LinuxCdevBackend` on Linux SBCs and mocks in tests.
pub trait GpioPinBackend: Send {
    fn apply(&mut self, out: PinOutputs);
}

#[derive(Default)]
pub struct NoopPinBackend;

impl GpioPinBackend for NoopPinBackend {
    fn apply(&mut self, _out: PinOutputs) {}
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum BurstStrengthTier {
    Weak = 1,     // < 20 dB:  2.5 Hz blink (200 ms ON / 200 ms OFF) for 1.6 s
    Moderate = 2, // 20..35 dB: 6.25 Hz blink (80 ms ON / 80 ms OFF) for 2.0 s
    Strong = 3,   // >= 35 dB: 12.5 Hz urgent strobe (40 ms ON / 40 ms OFF) for 2.5 s
}

impl BurstStrengthTier {
    #[inline]
    fn from_snr_db(snr_db: f32) -> Self {
        if snr_db >= 35.0 {
            Self::Strong
        } else if snr_db >= 20.0 {
            Self::Moderate
        } else {
            Self::Weak
        }
    }

    #[inline]
    const fn half_period_ms(self) -> u64 {
        match self {
            Self::Weak => 200,
            Self::Moderate => 80,
            Self::Strong => 40,
        }
    }

    #[inline]
    const fn hold_ms(self) -> u64 {
        match self {
            Self::Weak => 1_600,
            Self::Moderate => 2_000,
            Self::Strong => 2_500,
        }
    }
}

/// Pure, deterministic LED & buzzer pattern state machine (zero OS sleeps, 100% unit-testable).
pub struct GpioPatternEngine {
    status: DetectorLedState,
    buzzer_configured: bool,
    buzzer_min_snr_db: f32,
    buzzer_cooldown_ms: u64,
    buzzer_muted: bool,

    active_burst: Option<(BurstStrengthTier, u64, u64)>, // (tier, start_ms, until_ms)
    active_chirp: Option<(bool, u64)>,                   // (double_chirp, start_ms)
    next_buzzer_allowed_ms: u64,
    last_buzzer_was_urgent: bool,
}

impl GpioPatternEngine {
    pub fn new(cfg: &GpioConfig) -> Self {
        Self {
            status: DetectorLedState::Stopped,
            buzzer_configured: cfg.buzzer_line.is_some(),
            buzzer_min_snr_db: cfg.buzzer_min_snr_db,
            buzzer_cooldown_ms: cfg.buzzer_cooldown_ms,
            buzzer_muted: false,
            active_burst: None,
            active_chirp: None,
            next_buzzer_allowed_ms: 0,
            last_buzzer_was_urgent: false,
        }
    }

    #[inline]
    pub fn set_status(&mut self, status: DetectorLedState) {
        self.status = status;
    }

    #[inline]
    pub fn set_buzzer_muted(&mut self, muted: bool) {
        self.buzzer_muted = muted;
        if muted {
            self.active_chirp = None;
        }
    }

    /// Trigger or escalate burst-LED blink and optional piezo-buzzer chirp at `now_ms`.
    pub fn trigger_burst(&mut self, snr_db: f32, now_ms: u64) {
        let tier = BurstStrengthTier::from_snr_db(snr_db);
        let new_until = now_ms + tier.hold_ms();

        match self.active_burst {
            Some((cur_tier, start_ms, cur_until)) if now_ms < cur_until => {
                if tier > cur_tier {
                    // Escalate blink rate immediately on stronger burst
                    self.active_burst = Some((tier, now_ms, new_until.max(cur_until)));
                } else {
                    // Keep smooth blink phase while extending hold window
                    self.active_burst = Some((cur_tier, start_ms, new_until.max(cur_until)));
                }
            }
            _ => {
                self.active_burst = Some((tier, now_ms, new_until));
            }
        }

        if self.buzzer_configured && !self.buzzer_muted && snr_db >= self.buzzer_min_snr_db {
            let is_urgent = snr_db >= 35.0;
            let cooldown_ready = now_ms >= self.next_buzzer_allowed_ms;
            let urgent_escalation = is_urgent && !self.last_buzzer_was_urgent;

            if cooldown_ready || urgent_escalation {
                self.active_chirp = Some((is_urgent, now_ms));
                self.next_buzzer_allowed_ms = now_ms + self.buzzer_cooldown_ms;
                self.last_buzzer_was_urgent = is_urgent;
            }
        }
    }

    /// Compute exact logical pin states at `now_ms`.
    pub fn tick(&mut self, now_ms: u64) -> PinOutputs {
        // 1. Status LED
        let status_led = match self.status {
            DetectorLedState::Stopped => false,
            // Calm 0.5 Hz heartbeat: 150 ms pulse every 2000 ms
            DetectorLedState::ListeningHealthy => (now_ms % 2_000) < 150,
            // Rapid double-flash every 1000 ms: 0..100 ON, 100..200 OFF, 200..300 ON
            DetectorLedState::FaultOrDrops => {
                let phase = now_ms % 1_000;
                phase < 100 || (200..300).contains(&phase)
            }
        };

        // 2. Burst LED (SNR-scaled frequency)
        let burst_led = match self.active_burst {
            Some((tier, start_ms, until_ms)) if now_ms < until_ms => {
                let elapsed = now_ms.saturating_sub(start_ms);
                let hp = tier.half_period_ms().max(1);
                ((elapsed / hp) & 1) == 0
            }
            _ => {
                self.active_burst = None;
                false
            }
        };

        // 3. Piezo Buzzer (75 ms single chirp, or 75 ms + 75 ms gap + 100 ms urgent double chirp)
        let buzzer = if self.buzzer_muted {
            false
        } else {
            match self.active_chirp {
                Some((double_chirp, start_ms)) => {
                    let elapsed = now_ms.saturating_sub(start_ms);
                    if !double_chirp {
                        if elapsed < 75 {
                            true
                        } else {
                            self.active_chirp = None;
                            false
                        }
                    } else if elapsed < 75 {
                        true
                    } else if elapsed < 150 {
                        false
                    } else if elapsed < 250 {
                        true
                    } else {
                        self.active_chirp = None;
                        false
                    }
                }
                None => false,
            }
        };

        PinOutputs {
            status_led,
            burst_led,
            buzzer,
        }
    }
}

struct SharedGpioAtomics {
    status: AtomicU8,
    buzzer_muted: AtomicBool,
    latest_snr_bits: AtomicU32,
    burst_seq: AtomicU64,
    shutdown: AtomicBool,
}

/// Thread-safe, lock-free handle shared between the DSP worker thread and the local Web UI.
#[derive(Clone)]
pub struct GpioHandle {
    shared: Arc<SharedGpioAtomics>,
}

impl GpioHandle {
    #[inline]
    pub fn set_status(&self, state: DetectorLedState) {
        self.shared.status.store(state as u8, Ordering::Release);
    }

    #[inline]
    pub fn status(&self) -> DetectorLedState {
        DetectorLedState::from_u8(self.shared.status.load(Ordering::Acquire))
    }

    /// Notify a confirmed TETRA burst (`0 ns` blocking, `0` allocations).
    #[inline]
    pub fn notify_burst(&self, snr_db: f32) {
        // Several channels can match in one window: keep the strongest until the LED thread reads it.
        // Non-negative floats order the same as their bits.
        self.shared
            .latest_snr_bits
            .fetch_max(snr_db.max(0.0).to_bits(), Ordering::Relaxed);
        self.shared.burst_seq.fetch_add(1, Ordering::Release);
    }

    #[inline]
    pub fn set_buzzer_muted(&self, muted: bool) {
        self.shared.buzzer_muted.store(muted, Ordering::Release);
    }

    #[inline]
    pub fn is_buzzer_muted(&self) -> bool {
        self.shared.buzzer_muted.load(Ordering::Acquire)
    }
}

/// Owns the optional background `gpio-led` timer thread and guarantees clean pin shutdown on Drop.
pub struct GpioWorker {
    handle: GpioHandle,
    thread: Option<JoinHandle<()>>,
}

impl GpioWorker {
    pub fn start(cfg: &GpioConfig) -> Self {
        let shared = Arc::new(SharedGpioAtomics {
            status: AtomicU8::new(DetectorLedState::Stopped as u8),
            buzzer_muted: AtomicBool::new(false),
            latest_snr_bits: AtomicU32::new(0.0f32.to_bits()),
            burst_seq: AtomicU64::new(0),
            shutdown: AtomicBool::new(false),
        });
        let handle = GpioHandle {
            shared: Arc::clone(&shared),
        };

        if !cfg.enabled {
            return Self {
                handle,
                thread: None,
            };
        }

        let backend: Box<dyn GpioPinBackend> = Self::open_platform_backend(cfg);
        let cfg_clone = cfg.clone();
        let thread = thread::Builder::new()
            .name("gpio-led".into())
            .spawn(move || Self::run_loop(cfg_clone, backend, shared))
            .ok();

        Self { handle, thread }
    }

    fn open_platform_backend(cfg: &GpioConfig) -> Box<dyn GpioPinBackend> {
        #[cfg(all(target_os = "linux", feature = "gpio"))]
        {
            match linux_cdev::LinuxCdevBackend::open(cfg) {
                Ok(b) => {
                    info!(
                        chip = %cfg.chip,
                        status_led = cfg.status_led_line,
                        burst_led = cfg.burst_led_line,
                        buzzer = ?cfg.buzzer_line,
                        active_low = cfg.active_low,
                        "Initialized Linux /dev/gpiochip character-device controller"
                    );
                    return Box::new(b);
                }
                Err(e) => {
                    tracing::warn!(error = %e, "Failed to open Linux gpiochip; falling back to no-op GPIO");
                }
            }
        }
        #[cfg(not(all(target_os = "linux", feature = "gpio")))]
        {
            let _ = cfg;
            info!("GPIO enabled in config on non-Linux build; running simulated no-op GPIO sink");
        }
        Box::new(NoopPinBackend)
    }

    fn run_loop(
        cfg: GpioConfig,
        mut backend: Box<dyn GpioPinBackend>,
        shared: Arc<SharedGpioAtomics>,
    ) {
        let t0 = Instant::now();
        let mut engine = GpioPatternEngine::new(&cfg);
        let mut seen_seq = 0u64;
        let mut last_out = PinOutputs::default();
        backend.apply(last_out);

        while !shared.shutdown.load(Ordering::Acquire) {
            let now_ms = t0.elapsed().as_millis() as u64;
            engine.set_status(DetectorLedState::from_u8(
                shared.status.load(Ordering::Acquire),
            ));
            engine.set_buzzer_muted(shared.buzzer_muted.load(Ordering::Acquire));

            let cur_seq = shared.burst_seq.load(Ordering::Acquire);
            if cur_seq != seen_seq {
                let snr = f32::from_bits(shared.latest_snr_bits.swap(0, Ordering::Relaxed));
                engine.trigger_burst(snr, now_ms);
                seen_seq = cur_seq;
            }

            let out = engine.tick(now_ms);
            // Issue kernel ioctl ONLY when at least one pin actually changes state!
            if out != last_out {
                backend.apply(out);
                last_out = out;
            }

            thread::sleep(Duration::from_millis(25));
        }

        backend.apply(PinOutputs::default());
    }

    #[inline]
    pub fn handle(&self) -> GpioHandle {
        self.handle.clone()
    }
}

impl Drop for GpioWorker {
    fn drop(&mut self) {
        self.handle.shared.shutdown.store(true, Ordering::Release);
        if let Some(jh) = self.thread.take() {
            let _ = jh.join();
        }
    }
}
