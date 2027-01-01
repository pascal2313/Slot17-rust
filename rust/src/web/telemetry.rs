use std::fs;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

/// Lightweight host health metrics read directly from Linux `/proc` & `/sys/class/thermal`
/// without pulling in heavy system-monitoring crates.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct HostMetrics {
    pub sys_cpu_pct: f32,
    pub temp_c: Option<f32>,
    pub load_1m: f32,
    pub mem_free_mb: f32,
}

pub struct HostTelemetrySampler {
    last_sample_at: Option<Instant>,
    prev_sys_total: u64,
    prev_sys_idle: u64,
    cached: HostMetrics,
}

impl Default for HostTelemetrySampler {
    fn default() -> Self {
        Self::new()
    }
}

impl HostTelemetrySampler {
    pub fn new() -> Self {
        let mut s = Self {
            last_sample_at: None,
            prev_sys_total: 0,
            prev_sys_idle: 0,
            cached: HostMetrics::default(),
        };
        let _ = s.sample_now();
        s
    }

    /// Return cached metrics if sampled within `min_interval` (`4s`), otherwise refresh from `/proc`.
    pub fn poll(&mut self, min_interval: Duration) -> HostMetrics {
        if let Some(last) = self.last_sample_at {
            if last.elapsed() < min_interval {
                return self.cached;
            }
        }
        self.sample_now()
    }

    pub fn sample_now(&mut self) -> HostMetrics {
        self.last_sample_at = Some(Instant::now());

        // 1. System CPU % from `/proc/stat` first `cpu ` line
        if let Ok(stat) = fs::read_to_string("/proc/stat") {
            if let Some(line) = stat.lines().find(|l| l.starts_with("cpu ")) {
                let nums: Vec<u64> = line
                    .split_whitespace()
                    .skip(1)
                    .filter_map(|t| t.parse::<u64>().ok())
                    .collect();
                if nums.len() >= 4 {
                    let idle = nums[3] + nums.get(4).copied().unwrap_or(0);
                    let total: u64 = nums.iter().sum();
                    let d_total = total.saturating_sub(self.prev_sys_total);
                    let d_idle = idle.saturating_sub(self.prev_sys_idle);
                    if self.prev_sys_total > 0 && d_total > 0 {
                        let busy = d_total.saturating_sub(d_idle);
                        self.cached.sys_cpu_pct = ((busy as f32) / (d_total as f32)) * 100.0;
                    }
                    self.prev_sys_total = total;
                    self.prev_sys_idle = idle;
                }
            }
        }

        // 2. SoC temperature from `/sys/class/thermal/thermal_zone0/temp` (millidegrees C on RPi & Orange Pi)
        if let Ok(t_raw) = fs::read_to_string("/sys/class/thermal/thermal_zone0/temp") {
            if let Ok(milli_c) = t_raw.trim().parse::<f32>() {
                self.cached.temp_c = Some(if milli_c > 250.0 {
                    milli_c * 0.001
                } else {
                    milli_c
                });
            }
        }

        // 3. 1-minute load average from `/proc/loadavg`
        if let Ok(l_raw) = fs::read_to_string("/proc/loadavg") {
            if let Some(first) = l_raw.split_whitespace().next() {
                if let Ok(v) = first.parse::<f32>() {
                    self.cached.load_1m = v;
                }
            }
        }

        // 4. Available RAM in MiB from `/proc/meminfo` (`MemAvailable:` in kB)
        if let Ok(mem_raw) = fs::read_to_string("/proc/meminfo") {
            for line in mem_raw.lines() {
                if let Some(rest) = line.strip_prefix("MemAvailable:") {
                    if let Some(kb_str) = rest.split_whitespace().next() {
                        if let Ok(kb) = kb_str.parse::<f32>() {
                            self.cached.mem_free_mb = kb / 1024.0;
                            break;
                        }
                    }
                }
            }
        }

        self.cached
    }
}
