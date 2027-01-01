use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crate::config::SdrDriver;
use crate::sdr::SdrError;

/// Known USB `(idVendor, idProduct)` pairs (lowercase 4-hex) for sysfs presence checks.
pub const AIRSPY_USB_IDS: &[(&str, &str)] = &[("1d50", "60a1")];
pub const RTLSDR_USB_IDS: &[(&str, &str)] = &[("0bda", "2838"), ("0bda", "2832")];

/// Process-wide guard enforcing **strictly one live hardware SDR session per process boot**.
///
/// Rationale (`Slot17-main` hard rule #3):
/// Airspy Mini LPC4370 USB firmware can wedge its vendor-request endpoint if closed and
/// reopened within a running session (requiring physical USB VBUS power cycling).
static LIVE_SDR_SESSION_CLAIMED: AtomicBool = AtomicBool::new(false);

/// Token representing the single allowed live hardware SDR session for this process.
#[derive(Debug)]
pub struct LiveSessionGuard {
    driver: SdrDriver,
}

impl LiveSessionGuard {
    /// Claim the single live hardware session for this process.
    /// Fails immediately if a live SDR was already opened earlier in this process.
    pub fn claim(driver: SdrDriver) -> Result<Self, SdrError> {
        Self::claim_with_flag(driver, &LIVE_SDR_SESSION_CLAIMED)
    }

    /// Testable variant operating on an explicit `AtomicBool`.
    pub fn claim_with_flag(driver: SdrDriver, flag: &AtomicBool) -> Result<Self, SdrError> {
        if driver == SdrDriver::File {
            return Ok(Self { driver });
        }
        match flag.compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst) {
            Ok(_) => Ok(Self { driver }),
            Err(_) => Err(SdrError::Hardware(format!(
                "refusing to reopen live SDR ({:?}): strictly one hardware session per process boot \
                 is permitted to protect Airspy USB firmware from wedging",
                driver
            ))),
        }
    }

    #[inline]
    pub const fn driver(&self) -> SdrDriver {
        self.driver
    }
}

/// Passive sysfs check on Linux (`/sys/bus/usb/devices`) that waits up to `timeout`
/// for the target SDR's USB VID:PID to appear **without opening any `/dev/bus/usb` device**.
pub fn wait_for_usb_device_sysfs(driver: SdrDriver, timeout: Duration) -> Result<(), SdrError> {
    let wanted = match driver {
        SdrDriver::File => return Ok(()),
        SdrDriver::Airspy => AIRSPY_USB_IDS,
        SdrDriver::Rtlsdr => RTLSDR_USB_IDS,
    };

    let sysfs_root = Path::new("/sys/bus/usb/devices");
    if !sysfs_root.exists() {
        // Non-Linux host or container without /sys mounted: skip passive sysfs pre-wait.
        return Ok(());
    }

    if driver == SdrDriver::Rtlsdr && Path::new("/sys/module/dvb_usb_rtl28xxu").exists() {
        tracing::warn!(
            "Linux DVB-T kernel driver 'dvb_usb_rtl28xxu' is loaded in /sys/module! \
             If opening RTL-SDR fails with LIBUSB_ERROR_BUSY, blacklist dvb_usb_rtl28xxu in /etc/modprobe.d/"
        );
    }

    let deadline = Instant::now() + timeout;
    loop {
        if scan_sysfs_for_vid_pid(sysfs_root, wanted) {
            return Ok(());
        }
        if Instant::now() >= deadline {
            let ids_str: Vec<String> = wanted.iter().map(|(v, p)| format!("{v}:{p}")).collect();
            return Err(SdrError::Hardware(format!(
                "USB SDR ({:?}, VID:PID {}) not found in /sys/bus/usb/devices after {:.1}s",
                driver,
                ids_str.join(" or "),
                timeout.as_secs_f32()
            )));
        }
        std::thread::sleep(Duration::from_millis(250));
    }
}

/// Scan a `sysfs`-layout directory (`<dir>/<entry>/{idVendor,idProduct}`) for matching VID:PID.
/// Pure file reads; zero ioctl or USB device opens.
pub fn scan_sysfs_for_vid_pid(sysfs_usb_dir: &Path, wanted: &[(&str, &str)]) -> bool {
    let Ok(entries) = std::fs::read_dir(sysfs_usb_dir) else {
        return false;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        let Ok(vid_raw) = std::fs::read_to_string(p.join("idVendor")) else {
            continue;
        };
        let Ok(pid_raw) = std::fs::read_to_string(p.join("idProduct")) else {
            continue;
        };
        let vid = vid_raw.trim();
        let pid = pid_raw.trim();
        if wanted
            .iter()
            .any(|(wv, wp)| vid.eq_ignore_ascii_case(wv) && pid.eq_ignore_ascii_case(wp))
        {
            return true;
        }
    }
    false
}
