//! Linux `/dev/gpiochip*` character device v2 backend via `gpiocdev`.
//!
//! Works identically across Broadcom (Raspberry Pi 4 / Pi Zero 2 W) and
//! Allwinner H6 (Orange Pi 3) without deprecated `/sys/class/gpio` or `/dev/gpiomem`.

#[cfg(all(target_os = "linux", feature = "gpio"))]
mod imp {
    use gpiocdev::line::{Value, Values};
    use gpiocdev::request::Request;
    use tracing::warn;

    use crate::config::GpioConfig;
    use crate::gpio::{GpioPinBackend, PinOutputs};

    pub struct LinuxCdevBackend {
        req: Request,
        status_line: u32,
        burst_line: u32,
        buzzer_line: Option<u32>,
        values_scratch: Values,
    }

    impl LinuxCdevBackend {
        pub fn open(cfg: &GpioConfig) -> Result<Self, String> {
            let mut builder = Request::builder();
            builder.on_chip(&cfg.chip).with_consumer("slot17-rust");
            if cfg.active_low {
                builder.as_active_low();
            }
            builder
                .with_line(cfg.status_led_line)
                .as_output(Value::Inactive)
                .with_line(cfg.burst_led_line)
                .as_output(Value::Inactive);

            if let Some(buz) = cfg.buzzer_line {
                builder.with_line(buz).as_output(Value::Inactive);
            }

            let req = builder.request().map_err(|e| {
                format!(
                    "failed to request GPIO lines on {} (status={}, burst={}, buzzer={:?}): {e}",
                    cfg.chip, cfg.status_led_line, cfg.burst_led_line, cfg.buzzer_line
                )
            })?;

            Ok(Self {
                req,
                status_line: cfg.status_led_line,
                burst_line: cfg.burst_led_line,
                buzzer_line: cfg.buzzer_line,
                values_scratch: Values::default(),
            })
        }

        #[inline]
        fn to_val(on: bool) -> Value {
            if on {
                Value::Active
            } else {
                Value::Inactive
            }
        }
    }

    impl GpioPinBackend for LinuxCdevBackend {
        fn apply(&mut self, out: PinOutputs) {
            self.values_scratch
                .set(self.status_line, Self::to_val(out.status_led))
                .set(self.burst_line, Self::to_val(out.burst_led));
            if let Some(buz) = self.buzzer_line {
                self.values_scratch.set(buz, Self::to_val(out.buzzer));
            }
            if let Err(e) = self.req.set_values(&self.values_scratch) {
                warn!(error = %e, "Failed to update /dev/gpiochip line values");
            }
        }
    }

    impl Drop for LinuxCdevBackend {
        fn drop(&mut self) {
            // Ensure all LEDs and piezo buzzer are safely turned OFF before releasing lines
            self.apply(PinOutputs::default());
        }
    }
}

#[cfg(all(target_os = "linux", feature = "gpio"))]
pub use imp::LinuxCdevBackend;
