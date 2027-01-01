use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::Parser;
use num_complex::Complex32;
use tracing::{info, warn};

use slot17_rust::autocal::AutoCalibrator;
use slot17_rust::ble::{BleCredentials, BleHub, BleWorker, PhoneControlEvent};
use slot17_rust::config::{AppConfig, SdrDriver};
use slot17_rust::dsp::channelizer::Channelizer;
use slot17_rust::dsp::correlator::BurstCorrelator;
use slot17_rust::gpio::{DetectorLedState, GpioWorker};
use slot17_rust::logger::EventLoggerWorker;
use slot17_rust::recorder::Recorder;
use slot17_rust::sdr::health::StreamHealthMonitor;
use slot17_rust::sdr::runner::run_sdr_dsp_loop;
use slot17_rust::sdr::{open_sdr_source, SdrSource};
use slot17_rust::web::{LocalWebServer, WebHub};

#[derive(Debug, Parser)]
#[command(
    name = "slot17-rust",
    about = "100% standalone, zero-alloc receive-only TETRA training-sequence burst detector"
)]
struct Cli {
    /// Path to TOML configuration file
    #[arg(short, long)]
    config: Option<PathBuf>,

    /// Select SDR driver ("file", "rtlsdr", "airspy")
    #[arg(long)]
    driver: Option<String>,

    /// Direct offline IQ file path override (`.iq`, `.c64`, `.u8`)
    #[arg(short, long)]
    input: Option<PathBuf>,

    /// Override center frequency in Hz (e.g. 382500000 or 381250000)
    #[arg(long)]
    center_freq_hz: Option<u64>,

    /// Override sample rate in Hz (e.g. 6000000 or 2560000)
    #[arg(long)]
    sample_rate_hz: Option<u32>,

    /// Override detection threshold in dB above channel P25 floor
    #[arg(long)]
    threshold_db: Option<f32>,

    /// Override local web bind address (e.g. "0.0.0.0:5732")
    #[arg(long)]
    bind: Option<String>,

    /// Disable local Axum web/SSE/WebSocket server (pure headless CLI, GPIO, or Bluetooth-only mode)
    #[arg(long)]
    no_web: bool,

    /// Disable Bluetooth Low Energy (BLE) GATT server
    #[arg(long)]
    no_ble: bool,

    /// Override temporary JSONL event log directory (e.g. "/run/slot17/logs")
    #[arg(long)]
    log_dir: Option<PathBuf>,

    /// Disable temporary JSONL event logger
    #[arg(long)]
    no_log: bool,

    /// Print (or generate & save) the 27-character Bluetooth pairing code and exit
    #[arg(long)]
    show_ble_code: bool,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    let cli = Cli::parse();
    let is_cli_oneshot_file = cli.input.is_some() && cli.config.is_none() && cli.bind.is_none();

    let mut cfg = match &cli.config {
        Some(path) => AppConfig::from_toml_file(path)?,
        None => AppConfig::default(),
    };

    if cli.show_ble_code {
        let creds = BleCredentials::load_or_create(&cfg.ble)?;
        println!("Bluetooth naam : {}", cfg.ble.name);
        println!("Key ID         : {}", creds.key_id);
        println!("Koppelcode     : {}", creds.pairing_code);
        return Ok(());
    }

    if let Some(drv) = cli.driver.as_deref() {
        cfg.sdr.driver = match drv.to_ascii_lowercase().as_str() {
            "file" => SdrDriver::File,
            "rtlsdr" | "rtl" => SdrDriver::Rtlsdr,
            "airspy" => SdrDriver::Airspy,
            other => {
                return Err(format!(
                    "unknown --driver '{other}' (expected 'file', 'rtlsdr', or 'airspy')"
                )
                .into())
            }
        };
    }
    if let Some(input) = cli.input {
        cfg.sdr.driver = SdrDriver::File;
        cfg.sdr.file.path = input;
    }
    if let Some(cf) = cli.center_freq_hz {
        cfg.sdr.center_freq_hz = cf;
    }
    if let Some(sr) = cli.sample_rate_hz {
        cfg.sdr.sample_rate_hz = sr;
    }
    if let Some(thr) = cli.threshold_db {
        cfg.dsp.threshold_db = thr;
    }
    if let Some(bind) = cli.bind {
        cfg.web.bind = bind;
        cfg.web.enabled = true;
    }
    let is_oneshot_offline =
        is_cli_oneshot_file && !cfg.sdr.file.realtime && !cfg.sdr.file.loop_playback;
    if cli.no_web || is_oneshot_offline {
        cfg.web.enabled = false;
    }
    if cli.no_ble || is_oneshot_offline {
        cfg.ble.enabled = false;
    }
    if let Some(dir) = cli.log_dir {
        cfg.logger.dir = dir;
        cfg.logger.enabled = true;
    } else if is_oneshot_offline {
        cfg.logger.enabled = false;
    }
    if cli.no_log {
        cfg.logger.enabled = false;
    }
    if cfg.sdr.driver == SdrDriver::File && !cfg.sdr.file.realtime {
        // Not live: every candidate gets its turn, so the same file always gives the same result.
        cfg.dsp.confirm_budget_s = 0.0;
    }
    cfg.validate()?;

    let mut source = open_sdr_source(&cfg.sdr)?;
    let info = source.info().clone();
    info!(
        source = %info.source_name,
        sample_rate_hz = info.sample_rate_hz,
        center_freq_hz = info.center_freq_hz,
        narrowband = info.is_narrowband,
        "Opened IQ source"
    );

    if info.is_narrowband {
        return run_narrowband_file(&mut *source, cfg.dsp.max_bursts_per_candidate);
    }

    let mut autocal = if cfg.sdr.autocal_enabled && cfg.sdr.driver != SdrDriver::File {
        match AutoCalibrator::open(&cfg.sdr.autocal_file, &info.source_name) {
            Ok(learner) => {
                if cfg.sdr.ppm.abs() < 1e-6 {
                    if let Some(ppm) = learner.loaded_ppm() {
                        cfg.sdr.ppm = ppm;
                        info!(ppm, "Loaded receiver PPM calibration");
                    }
                }
                Some(learner)
            }
            Err(error) => {
                warn!(%error, "Could not load receiver PPM calibration; continuing with configured PPM");
                None
            }
        }
    } else {
        None
    };
    let live_ppm_bits = Arc::new(AtomicU32::new(cfg.sdr.ppm.to_bits()));
    // Shared lock-free state cells across SDR, DSP, GPIO, BLE, and optional local Web server
    let live_threshold_bits = Arc::new(AtomicU32::new(cfg.dsp.threshold_db.to_bits()));
    cfg.dsp.live_threshold_bits = Some(Arc::clone(&live_threshold_bits));
    cfg.dsp.live_ppm_bits = Some(Arc::clone(&live_ppm_bits));

    let stop_flag = Arc::new(AtomicBool::new(false));
    install_ctrlc_watcher(Arc::clone(&stop_flag));

    let health = Arc::new(StreamHealthMonitor::new(Duration::from_secs(
        cfg.sdr.startup_grace_s,
    )));

    // Start non-blocking GPIO LED & Piezo-Buzzer controller
    let gpio_worker = GpioWorker::start(&cfg.gpio);
    let gpio_handle = gpio_worker.handle();
    gpio_handle.set_status(DetectorLedState::ListeningHealthy);

    // Pre-query monitored channel count for telemetry header
    let monitored_channels =
        Channelizer::new(info.sample_rate_hz, info.center_freq_hz, cfg.sdr.ppm, 16_384)
            .map(|c| c.slots().len())
            .unwrap_or(0);

    // Optional direct Bluetooth Low Energy (BLE) GATT hub (works without Wi-Fi hotspot!)
    let ble_hub = if cfg.ble.enabled {
        let creds = BleCredentials::load_or_create(&cfg.ble)?;
        let boot_u32 = (SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0x5170_B1E0)
            ^ 0xB1E1_7017) as u32;
        info!(
            ble_name = %cfg.ble.name,
            key_id = %creds.key_id,
            code_file = %cfg.ble.pairing_code_file.display(),
            "Loaded Bluetooth Low Energy pairing credentials"
        );
        Some(BleHub::new(&cfg.ble, &creds, boot_u32))
    } else {
        None
    };

    // Start non-blocking temporary RAM (`tmpfs`) JSONL TETRA event logger
    let logger_session_id = format!(
        "s17-{:08x}",
        (SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0x5170_C0DE)
            ^ 0xA5A5_5A5A) as u32
    );
    let logger_worker = EventLoggerWorker::start(&cfg.logger, logger_session_id);
    let logger_handle = logger_worker.handle();

    // Instantiate shared telemetry/state hub whenever either BLE or local Axum Web is enabled
    let web_hub = if cfg.web.enabled || ble_hub.is_some() {
        Some(WebHub::new_with_ble_and_logger(
            info.source_name.clone(),
            info.center_freq_hz,
            info.sample_rate_hz,
            monitored_channels,
            cfg.dsp.window_hop_s,
            cfg.web.viewer_key.clone(),
            Arc::clone(&live_threshold_bits),
            Arc::clone(&stop_flag),
            Arc::clone(&health),
            gpio_handle.clone(),
            ble_hub.clone(),
            logger_handle.clone(),
        ))
    } else {
        None
    };

    // Evidence recorder (live receivers only). A problem here must never stop the detector.
    let recorder = if cfg.recorder.enabled && cfg.sdr.driver != SdrDriver::File {
        match Recorder::start(&cfg.recorder, info.sample_rate_hz, info.center_freq_hz) {
            Ok(rec) => Some(rec),
            Err(error) => {
                warn!(%error, dir = %cfg.recorder.dir.display(), "Evidence recorder not available");
                None
            }
        }
    } else {
        None
    };
    cfg.dsp.recorder = recorder.clone();
    if let (Some(hub), Some(rec)) = (&web_hub, &recorder) {
        hub.set_recorder(Arc::clone(rec));
    }

    // Start BlueZ BLE GATT server background worker if enabled
    let _ble_worker = if let Some(ref bhub) = ble_hub {
        let wh_for_ble = web_hub.clone();
        let stop_for_ble = Arc::clone(&stop_flag);
        Some(BleWorker::start(&cfg.ble, Arc::clone(bhub), move |ev| {
            match ev {
                PhoneControlEvent::Operation(op) => {
                    if op.kind == "stop" {
                        info!("Authenticated BLE phone requested detector stop");
                        stop_for_ble.store(true, Ordering::Release);
                    }
                    if let Some(ref wh) = wh_for_ble {
                        wh.record_operation(op);
                    }
                }
                PhoneControlEvent::Rename(new_name) => {
                    info!(ble_name = %new_name, "BLE peripheral renamed by authenticated phone");
                }
                PhoneControlEvent::SwitchBluetoothOff => {
                    info!("BLE phone requested Bluetooth switch-off for this session");
                }
            }
        }))
    } else {
        None
    };

    // Start optional local administration UI (configuration and diagnostics only)
    let _web_server = if cfg.web.enabled {
        let hub = web_hub.as_ref().expect("web_hub initialized");
        Some(LocalWebServer::start(&cfg.web, Arc::clone(hub))?)
    } else {
        None
    };

    let start_wall = Instant::now();
    let health_cb = Arc::clone(&health);
    let gpio_cb = gpio_handle.clone();
    let hub_cb = web_hub.clone();
    let logger_cb = logger_handle.clone();
    let recorder_cb = recorder.clone();
    let recorder_ppm = Arc::clone(&live_ppm_bits);
    let recorder_threshold = Arc::clone(&live_threshold_bits);

    let summary = run_sdr_dsp_loop(
        source,
        &cfg.sdr,
        &cfg.dsp,
        Arc::clone(&health),
        Arc::clone(&stop_flag),
        move |rep, events| {
            if rep.adc_saturated || health_cb.fault_current() {
                gpio_cb.set_status(DetectorLedState::FaultOrDrops);
            } else {
                gpio_cb.set_status(DetectorLedState::ListeningHealthy);
            }

            if rep.adc_saturated {
                warn!(
                    window_id = rep.window_id,
                    clipped_pct = format_args!("{:.2}%", rep.clipped_fraction * 100.0),
                    "ADC saturation detected (>= 0.1% rail clipping) — consider lowering RF gain"
                );
            }

            if !events.is_empty() {
                let ts_ms = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .ok()
                    .filter(|d| d.as_secs() > 1_700_000_000)
                    .map(|d| d.as_millis() as u64)
                    .unwrap_or_else(|| start_wall.elapsed().as_millis() as u64);

                for ev in events {
                    if let Some(learner) = autocal.as_mut() {
                        let current_ppm = f32::from_bits(live_ppm_bits.load(Ordering::Relaxed));
                        match learner.observe(ev, current_ppm) {
                            Ok(Some(ppm)) => {
                                live_ppm_bits.store(ppm.to_bits(), Ordering::Release);
                                info!(ppm, "Receiver PPM autocalibrated from strong TETRA bursts");
                            }
                            Ok(None) => {}
                            Err(error) => {
                                warn!(%error, "Failed to persist receiver PPM calibration")
                            }
                        }
                    }
                    logger_cb.log_detection(ev, rep.noise_floor_dbfs, ts_ms);
                    if ev.is_pulse {
                        info!(
                            ch = ev.tetra_channel,
                            freq_mhz = format_args!("{:.4}", ev.freq_mhz),
                            snr_db = format_args!("{:.1}", ev.snr_db),
                            tone_hz = format_args!("{:.0}", ev.residual_offset_hz),
                            purity = format_args!("{:.2}", ev.modulation_coherence),
                            duration_ms = format_args!("{:.2}", ev.duration_ms),
                            "TETRA idle-radio pulse detected"
                        );
                    } else {
                        gpio_cb.notify_burst(ev.snr_db);
                        info!(
                            ch = ev.tetra_channel,
                            freq_mhz = format_args!("{:.4}", ev.freq_mhz),
                            training = ev.training.map_or("unknown", |v| v.as_str()),
                            rule = ev.rule.map_or("unknown", |v| v.as_str()),
                            snr_db = format_args!("{:.1}", ev.snr_db),
                            rssi_dbfs = format_args!("{:.1}", ev.rssi_dbfs),
                            corr = format_args!("{:.3}", ev.correlation),
                            call_like = ev.call_like,
                            t_s = format_args!("{:.3}", ev.stream_time_s),
                            "TETRA training pattern detected"
                        );
                    }
                }
            }

            if let Some(rec) = &recorder_cb {
                let ppm = f32::from_bits(recorder_ppm.load(Ordering::Relaxed));
                let threshold = f32::from_bits(recorder_threshold.load(Ordering::Relaxed));
                rec.log_window(rep, events, ppm, threshold, health_cb.fault_drops());
            }

            if let Some(hub) = &hub_cb {
                hub.publish_window(rep, events);
            }
        },
    );
    if let Some(rec) = &recorder {
        rec.shutdown();
    }
    let summary = summary?;

    gpio_handle.set_status(DetectorLedState::Stopped);
    if let Some(hub) = &web_hub {
        hub.mark_stopped();
    }

    let signal_s = summary.total_samples as f64 / info.sample_rate_hz as f64;
    let dsp_s = summary.total_dsp_time_us as f64 * 1e-6;
    let cpu_pct = if signal_s > 0.0 {
        (dsp_s / signal_s) * 100.0
    } else {
        0.0
    };

    info!(
        samples = summary.total_samples,
        signal_s = format_args!("{signal_s:.2}"),
        wall_s = format_args!("{:.3}", start_wall.elapsed().as_secs_f64()),
        dsp_ms = format_args!("{:.2}", dsp_s * 1e3),
        realtime_cpu_pct = format_args!("{cpu_pct:.2}%"),
        windows = summary.total_windows,
        matches = summary.total_matches,
        startup_drops = summary.startup_drops,
        fault_drops = summary.fault_drops,
        discontinuities = summary.discontinuities_handled,
        "Finished processing IQ stream"
    );

    Ok(())
}

/// Lightweight OS signal listener setting `stop_flag = true` on `Ctrl+C` (`SIGINT`).
fn install_ctrlc_watcher(stop_flag: Arc<AtomicBool>) {
    let _ = std::thread::Builder::new()
        .name("signal-watch".into())
        .spawn(move || {
            let Ok(rt) = tokio::runtime::Builder::new_current_thread()
                .enable_io()
                .build()
            else {
                return;
            };
            rt.block_on(async move {
                if tokio::signal::ctrl_c().await.is_ok() {
                    info!("Received Ctrl+C / SIGINT — stopping SDR stream cleanly");
                    stop_flag.store(true, Ordering::Release);
                }
            });
        });
}

/// Direct narrowband inspection for `75 kHz` `.c64` snippet recordings.
fn run_narrowband_file(
    source: &mut dyn SdrSource,
    max_bursts: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut samples = Vec::new();
    let mut chunk = vec![Complex32::new(0.0, 0.0); 4096];
    loop {
        let n = source.read_samples(&mut chunk)?;
        if n == 0 {
            break;
        }
        samples.extend_from_slice(&chunk[..n]);
    }
    let mut corr = BurstCorrelator::with_capacity(samples.len().max(1024));
    let res = corr.analyse_75k(&samples, max_bursts);
    info!(
        samples = samples.len(),
        accepted = res.accepted,
        matched_bursts = res.matched_bursts,
        tested_bursts = res.tested_bursts,
        nub_tail_rejections = res.nub_tail_rejections,
        best = ?res.best_match,
        "Analyzed narrowband 75 kHz snippet"
    );
    Ok(())
}
