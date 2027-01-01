use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

use slot17_rust::config::{GpioConfig, WebConfig};
use slot17_rust::dsp::tetra::{MatchRule, TrainingKind};
use slot17_rust::dsp::{DetectionEvent, WindowReport};
use slot17_rust::gpio::{DetectorLedState, GpioPatternEngine, GpioWorker};
use slot17_rust::sdr::health::StreamHealthMonitor;
use slot17_rust::web::{LocalWebServer, WebHub};

fn sample_detection(event_id: u64, ch: u16, snr_db: f32, rssi_dbfs: f32) -> DetectionEvent {
    let freq_hz = 380_012_500.0 + (ch as f64) * 25_000.0;
    DetectionEvent {
        window_id: event_id,
        event_id,
        tetra_channel: ch,
        frequency_hz: freq_hz,
        freq_mhz: freq_hz * 1e-6,
        band_edge: false,
        air_channel: false,
        is_pulse: false,
        standby: None,
        training: Some(TrainingKind::Nub1),
        rule: Some(MatchRule::Standard),
        snr_db,
        rssi_dbfs,
        correlation: 0.96,
        modulation_coherence: 0.72,
        residual_offset_hz: 42.0,
        carrier_offset_hz: Some(42.0),
        carrier_noise_hz: None,
        duration_ms: 13.5,
        stream_time_s: 1.25,
        hits_60s: 3,
        call_like: true,
        coincident_impulse: false,
    }
}

fn sample_window_report(window_id: u64, matches: usize) -> WindowReport {
    WindowReport {
        window_id,
        stream_time_s: (window_id as f64) * 0.25,
        monitored_channels: 200,
        candidates_found: matches,
        candidates_checked: matches,
        candidates_partial: 0,
        confirmed_matches: matches,
        noise_floor_dbfs: -76.5,
        clipped_fraction: 0.0,
        adc_saturated: false,
        processing_time_us: 1_100,
    }
}

#[test]
fn gpio_pattern_engine_status_led_snr_scaling_and_piezo_buzzer_cooldown() {
    let cfg = GpioConfig {
        enabled: true,
        chip: "/dev/gpiochip0".into(),
        status_led_line: 17,
        burst_led_line: 27,
        buzzer_line: Some(22),
        buzzer_min_snr_db: 18.0,
        buzzer_cooldown_ms: 4_000,
        active_low: false,
    };
    let mut eng = GpioPatternEngine::new(&cfg);

    assert!(!eng.tick(0).status_led);
    assert!(!eng.tick(0).burst_led);
    assert!(!eng.tick(0).buzzer);

    eng.set_status(DetectorLedState::ListeningHealthy);
    assert!(eng.tick(50).status_led);
    assert!(!eng.tick(200).status_led);
    assert!(eng.tick(2_050).status_led);

    eng.set_status(DetectorLedState::FaultOrDrops);
    assert!(eng.tick(50).status_led);
    assert!(!eng.tick(150).status_led);
    assert!(eng.tick(250).status_led);
    assert!(!eng.tick(500).status_led);

    eng.trigger_burst(14.0, 1_000);
    let out_w0 = eng.tick(1_050);
    assert!(out_w0.burst_led);
    assert!(!out_w0.buzzer, "weak burst below 18 dB must not buzz");
    assert!(!eng.tick(1_250).burst_led, "200 ms half-period OFF phase");

    eng.trigger_burst(24.0, 1_300);
    assert!(eng.tick(1_320).burst_led);
    assert!(eng.tick(1_320).buzzer);
    assert!(!eng.tick(1_400).buzzer, "single moderate chirp ends at 75 ms");
    assert!(!eng.tick(1_390).burst_led, "escalated 80 ms half-period OFF phase");

    eng.trigger_burst(25.0, 2_000);
    assert!(!eng.tick(2_020).buzzer, "buzzer cooldown must suppress repeat moderate chirp");

    eng.trigger_burst(38.0, 2_500);
    assert!(eng.tick(2_520).buzzer, "urgent chirp 1 ON");
    assert!(!eng.tick(2_600).buzzer, "urgent inter-chirp gap OFF");
    assert!(eng.tick(2_680).buzzer, "urgent chirp 2 ON");
    assert!(!eng.tick(2_780).buzzer, "urgent double chirp finished");
    assert!(!eng.tick(2_550).burst_led, "40 ms strobe OFF phase");

    eng.set_buzzer_muted(true);
    eng.trigger_burst(42.0, 10_000);
    assert!(!eng.tick(10_010).buzzer);
}

fn raw_http_request(addr: std::net::SocketAddr, req: &str) -> String {
    let mut stream = TcpStream::connect(addr).expect("connect local Axum server");
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    stream.write_all(req.as_bytes()).unwrap();
    let mut resp = String::new();
    stream.read_to_string(&mut resp).unwrap();
    resp
}

#[test]
fn local_admin_server_serves_configuration_and_diagnostics_only() {
    let thr_bits = Arc::new(AtomicU32::new(8.0f32.to_bits()));
    let stop_flag = Arc::new(AtomicBool::new(false));
    let health = Arc::new(StreamHealthMonitor::new(Duration::from_secs(60)));
    let gpio_worker = GpioWorker::start(&GpioConfig::default());
    let gpio = gpio_worker.handle();

    let key = "localcarhotspotkey2026";
    let hub = WebHub::new(
        "soapy:airspy:Mini".into(),
        382_500_000,
        6_000_000,
        200,
        0.25,
        key.into(),
        Arc::clone(&thr_bits),
        Arc::clone(&stop_flag),
        Arc::clone(&health),
        gpio.clone(),
    );

    let srv = LocalWebServer::start(
        &WebConfig {
            enabled: true,
            bind: "127.0.0.1:0".into(),
            viewer_key: key.into(),
        },
        Arc::clone(&hub),
    )
    .expect("bind ephemeral local Axum server");
    let addr = srv.local_addr();

    let healthz = raw_http_request(
        addr,
        "GET /healthz HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    );
    assert!(healthz.starts_with("HTTP/1.1 200"));
    assert!(healthz.ends_with("ok\n"));

    let unauthorized = raw_http_request(
        addr,
        "GET /api/ui-status HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    );
    assert!(unauthorized.starts_with("HTTP/1.1 401"));

    let onboarding = raw_http_request(
        addr,
        &format!("GET /?key={key} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n"),
    );
    assert!(onboarding.starts_with("HTTP/1.1 303"));
    assert!(onboarding.to_ascii_lowercase().contains("set-cookie: s17="));

    let admin_page = raw_http_request(
        addr,
        &format!("GET / HTTP/1.1\r\nHost: localhost\r\nCookie: s17={key}\r\nConnection: close\r\n\r\n"),
    );
    assert!(admin_page.starts_with("HTTP/1.1 200"));
    assert!(admin_page.contains("Local configuration and diagnostics"));
    assert!(!admin_page.contains("EventSource"));

    let event = sample_detection(1, 112, 27.4, -38.5);
    hub.publish_window(&sample_window_report(1, 1), &[event]);
    let status_response = raw_http_request(
        addr,
        &format!("GET /api/ui-status HTTP/1.1\r\nHost: localhost\r\nCookie: s17={key}\r\nConnection: close\r\n\r\n"),
    );
    assert!(status_response.starts_with("HTTP/1.1 200"));
    let status_body = status_response
        .split("\r\n\r\n")
        .nth(1)
        .expect("status response body");
    let status: serde_json::Value = serde_json::from_str(status_body).expect("parse admin status");
    assert_eq!(status["state"], "running");
    assert_eq!(status["total_matches"], 1);
    assert_eq!(status["recent_detections"][0]["channel"], 112);

    let runtime_body = r#"{"threshold_db":12.5,"buzzer_muted":true}"#;
    let runtime_response = raw_http_request(
        addr,
        &format!(
            "POST /api/runtime HTTP/1.1\r\nHost: localhost\r\nCookie: s17={key}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            runtime_body.len(),
            runtime_body
        ),
    );
    assert!(runtime_response.starts_with("HTTP/1.1 200"));
    assert_eq!(f32::from_bits(thr_bits.load(Ordering::Relaxed)), 12.5);
    assert!(gpio.is_buzzer_muted());

    for (method, path) in [
        ("GET", "/api/state"),
        ("GET", "/api/stream"),
        ("GET", "/api/config"),
        ("POST", "/api/command"),
        ("POST", "/api/op"),
        ("GET", "/ws/overlay"),
    ] {
        let response = raw_http_request(
            addr,
            &format!("{method} {path} HTTP/1.1\r\nHost: localhost\r\nCookie: s17={key}\r\nConnection: close\r\n\r\n"),
        );
        assert!(
            response.starts_with("HTTP/1.1 404"),
            "expected removed endpoint {method} {path} to return 404: {response}"
        );
    }

    let pi_on = raw_http_request(
        addr,
        "GET /api/pi-on HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    );
    assert!(pi_on.ends_with("on\n"));
}

#[test]
fn temporary_ram_event_logger_writes_rotates_and_serves_jsonl_download() {
    use slot17_rust::config::LoggerConfig;
    use slot17_rust::logger::{EventLoggerWorker, LoggedEventRecord};

    let tmp_dir = std::env::temp_dir().join(format!(
        "slot17_rust_logger_test_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let logger_cfg = LoggerConfig {
        enabled: true,
        dir: tmp_dir.clone(),
        max_mb: 1,
    };
    let logger_worker = EventLoggerWorker::start(&logger_cfg, "s17-testlog".into());
    let logger = logger_worker.handle();

    let ev1 = sample_detection(101, 88, 22.4, -44.2);
    logger.log_detection(&ev1, -78.0, 1_765_000_000_100);
    logger.log_mark("politieauto", Some("kruispunt"), 5.5, 1_765_000_000_500);

    let thr_bits = Arc::new(AtomicU32::new(8.0f32.to_bits()));
    let stop_flag = Arc::new(AtomicBool::new(false));
    let health = Arc::new(StreamHealthMonitor::new(Duration::from_secs(60)));
    let gpio_worker = GpioWorker::start(&GpioConfig::default());

    let hub = WebHub::new_with_ble_and_logger(
        "soapy:airspy:Mini".into(),
        382_500_000,
        6_000_000,
        200,
        0.25,
        String::new(),
        thr_bits,
        stop_flag,
        health,
        gpio_worker.handle(),
        None,
        logger.clone(),
    );

    let srv = LocalWebServer::start(
        &WebConfig {
            enabled: true,
            bind: "127.0.0.1:0".into(),
            viewer_key: String::new(),
        },
        Arc::clone(&hub),
    )
    .expect("start local server with logger");
    let addr = srv.local_addr();

    std::thread::sleep(Duration::from_millis(60));

    let download = raw_http_request(
        addr,
        "GET /api/events.jsonl HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    );
    assert!(download.starts_with("HTTP/1.1 200"));
    let body = download.split("\r\n\r\n").nth(1).expect("jsonl body");
    let lines: Vec<&str> = body.lines().collect();
    assert_eq!(lines.len(), 3, "expected session_start + detection + mark: {body}");

    let detection: LoggedEventRecord = serde_json::from_str(lines[1]).expect("parse detection line");
    assert_eq!(detection.record_type, "tetra_detection");
    assert_eq!(detection.channel, Some(88));
    assert_eq!(detection.training.as_deref(), Some("nub1"));

    let mark: LoggedEventRecord = serde_json::from_str(lines[2]).expect("parse mark line");
    assert_eq!(mark.record_type, "user_mark");
    assert_eq!(mark.label.as_deref(), Some("politieauto"));

    let clear_body = r#"{"clear_logs":true}"#;
    let clear_response = raw_http_request(
        addr,
        &format!(
            "POST /api/runtime HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            clear_body.len(),
            clear_body
        ),
    );
    assert!(clear_response.starts_with("HTTP/1.1 200"));
    std::thread::sleep(Duration::from_millis(50));
    assert!(logger.read_combined_jsonl().unwrap().is_empty());

    drop(srv);
    drop(hub);
    drop(logger_worker);
    let _ = std::fs::remove_dir_all(&tmp_dir);
}
