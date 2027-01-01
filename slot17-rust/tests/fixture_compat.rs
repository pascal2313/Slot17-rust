use std::path::PathBuf;

use num_complex::Complex32;
use slot17_rust::config::FileSampleFormat;
use slot17_rust::dsp::correlator::BurstCorrelator;
use slot17_rust::sdr::file::FileSdrSource;
use slot17_rust::sdr::{IqWireFormat, SdrSource};

/// Verify 100% physical-layer & file-reader parity against the original `Slot17-main`
/// regression fixture `tests/fixtures/random-nub-7130.c64` (+ `.json` sidecar).
///
/// Background (`random-nub-7130.json`):
/// This 3,996-sample 75 kHz recording is an untrained pi/4-DQPSK burst whose middle 11
/// differential symbols accidentally correlate at 0.9932 with `nub1` (0 symbol errors!),
/// causing a v1 false positive before ETSI §9.4.4.3.5 NUB tail verification was added.
/// Our Rust recognizer MUST:
/// 1. Auto-read the `.json` sidecar (`sample_rate_hz = 75000`, `Cf32`, 3996 samples),
/// 2. Find the burst envelope around samples `~1491..2494`,
/// 3. Find one envelope; the fallback may inspect up to four additional second-look windows,
/// 4. Observe the middle `nub1` training correlation (`nub_training_matches == 1`), AND
/// 5. Reject it via the 3-symbol `NUB_TAIL` check (`nub_tail_rejections == 1`, `accepted == false`).
#[test]
fn original_slot17_random_nub_7130_fixture_is_rejected_by_nub_tail_gate() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let local_fixture = manifest_dir.join("tests/fixtures/random-nub-7130.c64");
    let fixture_path = if local_fixture.exists() {
        local_fixture
    } else {
        manifest_dir.join("../Slot17-main/tests/fixtures/random-nub-7130.c64")
    };
    assert!(
        fixture_path.exists(),
        "expected reference fixture at {}",
        fixture_path.display()
    );

    let mut src = FileSdrSource::open_path(
        &fixture_path,
        FileSampleFormat::Auto,
        382_500_000,
        6_000_000, // Deliberately wrong fallback rate to verify `.json` sidecar sets 75_000 Hz!
        false,
        false,
    )
    .expect("open random-nub-7130.c64");

    assert_eq!(src.info().sample_rate_hz, 75_000);
    assert_eq!(src.info().wire_format, IqWireFormat::Cf32);
    assert!(src.info().is_narrowband);

    let mut samples = Vec::new();
    let mut buf = vec![Complex32::new(0.0, 0.0); 1024];
    loop {
        let n = src.read_samples(&mut buf).expect("read .c64 samples");
        if n == 0 {
            break;
        }
        samples.extend_from_slice(&buf[..n]);
    }
    assert_eq!(samples.len(), 3_996, "31968 bytes / 8 bytes per Complex32");

    let mut corr = BurstCorrelator::with_capacity(samples.len());
    let mut edges = Vec::new();
    corr.find_bursts_75k(&samples, &mut edges);
    assert_eq!(
        edges.len(),
        1,
        "fixture should contain one segmented envelope"
    );
    let res = corr.analyse_75k(&samples, 6);

    assert_eq!(
        res.tested_bursts, 5,
        "one envelope plus four second-look windows are inspected"
    );
    assert_eq!(
        res.nub_training_matches, 1,
        "middle 11 symbols must match nub1 just as in Slot17-main"
    );
    assert_eq!(
        res.nub_tail_rejections, 1,
        "ETSI NUB tail transitions must catch and reject the untrained burst"
    );
    assert!(
        !res.accepted,
        "untrained regression fixture must NOT be accepted"
    );
}
