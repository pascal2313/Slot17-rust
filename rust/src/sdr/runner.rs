use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use num_complex::Complex32;
use rtrb::RingBuffer;
use tracing::{info, warn};

use crate::config::{DspConfig, SdrConfig, SdrDriver};
use crate::dsp::{DetectionEvent, DspPipeline, WindowReport};
use crate::sdr::health::{StreamHealthMonitor, ADC_SATURATION_FRACTION_THRESHOLD};
use crate::sdr::{IqWireFormat, SdrError, SdrSource};

/// In-band SPSC chunk descriptor paired 1-to-1 with committed `Complex32` slices in `sample_ring`.
/// Guarantees sample-exact USB discontinuity boundaries and exact per-window ADC clip counts
/// with zero locks and zero race conditions between the SDR reader and DSP worker threads.
#[derive(Debug, Clone, Copy)]
struct ChunkMeta {
    samples: usize,
    clipped: usize,
    dropped_before: u64,
}

/// Summary returned when the SDR -> DSP streaming loop finishes cleanly.
#[derive(Debug, Clone, Default)]
pub struct RunSummary {
    pub total_samples: u64,
    pub total_windows: u64,
    pub total_matches: u64,
    pub total_dsp_time_us: u64,
    pub startup_drops: u64,
    pub fault_drops: u64,
    pub clipped_samples: u64,
    pub discontinuities_handled: u64,
}

/// Run the lock-free `rtrb` SPSC streaming loop between a dedicated SDR reader OS-thread
/// and the real-time DSP worker on the calling OS-thread.
pub fn run_sdr_dsp_loop<F>(
    mut source: Box<dyn SdrSource>,
    sdr_cfg: &SdrConfig,
    dsp_cfg: &DspConfig,
    health: Arc<StreamHealthMonitor>,
    stop_flag: Arc<AtomicBool>,
    mut on_window: F,
) -> Result<RunSummary, SdrError>
where
    F: FnMut(&WindowReport, &[DetectionEvent]),
{
    const CHUNK_SAMPLES: usize = 3_840; // 2 * 1920 FFT block = 30 KB, fits in 32 KB L1 data cache
    let info = source.info().clone();

    // ~1 s lock-free SPSC ringbuffer (48 MB at 6 MS/s) + paired lock-free metadata descriptor ring:
    // room for several windows that each use their whole `confirm_budget_s`.
    let num_chunks = ((info.sample_rate_hz as usize) / CHUNK_SAMPLES).max(32);
    let ring_capacity = num_chunks * CHUNK_SAMPLES;
    let (mut sample_prod, mut sample_cons) = RingBuffer::<Complex32>::new(ring_capacity);
    let (mut meta_prod, mut meta_cons) = RingBuffer::<ChunkMeta>::new(num_chunks * 4);

    let remove_dc = info.wire_format == IqWireFormat::Cu8;
    let mut pipeline = DspPipeline::new(
        info.sample_rate_hz,
        info.center_freq_hz,
        sdr_cfg.ppm,
        remove_dc,
        dsp_cfg.clone(),
    )
    .map_err(SdrError::Config)?;

    let reader_finished = Arc::new(AtomicBool::new(false));
    let reader_finished_w = Arc::clone(&reader_finished);
    let stop_reader = Arc::clone(&stop_flag);
    let health_reader = Arc::clone(&health);
    let is_live_hw = sdr_cfg.driver != SdrDriver::File;
    let recorder = dsp_cfg.recorder.clone();

    info!(
        source = %info.source_name,
        monitored_channels = pipeline.monitored_channels(),
        ring_capacity_samples = ring_capacity,
        remove_dc,
        "Starting dedicated SDR reader thread & lock-free DSP worker"
    );

    let reader_handle = thread::Builder::new()
        .name("sdr-reader".into())
        .spawn(move || -> Result<(), SdrError> {
            let mut pending_drops = 0u64;

            while !stop_reader.load(Ordering::Relaxed) {
                if meta_prod.is_full() || sample_prod.slots() < CHUNK_SAMPLES {
                    if is_live_hw {
                        let is_fault = health_reader.record_drop(1);
                        pending_drops += 1;
                        if is_fault {
                            warn!("Ringbuffer full on live SDR: DSP fell behind real-time");
                        }
                        thread::sleep(Duration::from_millis(2));
                    } else {
                        thread::sleep(Duration::from_micros(200));
                    }
                    continue;
                }

                if let Ok(mut chunk) = sample_prod.write_chunk(CHUNK_SAMPLES) {
                    let dst = chunk.as_mut_slices().0;
                    match source.read_batch(dst) {
                        Ok(batch) => {
                            if batch.dropped_events > 0 {
                                let is_fault = health_reader.record_drop(batch.dropped_events);
                                pending_drops += batch.dropped_events;
                                if is_fault {
                                    warn!(
                                        drops = batch.dropped_events,
                                        "Hardware USB sample drop after startup grace"
                                    );
                                }
                            }
                            if batch.samples == 0 {
                                chunk.commit(0);
                                if pending_drops > 0 {
                                    let _ = meta_prod.push(ChunkMeta {
                                        samples: 0,
                                        clipped: 0,
                                        dropped_before: pending_drops,
                                    });
                                }
                                break;
                            }

                            health_reader.record_rx_batch(batch.samples, batch.clipped);
                            if let Some(rec) = &recorder {
                                rec.push_iq(&dst[..batch.samples], pending_drops > 0);
                            }
                            chunk.commit(batch.samples);
                            let _ = meta_prod.push(ChunkMeta {
                                samples: batch.samples,
                                clipped: batch.clipped,
                                dropped_before: std::mem::replace(&mut pending_drops, 0),
                            });
                        }
                        Err(err) => {
                            chunk.commit(0);
                            reader_finished_w.store(true, Ordering::Release);
                            return Err(err);
                        }
                    }
                }
            }
            reader_finished_w.store(true, Ordering::Release);
            Ok(())
        })
        .map_err(SdrError::Io)?;

    let mut summary = RunSummary::default();
    let mut win_samples_acc = 0u64;
    let mut win_clipped_acc = 0u64;

    loop {
        if stop_flag.load(Ordering::Relaxed) {
            break;
        }

        match meta_cons.pop() {
            Ok(meta) => {
                // Sample-exact discontinuity boundary: reset incomplete pre-drop window BEFORE
                // feeding the newly arrived post-drop samples!
                if meta.dropped_before > 0 {
                    // The signal before the gap is still good: look at it before starting over.
                    pipeline.flush_before_gap(|rep, events| {
                        let clip_frac = (win_clipped_acc as f32) / (win_samples_acc.max(1) as f32);
                        let mut enriched = rep.clone();
                        enriched.clipped_fraction = clip_frac;
                        enriched.adc_saturated = clip_frac >= ADC_SATURATION_FRACTION_THRESHOLD;
                        summary.total_windows += 1;
                        summary.total_dsp_time_us += enriched.processing_time_us;
                        summary.total_matches += events.len() as u64;
                        on_window(&enriched, events);
                    });
                    pipeline.notify_discontinuity();
                    win_samples_acc = 0;
                    win_clipped_acc = 0;
                    summary.discontinuities_handled += 1;
                }

                if meta.samples == 0 {
                    continue;
                }

                win_samples_acc += meta.samples as u64;
                win_clipped_acc += meta.clipped as u64;

                if let Ok(chunk) = sample_cons.read_chunk(meta.samples) {
                    let (s1, s2) = chunk.as_slices();
                    let mut handle_win = |rep: &WindowReport, events: &[DetectionEvent]| {
                        let clip_frac = if win_samples_acc > 0 {
                            (win_clipped_acc as f32) / (win_samples_acc as f32)
                        } else {
                            0.0
                        };
                        win_samples_acc = 0;
                        win_clipped_acc = 0;

                        let mut enriched = rep.clone();
                        enriched.clipped_fraction = clip_frac;
                        enriched.adc_saturated = clip_frac >= ADC_SATURATION_FRACTION_THRESHOLD;

                        summary.total_windows += 1;
                        summary.total_dsp_time_us += enriched.processing_time_us;
                        summary.total_matches += events.len() as u64;
                        on_window(&enriched, events);
                    };

                    if !s1.is_empty() {
                        pipeline.push_samples(s1, &mut handle_win);
                    }
                    if !s2.is_empty() {
                        pipeline.push_samples(s2, &mut handle_win);
                    }
                    chunk.commit_all();
                }
            }
            Err(_) => {
                if reader_finished.load(Ordering::Acquire) && meta_cons.is_empty() {
                    break;
                }
                // Live samples arrive in USB bursts and the ring holds ~1 s, so 4 ms is soon enough;
                // waking every 250 us only burns CPU. Offline files are read as fast as possible.
                thread::sleep(if is_live_hw {
                    Duration::from_millis(4)
                } else {
                    Duration::from_micros(250)
                });
            }
        }
    }

    if !is_live_hw && !stop_flag.load(Ordering::Relaxed) {
        pipeline.flush_eof(|rep, events| {
            let clip_frac = if win_samples_acc > 0 {
                (win_clipped_acc as f32) / (win_samples_acc as f32)
            } else {
                0.0
            };
            win_samples_acc = 0;
            win_clipped_acc = 0;

            let mut enriched = rep.clone();
            enriched.clipped_fraction = clip_frac;
            enriched.adc_saturated = clip_frac >= ADC_SATURATION_FRACTION_THRESHOLD;

            summary.total_windows += 1;
            summary.total_dsp_time_us += enriched.processing_time_us;
            summary.total_matches += events.len() as u64;
            on_window(&enriched, events);
        });
    }

    let reader_res = reader_handle
        .join()
        .map_err(|_| SdrError::Hardware("SDR reader thread panicked".into()))?;
    reader_res?;

    let snap = health.snapshot(Duration::from_secs(3));
    summary.total_samples = snap.total_samples;
    summary.startup_drops = snap.startup_drops;
    summary.fault_drops = snap.fault_drops;
    summary.clipped_samples = snap.clipped_samples;

    Ok(summary)
}
