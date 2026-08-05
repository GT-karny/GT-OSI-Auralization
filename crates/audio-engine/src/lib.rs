//! Real-time audio output engine.
//!
//! Opens the default output device via `cpal`, negotiates an f32 stream
//! near 48 kHz / 256-sample buffers, and dispatches a caller-provided
//! **stereo** sample generator on the RT audio thread. Each invocation
//! of the generator yields one `(left, right)` pair which the audio
//! callback deposits in channels 0 and 1 respectively; channel counts
//! other than 2 are handled by downmixing (mono) or zero-filling the
//! extras (surround layouts).
//!
//! # Real-time discipline
//!
//! The data callback must remain RT-safe: no allocation, no locking, no
//! syscalls, no tracing, no panics. Per-sample generation is delegated to
//! a user closure, which must honour the same rules. All diagnostics flow
//! through [`std::sync::atomic`] counters sampled by the caller, or
//! through the cpal error callback which only fires on backend errors
//! (outside the hot path).

use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;

use anyhow::{Context, Result};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{BufferSize, SampleFormat, Stream, StreamConfig};
use tracing::{info, warn};

/// Desired negotiated output configuration.
pub const TARGET_SAMPLE_RATE: u32 = 48_000;
pub const TARGET_BUFFER_FRAMES: u32 = 256;

/// Configuration that was actually selected after negotiating with the
/// audio backend. `buffer_frames == 0` means the backend is using a
/// default-sized buffer chosen at runtime (typical on WASAPI shared mode).
#[derive(Debug, Clone, Copy)]
pub struct ResolvedConfig {
    pub sample_rate: u32,
    pub channels: u16,
    pub buffer_frames: u32,
}

/// Diagnostic counters written from the RT callback (`Relaxed` ordering)
/// and sampled from the caller thread.
#[derive(Debug, Default)]
struct SharedStats {
    callbacks: AtomicU64,
    samples_out: AtomicU64,
    errors: AtomicU64,
    observed_frames_per_callback: AtomicU32,
}

/// Phase-accumulating sine oscillator used by [`AudioEngine::start_sine`].
struct SineOsc {
    phase: f32,
    phase_inc: f32,
}

impl SineOsc {
    fn new(freq_hz: f32, sample_rate: u32) -> Self {
        Self {
            phase: 0.0,
            phase_inc: std::f32::consts::TAU * freq_hz / sample_rate as f32,
        }
    }

    #[inline]
    fn tick(&mut self) -> f32 {
        let s = self.phase.sin();
        self.phase += self.phase_inc;
        if self.phase >= std::f32::consts::TAU {
            self.phase -= std::f32::consts::TAU;
        }
        s
    }
}

/// An opened cpal output stream driven by a caller-supplied mono sample
/// generator. Streams audio until the engine is dropped.
pub struct AudioEngine {
    _stream: Stream,
    resolved: ResolvedConfig,
    stats: Arc<SharedStats>,
}

impl AudioEngine {
    /// Open the default output device and stream audio from `make_generator`.
    ///
    /// The factory runs once on the caller thread **after** the audio
    /// configuration has been negotiated, so the generator can precompute
    /// sample-rate-dependent coefficients (e.g. filter poles, oscillator
    /// phase increments) using the real [`ResolvedConfig`]. The returned
    /// closure is then moved into the RT audio callback and invoked once
    /// per output frame to produce a stereo `(left, right)` pair, which
    /// is placed in channels 0 and 1 of the output buffer. Mono output
    /// devices receive the downmixed `(l + r) * 0.5`; surround layouts
    /// beyond stereo get silence in the extra channels.
    pub fn start<F, G>(make_generator: F) -> Result<Self>
    where
        F: FnOnce(ResolvedConfig) -> G,
        G: FnMut() -> (f32, f32) + Send + 'static,
    {
        let host = cpal::default_host();
        let device = host
            .default_output_device()
            .context("no default audio output device available")?;
        let device_name = device.name().unwrap_or_else(|_| "<unknown>".to_string());

        let supported_range = device
            .supported_output_configs()
            .context("failed to query supported output configs")?
            .filter(|c| c.sample_format() == SampleFormat::F32)
            .collect::<Vec<_>>();

        if supported_range.is_empty() {
            anyhow::bail!(
                "device {device_name:?} has no f32 output configurations; \
                 currently only f32 output is supported"
            );
        }

        // Prefer a range that contains our target sample rate.
        let chosen = supported_range
            .iter()
            .find(|c| {
                c.min_sample_rate().0 <= TARGET_SAMPLE_RATE
                    && c.max_sample_rate().0 >= TARGET_SAMPLE_RATE
            })
            .cloned()
            .unwrap_or_else(|| supported_range[0].clone());

        let sample_rate = if chosen.min_sample_rate().0 <= TARGET_SAMPLE_RATE
            && chosen.max_sample_rate().0 >= TARGET_SAMPLE_RATE
        {
            TARGET_SAMPLE_RATE
        } else {
            chosen.max_sample_rate().0
        };
        let channels = chosen.channels();
        let supported = chosen.with_sample_rate(cpal::SampleRate(sample_rate));

        // Request the target buffer size if the backend advertises a range.
        // If it reports Unknown (typical on WASAPI shared mode), leave the
        // default and let the backend decide.
        let mut config: StreamConfig = supported.config();
        if let cpal::SupportedBufferSize::Range { min, max } = supported.buffer_size() {
            let target = TARGET_BUFFER_FRAMES.clamp(*min, *max);
            config.buffer_size = BufferSize::Fixed(target);
        }

        let buffer_frames_requested = match config.buffer_size {
            BufferSize::Fixed(n) => n,
            BufferSize::Default => 0,
        };

        let resolved = ResolvedConfig {
            sample_rate,
            channels,
            buffer_frames: buffer_frames_requested,
        };

        info!(
            target: "audio",
            device = %device_name,
            sample_rate = resolved.sample_rate,
            channels = resolved.channels,
            buffer_frames_requested,
            "opening output stream"
        );

        // Build the generator now that the config is known.
        let mut generator = make_generator(resolved);

        let stats = Arc::new(SharedStats::default());
        let stats_cb = Arc::clone(&stats);
        let stats_err = Arc::clone(&stats);
        let channels_usize = channels as usize;

        let stream = device
            .build_output_stream(
                &config,
                move |out: &mut [f32], _info| {
                    // RT-safe hot path: per-frame generator tick, no allocation.
                    let frames = out.len() / channels_usize;
                    for frame_idx in 0..frames {
                        let (l, r) = generator();
                        let base = frame_idx * channels_usize;
                        match channels_usize {
                            1 => {
                                out[base] = (l + r) * 0.5;
                            }
                            2 => {
                                out[base] = l;
                                out[base + 1] = r;
                            }
                            _ => {
                                out[base] = l;
                                out[base + 1] = r;
                                for ch in 2..channels_usize {
                                    out[base + ch] = 0.0;
                                }
                            }
                        }
                    }
                    stats_cb.callbacks.fetch_add(1, Ordering::Relaxed);
                    stats_cb
                        .samples_out
                        .fetch_add(frames as u64, Ordering::Relaxed);
                    stats_cb
                        .observed_frames_per_callback
                        .store(frames as u32, Ordering::Relaxed);
                },
                move |err| {
                    stats_err.errors.fetch_add(1, Ordering::Relaxed);
                    warn!(target: "audio", error = %err, "stream error");
                },
                None,
            )
            .context("failed to build output stream")?;

        stream.play().context("failed to start output stream")?;

        Ok(Self {
            _stream: stream,
            resolved,
            stats,
        })
    }

    /// Convenience helper that streams a constant-frequency sine tone
    /// on both channels.
    ///
    /// `amplitude` is clamped to `[0.0, 1.0]`. A sensible starting value is
    /// around `0.25` (about −12 dBFS).
    pub fn start_sine(freq_hz: f32, amplitude: f32) -> Result<Self> {
        Self::start(move |cfg| {
            let mut osc = SineOsc::new(freq_hz, cfg.sample_rate);
            let amp = amplitude.clamp(0.0, 1.0);
            move || {
                let s = osc.tick() * amp;
                (s, s)
            }
        })
    }

    pub fn resolved(&self) -> ResolvedConfig {
        self.resolved
    }

    /// Number of times the data callback has been invoked.
    pub fn callbacks(&self) -> u64 {
        self.stats.callbacks.load(Ordering::Relaxed)
    }

    /// Total audio frames written (per-channel count, not sample count).
    pub fn samples_out(&self) -> u64 {
        self.stats.samples_out.load(Ordering::Relaxed)
    }

    /// Number of stream errors observed since start.
    pub fn errors(&self) -> u64 {
        self.stats.errors.load(Ordering::Relaxed)
    }

    /// Frames observed in the most recent data callback. 0 until the first
    /// callback has fired. Lets the caller learn the effective buffer size
    /// even when the device reported `Unknown`.
    pub fn observed_frames_per_callback(&self) -> u32 {
        self.stats
            .observed_frames_per_callback
            .load(Ordering::Relaxed)
    }
}
