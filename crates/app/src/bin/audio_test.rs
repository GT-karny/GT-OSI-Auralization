//! Phase 3 standalone audio sanity-check binary.
//!
//! Opens the default output device via [`audio_engine::AudioEngine`] and
//! plays a configurable sine tone for a fixed duration. Used to verify the
//! cpal output path independently of the OSI client.
//!
//! Usage:
//! ```text
//! cargo run -p app --bin audio_test -- --freq 440 --seconds 3
//! ```

use anyhow::Result;
use audio_engine::AudioEngine;
use clap::Parser;
use std::time::Duration;
use tracing::info;

#[derive(Parser, Debug)]
#[command(
    name = "audio-test",
    about = "Phase 3 cpal sine-wave output sanity check"
)]
struct Args {
    /// Test tone frequency in Hz.
    #[arg(long, default_value_t = 440.0)]
    freq: f32,

    /// Duration to hold the tone, in seconds.
    #[arg(long, default_value_t = 3.0)]
    seconds: f32,

    /// Amplitude 0.0..1.0 (default ~-12 dBFS).
    #[arg(long, default_value_t = 0.25)]
    amplitude: f32,
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "info".into()),
        )
        .with_target(true)
        .compact()
        .init();

    let args = Args::parse();
    info!(
        freq_hz = args.freq,
        seconds = args.seconds,
        amplitude = args.amplitude,
        "starting audio test"
    );

    let engine = AudioEngine::start_sine(args.freq, args.amplitude)?;
    let r = engine.resolved();
    info!(
        target: "audio",
        sample_rate = r.sample_rate,
        channels = r.channels,
        buffer_frames_requested = r.buffer_frames,
        "output stream running"
    );

    std::thread::sleep(Duration::from_secs_f32(args.seconds));

    let callbacks = engine.callbacks();
    let samples_out = engine.samples_out();
    let observed_frames = engine.observed_frames_per_callback();
    let errors = engine.errors();
    let expected_samples = (r.sample_rate as f32 * args.seconds) as u64;

    info!(
        target: "audio",
        callbacks,
        samples_out,
        observed_frames_per_callback = observed_frames,
        errors,
        expected_samples,
        "audio test complete"
    );

    if errors > 0 {
        anyhow::bail!("{errors} stream error(s) reported during playback");
    }
    if callbacks == 0 {
        anyhow::bail!("audio callback never fired; the output stream never started");
    }

    Ok(())
}
