//! Phase 8a standalone binaural sanity-check binary.
//!
//! Plays the I4 engine synth at a fixed RPM through the
//! `SyntheticBinauralHrtf` while slowly sweeping the source azimuth
//! from −90° to +90° and back, so the user can audibly verify the
//! ITD and head-shadow ILD without needing an OSI stream.
//!
//! Usage:
//! ```text
//! cargo run -p app --bin spatial_test -- --rpm 2500 --seconds 12 --sweep-period 6
//! ```

use anyhow::Result;
use audio_engine::AudioEngine;
use clap::Parser;
use powertrain::{IceAdditiveSynth, IceConfig};
use spatializer::{SourcePosition, Spatializer, SyntheticBinauralHrtf};
use std::f32::consts::PI;
use std::time::Duration;
use tracing::info;

#[derive(Parser, Debug)]
#[command(
    name = "spatial-test",
    about = "Phase 8a: synthetic binaural HRTF sweep demo"
)]
struct Args {
    /// RPM held constant during the sweep.
    #[arg(long, default_value_t = 2500.0)]
    rpm: f32,

    /// Total playback duration in seconds.
    #[arg(long, default_value_t = 10.0)]
    seconds: f32,

    /// Full sweep period (−90° → +90° → −90°) in seconds.
    #[arg(long, default_value_t = 6.0)]
    sweep_period: f32,

    /// Output gain multiplier.
    #[arg(long, default_value_t = 0.5)]
    gain: f32,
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
        rpm = args.rpm,
        seconds = args.seconds,
        sweep_period = args.sweep_period,
        gain = args.gain,
        "starting spatial test"
    );

    let rpm = args.rpm;
    let gain = args.gain.max(0.0);
    let sweep_period = args.sweep_period.max(0.1);

    let engine = AudioEngine::start(move |cfg| {
        let sr = cfg.sample_rate as f32;
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), sr);
        let mut hrtf = SyntheticBinauralHrtf::new(sr);
        let inv_sr = 1.0 / sr;
        let mut t_sec = 0.0_f32;

        move || {
            // Triangle sweep starting at the far left (−90°),
            // crossing dead-ahead (0°) at `sweep_period / 2`, reaching
            // the far right (+90°), and returning. `tri` maps phase
            // ∈ [0, 1) to [-1, +1, -1].
            let phase = (t_sec % sweep_period) / sweep_period;
            let tri = 1.0 - 2.0 * (phase * 2.0 - 1.0).abs();
            let az_rad = tri * (PI / 2.0);
            hrtf.set_source_position(SourcePosition {
                azimuth_rad: az_rad,
                elevation_rad: 0.0,
                distance_m: 1.0,
            });

            let mono = synth.tick(rpm, 0.8) * gain;
            t_sec += inv_sr;
            hrtf.process(mono)
        }
    })?;

    let r = engine.resolved();
    info!(
        target: "audio",
        sample_rate = r.sample_rate,
        channels = r.channels,
        buffer_frames_requested = r.buffer_frames,
        "output stream running"
    );

    std::thread::sleep(Duration::from_secs_f32(args.seconds));

    info!(
        target: "audio",
        callbacks = engine.callbacks(),
        samples_out = engine.samples_out(),
        errors = engine.errors(),
        "spatial test complete"
    );

    if engine.errors() > 0 {
        anyhow::bail!("{} stream error(s) reported", engine.errors());
    }

    Ok(())
}
