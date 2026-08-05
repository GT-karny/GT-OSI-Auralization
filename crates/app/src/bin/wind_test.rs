//! Phase 10 standalone wind-noise sanity check.
//!
//! Plays two wind-noise sources at the left and right A-pillar
//! positions while sweeping the vehicle speed from 0 → `--max-speed`
//! → 0 with a triangle wave. Used to audibly verify the speed²
//! amplitude law, the spectral-centroid sweep, and the buffeting
//! LFO without an OSI stream.
//!
//! Usage:
//! ```text
//! cargo run -p app --bin wind_test -- --max-speed 35 --seconds 12
//! ```

use anyhow::Result;
use audio_engine::AudioEngine;
use clap::{Parser, ValueEnum};
use spatializer::{SourcePosition, Spatializer, SyntheticBinauralHrtf};
use std::time::Duration;
use tracing::info;
use wind::{WindLpfMode, WindNoiseConfig, WindNoiseMode, WindNoiseSource};

/// CLI mirror of [`wind::WindLpfMode`] (clap can't derive `ValueEnum` on
/// a type in another crate). See W4 in
/// `docs/investigations/noise-graininess-work-items.md` and the
/// "Low-pass filter topology" docs in `crates/wind/src/lib.rs`.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum LpfModeArg {
    /// Pre-W4 behaviour: broken coefficient approximation, filter
    /// effectively disabled above ~15 kHz. For A/B only.
    Legacy,
    /// W4 fix #1 only: correct cutoff, same -6 dB/oct slope.
    Corrected,
    /// W4 fix #1 + #2 (default): correct cutoff, -12 dB/oct slope.
    Steep,
}

impl From<LpfModeArg> for WindLpfMode {
    fn from(v: LpfModeArg) -> Self {
        match v {
            LpfModeArg::Legacy => WindLpfMode::LegacyApproxOnePole,
            LpfModeArg::Corrected => WindLpfMode::CorrectedOnePole,
            LpfModeArg::Steep => WindLpfMode::SteepButterworth,
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "wind-test",
    about = "Phase 10: two-source wind-noise speed sweep demo"
)]
struct Args {
    /// Maximum speed reached at the top of the triangle sweep (m/s).
    #[arg(long, default_value_t = 35.0)]
    max_speed: f32,

    /// Total playback duration in seconds.
    #[arg(long, default_value_t = 10.0)]
    seconds: f32,

    /// Full sweep period (0 → max → 0) in seconds.
    #[arg(long, default_value_t = 6.0)]
    sweep_period: f32,

    /// Output gain multiplier applied to the summed wind noise.
    #[arg(long, default_value_t = 1.0)]
    gain: f32,

    /// W4 A/B: low-pass filter topology after the pink-noise
    /// generator. `steep` (default) is the -12 dB/oct fix;
    /// `corrected` is the cutoff-only fix; `legacy` reproduces the
    /// pre-W4 broken-coefficient behaviour.
    #[arg(long, value_enum, default_value_t = LpfModeArg::Steep)]
    lpf_mode: LpfModeArg,

    /// W5 A/B: which generator feeds the pink-noise voice. `lfn`
    /// (default) is the low-fluctuation-noise table; `white`
    /// reproduces the pre-W5 live Kellet pink generator. See
    /// `docs/investigations/noise-graininess-work-items.md` W5 and the
    /// "Noise-source topology (W5)" docs in `crates/wind/src/lib.rs`.
    #[arg(long, default_value = "lfn")]
    noise_mode: String,
}

fn wind_positions() -> [SourcePosition; 2] {
    const L_DEG: f32 = -45.0;
    const R_DEG: f32 = 45.0;
    [
        SourcePosition {
            azimuth_rad: L_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 0.6,
        },
        SourcePosition {
            azimuth_rad: R_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 0.6,
        },
    ]
}

const WIND_SEEDS: [u32; 2] = [0x1111_F00D, 0x2222_F00D];

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .with_target(true)
        .compact()
        .init();

    let args = Args::parse();
    info!(
        max_speed = args.max_speed,
        seconds = args.seconds,
        sweep_period = args.sweep_period,
        gain = args.gain,
        lpf_mode = ?args.lpf_mode,
        noise_mode = %args.noise_mode,
        "starting wind test"
    );

    let max_speed = args.max_speed.max(0.1);
    let sweep_period = args.sweep_period.max(0.1);
    let gain = args.gain.max(0.0);
    let lpf_mode: WindLpfMode = args.lpf_mode.into();
    let noise_mode = if args.noise_mode.as_str() == "white" {
        WindNoiseMode::White
    } else {
        WindNoiseMode::Lfn
    };

    let engine = AudioEngine::start(move |cfg| {
        let sr = cfg.sample_rate as f32;
        let inv_sr = 1.0 / sr;

        let mut sources: [WindNoiseSource; 2] = std::array::from_fn(|i| {
            let mut cfg = WindNoiseConfig::compact_car();
            cfg.lpf_mode = lpf_mode;
            cfg.noise_mode = noise_mode;
            WindNoiseSource::new(cfg, sr, WIND_SEEDS[i])
        });
        let positions = wind_positions();
        let mut spatials: [SyntheticBinauralHrtf; 2] = std::array::from_fn(|i| {
            let mut h = SyntheticBinauralHrtf::new(sr);
            h.set_source_position(positions[i]);
            h
        });

        let mut t_sec = 0.0_f32;

        move || {
            let phase = (t_sec % sweep_period) / sweep_period;
            let tri = 1.0 - (2.0 * phase - 1.0).abs();
            let speed = max_speed * tri;
            t_sec += inv_sr;

            let (mut l, mut r) = (0.0_f32, 0.0_f32);
            for i in 0..2 {
                let s = sources[i].tick(speed) * gain;
                let (wl, wr) = spatials[i].process(s);
                l += wl;
                r += wr;
            }
            (l, r)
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
        "wind test complete"
    );

    if engine.errors() > 0 {
        anyhow::bail!("{} stream error(s) reported", engine.errors());
    }

    Ok(())
}
