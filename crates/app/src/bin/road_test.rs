//! Phase 9 standalone 4-wheel road-noise sanity check.
//!
//! Plays four road-noise sources at their cabin-relative wheel
//! positions while sweeping the vehicle speed from 0 → `--max-speed`
//! → 0 with a triangle wave. Useful for auditing the road-noise
//! balance and four-corner soundstage without an OSI stream or an
//! active simulation.
//!
//! Usage:
//! ```text
//! cargo run -p app --bin road_test -- --max-speed 30 --seconds 12
//! ```

use anyhow::Result;
use audio_engine::AudioEngine;
use clap::Parser;
use road::{RoadNoiseConfig, RoadNoiseMode, RoadNoiseSource, WheelRole};
use spatializer::{SourcePosition, Spatializer, SyntheticBinauralHrtf};
use std::time::Duration;
use tracing::info;

#[derive(Parser, Debug)]
#[command(
    name = "road-test",
    about = "Phase 9: four-wheel road noise sweep demo"
)]
struct Args {
    /// Maximum speed reached at the top of the triangle sweep (m/s).
    #[arg(long, default_value_t = 30.0)]
    max_speed: f32,

    /// Total playback duration in seconds.
    #[arg(long, default_value_t = 10.0)]
    seconds: f32,

    /// Full sweep period (0 → max → 0) in seconds.
    #[arg(long, default_value_t = 6.0)]
    sweep_period: f32,

    /// Output gain multiplier applied to the summed road noise.
    #[arg(long, default_value_t = 1.0)]
    gain: f32,

    /// W5 A/B: which generator feeds the brown (leaky-integrator)
    /// voice. `lfn` (default) is the low-fluctuation-noise table;
    /// `white` reproduces the pre-W5 live leaky-integrator generator.
    /// See `docs/investigations/noise-graininess-work-items.md` W5 and
    /// the "Noise-source topology (W5)" docs in
    /// `crates/road/src/lib.rs`.
    #[arg(long, default_value = "lfn")]
    noise_mode: String,

    /// W6(a) A/B: number of superposed tread-impact trigger voices per
    /// wheel (`RoadNoiseConfig::tread_voice_count`). `3` (default)
    /// raises the effective pulse density above the Fagerström et al.
    /// (2024) 1500 pulses/s smoothness threshold at 60/100 km/h; `1`
    /// reproduces the pre-W6 single-stream behaviour. See
    /// `docs/investigations/noise-graininess-work-items.md` W6(a).
    #[arg(long, default_value_t = 3)]
    tread_voice_count: usize,

    /// W6(c) A/B: low-shelf gain (dB) applied to the brown voice only
    /// (`RoadNoiseConfig::brown_sub_bass_gain_db`). `0.0` reproduces
    /// pre-W6(c) behaviour. See
    /// `docs/investigations/noise-graininess-work-items.md` W6(c).
    #[arg(long, default_value_t = 3.0)]
    road_sub_bass_gain_db: f32,
}

fn wheel_positions() -> [SourcePosition; 4] {
    const FL_DEG: f32 = -20.0;
    const FR_DEG: f32 = 35.0;
    const RL_DEG: f32 = -150.0;
    const RR_DEG: f32 = 145.0;
    [
        SourcePosition {
            azimuth_rad: FL_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.0,
        },
        SourcePosition {
            azimuth_rad: FR_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.6,
        },
        SourcePosition {
            azimuth_rad: RL_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.4,
        },
        SourcePosition {
            azimuth_rad: RR_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.8,
        },
    ]
}

const WHEEL_SEEDS: [u32; 4] = [0x01A1_5EED, 0x02B2_5EED, 0x03C3_5EED, 0x04D4_5EED];

const WHEEL_ROLES: [WheelRole; 4] = [
    WheelRole::FrontLeft,
    WheelRole::FrontRight,
    WheelRole::RearLeft,
    WheelRole::RearRight,
];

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
        noise_mode = %args.noise_mode,
        tread_voice_count = args.tread_voice_count,
        road_sub_bass_gain_db = args.road_sub_bass_gain_db,
        "starting road test"
    );

    let max_speed = args.max_speed.max(0.1);
    let sweep_period = args.sweep_period.max(0.1);
    let gain = args.gain.max(0.0);
    let noise_mode = if args.noise_mode.as_str() == "white" {
        RoadNoiseMode::White
    } else {
        RoadNoiseMode::Lfn
    };

    let tread_voice_count = args.tread_voice_count;
    let road_sub_bass_gain_db = args.road_sub_bass_gain_db;
    let engine = AudioEngine::start(move |cfg| {
        let sr = cfg.sample_rate as f32;
        let inv_sr = 1.0 / sr;

        let mut sources: [RoadNoiseSource; 4] = std::array::from_fn(|i| {
            let mut cfg = RoadNoiseConfig::compact_car_for_wheel(WHEEL_ROLES[i]);
            cfg.noise_mode = noise_mode;
            // W6(a)/(c) A/B knobs — see
            // `docs/investigations/noise-graininess-work-items.md` W6.
            cfg.tread_voice_count = tread_voice_count;
            cfg.brown_sub_bass_gain_db = road_sub_bass_gain_db;
            RoadNoiseSource::new(cfg, sr, WHEEL_SEEDS[i])
        });
        let wheels = wheel_positions();
        let mut spatials: [SyntheticBinauralHrtf; 4] = std::array::from_fn(|i| {
            let mut h = SyntheticBinauralHrtf::new(sr);
            h.set_source_position(wheels[i]);
            h
        });

        let mut t_sec = 0.0_f32;

        move || {
            // Triangle speed sweep: 0 → max → 0 → max → … with
            // `sweep_period` covering one full 0 → max → 0 cycle.
            let phase = (t_sec % sweep_period) / sweep_period;
            let tri = 1.0 - (2.0 * phase - 1.0).abs();
            let speed = max_speed * tri;
            t_sec += inv_sr;

            let (mut l, mut r) = (0.0_f32, 0.0_f32);
            for i in 0..4 {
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
        "road test complete"
    );

    if engine.errors() > 0 {
        anyhow::bail!("{} stream error(s) reported", engine.errors());
    }

    Ok(())
}
