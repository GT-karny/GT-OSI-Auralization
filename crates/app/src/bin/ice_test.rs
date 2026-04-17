//! Phase 4 standalone ICE synth sanity-check binary.
//!
//! Drives the Phase 4 [`powertrain::IceAdditiveSynth`] through
//! [`audio_engine::AudioEngine::start`] and plays either a constant RPM
//! or a triangle-wave sweep (idle ↔ redline) on the default output
//! device. Used to audition the pulse-train exhaust model without any
//! gRPC involvement.
//!
//! Usage:
//! ```text
//! cargo run -p app --bin ice_test -- --rpm 2500 --seconds 4
//! cargo run -p app --bin ice_test -- --sweep --sweep-period 6 --seconds 12
//! ```
//!
//! For Phase 7c DFCO / overrun auditioning:
//! ```text
//! cargo run -p app --bin ice_test --release -- \
//!     --rpm 5000 --load 1.0 --lift-after-secs 3 --seconds 10
//! ```
//! holds WOT for 3 s then drops load to 0, which trips the DFCO state
//! machine and makes the crackle voice audible.

use anyhow::Result;
use audio_engine::AudioEngine;
use clap::Parser;
use powertrain::{IceAdditiveSynth, IceConfig};
use std::time::Duration;
use tracing::info;

#[derive(Parser, Debug)]
#[command(
    name = "ice-test",
    about = "Phase 4/5/6a ICE pulse-train synthesis sanity check"
)]
struct Args {
    /// Fixed RPM (ignored if --sweep is set).
    #[arg(long, default_value_t = 1500.0)]
    rpm: f32,

    /// Triangle-sweep mode: RPM ramps idle_rpm ↔ redline_rpm.
    #[arg(long, default_value_t = false)]
    sweep: bool,

    /// Triangle sweep period in seconds (full idle → redline → idle).
    #[arg(long, default_value_t = 6.0)]
    sweep_period: f32,

    /// Total playback duration in seconds.
    #[arg(long, default_value_t = 4.0)]
    seconds: f32,

    /// Output gain multiplier applied on top of the preset's own gain.
    #[arg(long, default_value_t = 1.0)]
    gain: f32,

    /// Fixed throttle / load in `[0.0, 1.0]`. In `--sweep` mode load
    /// tracks the RPM triangle unless `--fixed-load` is also set.
    #[arg(long, default_value_t = 0.8)]
    load: f32,

    /// When set together with `--sweep`, hold load constant at
    /// `--load` instead of tracking the RPM ramp.
    #[arg(long, default_value_t = false)]
    fixed_load: bool,

    /// If set, after this many seconds of playback the load is forced
    /// to zero for the rest of the run. Simulates a clean throttle
    /// lift, which is needed to trip the Phase 7c DFCO state machine
    /// and hear the crackle voice. Typical usage:
    /// `--rpm 5000 --load 1.0 --lift-after-secs 3 --seconds 10`.
    #[arg(long)]
    lift_after_secs: Option<f32>,

    /// Phase 10 A/B. When set, the integer harmonic stack is
    /// replaced by the impulse-excited modal bandpass bank. Used to
    /// compare "continuous sine additive" vs "parallel bandpass
    /// modal" synthesis side by side. The half-order sub-integers
    /// stay on the sine path in either mode (v1 scope).
    #[arg(long, default_value_t = false)]
    modal: bool,

    /// Phase 11 A/B. When set, the per-firing envelope `e_phase` is
    /// computed by the thermodynamic combustion simulation instead of
    /// the Phase 7b closed-form pulse primitive.
    #[arg(long, default_value_t = false)]
    combustion: bool,

    /// Engine preset for the combustion simulation.  Only used when
    /// `--combustion` is also set.
    ///   "i4"    — Generic 2.0L I4 NA (default)
    ///   "b18c5" — Honda B18C5 VTEC 1.8L I4 (Integra Type R)
    ///   "m52"   — BMW M52B28 2.8L I6 (E36 328i)
    #[arg(long, default_value = "i4")]
    engine: String,
}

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
        rpm = args.rpm,
        sweep = args.sweep,
        sweep_period = args.sweep_period,
        seconds = args.seconds,
        gain = args.gain,
        load = args.load,
        fixed_load = args.fixed_load,
        modal = args.modal,
        combustion = args.combustion,
        engine = args.engine,
        "starting ice test"
    );

    let mode_rpm = args.rpm;
    let sweep = args.sweep;
    let sweep_period = args.sweep_period.max(0.1);
    let user_gain = args.gain.max(0.0);
    let fixed_load = args.load.clamp(0.0, 1.0);
    let fixed_load_mode = args.fixed_load || !args.sweep;
    let lift_after_secs = args.lift_after_secs;
    let use_modal_bank = args.modal;
    let use_combustion = args.combustion;

    // Resolve the engine preset for the combustion simulation.
    let engine_preset: Option<combustion::EngineConfig> = if use_combustion {
        let cfg = match args.engine.as_str() {
            "b18c5" | "vtec" | "honda" => combustion::EngineConfig::b18c5_vtec(),
            "m52" | "m52b28" | "bmw" => combustion::EngineConfig::m52b28(),
            _ => combustion::EngineConfig::i4_2l_na(),
        };
        info!(name = cfg.name, cc = cfg.displacement_cc(), "engine preset");
        Some(cfg)
    } else {
        None
    };

    let engine = AudioEngine::start(move |cfg| {
        let mut preset = IceConfig::i4_na();
        preset.use_modal_harmonic_bank = use_modal_bank;
        preset.use_combustion_sim = use_combustion;
        if let Some(ref ecfg) = engine_preset {
            preset.combustion_config = Some(ecfg.clone());
            // Match the powertrain preset cylinder count to the engine
            preset.cylinders = ecfg.n_cylinders;
            preset.redline_rpm = ecfg.redline_rpm as f32;
        }
        let idle = preset.idle_rpm;
        let redline = preset.redline_rpm;
        let mut synth = IceAdditiveSynth::new(preset, cfg.sample_rate as f32);
        let inv_sr = 1.0 / cfg.sample_rate as f32;
        let mut t_sec = 0.0_f32;

        move || {
            let tri = if sweep {
                let phase = (t_sec % sweep_period) / sweep_period;
                1.0 - (2.0 * phase - 1.0).abs()
            } else {
                0.0
            };
            let rpm = if sweep {
                idle + (redline - idle) * tri
            } else {
                mode_rpm
            };
            let base_load = if fixed_load_mode { fixed_load } else { tri };
            let load = match lift_after_secs {
                Some(t_lift) if t_sec >= t_lift => 0.0,
                _ => base_load,
            };
            t_sec += inv_sr;
            let s = synth.tick(rpm, load) * user_gain;
            (s, s)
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

    let callbacks = engine.callbacks();
    let samples_out = engine.samples_out();
    let observed_frames = engine.observed_frames_per_callback();
    let errors = engine.errors();

    info!(
        target: "audio",
        callbacks,
        samples_out,
        observed_frames_per_callback = observed_frames,
        errors,
        "ice test complete"
    );

    if errors > 0 {
        anyhow::bail!("{errors} stream error(s) reported during playback");
    }
    if callbacks == 0 {
        anyhow::bail!("audio callback never fired; the output stream never started");
    }

    Ok(())
}
