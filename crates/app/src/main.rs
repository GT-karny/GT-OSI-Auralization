//! Phase 6 client binary for the OSI Acoustic Scene Simulator.
//!
//! Connects to `GroundTruthService.StreamGroundTruth` and
//! `HostVehicleDataService.StreamHostVehicleData` concurrently, drives a
//! [`scene::SceneState`] from whichever stream yields next, and — in
//! audio mode — feeds the merged `HostState.powertrain.rpm` into an
//! [`audio_engine::AudioEngine`]-hosted [`powertrain::IceAdditiveSynth`]
//! through a lock-free `Arc<AtomicU32>` slot (f32 bitcast).
//!
//! Usage:
//! ```text
//! cargo run -p app -- --endpoint http://127.0.0.1:50051
//! cargo run -p app -- --no-audio --max-frames 100   # headless dump
//! ```

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context, Result};
use audio_engine::AudioEngine;
use cabin::{CabinConfig, CabinFilter};
use clap::Parser;
use osi_client::{osi3, GroundTruthServiceClient, HostVehicleDataServiceClient};
use other_vehicles::{SharedVehicleParams, VehiclePool};
use powertrain::{
    HarmonicPhaseMode, IceAdditiveSynth, IceConfig, StereoPeakLimiter, DEFAULT_LIMITER_ATTACK_S,
};
use road::{RoadNoiseConfig, RoadNoiseMode, RoadNoiseSource, WheelRole};
use scene::SceneState;
use spatializer::{NullSpatializer, SourcePosition, Spatializer, SyntheticBinauralHrtf};
use tokio_stream::StreamExt;
use tracing::{info, warn};
use wind::{WindLpfMode, WindNoiseConfig, WindNoiseMode, WindNoiseSource};

/// Per-wheel source position for a typical compact car, driver on the
/// left of the cabin. Angles are radians.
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

/// Corner-of-car role for each wheel slot, in the same order as
/// [`wheel_positions`] and `WHEEL_SEEDS`. Drives per-wheel cabin
/// TL cutoff, wheel-house cavity resonance, and tread pitch phase.
const WHEEL_ROLES: [WheelRole; 4] = [
    WheelRole::FrontLeft,
    WheelRole::FrontRight,
    WheelRole::RearLeft,
    WheelRole::RearRight,
];

/// Left / right A-pillar source positions for the wind-noise voices.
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

#[derive(Parser, Debug)]
#[command(
    name = "osi-acoustic",
    about = "OSI Acoustic Scene Simulator — Phase 6 (OSI-driven engine audio)"
)]
struct Args {
    /// gRPC endpoint hosting both GroundTruthService and HostVehicleDataService.
    #[arg(long, default_value = "http://127.0.0.1:50051")]
    endpoint: String,

    /// Stop after this many combined frames have been ingested.
    /// `0` means run until Ctrl+C or either stream ends.
    #[arg(long, default_value_t = 0)]
    max_frames: usize,

    /// Disable audio output entirely (headless diagnostic mode).
    #[arg(long)]
    no_audio: bool,

    /// Bypass the cabin transfer function (raw engine synth to output).
    #[arg(long)]
    no_cabin: bool,

    /// Bypass binaural spatialization (mono engine duplicated to L/R).
    #[arg(long)]
    no_spatial: bool,

    /// Engine source azimuth in degrees (0 = front, positive = right,
    /// negative = left). Applied as-is to the synthetic HRTF.
    #[arg(long, default_value_t = 0.0)]
    engine_azimuth_deg: f32,

    /// Disable the four-wheel road noise path.
    #[arg(long)]
    no_road: bool,

    /// Additional linear gain applied to the summed road noise contribution.
    #[arg(long, default_value_t = 1.0)]
    road_gain: f32,

    /// Disable the A-pillar wind-noise path.
    #[arg(long)]
    no_wind: bool,

    /// Additional linear gain applied to the summed wind noise contribution.
    #[arg(long, default_value_t = 1.0)]
    wind_gain: f32,

    /// W4 A/B: wind low-pass filter topology (see
    /// `docs/investigations/noise-graininess-work-items.md` W4 and
    /// `crates/wind/src/lib.rs`'s "Low-pass filter topology" docs).
    ///   "steep"     — corrected cutoff + -12 dB/oct slope (default)
    ///   "corrected" — corrected cutoff only, original -6 dB/oct slope
    ///   "legacy"    — pre-W4 broken coefficient approximation (A/B only)
    #[arg(long, default_value = "steep")]
    wind_lpf_mode: String,

    /// Fallback RPM used before the first HostVehicleData powertrain
    /// frame arrives, and whenever the scene's powertrain snapshot is
    /// invalid. Also used as the starting value for the audio thread's
    /// RPM smoother.
    #[arg(long, default_value_t = 800.0)]
    idle_rpm: f32,

    /// Time constant (milliseconds) of the one-pole smoother that
    /// interpolates between successive RPM targets inside the audio
    /// callback. Prevents zipper noise at each control-rate update.
    #[arg(long, default_value_t = 20.0)]
    smoothing_tau_ms: f32,

    /// Only log every N scene updates (both streams combined) to avoid
    /// flooding the terminal at 120 Hz OSI rates.
    #[arg(long, default_value_t = 30)]
    log_every: usize,

    /// Phase 10 A/B. When set, the integer harmonic stack in the ICE
    /// synth is replaced by the impulse-excited modal bandpass bank
    /// (see `IceConfig::use_modal_harmonic_bank`). Used for live
    /// comparison of "continuous sine additive" vs "parallel bandpass
    /// modal" synthesis while driven by esmini OSI frames.
    #[arg(long, default_value_t = false)]
    modal: bool,

    /// Phase 11 A/B. When set, the per-firing envelope is computed by
    /// the thermodynamic combustion simulation instead of the Phase 7b
    /// closed-form pulse primitive.
    #[arg(long, default_value_t = false)]
    combustion: bool,

    /// Engine preset for combustion simulation (requires --combustion).
    ///   "i4"    — Generic 2.0L I4 NA (default)
    ///   "b18c5" — Honda B18C5 VTEC 1.8L I4
    ///   "m52"   — BMW M52B28 2.8L I6
    #[arg(long, default_value = "i4")]
    engine: String,

    /// Disable other-vehicle sound synthesis.
    #[arg(long)]
    no_other_vehicles: bool,

    /// Additional linear gain applied to other-vehicle sounds.
    #[arg(long, default_value_t = 1.0)]
    other_vehicle_gain: f32,

    /// Maximum number of simultaneously audible other vehicles (1–8).
    #[arg(long, default_value_t = 8)]
    max_other_vehicles: usize,

    /// W2 A/B. When set, both `asymmetric_tanh` waveshaper call sites
    /// in the ICE synth run through a 4x-oversampling wrapper
    /// (`IceConfig::waveshaper_oversample_4x`) instead of being
    /// applied directly at 48 kHz. See
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.4(a) / §5.2 — this removes an inharmonic-alias artifact
    /// that real engine acoustics never produce. Off by default.
    #[arg(long, default_value_t = false)]
    waveshaper_oversample_4x: bool,

    /// W3 A/B. When set, the master bus limiter (after engine + road +
    /// wind are summed) reverts to the pre-W3 behavior: an
    /// instantaneous (0-sample) attack and two fully independent L/R
    /// `PeakLimiter`s. The W3 default (this flag unset) smooths the
    /// attack side with a short one-pole time constant
    /// (`powertrain::DEFAULT_LIMITER_ATTACK_S`, 0.05 ms) to remove the
    /// broadband IMD a single-sample gain jump injects, and links L/R
    /// gain reduction via `min` so a transient does not duck one
    /// channel and shift the stereo image. See
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.4(b) / §5.3 and work item W3.
    #[arg(long, default_value_t = false)]
    limiter_legacy: bool,

    /// W5 A/B: which noise generator feeds the road brown voice and the
    /// wind pink voice (see
    /// `docs/investigations/noise-graininess-work-items.md` W5 and the
    /// "Noise-source topology (W5)" docs in `crates/road/src/lib.rs` /
    /// `crates/wind/src/lib.rs`).
    ///   "lfn"   — low-fluctuation-noise table: same magnitude spectrum
    ///             as the generator it replaces, minimized envelope
    ///             fluctuation (default)
    ///   "white" — pre-W5 live white/leaky-integrator generators (A/B
    ///             only; structurally carries roughness-band envelope
    ///             fluctuation, see
    ///             `docs/investigations/noise-graininess-roughness-sharpness.md`
    ///             §2)
    #[arg(long, default_value = "lfn")]
    noise_mode: String,

    /// W6(a) A/B: number of superposed tread-impact trigger voices per
    /// wheel (`RoadNoiseConfig::tread_voice_count`). `3` (default)
    /// raises the effective pulse density past the Fagerström et al.
    /// (2024, arXiv:2403.20090) 1500 pulses/s "smooth broadband noise"
    /// threshold at 60/100 km/h while `1` reproduces the pre-W6
    /// single-stream behaviour. See
    /// `docs/investigations/noise-graininess-work-items.md` W6(a) and
    /// the "Tread-impact voice density (W6(a))" docs in
    /// `crates/road/src/lib.rs`.
    #[arg(long, default_value_t = 3)]
    tread_voice_count: usize,

    /// W6(c) A/B: low-shelf gain (dB) applied to the road brown voice
    /// only, below `--road-sub-bass-shelf-hz`
    /// (`RoadNoiseConfig::brown_sub_bass_gain_db`). `0.0` reproduces
    /// pre-W6(c) behaviour exactly. See
    /// `docs/investigations/noise-graininess-work-items.md` W6(c) and
    /// the "Low-end reinforcement (W6(c))" docs in
    /// `crates/road/src/lib.rs` — this targets a different mechanism
    /// than the engine's `31cd004` structure-borne sub-bass, not a
    /// replacement for it.
    #[arg(long, default_value_t = 3.0)]
    road_sub_bass_gain_db: f32,

    /// W6(c): corner frequency (Hz) of the road brown-voice sub-bass
    /// low shelf (`RoadNoiseConfig::brown_sub_bass_shelf_hz`).
    #[arg(long, default_value_t = 80.0)]
    road_sub_bass_shelf_hz: f32,

    /// T3 §6.1/§6.2 A/B opt-in. **Measured counterproductive** — MOSQITO
    /// Daniel–Weber roughness on the engine stem (normalized 68 dB(A))
    /// at cruise100 (2000 rpm) *rose* from 2.9811 asper (legacy) to
    /// 3.1905 asper with this leg alone, and the decisive
    /// `--pulse-floor-max 1.0` test (envelope contributes nothing)
    /// gives 4.5067 asper, the worst of every configuration measured.
    /// It also erodes crest factor inside the rpm gate band. See
    /// `docs/investigations/engine-order-am-roughness-t3.md` §8 for the
    /// full measurement and root-cause analysis (the pulse-envelope
    /// harmonics are all phase-locked to the firing phase, so raising
    /// the floor only adds more impulsive energy rather than diluting
    /// the modulation). Default (unset) is the recommended,
    /// bit-identical-to-pre-T3 behaviour, matching `IceConfig::
    /// i4_na()`'s default (`use_roughness_pulse_floor: false`). Pass
    /// this flag only to reproduce the refuted A/B leg for further
    /// study — do not re-enable it as a fix.
    #[arg(long, default_value_t = false)]
    pulse_floor: bool,

    /// T3 §6.1 tuning knob: overrides `IceConfig::pulse_floor_max`
    /// (fraction of the pulse's own peak added as an envelope floor at
    /// full rpm-gate). Default 0.15 matches `IceConfig::i4_na()`.
    /// Clamped to `[0.0, 1.0]`. No effect unless `--pulse-floor` is
    /// also set (see that flag's doc comment for why enabling this
    /// mechanism is not recommended).
    #[arg(long, default_value_t = 0.15)]
    pulse_floor_max: f32,

    /// T3 §6.2 tuning knob: overrides `IceConfig::
    /// pulse_beta_rough_scale` (multiplier applied to the tail-decay
    /// `β` at full rpm-gate; `< 1.0` lengthens the tail). Default 0.6
    /// matches `IceConfig::i4_na()`. Clamped to `[0.05, 1.0]`. No
    /// effect unless `--pulse-floor` is also set (see that flag's doc
    /// comment for why enabling this mechanism is not recommended).
    #[arg(long, default_value_t = 0.6)]
    pulse_beta_rough_scale: f32,

    /// T3-c (`docs/investigations/engine-order-am-roughness-t3.md`
    /// §9) A/B: Schroeder-phase treatment of the harmonic stack.
    ///   "off"           — pre-T3-c sine-phase stack, bit-identical (default)
    ///   "schroeder-pos" — positive Schroeder phase (§9.3, C = +1)
    ///   "schroeder-neg" — negative Schroeder phase (§9.3, C = -1)
    /// Both Schroeder signs are physically flat-envelope but differ in
    /// the cochlear internal representation (§9.4) — measure both.
    #[arg(long, default_value = "off")]
    harmonic_phase: String,

    /// §9.5: overrides `IceConfig::pulse_burst_mix`. Flattening the
    /// harmonic stack's own impulsiveness (via `--harmonic-phase`)
    /// means the "burst" transient voices need to carry more of the
    /// crest-factor budget to compensate. Unset (default) leaves the
    /// preset's own value untouched.
    #[arg(long)]
    pulse_burst_mix: Option<f32>,

    /// §9.5: overrides `IceConfig::injector_click_mix`. Same
    /// rationale as `--pulse-burst-mix`.
    #[arg(long)]
    injector_click_mix: Option<f32>,

    /// T3 §6.3: overrides `CabinConfig::reverb_wet` for the engine's
    /// cabin FDN filter. The `CabinConfig::compact_car()` preset
    /// default is 0.30; T3 §6.3 raises this to fill the inter-firing
    /// AM troughs and lower engine roughness. Pass `--cabin-wet 0.30`
    /// to revert to the pre-T3 preset value. Engine-path-only: road
    /// and wind never pass through the cabin filter. See
    /// `docs/investigations/engine-order-am-roughness-t3.md` §6.3.
    /// Clamped to `[0.0, 1.0]`. Has no effect when `--no-cabin` is set
    /// or `--combustion` bypasses the cabin filter.
    #[arg(long, default_value_t = 0.45)]
    cabin_wet: f32,
}

/// Bridge between the control-thread scene loop and the RT audio
/// callback. Holds the live `AudioEngine` and the lock-free parameter
/// slots read by the synth closure every sample.
struct AudioBridge {
    engine: AudioEngine,
    rpm: Arc<AtomicU32>,
    throttle: Arc<AtomicU32>,
    speed: Arc<AtomicU32>,
    other_vehicle_params: Option<SharedVehicleParams>,
}

impl AudioBridge {
    #[allow(clippy::too_many_arguments)]
    fn start(
        idle_rpm: f32,
        smoothing_tau_ms: f32,
        cabin_enabled: bool,
        spatial_enabled: bool,
        engine_azimuth_rad: f32,
        road_enabled: bool,
        road_gain: f32,
        wind_enabled: bool,
        wind_gain: f32,
        wind_lpf_mode: WindLpfMode,
        use_modal_harmonic_bank: bool,
        use_combustion_sim: bool,
        combustion_config: Option<combustion::EngineConfig>,
        other_vehicles_enabled: bool,
        other_vehicle_gain: f32,
        max_other_vehicles: usize,
        waveshaper_oversample_4x: bool,
        limiter_legacy: bool,
        noise_mode_lfn: bool,
        tread_voice_count: usize,
        road_sub_bass_gain_db: f32,
        road_sub_bass_shelf_hz: f32,
        pulse_floor: bool,
        pulse_floor_max: f32,
        pulse_beta_rough_scale: f32,
        harmonic_phase_mode: HarmonicPhaseMode,
        pulse_burst_mix: Option<f32>,
        injector_click_mix: Option<f32>,
        cabin_wet: f32,
    ) -> Result<Self> {
        let rpm_slot = Arc::new(AtomicU32::new(idle_rpm.to_bits()));
        // Default throttle to a low-idle load so the engine has some
        // combustion noise even before the first HostVehicleData frame
        // arrives — matches how a real idle feels (small non-zero
        // load to keep the engine running).
        let throttle_slot = Arc::new(AtomicU32::new(0.08_f32.to_bits()));
        let speed_slot = Arc::new(AtomicU32::new(0.0_f32.to_bits()));
        let rpm_reader = Arc::clone(&rpm_slot);
        let throttle_reader = Arc::clone(&throttle_slot);
        let speed_reader = Arc::clone(&speed_slot);

        // Other-vehicle shared parameter buffer
        let ov_params = if other_vehicles_enabled {
            Some(SharedVehicleParams::new(max_other_vehicles))
        } else {
            None
        };
        let ov_reader = ov_params.as_ref().map(|p| p.reader());
        let ov_max = ov_params.as_ref().map(|p| p.max_slots()).unwrap_or(0);

        let engine = AudioEngine::start(move |cfg| {
            let sr = cfg.sample_rate as f32;
            let mut ice_cfg = IceConfig::i4_na();
            ice_cfg.use_modal_harmonic_bank = use_modal_harmonic_bank;
            ice_cfg.use_combustion_sim = use_combustion_sim;
            ice_cfg.waveshaper_oversample_4x = waveshaper_oversample_4x;
            // T3 §6.1/§6.2 A/B: default (`IceConfig::i4_na()`) is
            // `use_roughness_pulse_floor: false` — measured
            // counterproductive, see the flag's doc comment and
            // `docs/investigations/engine-order-am-roughness-t3.md`
            // §8. `--pulse-floor` opts back into the refuted leg for
            // reproduction/study; the two tuning knobs below are
            // applied regardless (clamped so a CLI typo cannot produce
            // NaN or a runaway envelope) but only take effect when the
            // toggle is on.
            if pulse_floor {
                ice_cfg.use_roughness_pulse_floor = true;
            }
            ice_cfg.pulse_floor_max = pulse_floor_max.clamp(0.0, 1.0);
            ice_cfg.pulse_beta_rough_scale = pulse_beta_rough_scale.clamp(0.05, 1.0);
            // T3-c §9: Schroeder-phase A/B, off by default (matches
            // `IceConfig::i4_na()`). The §9.5 compensating transient
            // mixes only take effect when explicitly passed.
            ice_cfg.harmonic_phase_mode = harmonic_phase_mode;
            if let Some(v) = pulse_burst_mix {
                ice_cfg.pulse_burst_mix = v;
            }
            if let Some(v) = injector_click_mix {
                ice_cfg.injector_click_mix = v;
            }
            if let Some(ref ecfg) = combustion_config {
                ice_cfg.combustion_config = Some(ecfg.clone());
                ice_cfg.cylinders = ecfg.n_cylinders;
                ice_cfg.redline_rpm = ecfg.redline_rpm as f32;
            }
            let mut synth = IceAdditiveSynth::new(ice_cfg, sr);
            // Bypass cabin filter when combustion sim is active: the
            // Phase 7 cabin EQ (+6 dB @ 100 Hz, −2 dB @ 700 Hz, LP
            // @ 5.5 kHz) and FDN reverb were tuned for the Phase 7b
            // sine stack. The combustion sim's exhaust pressure already
            // carries physical spectral content; applying the cabin EQ
            // on top double-boosts the low end and thins the mids.
            // T3 §6.3: `--cabin-wet` overrides `CabinConfig::compact_car()`'s
            // preset `reverb_wet` (0.30) — raised by default to 0.45 to fill
            // the inter-firing AM troughs and lower engine roughness; pass
            // `--cabin-wet 0.30` to revert to the preset value exactly. Only
            // the engine path runs through `cabin` (road/wind never touch
            // it), so this knob is engine-only regardless of the value.
            let mut cabin_cfg = CabinConfig::compact_car();
            cabin_cfg.reverb_wet = cabin_wet.clamp(0.0, 1.0);
            let mut cabin: Option<CabinFilter> = if cabin_enabled && !use_combustion_sim {
                Some(CabinFilter::new(cabin_cfg, sr))
            } else {
                None
            };

            // Engine spatializer (one source at --engine-azimuth-deg).
            let mut engine_spatial: Box<dyn Spatializer> = if spatial_enabled {
                let mut h = SyntheticBinauralHrtf::new(sr);
                h.set_source_position(SourcePosition {
                    azimuth_rad: engine_azimuth_rad,
                    elevation_rad: 0.0,
                    distance_m: 1.0,
                });
                Box::new(h)
            } else {
                Box::new(NullSpatializer)
            };

            // Four wheel road-noise sources, each at its own seed and
            // wheel position. If spatialization is disabled they all
            // still run through NullSpatializers so the road path keeps
            // contributing (summed equally to L/R).
            let wheels = wheel_positions();
            let noise_mode_road = if noise_mode_lfn {
                RoadNoiseMode::Lfn
            } else {
                RoadNoiseMode::White
            };
            let mut road_sources: [RoadNoiseSource; 4] = std::array::from_fn(|i| {
                let mut road_cfg = RoadNoiseConfig::compact_car_for_wheel(WHEEL_ROLES[i]);
                road_cfg.noise_mode = noise_mode_road;
                // W6(a)/(c) A/B knobs — see
                // `docs/investigations/noise-graininess-work-items.md` W6.
                road_cfg.tread_voice_count = tread_voice_count;
                road_cfg.brown_sub_bass_gain_db = road_sub_bass_gain_db;
                road_cfg.brown_sub_bass_shelf_hz = road_sub_bass_shelf_hz;
                RoadNoiseSource::new(road_cfg, sr, WHEEL_SEEDS[i])
            });
            let mut road_spatials: [Box<dyn Spatializer>; 4] = if spatial_enabled {
                std::array::from_fn(|i| {
                    let mut h = SyntheticBinauralHrtf::new(sr);
                    h.set_source_position(wheels[i]);
                    Box::new(h) as Box<dyn Spatializer>
                })
            } else {
                std::array::from_fn(|_| Box::new(NullSpatializer) as Box<dyn Spatializer>)
            };

            // Two wind sources at the left and right A-pillars.
            let wind_pos = wind_positions();
            let noise_mode_wind = if noise_mode_lfn {
                WindNoiseMode::Lfn
            } else {
                WindNoiseMode::White
            };
            let mut wind_sources: [WindNoiseSource; 2] = std::array::from_fn(|i| {
                let mut wind_cfg = WindNoiseConfig::compact_car();
                wind_cfg.lpf_mode = wind_lpf_mode;
                wind_cfg.noise_mode = noise_mode_wind;
                WindNoiseSource::new(wind_cfg, sr, WIND_SEEDS[i])
            });
            let mut wind_spatials: [Box<dyn Spatializer>; 2] = if spatial_enabled {
                std::array::from_fn(|i| {
                    let mut h = SyntheticBinauralHrtf::new(sr);
                    h.set_source_position(wind_pos[i]);
                    Box::new(h) as Box<dyn Spatializer>
                })
            } else {
                std::array::from_fn(|_| Box::new(NullSpatializer) as Box<dyn Spatializer>)
            };

            // Other-vehicle pool (pre-allocated synth slots)
            let mut ov_pool = if ov_max > 0 {
                Some(VehiclePool::new(ov_max, sr))
            } else {
                None
            };
            // Pre-allocate a per-sample SlotParams buffer to avoid
            // allocation in the hot path.
            let mut ov_slot_buf = vec![other_vehicles::SlotParams::default(); ov_max];

            let mut rpm_smooth = idle_rpm;
            let mut throttle_smooth = 0.08_f32;
            let mut speed_smooth = 0.0_f32;

            // 1-pole IIR lowpass coefficient derived from the requested
            // time constant: y += (x - y) * alpha, with alpha chosen so
            // that y reaches (1 - 1/e) of the target in `tau` seconds.
            let tau_samples = (smoothing_tau_ms * 0.001 * sr).max(1.0);
            let alpha = 1.0 - (-1.0 / tau_samples).exp();

            // Master bus limiter: sits after ALL sources (engine +
            // road + wind) are summed.  Prevents clipping while
            // preserving relative dynamics between sources.
            //
            // W3: default is the smoothed-attack, L/R-linked
            // `StereoPeakLimiter` (see its docs in
            // `powertrain::dsp` for the attack-time-constant vs.
            // look-ahead trade-off). `--limiter-legacy` selects
            // `attack_s = 0.0, linked = false`, which reproduces the
            // pre-W3 two-independent-`PeakLimiter`s behavior exactly.
            let (limiter_attack_s, limiter_linked) = if limiter_legacy {
                (0.0, false)
            } else {
                (DEFAULT_LIMITER_ATTACK_S, true)
            };
            let mut master_limiter =
                StereoPeakLimiter::new(0.95, limiter_attack_s, 0.050, sr, limiter_linked);

            move || {
                let rpm_target = f32::from_bits(rpm_reader.load(Ordering::Relaxed));
                rpm_smooth += (rpm_target - rpm_smooth) * alpha;
                let throttle_target = f32::from_bits(throttle_reader.load(Ordering::Relaxed));
                throttle_smooth += (throttle_target - throttle_smooth) * alpha;
                let speed_target = f32::from_bits(speed_reader.load(Ordering::Relaxed));
                speed_smooth += (speed_target - speed_smooth) * alpha;

                // Engine path: synth → cabin → engine spatializer
                let engine_mono = synth.tick(rpm_smooth, throttle_smooth);
                let engine_coloured = match cabin.as_mut() {
                    Some(c) => c.process(engine_mono),
                    None => engine_mono,
                };
                let (mut l, mut r) = engine_spatial.process(engine_coloured);

                // Road path: four wheels, each spatialized at its own position
                if road_enabled {
                    for i in 0..4 {
                        let s = road_sources[i].tick(speed_smooth) * road_gain;
                        let (wl, wr) = road_spatials[i].process(s);
                        l += wl;
                        r += wr;
                    }
                }

                // Wind path: two A-pillar sources.
                if wind_enabled {
                    for i in 0..2 {
                        let s = wind_sources[i].tick(speed_smooth) * wind_gain;
                        let (wl, wr) = wind_spatials[i].process(s);
                        l += wl;
                        r += wr;
                    }
                }

                // Other-vehicle path
                if let (Some(pool), Some(ov_data)) = (ov_pool.as_mut(), ov_reader.as_ref()) {
                    for (i, slot_buf) in ov_slot_buf.iter_mut().enumerate().take(ov_max) {
                        *slot_buf = other_vehicles::shared_params::read_slot_params(ov_data, i);
                    }
                    let (ol, or) = pool.tick(&ov_slot_buf);
                    l += ol * other_vehicle_gain;
                    r += or * other_vehicle_gain;
                }

                // Master limiter on the final L/R sum
                master_limiter.process(l, r)
            }
        })
        .context("failed to start audio engine")?;

        Ok(Self {
            engine,
            rpm: rpm_slot,
            throttle: throttle_slot,
            speed: speed_slot,
            other_vehicle_params: ov_params,
        })
    }

    #[inline]
    fn set_rpm(&self, rpm: f32) {
        self.rpm.store(rpm.to_bits(), Ordering::Relaxed);
    }

    #[inline]
    fn set_throttle(&self, throttle: f32) {
        self.throttle
            .store(throttle.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    }

    #[inline]
    fn set_speed(&self, speed: f32) {
        self.speed.store(speed.to_bits(), Ordering::Relaxed);
    }

    /// Push other-vehicle spatial parameters to the audio thread.
    /// Returns the number of active other-vehicle slots (for logging).
    fn update_other_vehicles(&self, scene: &SceneState) -> usize {
        if let Some(ref params) = self.other_vehicle_params {
            let nearest = scene.nearest_others(params.max_slots());
            let n = nearest.len();
            params.write_from_scene(&nearest);
            n
        } else {
            0
        }
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .with_target(true)
        .compact()
        .init();

    let args = Args::parse();
    info!(
        endpoint = %args.endpoint,
        max_frames = args.max_frames,
        no_audio = args.no_audio,
        idle_rpm = args.idle_rpm,
        smoothing_tau_ms = args.smoothing_tau_ms,
        "starting osi-acoustic client"
    );

    let audio = if args.no_audio {
        None
    } else {
        let engine_az_rad = args.engine_azimuth_deg.to_radians();
        let wind_lpf_mode = match args.wind_lpf_mode.as_str() {
            "legacy" => WindLpfMode::LegacyApproxOnePole,
            "corrected" => WindLpfMode::CorrectedOnePole,
            _ => WindLpfMode::SteepButterworth,
        };
        // T3-c §9: same plain-string-field pattern as `wind_lpf_mode`
        // above. Anything other than the two Schroeder tokens falls
        // back to `Off`, matching `IceConfig::i4_na()`'s default.
        let harmonic_phase_mode = match args.harmonic_phase.as_str() {
            "schroeder-pos" => HarmonicPhaseMode::SchroederPos,
            "schroeder-neg" => HarmonicPhaseMode::SchroederNeg,
            _ => HarmonicPhaseMode::Off,
        };
        let noise_mode_lfn = args.noise_mode.as_str() != "white";
        match AudioBridge::start(
            args.idle_rpm,
            args.smoothing_tau_ms,
            !args.no_cabin,
            !args.no_spatial,
            engine_az_rad,
            !args.no_road,
            args.road_gain,
            !args.no_wind,
            args.wind_gain,
            wind_lpf_mode,
            args.modal,
            args.combustion,
            if args.combustion {
                let cfg = match args.engine.as_str() {
                    "b18c5" | "vtec" | "honda" => combustion::EngineConfig::b18c5_vtec(),
                    "m52" | "m52b28" | "bmw" => combustion::EngineConfig::m52b28(),
                    _ => combustion::EngineConfig::i4_2l_na(),
                };
                info!(name = cfg.name, cc = cfg.displacement_cc(), "engine preset");
                Some(cfg)
            } else {
                None
            },
            !args.no_other_vehicles,
            args.other_vehicle_gain,
            args.max_other_vehicles,
            args.waveshaper_oversample_4x,
            args.limiter_legacy,
            noise_mode_lfn,
            args.tread_voice_count,
            args.road_sub_bass_gain_db,
            args.road_sub_bass_shelf_hz,
            args.pulse_floor,
            args.pulse_floor_max,
            args.pulse_beta_rough_scale,
            harmonic_phase_mode,
            args.pulse_burst_mix,
            args.injector_click_mix,
            args.cabin_wet,
        ) {
            Ok(bridge) => {
                let r = bridge.engine.resolved();
                info!(
                    target: "audio",
                    sample_rate = r.sample_rate,
                    channels = r.channels,
                    buffer_frames_requested = r.buffer_frames,
                    idle_rpm = args.idle_rpm,
                    cabin = !args.no_cabin,
                    spatial = !args.no_spatial,
                    engine_azimuth_deg = args.engine_azimuth_deg,
                    road = !args.no_road,
                    road_gain = args.road_gain,
                    wind = !args.no_wind,
                    wind_gain = args.wind_gain,
                    wind_lpf_mode = %args.wind_lpf_mode,
                    other_vehicles = !args.no_other_vehicles,
                    other_vehicle_gain = args.other_vehicle_gain,
                    max_other_vehicles = args.max_other_vehicles,
                    waveshaper_oversample_4x = args.waveshaper_oversample_4x,
                    limiter_legacy = args.limiter_legacy,
                    noise_mode = %args.noise_mode,
                    tread_voice_count = args.tread_voice_count,
                    road_sub_bass_gain_db = args.road_sub_bass_gain_db,
                    pulse_floor = args.pulse_floor,
                    pulse_floor_max = args.pulse_floor_max,
                    pulse_beta_rough_scale = args.pulse_beta_rough_scale,
                    harmonic_phase = %args.harmonic_phase,
                    pulse_burst_mix = ?args.pulse_burst_mix,
                    injector_click_mix = ?args.injector_click_mix,
                    cabin_wet = args.cabin_wet,
                    "audio engine started"
                );
                Some(bridge)
            }
            Err(e) => {
                warn!(target: "audio", error = %e, "audio engine failed to start; continuing headless");
                None
            }
        }
    };

    if let Err(e) = run(&args, audio.as_ref()).await {
        warn!(error = ?e, "client run exited with error");
    }

    if let Some(bridge) = &audio {
        info!(
            target: "audio",
            callbacks = bridge.engine.callbacks(),
            samples_out = bridge.engine.samples_out(),
            errors = bridge.engine.errors(),
            "audio shutdown"
        );
    }

    info!("shutdown");
    Ok(())
}

/// Backoff between reconnect attempts when the gRPC server is
/// unreachable or a stream ends / errors. Fixed 1 s — the audio
/// engine is already running at idle while we wait, so there is no
/// rush. The user is expected to Ctrl+C if they want to abort.
const RECONNECT_BACKOFF: Duration = Duration::from_secs(1);

async fn run(args: &Args, audio: Option<&AudioBridge>) -> Result<()> {
    let mut scene = SceneState::new();
    let mut gt_count = 0usize;
    let mut hv_count = 0usize;
    let mut total = 0usize;
    let log_every = args.log_every.max(1);

    // Announce "waiting for server" exactly once per disconnection
    // episode so the log doesn't fill with one retry line per
    // second during an extended outage. Reset to `false` after a
    // successful connect so the next outage re-announces.
    let mut announced_waiting = false;

    'reconnect: loop {
        // Step 1: dial both gRPC services. Any failure here means
        // the server is down, still booting, or on a different
        // endpoint — in all cases we just wait and retry.
        let gt_connect = GroundTruthServiceClient::connect(args.endpoint.clone()).await;
        let hv_connect = HostVehicleDataServiceClient::connect(args.endpoint.clone()).await;
        let (mut gt_client, mut hv_client) = match (gt_connect, hv_connect) {
            (Ok(g), Ok(h)) => (g, h),
            (gt_res, hv_res) => {
                if !announced_waiting {
                    warn!(
                        target: "osi",
                        endpoint = %args.endpoint,
                        gt_err = ?gt_res.as_ref().err().map(|e| e.to_string()),
                        hv_err = ?hv_res.as_ref().err().map(|e| e.to_string()),
                        "server unreachable; waiting for OSI streams (Ctrl+C to abort)"
                    );
                    announced_waiting = true;
                }
                tokio::time::sleep(RECONNECT_BACKOFF).await;
                continue 'reconnect;
            }
        };

        // Step 2: subscribe to both server-streaming RPCs. If the
        // server is up but the RPC methods aren't implemented, we
        // also retry rather than crashing.
        let gt_sub = gt_client.stream_ground_truth(()).await;
        let hv_sub = hv_client.stream_host_vehicle_data(()).await;
        let (mut gt_stream, mut hv_stream) = match (gt_sub, hv_sub) {
            (Ok(g), Ok(h)) => (g.into_inner(), h.into_inner()),
            (gt_res, hv_res) => {
                warn!(
                    target: "osi",
                    gt_err = ?gt_res.as_ref().err().map(|e| e.to_string()),
                    hv_err = ?hv_res.as_ref().err().map(|e| e.to_string()),
                    "stream subscription failed; retrying"
                );
                tokio::time::sleep(RECONNECT_BACKOFF).await;
                continue 'reconnect;
            }
        };

        info!(
            target: "osi",
            endpoint = %args.endpoint,
            "connected, streaming GroundTruth + HostVehicleData"
        );
        announced_waiting = false;

        // Step 3: consume frames until a stream error/end kicks us
        // back to the reconnect loop, or max_frames is reached and
        // we can return cleanly.
        loop {
            tokio::select! {
                gt = gt_stream.next() => {
                    match gt {
                        Some(Ok(frame)) => {
                            scene.update_from_ground_truth(&frame);
                            gt_count += 1;
                            total += 1;
                            if gt_count % log_every == 1 {
                                log_scene(&scene, "gt", gt_count);
                            }
                        }
                        Some(Err(status)) => {
                            warn!(target: "osi.gt", error = %status, "stream error, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                        None => {
                            info!(target: "osi.gt", "stream ended, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                    }
                }
                hv = hv_stream.next() => {
                    match hv {
                        Some(Ok(frame)) => {
                            scene.update_from_host_vehicle(&frame);
                            hv_count += 1;
                            total += 1;
                            if hv_count % log_every == 1 {
                                log_scene(&scene, "hv", hv_count);
                            }
                        }
                        Some(Err(status)) => {
                            warn!(target: "osi.hv", error = %status, "stream error, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                        None => {
                            info!(target: "osi.hv", "stream ended, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                    }
                }
            }

            // Push the latest powertrain RPM and kinematic speed to the
            // audio thread. If the scene's powertrain snapshot has no RPM
            // (proto2 optional unset) the audio side simply keeps its
            // previous target so the smoother glides rather than snapping
            // back to idle. The speed atomic defaults to 0 until the first
            // valid GroundTruth arrives — road noise stays muted below the
            // onset threshold so that is silent too.
            if let Some(bridge) = audio {
                if let Some(rpm) = scene.host().powertrain.rpm {
                    bridge.set_rpm(rpm as f32);
                }
                if let Some(throttle) = scene.host().powertrain.throttle {
                    bridge.set_throttle(throttle as f32);
                }
                if scene.host().kinematics.valid {
                    bridge.set_speed(scene.host().kinematics.speed as f32);
                }
                bridge.update_other_vehicles(&scene);
            }

            if args.max_frames > 0 && total >= args.max_frames {
                info!(
                    target: "osi.scene",
                    total,
                    gt_count,
                    hv_count,
                    "max_frames reached"
                );
                return Ok(());
            }
        }
    }
}

fn log_scene(scene: &SceneState, source: &'static str, frame_idx: usize) {
    let host = scene.host();
    let k = &host.kinematics;
    let p = &host.powertrain;

    // Compute nearest vehicle distance for diagnostic
    let nearest = scene.nearest_others(1);
    let nearest_dist = nearest.first().map(|r| r.distance_m as f32);

    info!(
        target: "osi.scene",
        source,
        frame = frame_idx,
        ego_id = ?scene.ego_id(),
        speed_mps = k.speed,
        vx = k.velocity.x,
        vy = k.velocity.y,
        px = k.position.x,
        py = k.position.y,
        yaw = k.orientation.yaw,
        rpm = ?p.rpm,
        gear = ?p.gear,
        throttle = ?p.throttle,
        brake = ?p.brake,
        others = scene.others().len(),
        nearest_m = ?nearest_dist,
        skew_ms = ?scene.stream_skew_seconds().map(|s| s * 1000.0),
        kine_valid = k.valid,
        pt_valid = p.valid,
        "scene"
    );
}

// Keep the osi3 type reference used by the binary's integration with
// the scene crate alive in the compile graph even if tracing macros
// drop it in release builds.
#[allow(dead_code)]
fn _type_anchor() -> Option<osi3::HostVehicleData> {
    None
}
