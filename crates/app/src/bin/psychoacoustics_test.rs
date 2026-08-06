//! W1 standalone psychoacoustic measurement-proxy sanity check.
//!
//! Synthesizes a fixed-length steady-state buffer for one of the
//! sound-source paths (engine-only, road-only, wind-only, or the full
//! engine+road+wind mix through the master limiter, mirroring
//! `app::main`'s audio callback), runs it through
//! `psychoacoustics::analyze`, and prints the resulting roughness (R),
//! sharpness (S), fluctuation-strength (F), loudness stand-in (N), and
//! annoyance (PA) proxies.
//!
//! This binary does **not** open an audio device — it synthesizes the
//! buffer directly (same `tick()` calls the RT callback would make,
//! just driven from a plain loop) and only touches the CPU/analysis
//! side. Use `ice_test` / `road_test` / `wind_test` if you want to
//! actually listen to a source.
//!
//! See `docs/investigations/noise-graininess-roughness-sharpness.md`
//! §6 for the rationale (S vs. R confusion when tuning by ear) and
//! `docs/investigations/noise-graininess-work-items.md` W1.
//!
//! # B1: WAV export for standard-compliant analysis
//!
//! `--wav-dir DIR` additionally writes the synthesized buffer to a
//! 32-bit-float WAV in `DIR`, plus a `.json` sidecar manifest carrying
//! every synthesis parameter, the W1 proxy results, and the
//! [`psychoacoustics::calibration::FULL_SCALE_DB_SPL`] constant needed
//! to convert the samples to pascals. `tools/psychoacoustics/` reads
//! those WAVs with MOSQITO to get DIN 45692 sharpness (acum),
//! Daniel–Weber roughness (asper) and ISO 532-1 loudness (sone) — see
//! `docs/investigations/noise-graininess-target-values.md` §3/§7.
//!
//! The filename encodes the full condition, so a whole matrix can be
//! dumped into one directory and batch-analyzed later.
//!
//! Usage:
//! ```text
//! cargo run -p app --bin psychoacoustics_test -- --source engine --rpm 2500 --load 0.5
//! cargo run -p app --bin psychoacoustics_test -- --source road --speed 25
//! cargo run -p app --bin psychoacoustics_test -- --source wind --speed 25
//! cargo run -p app --bin psychoacoustics_test -- --source mix --rpm 2500 --load 0.5 --speed 25
//!
//! # B1: dump a WAV + manifest for MOSQITO
//! cargo run -p app --bin psychoacoustics_test -- \
//!     --source mix --speed 27.8 --rpm 2000 --load 0.25 --seconds 5 \
//!     --label cruise100 --wav-dir tmp/psychoacoustics-wav
//!
//! # B2: re-derive the calibration constant from the reference condition
//! cargo run -p app --bin psychoacoustics_test -- \
//!     --source mix --speed 27.8 --rpm 2000 --load 0.25 --seconds 5 --calibrate
//! ```

use std::io::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use cabin::{CabinConfig, CabinFilter};
use clap::{Parser, ValueEnum};
use powertrain::{
    HarmonicPhaseMode, IceAdditiveSynth, IceConfig, StereoPeakLimiter, DEFAULT_LIMITER_ATTACK_S,
};
use psychoacoustics::calibration::{
    a_weighted_dbfs, full_scale_db_spl_for, full_scale_to_pascals, FULL_SCALE_DB_SPL,
    REFERENCE_CONDITION_DB_A,
};
use psychoacoustics::{analyze, AnalysisResult};
use road::{RoadNoiseConfig, RoadNoiseMode, RoadNoiseSource, WheelRole};
use spatializer::{
    interaural_coherence, SourcePosition, Spatializer, SyntheticBinauralHrtf, VelvetDecorrelator,
    LEFT_SEED,
};
use tracing::info;
use wind::{WindLpfMode, WindNoiseConfig, WindNoiseMode, WindNoiseSource};

/// CLI mirror of [`wind::WindLpfMode`] for the W4 3-stage A/B
/// comparison (legacy / coefficient-fix-only / coefficient-fix +
/// steeper slope). See
/// `docs/investigations/noise-graininess-work-items.md` W4.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum WindLpfModeArg {
    Legacy,
    Corrected,
    Steep,
}

impl From<WindLpfModeArg> for WindLpfMode {
    fn from(v: WindLpfModeArg) -> Self {
        match v {
            WindLpfModeArg::Legacy => WindLpfMode::LegacyApproxOnePole,
            WindLpfModeArg::Corrected => WindLpfMode::CorrectedOnePole,
            WindLpfModeArg::Steep => WindLpfMode::SteepButterworth,
        }
    }
}

impl WindLpfModeArg {
    /// Short filename/manifest token.
    fn as_str(self) -> &'static str {
        match self {
            WindLpfModeArg::Legacy => "legacy",
            WindLpfModeArg::Corrected => "corrected",
            WindLpfModeArg::Steep => "steep",
        }
    }
}

/// T3-c (`docs/investigations/engine-order-am-roughness-t3.md` §9)
/// CLI mirror of `powertrain::HarmonicPhaseMode`. `off` reproduces the
/// pre-T3-c sine-phase harmonic stack bit-for-bit; the two Schroeder
/// signs are physically flat but differ in the cochlear internal
/// representation (§9.4), so both must be A/B'd.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum HarmonicPhaseArg {
    Off,
    SchroederPos,
    SchroederNeg,
}

impl From<HarmonicPhaseArg> for HarmonicPhaseMode {
    fn from(v: HarmonicPhaseArg) -> Self {
        match v {
            HarmonicPhaseArg::Off => HarmonicPhaseMode::Off,
            HarmonicPhaseArg::SchroederPos => HarmonicPhaseMode::SchroederPos,
            HarmonicPhaseArg::SchroederNeg => HarmonicPhaseMode::SchroederNeg,
        }
    }
}

impl HarmonicPhaseArg {
    /// Short filename/manifest token.
    fn as_str(self) -> &'static str {
        match self {
            HarmonicPhaseArg::Off => "off",
            HarmonicPhaseArg::SchroederPos => "schroeder-pos",
            HarmonicPhaseArg::SchroederNeg => "schroeder-neg",
        }
    }
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum Source {
    /// Engine only (ICE additive synth). Cabin filter is applied only
    /// when `--cabin` is passed — see [`Args::cabin`].
    Engine,
    /// Road noise only (four wheels).
    Road,
    /// Wind noise only (two A-pillar sources).
    Wind,
    /// Engine + road + wind, summed and run through the master
    /// limiter, matching `app::main`'s audio callback chain.
    Mix,
}

impl Source {
    /// Short filename/manifest token.
    fn as_str(self) -> &'static str {
        match self {
            Source::Engine => "engine",
            Source::Road => "road",
            Source::Wind => "wind",
            Source::Mix => "mix",
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "psychoacoustics-test",
    about = "W1: print S/R/F/PA proxies for a synthesized steady-state buffer"
)]
struct Args {
    /// Which signal path to synthesize and analyze.
    #[arg(long, value_enum, default_value_t = Source::Mix)]
    source: Source,

    /// Sample rate used for synthesis and analysis (Hz).
    #[arg(long, default_value_t = 48_000.0)]
    sample_rate: f32,

    /// Buffer length to synthesize and analyze, in seconds. Kept
    /// well above 1/15 Hz (the low edge of the roughness band) so the
    /// FFT has enough low-frequency resolution.
    #[arg(long, default_value_t = 3.0)]
    seconds: f32,

    /// Engine RPM (constant, steady-state). Used by `engine` and
    /// `mix`.
    #[arg(long, default_value_t = 2500.0)]
    rpm: f32,

    /// Engine load / throttle in [0, 1] (constant, steady-state).
    /// Used by `engine` and `mix`.
    #[arg(long, default_value_t = 0.5)]
    load: f32,

    /// Vehicle speed in m/s (constant, steady-state). Used by `road`,
    /// `wind`, and `mix`.
    #[arg(long, default_value_t = 25.0)]
    speed: f32,

    /// W4 A/B: wind low-pass filter topology. `steep` (default) is
    /// the corrected-cutoff + -12dB/oct fix; `corrected` is the
    /// cutoff-only fix; `legacy` reproduces the pre-W4 broken
    /// coefficient approximation. Used by `wind` and `mix`.
    #[arg(long, value_enum, default_value_t = WindLpfModeArg::Steep)]
    wind_lpf_mode: WindLpfModeArg,

    /// W2 A/B. When set, the ICE synth's `asymmetric_tanh` waveshaper
    /// call sites run through a 4x-oversampling wrapper
    /// (`IceConfig::waveshaper_oversample_4x`) instead of being
    /// applied directly at `sample_rate`. Compare the printed R
    /// (roughness) with this off vs. on — see
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.4(a) / §5.2 and work item W2. Used by `engine` and `mix`.
    #[arg(long, default_value_t = false)]
    waveshaper_oversample_4x: bool,

    /// Exercise `IceAdditiveSynth::tick_combustion_direct` (Phase 11
    /// thermodynamic combustion sim path) instead of the default
    /// pulse-primitive `tick()` path. This is the call site the
    /// noise-graininess investigation's "15x" comment
    /// (`synth.rs:1314`, `boosted = pressure_ac * 15.0`) refers to —
    /// the default preset's *other* waveshaper call site
    /// (continuous-bus, `sat_drive = waveshaper_asymmetry = 0.25`)
    /// turns out not to drive `tanh` hard enough to alias
    /// meaningfully on its own. Used by `engine` and `mix`.
    #[arg(long, default_value_t = false)]
    combustion: bool,

    /// Engine preset for the combustion simulation (only meaningful
    /// with `--combustion`). Mirrors `main.rs --engine` exactly:
    ///   "i4"    — Generic 2.0L I4 NA (default; reproduces every
    ///             pre-existing `--combustion` measurement, which
    ///             hardcoded `EngineConfig::i4_2l_na()`)
    ///   "b18c5" — Honda B18C5 VTEC 1.8L I4 (the standard
    ///             configuration — see CLAUDE.md and
    ///             `docs/investigations/combustion-path-audit.md`)
    ///   "m52"   — BMW M52B28 2.8L I6
    #[arg(long, default_value = "i4")]
    engine: String,

    /// W3 A/B: revert the master bus limiter (applied to the final L/R
    /// sum, matching `app::main`) to its pre-W3 behavior — 0-sample
    /// attack, L/R fully independent. Default (unset) uses the W3
    /// smoothed-attack + L/R-linked `StereoPeakLimiter`. See
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.4(b) / §5.3 and work item W3. Used by all sources (the
    /// master limiter runs even for single-source buffers, matching
    /// `app::main`'s chain).
    #[arg(long, default_value_t = false)]
    limiter_legacy: bool,

    /// W5 A/B: which noise generator feeds the road brown voice and the
    /// wind pink voice. `lfn` (default) is the low-fluctuation-noise
    /// table (same magnitude spectrum, minimized envelope fluctuation);
    /// `white` reproduces the pre-W5 live white/leaky-integrator
    /// generators. This is the flag to flip when checking the W5
    /// acceptance criterion ("R drops, S stays put") — see
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §2/§5.1 and work item W5. Used by `road`, `wind`, and `mix`.
    #[arg(long, default_value = "lfn")]
    noise_mode: String,

    /// W6(a) A/B: number of superposed tread-impact trigger voices per
    /// wheel (`RoadNoiseConfig::tread_voice_count`). `3` (default)
    /// raises the effective pulse density past the Fagerström et al.
    /// (2024) 1500 pulses/s "smooth broadband noise" threshold at
    /// 60/100 km/h while `1` reproduces the pre-W6 single-stream
    /// behaviour. See
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.3 and work item W6(a). Used by `road` and `mix`.
    #[arg(long, default_value_t = 3)]
    tread_voice_count: usize,

    /// W6(c) A/B: low-shelf gain (dB) applied to the road brown voice
    /// only, below `--road-sub-bass-shelf-hz`
    /// (`RoadNoiseConfig::brown_sub_bass_gain_db`). `0.0` reproduces
    /// pre-W6(c) behaviour exactly. See
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §5.5 and work item W6(c) — this is a *different* mechanism from
    /// the engine's `31cd004` structure-borne sub-bass, not a
    /// replacement for it. Used by `road` and `mix`.
    #[arg(long, default_value_t = 3.0)]
    road_sub_bass_gain_db: f32,

    /// W6(c): corner frequency (Hz) of the road brown-voice sub-bass
    /// low shelf (`RoadNoiseConfig::brown_sub_bass_shelf_hz`). Used by
    /// `road` and `mix`.
    #[arg(long, default_value_t = 80.0)]
    road_sub_bass_shelf_hz: f32,

    /// W6(b) A/B: disable the velvet-noise interaural decorrelator
    /// applied to the road and wind voices (see
    /// `spatializer::decorrelator` and
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.5 / §5.7 and work item W6(b)). Default (unset) applies the
    /// decorrelator; pass this flag to reproduce the pre-W6(b)
    /// fully-coherent point-source rendering for A/B comparison. Never
    /// applied to the engine voice (its localization must stay intact).
    #[arg(long, default_value_t = false)]
    no_decorrelator: bool,

    /// B1: also write the synthesized buffer to a 32-bit-float WAV in
    /// this directory (created if missing), plus a `.json` sidecar
    /// manifest with every synthesis parameter, the W1 proxy results,
    /// and the `FULL_SCALE_DB_SPL` calibration constant. The filename
    /// encodes the full condition, so an entire matrix can be dumped
    /// into one directory and batch-analyzed by
    /// `tools/psychoacoustics/mosqito_analyze.py`.
    #[arg(long)]
    wav_dir: Option<PathBuf>,

    /// Condition label baked into the WAV/manifest filename and
    /// recorded in the manifest (e.g. `idle`, `cruise60`, `wot`).
    /// Purely cosmetic — it identifies the row in the condition matrix
    /// but does not affect synthesis.
    #[arg(long)]
    label: Option<String>,

    /// Write the WAV as stereo L/R (for listening) instead of the
    /// analysis mono-sum. Default is mono, so that the WAV MOSQITO
    /// sees is bit-for-bit the buffer the W1 proxies were computed
    /// from — which is what makes the proxy-vs-MOSQITO comparison in
    /// `docs/investigations/noise-graininess-target-values.md` §7
    /// apples-to-apples.
    #[arg(long, default_value_t = false)]
    wav_stereo: bool,

    /// B2: print the A-weighted level of the buffer in dBFS and the
    /// `FULL_SCALE_DB_SPL` it implies under the assumed reference level
    /// (`REFERENCE_CONDITION_DB_A`, currently 68 dB(A)). Run this on
    /// the reference condition — `--source mix --speed 27.8 --rpm 2000
    /// --load 0.25 --seconds 5` — and paste the printed value into
    /// `psychoacoustics::calibration::FULL_SCALE_DB_SPL`. Do not
    /// re-derive it in the middle of an A/B comparison: it rescales
    /// every MOSQITO number at once.
    #[arg(long, default_value_t = false)]
    calibrate: bool,

    /// T3 §6.3: route the engine signal through a `CabinFilter`, at the
    /// same point in the chain as `app::main`'s audio callback
    /// (`synth.tick(...)` → cabin → engine spatializer — see
    /// `crates/app/src/main.rs`'s "Engine path: synth → cabin → engine
    /// spatializer" comment). The offline harness previously never
    /// instantiated a `CabinFilter` at all, so cabin-side tuning (e.g.
    /// `--cabin-wet`) was invisible to these measurements even though
    /// the real listener always hears the engine through it (unless
    /// `--combustion`/`use_combustion_sim` bypasses it, which this
    /// harness does not attempt to reproduce). For `--source mix`, only
    /// the engine component is filtered — road and wind never touch the
    /// cabin, matching main.rs and the doc's "エンジン経路のみ" note.
    /// Defaults to **false** so every existing recorded measurement in
    /// `docs/investigations/noise-graininess-target-values.md` §7.4/§7.7
    /// stays reproducible byte-for-byte without passing this flag. See
    /// `docs/investigations/engine-order-am-roughness-t3.md` §6.3.
    #[arg(long, default_value_t = false)]
    cabin: bool,

    /// T3 §6.3: overrides `CabinConfig::reverb_wet` (only meaningful
    /// with `--cabin`). The T3 work item wants this raised from the
    /// `CabinConfig::compact_car()` preset default of 0.30 to ~0.45 to
    /// fill the inter-firing troughs and lower engine roughness; passing
    /// `--cabin-wet 0.30` instead reproduces the current preset exactly
    /// (modulo the cabin filter being applied at all — see `--cabin`).
    /// See `docs/investigations/engine-order-am-roughness-t3.md` §6.3.
    #[arg(long, default_value_t = 0.45)]
    cabin_wet: f32,

    /// T3 §6.1/§6.2 A/B opt-in. **Measured counterproductive** — MOSQITO
    /// Daniel–Weber roughness on the engine stem (normalized 68 dB(A))
    /// at cruise100 (2000 rpm) *rose* from 2.9811 asper (legacy) to
    /// 3.1905 asper with this leg alone, and the decisive
    /// `--pulse-floor-max 1.0` test (envelope contributes nothing)
    /// gives 4.5067 asper, the worst of every configuration measured.
    /// Root cause and full measurement table:
    /// `docs/investigations/engine-order-am-roughness-t3.md` §8. Default
    /// (unset) is `IceConfig::i4_na()`'s default
    /// (`use_roughness_pulse_floor: false`) — the recommended,
    /// pre-T3-bit-identical behaviour. Pass this flag only to reproduce
    /// the refuted A/B leg. Used by `engine` and `mix`.
    #[arg(long, default_value_t = false)]
    pulse_floor: bool,

    /// T3 §6.1 tuning knob: overrides `IceConfig::pulse_floor_max`
    /// (fraction of the pulse's own peak added as an envelope floor at
    /// full rpm-gate). Default 0.15 matches `IceConfig::i4_na()`.
    /// Clamped to `[0.0, 1.0]`. No effect unless `--pulse-floor` is
    /// also set (see that flag's doc comment for why enabling this
    /// mechanism is not recommended). Used by `engine` and `mix`.
    /// Sweep this from the shell with `--wav-dir` to build a MOSQITO
    /// matrix without recompiling.
    #[arg(long, default_value_t = 0.15)]
    pulse_floor_max: f32,

    /// T3 §6.2 tuning knob: overrides `IceConfig::
    /// pulse_beta_rough_scale` (multiplier applied to the tail-decay
    /// `β` at full rpm-gate; `< 1.0` lengthens the tail). Default 0.6
    /// matches `IceConfig::i4_na()`. Clamped to `[0.05, 1.0]`. No
    /// effect unless `--pulse-floor` is also set (see that flag's doc
    /// comment for why enabling this mechanism is not recommended).
    /// Used by `engine` and `mix`.
    #[arg(long, default_value_t = 0.6)]
    pulse_beta_rough_scale: f32,

    /// T3-c (`docs/investigations/engine-order-am-roughness-t3.md`
    /// §9) A/B: Schroeder-phase treatment of the harmonic stack.
    /// `off` (default) reproduces the pre-T3-c sine-phase stack
    /// bit-for-bit. Both `schroeder-pos` and `schroeder-neg` are
    /// physically flat-envelope but differ in the cochlear internal
    /// representation per Hall et al. (JASA 2016) — see §9.4; measure
    /// both rather than assuming the sign that theory favors. Used by
    /// `engine` and `mix`.
    #[arg(long, value_enum, default_value_t = HarmonicPhaseArg::Off)]
    harmonic_phase: HarmonicPhaseArg,

    /// §9.5: overrides `IceConfig::pulse_burst_mix`. Flattening the
    /// harmonic stack's own impulsiveness (via `--harmonic-phase`)
    /// means the "burst" transient voices need to carry more of the
    /// crest-factor budget to compensate — §9.5's "move impulsiveness
    /// to the transient voices". `None` (default) leaves the preset's
    /// own value untouched, so this A/B's without a rebuild. Used by
    /// `engine` and `mix`.
    #[arg(long)]
    pulse_burst_mix: Option<f32>,

    /// §9.5: overrides `IceConfig::injector_click_mix`. Same
    /// rationale as `--pulse-burst-mix`. Used by `engine` and `mix`.
    #[arg(long)]
    injector_click_mix: Option<f32>,

    /// T3-c MEASUREMENT-ONLY control, not exposed on the runtime
    /// binary (`main.rs`) or `crest_sweep`. Multiplies every element
    /// of `ice_cfg.harmonic_amplitudes` by this scale before the
    /// synth is constructed, when the value is not `1.0`. Exists to
    /// separate "Schroeder phase flattened the carrier" from "the
    /// carrier just got quieter relative to the (unmodulated) noise
    /// voices" — i.e. to check whether a plain level cut on the `off`
    /// leg can reproduce the roughness drop `--harmonic-phase
    /// schroeder-pos` produces, which would mean the measured
    /// roughness win is a level artefact rather than a genuine phase
    /// effect. Used by `engine` and `mix`.
    #[arg(long, default_value_t = 1.0)]
    harmonic_level_scale: f32,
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

/// Synthesizes `n_samples` of stereo output for the requested
/// `source`, applying the same master limiter (threshold 0.95, release
/// 50 ms) that `app::main`'s audio callback uses on the final L/R sum
/// — a W3 `StereoPeakLimiter` (smoothed attack + L/R-linked by
/// default, or `--limiter-legacy` for the pre-W3 behavior). Returns
/// the post-limiter stereo frames; the R/S/F proxies (and, by default,
/// the B1 WAV export) operate on the mono sum `(l+r)/2` produced by
/// [`mono_sum`].
#[allow(clippy::too_many_arguments)]
fn synthesize(
    source: Source,
    sr: f32,
    n_samples: usize,
    rpm: f32,
    load: f32,
    speed: f32,
    wind_lpf_mode: WindLpfMode,
    waveshaper_oversample_4x: bool,
    combustion_direct: bool,
    engine_preset: &str,
    limiter_legacy: bool,
    noise_mode_lfn: bool,
    decorrelate_noise: bool,
    tread_voice_count: usize,
    road_sub_bass_gain_db: f32,
    road_sub_bass_shelf_hz: f32,
    cabin_enabled: bool,
    cabin_wet: f32,
    pulse_floor: bool,
    pulse_floor_max: f32,
    pulse_beta_rough_scale: f32,
    harmonic_phase_mode: HarmonicPhaseMode,
    pulse_burst_mix: Option<f32>,
    injector_click_mix: Option<f32>,
    harmonic_level_scale: f32,
) -> Vec<(f32, f32)> {
    let mut ice_cfg = IceConfig::i4_na();
    ice_cfg.waveshaper_oversample_4x = waveshaper_oversample_4x;
    // T3 §6.1/§6.2 A/B: default (`IceConfig::i4_na()`) is
    // `use_roughness_pulse_floor: false` — measured counterproductive,
    // see the CLI flag's doc comment and
    // `docs/investigations/engine-order-am-roughness-t3.md` §8.
    // `--pulse-floor` opts back into the refuted leg for
    // reproduction/study; the two tuning knobs below are applied
    // regardless (clamped so a CLI typo cannot produce NaN or a
    // runaway envelope) but only take effect when the toggle is on.
    if pulse_floor {
        ice_cfg.use_roughness_pulse_floor = true;
    }
    ice_cfg.pulse_floor_max = pulse_floor_max.clamp(0.0, 1.0);
    ice_cfg.pulse_beta_rough_scale = pulse_beta_rough_scale.clamp(0.05, 1.0);
    // T3-c §9: Schroeder-phase A/B, off by default (matches
    // `IceConfig::i4_na()`). §9.5's compensating transient-mix
    // overrides only take effect when explicitly passed.
    ice_cfg.harmonic_phase_mode = harmonic_phase_mode;
    if let Some(v) = pulse_burst_mix {
        ice_cfg.pulse_burst_mix = v;
    }
    if let Some(v) = injector_click_mix {
        ice_cfg.injector_click_mix = v;
    }
    // T3-c measurement-only control: NOT threaded through `main.rs` or
    // `crest_sweep` on purpose (see the CLI flag's doc comment). Scales
    // every harmonic_amplitudes element uniformly so the "off" leg can
    // be attenuated to match what `--harmonic-phase schroeder-pos`
    // does to the harmonic stack's output level, isolating whether a
    // roughness drop is a genuine phase effect or just a level
    // artefact relative to the (unmodulated) noise voices.
    if (harmonic_level_scale - 1.0).abs() > f32::EPSILON {
        for a in ice_cfg.harmonic_amplitudes.iter_mut() {
            *a *= harmonic_level_scale;
        }
    }
    if combustion_direct {
        ice_cfg.use_combustion_sim = true;
        // Same alias table as `main.rs`'s `--engine` resolution, so a
        // condition measured here is the condition the runtime binary
        // actually plays. Unknown names fall back to i4_2l_na(), which
        // is also what every pre-`--engine` measurement used.
        let engine_cfg = match engine_preset {
            "b18c5" | "vtec" | "honda" => combustion::EngineConfig::b18c5_vtec(),
            "m52" | "m52b28" | "bmw" => combustion::EngineConfig::m52b28(),
            _ => combustion::EngineConfig::i4_2l_na(),
        };
        // Audit fix: mirror `main.rs:446`'s `cylinders`/`redline_rpm`
        // sync from the selected `EngineConfig`, which this harness had
        // been missing. Without it, `ice_cfg.redline_rpm` stayed at
        // `IceConfig::i4_na()`'s default 7000.0 regardless of
        // `--engine`, so `tick()`'s `rpm.clamp(0.0, self.cfg.redline_rpm)`
        // (`synth.rs:787`) silently froze every b18c5 (redline 8400)
        // measurement requesting rpm > 7000 at the 7000 rpm sample —
        // confirmed by `--rpm 7500` and `--rpm 8000` producing
        // bit-identical output before this fix. `i4_2l_na()`'s redline
        // (7000.0) and cylinder count (4) already match
        // `IceConfig::i4_na()`'s defaults, so `--engine i4` (the
        // default) measurements are unaffected by this sync.
        ice_cfg.cylinders = engine_cfg.n_cylinders;
        ice_cfg.redline_rpm = engine_cfg.redline_rpm as f32;
        ice_cfg.combustion_config = Some(engine_cfg);
    }
    let mut ice_synth = IceAdditiveSynth::new(ice_cfg, sr);

    // T3 §6.3 / `--cabin`: constructed once here (it allocates — an FDN
    // reverb's delay-line buffers — which is fine for this offline tool
    // but would not be RT-safe inside the per-sample loop below).
    // Mirrors `app::main`'s `cabin` local exactly except this harness
    // has no `use_combustion_sim` bypass to reproduce, since `--cabin`
    // is an explicit opt-in the caller controls directly.
    let mut cabin: Option<CabinFilter> = if cabin_enabled {
        let mut cabin_cfg = CabinConfig::compact_car();
        cabin_cfg.reverb_wet = cabin_wet;
        Some(CabinFilter::new(cabin_cfg, sr))
    } else {
        None
    };

    let mut engine_spatial = SyntheticBinauralHrtf::new(sr);
    engine_spatial.set_source_position(SourcePosition {
        azimuth_rad: 0.0,
        elevation_rad: 0.0,
        distance_m: 1.0,
    });

    let noise_mode_road = if noise_mode_lfn {
        RoadNoiseMode::Lfn
    } else {
        RoadNoiseMode::White
    };
    let wheels = wheel_positions();
    let mut road_sources: [RoadNoiseSource; 4] = std::array::from_fn(|i| {
        let mut road_cfg = RoadNoiseConfig::compact_car_for_wheel(WHEEL_ROLES[i]);
        road_cfg.noise_mode = noise_mode_road;
        // W6(a)/(c) A/B knobs — see `docs/investigations/noise-graininess-work-items.md`
        // W6.
        road_cfg.tread_voice_count = tread_voice_count;
        road_cfg.brown_sub_bass_gain_db = road_sub_bass_gain_db;
        road_cfg.brown_sub_bass_shelf_hz = road_sub_bass_shelf_hz;
        RoadNoiseSource::new(road_cfg, sr, WHEEL_SEEDS[i])
    });
    let mut road_spatials: [SyntheticBinauralHrtf; 4] = std::array::from_fn(|i| {
        let mut h = SyntheticBinauralHrtf::new(sr);
        h.set_source_position(wheels[i]);
        h
    });

    let noise_mode_wind = if noise_mode_lfn {
        WindNoiseMode::Lfn
    } else {
        WindNoiseMode::White
    };
    let wind_pos = wind_positions();
    let mut wind_sources: [WindNoiseSource; 2] = std::array::from_fn(|i| {
        let mut cfg = WindNoiseConfig::compact_car();
        cfg.lpf_mode = wind_lpf_mode;
        cfg.noise_mode = noise_mode_wind;
        WindNoiseSource::new(cfg, sr, WIND_SEEDS[i])
    });
    let mut wind_spatials: [SyntheticBinauralHrtf; 2] = std::array::from_fn(|i| {
        let mut h = SyntheticBinauralHrtf::new(sr);
        h.set_source_position(wind_pos[i]);
        h
    });

    // W6(b): one velvet-noise decorrelator per source (road wheel /
    // wind voice), applied via `decorrelate_pair` — see
    // `crates/spatializer/src/decorrelator.rs`'s "Mono-sum-safe
    // application" docs for why this is a single mid/side-style
    // instance rather than two independent per-ear filters (the
    // independent-filter approach measurably comb-filtered the mono
    // downmix and moved the sharpness proxy). Every instance shares
    // LEFT_SEED (same tap pattern), differing only in ring-buffer
    // state per source. Road and wind only — never the engine voice,
    // which must keep its point-source localization intact.
    let mut road_decorr: [VelvetDecorrelator; 4] =
        std::array::from_fn(|_| VelvetDecorrelator::new(sr, LEFT_SEED));
    let mut wind_decorr: [VelvetDecorrelator; 2] =
        std::array::from_fn(|_| VelvetDecorrelator::new(sr, LEFT_SEED));

    let (limiter_attack_s, limiter_linked) = if limiter_legacy {
        (0.0, false)
    } else {
        (DEFAULT_LIMITER_ATTACK_S, true)
    };
    let mut master_limiter =
        StereoPeakLimiter::new(0.95, limiter_attack_s, 0.050, sr, limiter_linked);

    let run_engine = matches!(source, Source::Engine | Source::Mix);
    let run_road = matches!(source, Source::Road | Source::Mix);
    let run_wind = matches!(source, Source::Wind | Source::Mix);

    let mut frames = Vec::with_capacity(n_samples);
    for _ in 0..n_samples {
        let (mut l, mut r) = (0.0_f32, 0.0_f32);

        if run_engine {
            // Engine path: synth → cabin → engine spatializer — same
            // order as `app::main`'s callback (main.rs's "Engine path:
            // synth → cabin → engine spatializer" comment).
            let engine_mono = ice_synth.tick(rpm, load);
            let engine_coloured = match cabin.as_mut() {
                Some(c) => c.process(engine_mono),
                None => engine_mono,
            };
            let (el, er) = engine_spatial.process(engine_coloured);
            l += el;
            r += er;
        }

        if run_road {
            for i in 0..4 {
                let s = road_sources[i].tick(speed);
                let (mut wl, mut wr) = road_spatials[i].process(s);
                if decorrelate_noise {
                    (wl, wr) = road_decorr[i].decorrelate_pair(s, wl, wr);
                }
                l += wl;
                r += wr;
            }
        }

        if run_wind {
            for i in 0..2 {
                let s = wind_sources[i].tick(speed);
                let (mut wl, mut wr) = wind_spatials[i].process(s);
                if decorrelate_noise {
                    (wl, wr) = wind_decorr[i].decorrelate_pair(s, wl, wr);
                }
                l += wl;
                r += wr;
            }
        }

        frames.push(master_limiter.process(l, r));
    }

    frames
}

/// Mono sum `(l + r) / 2` of the stereo frames — the single channel the
/// R/S/F proxies and (by default) the exported WAV both operate on.
fn mono_sum(frames: &[(f32, f32)]) -> Vec<f32> {
    frames.iter().map(|&(l, r)| (l + r) * 0.5).collect()
}

/// W6(b): split the stereo frames into separate L/R buffers for the
/// interaural-coherence measurement (`spatializer::interaural_coherence`
/// needs two `&[f32]` slices, not the tuple pairs `synthesize` returns).
fn split_channels(frames: &[(f32, f32)]) -> (Vec<f32>, Vec<f32>) {
    (
        frames.iter().map(|&(l, _)| l).collect(),
        frames.iter().map(|&(_, r)| r).collect(),
    )
}

/// Condition-encoding filename stem for the B1 WAV/manifest pair.
///
/// Every synthesis-affecting argument appears, so a whole matrix can be
/// dumped into one directory without collisions and each file can be
/// identified from its name alone. `.` in the numeric fields is
/// replaced with `p` to keep the stem shell- and glob-friendly.
fn wav_stem(args: &Args) -> String {
    fn num(v: f32, decimals: usize) -> String {
        format!("{v:.decimals$}")
            .replace('.', "p")
            .replace('-', "m")
    }

    let label = args
        .label
        .as_deref()
        .map(|l| {
            let sanitized: String = l
                .chars()
                .map(|c| if c.is_ascii_alphanumeric() { c } else { '-' })
                .collect();
            format!("{sanitized}_")
        })
        .unwrap_or_default();

    // T3 §6.3 / `--cabin`: the cabin token must appear whenever `--cabin`
    // is set (default off, so the default filename stem — and therefore
    // every existing recorded measurement — is unaffected) and must vary
    // with `--cabin-wet` too, so two cabin renders that differ only in
    // wet amount don't collide on filename.
    let cabin = if args.cabin {
        format!("_cabin{}", num(args.cabin_wet, 2))
    } else {
        String::new()
    };

    // T3 §6.1/§6.2 sweep knobs (opt-in, `--pulse-floor`; measured
    // counterproductive, see the flag's doc comment and
    // `docs/investigations/engine-order-am-roughness-t3.md` §8):
    // `tools/psychoacoustics/mosqito_analyze.py` globs the WAV
    // directory and pairs WAV+JSON by filename stem, so two sweep
    // points that differ only in these values must not collide. The
    // default case (`--pulse-floor` unset, i.e. the mechanism is off)
    // must reproduce today's stem exactly — i.e. no token at all — so
    // every recorded measurement stays reproducible byte-for-byte
    // without passing these flags. The opt-in case gets a distinct
    // `_pfon` token so it never collides with a default-case render at
    // the same rpm/load/etc.
    let pulse_floor = if args.pulse_floor {
        let mut tok = "_pfon".to_string();
        if (args.pulse_floor_max - 0.15).abs() > f32::EPSILON {
            tok.push_str(&format!("_pfmax{}", num(args.pulse_floor_max, 3)));
        }
        if (args.pulse_beta_rough_scale - 0.6).abs() > f32::EPSILON {
            tok.push_str(&format!("_pfbeta{}", num(args.pulse_beta_rough_scale, 3)));
        }
        tok
    } else {
        String::new()
    };

    // T3-c §9 tokens (opt-in): `--harmonic-phase off` (the default)
    // must reproduce today's stem exactly — no token at all — so
    // every recorded measurement stays reproducible without passing
    // these flags. `--pulse-burst-mix`/`--injector-click-mix` are
    // `Option<f32>`, so "unset" (`None`) is already their default and
    // needs no comparison against the preset's own value.
    let harmonic_phase = match args.harmonic_phase {
        HarmonicPhaseArg::Off => String::new(),
        other => format!("_hp-{}", other.as_str()),
    };
    // `--engine` token: absent for the default "i4" (so every
    // pre-`--engine` recorded stem is unchanged), present otherwise.
    // Only meaningful with `--combustion`, but emitted whenever
    // non-default so a mis-invocation is visible in the filename.
    let engine = if args.engine == "i4" {
        String::new()
    } else {
        format!("_eng-{}", args.engine)
    };
    let pulse_burst_mix = args
        .pulse_burst_mix
        .map(|v| format!("_pbmix{}", num(v, 3)))
        .unwrap_or_default();
    let injector_click_mix = args
        .injector_click_mix
        .map(|v| format!("_icmix{}", num(v, 3)))
        .unwrap_or_default();
    // T3-c measurement-only control: token absent at the default 1.0
    // (no filename churn), present otherwise.
    let harmonic_level_scale = if (args.harmonic_level_scale - 1.0).abs() > f32::EPSILON {
        format!("_hlscale{}", num(args.harmonic_level_scale, 3))
    } else {
        String::new()
    };

    format!(
        "{label}src-{src}_rpm{rpm}_load{load}_spd{spd}_lpf-{lpf}_os4x{os}_comb{comb}{engine}_lim-{lim}_noise-{noise}_dec{dec}_tv{tv}_subdb{subdb}{cabin}{pulse_floor}{harmonic_phase}{pulse_burst_mix}{injector_click_mix}{harmonic_level_scale}_sr{sr}_t{secs}",
        src = args.source.as_str(),
        rpm = num(args.rpm, 0),
        load = num(args.load, 2),
        spd = num(args.speed, 1),
        lpf = args.wind_lpf_mode.as_str(),
        os = u8::from(args.waveshaper_oversample_4x),
        comb = u8::from(args.combustion),
        engine = engine,
        lim = if args.limiter_legacy { "legacy" } else { "w3" },
        noise = if args.noise_mode.as_str() == "white" {
            "white"
        } else {
            "lfn"
        },
        dec = u8::from(!args.no_decorrelator),
        tv = args.tread_voice_count,
        subdb = num(args.road_sub_bass_gain_db, 1),
        cabin = cabin,
        pulse_floor = pulse_floor,
        sr = num(args.sample_rate, 0),
        secs = num(args.seconds, 1),
    )
}

/// Writes `frames` (or their mono sum) as a 32-bit-float WAV at
/// `sample_rate`.
fn write_wav(
    path: &Path,
    frames: &[(f32, f32)],
    mono: &[f32],
    stereo: bool,
    sample_rate: f32,
) -> Result<()> {
    let spec = hound::WavSpec {
        channels: if stereo { 2 } else { 1 },
        sample_rate: sample_rate as u32,
        bits_per_sample: 32,
        sample_format: hound::SampleFormat::Float,
    };
    let mut writer = hound::WavWriter::create(path, spec)
        .with_context(|| format!("creating WAV {}", path.display()))?;
    if stereo {
        for &(l, r) in frames {
            writer.write_sample(l)?;
            writer.write_sample(r)?;
        }
    } else {
        for &s in mono {
            writer.write_sample(s)?;
        }
    }
    writer.finalize().context("finalizing WAV")?;
    Ok(())
}

/// Writes the JSON sidecar manifest next to the WAV.
///
/// Hand-rolled rather than serde-derived: `app` has no serde dependency
/// and this is a flat, fixed set of scalars. The Python side
/// (`tools/psychoacoustics/mosqito_analyze.py`) reads it with the
/// stdlib `json` module, which is why the values are emitted as JSON
/// numbers/strings rather than the `key=value` line format the console
/// output uses.
fn write_manifest(
    path: &Path,
    args: &Args,
    result: &AnalysisResult,
    dbfs_a: f32,
    wav_name: &str,
    channels: u16,
    interaural_coherence: f32,
) -> Result<()> {
    let mut f = std::fs::File::create(path)
        .with_context(|| format!("creating manifest {}", path.display()))?;
    // `dbfs_a` is -inf for a silent buffer, which is not valid JSON —
    // emit null in that case rather than writing something a JSON
    // parser will reject.
    let dbfs_json = if dbfs_a.is_finite() {
        format!("{dbfs_a:.4}")
    } else {
        "null".to_string()
    };
    // T3-c §9: `--pulse-burst-mix`/`--injector-click-mix` are
    // `Option<f32>`, so emit JSON `null` when unset rather than a
    // sentinel float — same pattern as `dbfs_json` above.
    let pulse_burst_mix_json = args
        .pulse_burst_mix
        .map(|v| format!("{v}"))
        .unwrap_or_else(|| "null".to_string());
    let injector_click_mix_json = args
        .injector_click_mix
        .map(|v| format!("{v}"))
        .unwrap_or_else(|| "null".to_string());
    write!(
        f,
        concat!(
            "{{\n",
            "  \"wav\": \"{wav}\",\n",
            "  \"label\": {label},\n",
            "  \"source\": \"{source}\",\n",
            "  \"channels\": {channels},\n",
            "  \"sample_rate\": {sr},\n",
            "  \"seconds\": {secs},\n",
            "  \"rpm\": {rpm},\n",
            "  \"load\": {load},\n",
            "  \"speed_mps\": {speed},\n",
            "  \"wind_lpf_mode\": \"{lpf}\",\n",
            "  \"waveshaper_oversample_4x\": {os},\n",
            "  \"combustion\": {comb},\n",
            "  \"engine\": \"{engine}\",\n",
            "  \"limiter_legacy\": {lim},\n",
            "  \"noise_mode\": \"{noise}\",\n",
            "  \"decorrelator_enabled\": {dec},\n",
            "  \"tread_voice_count\": {tv},\n",
            "  \"road_sub_bass_gain_db\": {subdb},\n",
            "  \"road_sub_bass_shelf_hz\": {subhz},\n",
            "  \"cabin\": {cabin},\n",
            "  \"cabin_wet\": {cabin_wet},\n",
            "  \"pulse_floor\": {pulse_floor},\n",
            "  \"pulse_floor_max\": {pulse_floor_max},\n",
            "  \"pulse_beta_rough_scale\": {pulse_beta_rough_scale},\n",
            "  \"harmonic_phase\": \"{harmonic_phase}\",\n",
            "  \"pulse_burst_mix\": {pulse_burst_mix_json},\n",
            "  \"injector_click_mix\": {injector_click_mix_json},\n",
            "  \"harmonic_level_scale\": {harmonic_level_scale},\n",
            "  \"interaural_coherence\": {ic:.6},\n",
            "  \"full_scale_db_spl\": {fs_db},\n",
            "  \"reference_condition_db_a\": {ref_dba},\n",
            "  \"full_scale_to_pascals\": {fs_pa:.9},\n",
            "  \"proxy\": {{\n",
            "    \"roughness\": {r:.9},\n",
            "    \"sharpness\": {s:.9},\n",
            "    \"fluctuation\": {fl:.9},\n",
            "    \"loudness_a_weighted_rms\": {n:.9},\n",
            "    \"annoyance\": {pa:.9},\n",
            "    \"a_weighted_dbfs\": {dbfs}\n",
            "  }}\n",
            "}}\n",
        ),
        wav = wav_name,
        label = args
            .label
            .as_deref()
            .map(|l| format!("\"{l}\""))
            .unwrap_or_else(|| "null".to_string()),
        source = args.source.as_str(),
        channels = channels,
        sr = args.sample_rate,
        secs = args.seconds,
        rpm = args.rpm,
        load = args.load,
        speed = args.speed,
        lpf = args.wind_lpf_mode.as_str(),
        os = args.waveshaper_oversample_4x,
        comb = args.combustion,
        engine = args.engine,
        lim = args.limiter_legacy,
        noise = if args.noise_mode.as_str() == "white" {
            "white"
        } else {
            "lfn"
        },
        dec = !args.no_decorrelator,
        tv = args.tread_voice_count,
        subdb = args.road_sub_bass_gain_db,
        subhz = args.road_sub_bass_shelf_hz,
        cabin = args.cabin,
        cabin_wet = args.cabin_wet,
        pulse_floor = args.pulse_floor,
        pulse_floor_max = args.pulse_floor_max,
        pulse_beta_rough_scale = args.pulse_beta_rough_scale,
        harmonic_phase = args.harmonic_phase.as_str(),
        pulse_burst_mix_json = pulse_burst_mix_json,
        injector_click_mix_json = injector_click_mix_json,
        harmonic_level_scale = args.harmonic_level_scale,
        ic = interaural_coherence,
        fs_db = FULL_SCALE_DB_SPL,
        ref_dba = REFERENCE_CONDITION_DB_A,
        fs_pa = full_scale_to_pascals(),
        r = result.roughness,
        s = result.sharpness,
        fl = result.fluctuation,
        n = result.loudness_proxy,
        pa = result.annoyance,
        dbfs = dbfs_json,
    )?;
    Ok(())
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
    let sr = args.sample_rate;
    let n_samples = (sr * args.seconds.max(0.1)) as usize;

    info!(
        source = ?args.source,
        sample_rate = sr,
        seconds = args.seconds,
        rpm = args.rpm,
        load = args.load,
        speed = args.speed,
        wind_lpf_mode = ?args.wind_lpf_mode,
        waveshaper_oversample_4x = args.waveshaper_oversample_4x,
        combustion = args.combustion,
        engine = %args.engine,
        limiter_legacy = args.limiter_legacy,
        noise_mode = %args.noise_mode,
        decorrelator_enabled = !args.no_decorrelator,
        tread_voice_count = args.tread_voice_count,
        road_sub_bass_gain_db = args.road_sub_bass_gain_db,
        pulse_floor = args.pulse_floor,
        pulse_floor_max = args.pulse_floor_max,
        pulse_beta_rough_scale = args.pulse_beta_rough_scale,
        harmonic_phase = args.harmonic_phase.as_str(),
        pulse_burst_mix = ?args.pulse_burst_mix,
        injector_click_mix = ?args.injector_click_mix,
        harmonic_level_scale = args.harmonic_level_scale,
        "synthesizing steady-state buffer"
    );

    // W2 CPU-cost check: wall-clock time to synthesize the buffer,
    // reported alongside R/S/F/PA so the oversampling A/B carries its
    // CPU cost with it. Coarse (whole-buffer) rather than a proper
    // per-tick microbenchmark, but sufficient to see whether 4x
    // oversampling is anywhere near the RT budget (256 samples /
    // 48 kHz ≈ 5.33 ms per audio callback).
    //
    // W5 note: this same wall-clock measurement also captures the
    // one-time LFN table generation cost when `noise_mode=lfn` (the
    // default), since `RoadNoiseSource::new` / `WindNoiseSource::new`
    // (called inside `synthesize` below) generate-and-cache the shared
    // brown/pink tables on first use in this process. Compare
    // `synth_wall_ms` between `--noise-mode white` and `--noise-mode
    // lfn` (source=mix) to see the startup cost this work item added —
    // see `crates/road/src/lib.rs`'s / `crates/wind/src/lib.rs`'s
    // `tracing::info!("generated ... low-fluctuation-noise table")`
    // log lines for the generation time of each table individually.
    let noise_mode_lfn = args.noise_mode.as_str() != "white";
    let decorrelate_noise = !args.no_decorrelator;
    let synth_start = std::time::Instant::now();
    let frames = synthesize(
        args.source,
        sr,
        n_samples,
        args.rpm,
        args.load,
        args.speed,
        args.wind_lpf_mode.into(),
        args.waveshaper_oversample_4x,
        args.combustion,
        args.engine.as_str(),
        args.limiter_legacy,
        noise_mode_lfn,
        decorrelate_noise,
        args.tread_voice_count,
        args.road_sub_bass_gain_db,
        args.road_sub_bass_shelf_hz,
        args.cabin,
        args.cabin_wet,
        args.pulse_floor,
        args.pulse_floor_max,
        args.pulse_beta_rough_scale,
        args.harmonic_phase.into(),
        args.pulse_burst_mix,
        args.injector_click_mix,
        args.harmonic_level_scale,
    );
    let synth_elapsed = synth_start.elapsed();
    let mono = mono_sum(&frames);
    let result = analyze(&mono, sr);
    let dbfs_a = a_weighted_dbfs(&mono, sr);

    // W6(b): interaural coherence of the L/R stereo pair actually
    // produced by `synthesize` (post spatializer, post decorrelator,
    // post master limiter — the same signal the ear would receive).
    // `max_lag_ms = 1.0` comfortably covers the SyntheticBinauralHrtf
    // Woodworth-formula ITD range (< ~0.7 ms) so genuine ITD alone
    // does not read as "decorrelated" — see
    // `spatializer::interaural_coherence`'s docs.
    let (left, right) = split_channels(&frames);
    let ic = interaural_coherence(&left, &right, sr, 1.0);

    info!(
        target: "psychoacoustics",
        source = ?args.source,
        roughness = result.roughness,
        sharpness = result.sharpness,
        fluctuation = result.fluctuation,
        loudness_proxy = result.loudness_proxy,
        annoyance = result.annoyance,
        interaural_coherence = ic,
        "measurement proxies (relative comparison only — NOT ISO 532 calibrated)"
    );

    let per_sample_ns = synth_elapsed.as_secs_f64() * 1e9 / n_samples as f64;
    let per_256_block_us = per_sample_ns * 256.0 / 1000.0;
    println!(
        "source={:?} R={:.6} S={:.4} F={:.6} N={:.6} PA={:.6} IC={:.4} synth_wall_ms={:.2} per_sample_ns={:.1} per_256_block_us={:.2}",
        args.source,
        result.roughness,
        result.sharpness,
        result.fluctuation,
        result.loudness_proxy,
        result.annoyance,
        ic,
        synth_elapsed.as_secs_f64() * 1000.0,
        per_sample_ns,
        per_256_block_us,
    );

    // B2: calibration helper. Reports the A-weighted level of this
    // buffer in dBFS and the FULL_SCALE_DB_SPL it would imply if this
    // condition were declared to be REFERENCE_CONDITION_DB_A dB(A).
    // Only meaningful when run on the reference condition itself
    // (mix / 27.8 m/s / 2000 rpm / load 0.25); on any other condition
    // the "implied" figure is just arithmetic, not a calibration.
    if args.calibrate {
        let implied = full_scale_db_spl_for(REFERENCE_CONDITION_DB_A, dbfs_a);
        println!(
            "calibration: a_weighted_dbfs={dbfs_a:.4} assumed_reference_db_a={REFERENCE_CONDITION_DB_A:.1} \
             implied_full_scale_db_spl={implied:.4} current_full_scale_db_spl={FULL_SCALE_DB_SPL:.4}"
        );
    }

    // B1: WAV + manifest export.
    if let Some(dir) = args.wav_dir.as_deref() {
        std::fs::create_dir_all(dir)
            .with_context(|| format!("creating WAV output directory {}", dir.display()))?;
        let stem = wav_stem(&args);
        let wav_name = format!("{stem}.wav");
        let wav_path = dir.join(&wav_name);
        let manifest_path = dir.join(format!("{stem}.json"));
        let channels = if args.wav_stereo { 2 } else { 1 };

        write_wav(&wav_path, &frames, &mono, args.wav_stereo, sr)?;
        write_manifest(
            &manifest_path,
            &args,
            &result,
            dbfs_a,
            &wav_name,
            channels,
            ic,
        )?;

        println!("wrote {}", wav_path.display());
        println!("wrote {}", manifest_path.display());
    }

    Ok(())
}
