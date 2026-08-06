//! Standard-configuration (`--combustion --engine b18c5`) characterization.
//!
//! `docs/investigations/combustion-path-audit.md` established that
//! `tick_combustion_direct` — the code path every `use_combustion_sim`
//! config actually runs, and therefore the path the project's declared
//! standard configuration (`--combustion --engine b18c5`, CLAUDE.md
//! "Standard configuration") plays — had **zero** test coverage. Every
//! pre-existing `powertrain`/`combustion` test either drives the
//! harmonic-stack `tick()` path with `use_combustion_sim: false`
//! (all of `crates/powertrain/src/tests/*`, confirmed by grep: no
//! other file in this directory sets `use_combustion_sim` or
//! `combustion_config`) or exercises `combustion::EngineConfig`'s own
//! field values in isolation (`crates/combustion/src/config.rs`'s unit
//! tests: displacement math, VTEC flags, firing-offset counts — never
//! through `IceAdditiveSynth`).
//!
//! This file's only job is to notice if that path *breaks* — goes
//! silent, produces NaN/Inf, or its output character changes
//! unexpectedly. It intentionally does **not** assert anything about
//! sound quality (roughness, crest factor, etc. — see
//! `crest_factor.rs` and `roughness_floor.rs` for that, both of which
//! are additive-path-only and out of scope here).

use super::*;

/// Builds the standard-configuration `IceConfig`, mirroring the
/// `--combustion --engine b18c5` resolution exactly as done in
/// `app::main::AudioBridge::start` (`crates/app/src/main.rs`, the
/// `combustion_config` block that sets `use_combustion_sim`,
/// `combustion_config`, `cylinders`, and `redline_rpm` together) and in
/// `ice_test.rs` / `psychoacoustics_test.rs`'s `--engine` resolution.
/// If any of those three call sites drift from this helper, that is
/// exactly the kind of divergence this test exists to catch — so keep
/// it a literal copy, not an abstraction shared with production code.
fn standard_config() -> IceConfig {
    let mut cfg = IceConfig::i4_na();
    cfg.use_combustion_sim = true;
    let engine = combustion::EngineConfig::b18c5_vtec();
    cfg.cylinders = engine.n_cylinders;
    cfg.redline_rpm = engine.redline_rpm as f32;
    cfg.combustion_config = Some(engine);
    cfg
}

/// A representative steady-state operating point: mid rpm, half load.
/// Same point `docs/investigations/combustion-path-audit.md` used for
/// its first A/B measurement (`--rpm 2500 --load 0.5`), so a human
/// re-running that investigation's proxy numbers by hand lands on the
/// same condition this test pins.
const RPM: f32 = 2500.0;
const LOAD: f32 = 0.5;

/// Warm-up before the analysis window. `tick_combustion_direct` steps
/// a stateful thermodynamic sim at 10 kHz and interpolates to audio
/// rate (see `crates/powertrain/src/synth.rs` doc comment above
/// `tick_combustion_direct`); this gives its internal pressure/thermal
/// state time to leave its fresh-construction initial condition before
/// the window that gets measured.
const WARMUP_S: f32 = 0.5;

/// (i) Non-zero, finite output across a multi-second run of the
/// standard configuration. A regression that silenced the combustion
/// path (e.g. a botched `combustion_sim.is_some()` check) or made it
/// numerically unstable (NaN/Inf from the sim's ODE step) would fail
/// this immediately.
#[test]
fn standard_config_produces_finite_nonzero_output() {
    let mut synth = IceAdditiveSynth::new(standard_config(), SR);
    let warmup_n = (SR * WARMUP_S) as usize;
    for _ in 0..warmup_n {
        let s = synth.tick(RPM, LOAD);
        assert!(s.is_finite(), "non-finite sample during warm-up");
    }

    let n = SR as usize * 2; // 2 s
    let mut any_nonzero = false;
    let mut max_abs = 0.0_f32;
    let mut rms = 0.0_f64;
    for i in 0..n {
        let s = synth.tick(RPM, LOAD);
        assert!(s.is_finite(), "non-finite sample at frame {i}");
        if s != 0.0 {
            any_nonzero = true;
        }
        max_abs = max_abs.max(s.abs());
        rms += (s as f64) * (s as f64);
    }
    rms = (rms / n as f64).sqrt();

    assert!(
        any_nonzero,
        "standard configuration (--combustion --engine b18c5) produced total silence"
    );

    // (ii) RMS sanity band. Loose on purpose: this is a "did the whole
    // path go quiet or go berserk" guard, not a tuning target. The
    // combustion path has no built-in peak limiter of its own inside
    // `tick_combustion_direct` (T3-b/T3-c's envelope and phase controls
    // don't reach it either — see combustion-path-audit.md), so the
    // only hard ceiling is `output_gain * limiter_threshold` from the
    // *additive* path's constants; this path can legitimately run
    // under that ceiling without ever touching it. The band below was
    // set from an actual measurement at this operating point (see the
    // module doc for the analogous CLAUDE.md standard-configuration
    // condition) with roughly 3x headroom on each side.
    assert!(
        rms > 0.01 && rms < 3.0,
        "RMS {rms:.6} at rpm={RPM}, load={LOAD} is outside the sanity band \
         [0.01, 3.0] — the standard configuration may have gone silent or unstable"
    );
    assert!(
        max_abs < 20.0,
        "peak |sample| {max_abs} is implausibly large for the standard configuration \
         (no per-sample limiter guards this path — see module doc)"
    );
}

/// (iii) Deterministic snapshot of the first samples after warm-up.
///
/// Every RNG `IceAdditiveSynth::new` seeds is a fixed literal (see
/// `crates/powertrain/src/synth.rs`, e.g. `XorShift32::new(0xC0FF_EE5E)`
/// for `combustion_rng`) and the combustion ODE step
/// (`combustion::EngineSim::step`) is itself deterministic given
/// `(d_theta, rpm, load)`, so `standard_config()` run at a fixed
/// `(rpm, load)` from a fresh synth is bit-for-bit reproducible on any
/// machine/OS/build. A change here means the standard configuration's
/// actual audio output changed — which is either an intended tuning
/// change (update the snapshot and say why in the commit) or the
/// regression this test is for.
///
/// Tolerance is `1e-6` absolute, not exact equality, so this survives
/// harmless `f32`-arithmetic reordering (e.g. from compiler/LLVM
/// version changes) without survivng an actual behavior change.
#[test]
fn standard_config_first_samples_match_recorded_snapshot() {
    let mut synth = IceAdditiveSynth::new(standard_config(), SR);
    let warmup_n = (SR * WARMUP_S) as usize;
    for _ in 0..warmup_n {
        synth.tick(RPM, LOAD);
    }

    const N: usize = 16;
    let mut got = [0.0_f32; N];
    for slot in &mut got {
        *slot = synth.tick(RPM, LOAD);
    }

    // Recorded from this exact test on 2026-08-06 (see
    // docs/investigations/combustion-path-audit.md for the standard
    // configuration this pins).
    const RECORDED: [f32; N] = [
        -0.080_124_885,
        -0.078_513_33,
        -0.077_432_84,
        -0.076_478_38,
        -0.075_194_955,
        -0.073_902_68,
        -0.071_962_79,
        -0.069_385_47,
        -0.066_700_71,
        -0.064_754_67,
        -0.063_435_84,
        -0.061_882_336,
        -0.060_782_015,
        -0.059_913_065,
        -0.059_362_344,
        -0.058_723_636,
    ];

    for (i, (&g, &r)) in got.iter().zip(RECORDED.iter()).enumerate() {
        assert!(
            (g - r).abs() < 1e-6,
            "sample {i}: got {g:.9}, recorded {r:.9} (diff {:.9})",
            (g - r).abs()
        );
    }
}
