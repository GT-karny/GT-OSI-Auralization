//! Test-only submodule. Everything inside is `#[cfg(test)]` via the
//! parent `mod tests;` declaration in `lib.rs`. Each Phase-level
//! feature has its own file under this directory; the shared helpers
//! (spectral analysis, RMS, silencing config mutators) live here so
//! the sub-files can pull them with `use super::*;`.

pub(super) use std::f32::consts::TAU;

pub(super) use crate::config::{HarmonicPhaseMode, IceConfig, MAX_CYLINDERS};
pub(super) use crate::dsp::{
    asymmetric_tanh, AttackReleaseEnv, Biquad, Oversampler4x, PinkNoise, XorShift32,
};
pub(super) use crate::synth::IceAdditiveSynth;

pub(super) const SR: f32 = 48_000.0;
pub(super) const WOT: f32 = 1.0;
pub(super) const COAST: f32 = 0.0;

/// Measure sub-band energy by applying a single biquad and summing
/// squared outputs. Used to check that load changes the spectral
/// tilt in the expected direction.
pub(super) fn band_energy(samples: &[f32], mut bp: Biquad) -> f64 {
    let mut acc = 0.0_f64;
    for &s in samples {
        let y = bp.process(s) as f64;
        acc += y * y;
    }
    acc
}

/// Project a buffer onto `sin(2π f t)` and `cos(2π f t)` and
/// return the magnitude — i.e. a single-frequency DFT bin. Much
/// more selective than a Q=12 bandpass for tests on short buffers
/// where off-bin leakage would otherwise dominate.
pub(super) fn bin_magnitude(samples: &[f32], f: f32, sr: f32) -> f64 {
    let mut re = 0.0_f64;
    let mut im = 0.0_f64;
    let w = TAU * f / sr;
    for (n, &s) in samples.iter().enumerate() {
        let phase = w * n as f32;
        re += s as f64 * phase.cos() as f64;
        im += s as f64 * phase.sin() as f64;
    }
    ((re * re + im * im).sqrt()) / samples.len() as f64
}

/// Shared helper: zero every stochastic / effects voice so the
/// only dynamics left in the synth are the harmonic stack +
/// firing envelope. Used by the Phase 7a per-cylinder tests
/// to isolate the effect of `cyl_bias_depth`.
pub(super) fn silence_stochastic(cfg: &mut IceConfig) {
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.exhaust_wet = 0.0;
    cfg.freq_jitter_depth = 0.0;
    cfg.amp_jitter_depth = 0.0;
    cfg.waveshaper_asymmetry = 0.0;
    cfg.half_order_amplitudes = vec![];
    // Phase 7e: the body bank's pink-noise "ground" bed is a
    // stochastic source that must also be silenced for the
    // per-cylinder determinism assumed by these tests.
    cfg.body_pink_excite_mix = 0.0;
    // Phase 7f: the injector click voice is another band-
    // passed white-noise source; silence it here too.
    cfg.injector_click_mix = 0.0;
    // Phase 9 macro modulation (idle hunt, slow AM, AR(1) amp
    // jitter) introduces slow LFO-driven drift in both f_fire
    // and the continuous bus. Per-cylinder determinism tests
    // expect exact cycle periodicity, so disable the whole
    // macro-modulation tier here.
    cfg.idle_hunt_depth = 0.0;
    cfg.slow_am_depth = 0.0;
    cfg.amp_jitter_ar1_coef = 0.0;
}

pub(super) fn diff_rms(a: &[f32], b: &[f32]) -> f64 {
    let sum: f64 = a
        .iter()
        .zip(b.iter())
        .map(|(&x, &y)| ((x - y) as f64).powi(2))
        .sum();
    (sum / a.len() as f64).sqrt()
}

pub(super) fn signal_rms(v: &[f32]) -> f64 {
    (v.iter().map(|&x| (x as f64).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
}

/// Goertzel single-bin DFT magnitude. Shared by the Biquad
/// primitive test and the Phase 10 modal-bank test.
pub(super) fn goertzel(x: &[f32], f: f32, sr: f32) -> f32 {
    let w = std::f32::consts::TAU * f / sr;
    let coeff = 2.0 * w.cos();
    let mut s1 = 0.0_f32;
    let mut s2 = 0.0_f32;
    for &sample in x {
        let s0 = sample + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    (s1 * s1 + s2 * s2 - coeff * s1 * s2).sqrt()
}

mod base;
mod combustion_path;
mod crest_factor;
mod dfco;
mod exhaust_body;
mod harmonic_phase;
mod limiter;
mod modal;
mod noise_voices;
mod phase9;
mod primitives;
mod roughness_floor;
