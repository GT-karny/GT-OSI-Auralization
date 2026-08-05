//! W3 — `PeakLimiter` attack-side smoothing and `StereoPeakLimiter`
//! L/R linking.
//!
//! `docs/investigations/noise-graininess-roughness-sharpness.md`
//! §4.4(b) / §5.3 and work item W3 in `noise-graininess-work-items.md`.

use super::*;
use crate::dsp::{PeakLimiter, StereoPeakLimiter, DEFAULT_LIMITER_ATTACK_S};

/// Below the threshold, with no recent excursion, the limiter must be
/// a pure pass-through regardless of attack mode — this is the
/// "threshold below = fully linear" requirement the W3 task explicitly
/// preserves.
#[test]
fn below_threshold_is_fully_linear_in_both_attack_modes() {
    let threshold = 0.9_f32;
    let mut legacy = PeakLimiter::new(threshold, 0.050, SR);
    let mut smoothed = PeakLimiter::with_attack(threshold, DEFAULT_LIMITER_ATTACK_S, 0.050, SR);

    for i in 0..2000 {
        let t = i as f32 / SR;
        // A steady sine comfortably under threshold; no excursion
        // ever occurs so gain should sit at exactly 1.0 throughout.
        let x = (TAU * 200.0 * t).sin() * 0.3;
        let out_legacy = legacy.process(x);
        let out_smoothed = smoothed.process(x);
        assert!(
            (out_legacy - x).abs() < 1e-6,
            "legacy limiter altered a sub-threshold sample: in={x} out={out_legacy}"
        );
        assert!(
            (out_smoothed - x).abs() < 1e-6,
            "smoothed limiter altered a sub-threshold sample: in={x} out={out_smoothed}"
        );
    }
}

/// Legacy mode (`attack_s <= 0.0`) must reproduce the exact pre-W3
/// brick-wall guarantee: `|output| <= threshold` on every sample, no
/// matter how large or sudden the input.
#[test]
fn legacy_attack_never_overshoots_threshold() {
    let threshold = 0.8_f32;
    let mut limiter = PeakLimiter::new(threshold, 0.050, SR);
    let mut rng = XorShift32::new(0xABCD_1234);
    for _ in 0..48_000 {
        // Occasional huge spikes on top of small noise, to exercise
        // both the attack and release branches repeatedly.
        let spike = if rng.next_u32() % 200 == 0 { 5.0 } else { 0.0 };
        let x = rng.next_white() * 0.2 + spike;
        let out = limiter.process(x);
        assert!(
            out.abs() <= threshold + 1e-4,
            "legacy limiter overshot: x={x} out={out} threshold={threshold}"
        );
    }
}

/// W3 core trade-off check: the smoothed-attack path may overshoot,
/// but only by a small, bounded amount for a *realistic* transient
/// onset, and it must recover promptly. Uses the same default attack
/// time constant `main.rs` / `psychoacoustics_test.rs` ship.
///
/// The rise shape here (0 → 2x threshold over 5 ms, a raised-cosine
/// ramp) matches the onset rate `engine-sound-visceral-heft-crest-
/// factor.md` §5.4 (Rylander 2020 / Caetano 2016) treats as the floor
/// for "percussive" — i.e. this is close to the *fastest* onset the
/// literature expects a real firing transient to have. A literal
/// single-sample jump from silence straight to several times threshold
/// (a true numerical Dirac) is a harsher edge case than any real
/// program material reaching this limiter: by the time signal reaches
/// the master bus it has already passed through the cabin filter,
/// spatializer, and (for road/wind) their own shaping filters, all of
/// which band-limit away a literal 1-sample edge. Bounding against
/// that unrealistic case would only justify picking an attack time
/// constant so fast it recreates the single-sample jump this change
/// removes — so this test intentionally measures the realistic case.
#[test]
fn smoothed_attack_overshoot_is_small_for_a_realistic_onset() {
    let threshold = 0.8_f32;
    let mut limiter = PeakLimiter::with_attack(threshold, DEFAULT_LIMITER_ATTACK_S, 0.050, SR);

    let rise_samples = (SR * 0.005) as usize; // 5 ms, the literature's percussive-onset floor
    let target = threshold * 2.0;
    let mut max_overshoot_db = 0.0_f32;
    for i in 0..(rise_samples * 3) {
        let x = if i < rise_samples {
            // Raised-cosine ramp 0 -> target over `rise_samples`.
            let t = i as f32 / rise_samples as f32;
            target * 0.5 * (1.0 - (std::f32::consts::PI * t).cos())
        } else {
            target
        };
        let out = limiter.process(x);
        if out.abs() > threshold {
            let db = 20.0 * (out.abs() / threshold).log10();
            max_overshoot_db = max_overshoot_db.max(db);
        }
    }
    // A sub-millisecond attack against a 5 ms rise converges well
    // before the transient reaches its own peak, so overshoot should
    // stay small. 1.5 dB is a generous ceiling that still clearly
    // fails if a future change slows the attack constant down into
    // compressor territory.
    assert!(
        max_overshoot_db < 1.5,
        "smoothed attack overshoot on a realistic onset is larger than expected: {max_overshoot_db:.2} dB"
    );
}

/// Documents (rather than strictly bounds) the pathological worst
/// case: a literal single-sample jump from silence to several times
/// threshold. This is *not* representative of real program material
/// (see the realistic-onset test above for why), but the limiter must
/// still recover to unity gain and never produce non-finite output,
/// and — thanks to the W3 hard-ceiling backstop — must never exceed
/// `threshold * HARD_CEILING_MULTIPLE` regardless of how extreme the
/// input spike is.
#[test]
fn smoothed_attack_recovers_cleanly_after_a_pathological_single_sample_spike() {
    let threshold = 0.8_f32;
    let ceiling = threshold * crate::dsp::HARD_CEILING_MULTIPLE;
    let mut limiter = PeakLimiter::with_attack(threshold, DEFAULT_LIMITER_ATTACK_S, 0.050, SR);
    for i in 0..48_000 {
        let x = if i == 500 { 3.0 } else { 0.0 };
        let out = limiter.process(x);
        assert!(out.is_finite(), "non-finite output at sample {i}: {out}");
        assert!(
            out.abs() <= ceiling + 1e-6,
            "hard ceiling backstop failed at sample {i}: out={out} ceiling={ceiling}"
        );
    }
    // Must have fully released back to unity gain long after the
    // spike (release_s = 50 ms => 48000*0.05 = 2400 samples; give it
    // 10x margin).
    let settled = limiter.process(0.3);
    assert!(
        (settled - 0.3).abs() < 1e-3,
        "limiter failed to release back to unity gain: settled output={settled} for input=0.3"
    );
}

/// The hard-ceiling backstop must stay L/R-linked exactly like the
/// primary gain does: since the ceiling is an *absolute* cap (not a
/// ratio), applying it independently per channel would reintroduce
/// the very L/R-independence bug W3 exists to fix whenever only one
/// channel's raw amplitude is hot enough to reach it. Construct a
/// scenario that reaches the ceiling (a raw amplitude so large that
/// even the fully-reduced primary gain is not enough) and confirm both
/// channels still receive the identical final gain.
#[test]
fn linked_stereo_limiter_keeps_hard_ceiling_backstop_linked() {
    let threshold = 0.5_f32;
    let mut lim = StereoPeakLimiter::new(threshold, DEFAULT_LIMITER_ATTACK_S, 0.050, SR, true);
    for _ in 0..10 {
        lim.process(0.0, 0.0);
    }
    // L gets a huge single-sample spike (guaranteed to push the
    // smoothed gain's output past the hard ceiling); R gets a modest,
    // clearly-under-threshold level so its *own* independent gain
    // would otherwise stay at 1.0.
    let r_in = 0.05_f32;
    let (out_l, out_r) = lim.process(20.0, r_in);
    let ceiling = threshold * crate::dsp::HARD_CEILING_MULTIPLE;
    assert!(
        out_l.abs() <= ceiling + 1e-4,
        "L exceeded the hard ceiling: {out_l} (ceiling {ceiling})"
    );
    let gain_l = out_l / 20.0;
    let gain_r = out_r / r_in;
    assert!(
        (gain_l - gain_r).abs() < 1e-6,
        "hard ceiling backstop broke L/R linking: gain_l={gain_l} gain_r={gain_r}"
    );
}

/// The whole point of W3: smoothing the attack must not measurably
/// reduce crest factor (peak / RMS) relative to the legacy instant
/// jump, on a train of sharp impulses standing in for per-firing
/// transients. If smoothing collapsed crest factor the way the old
/// bus `tanh` did, this would fail loudly.
#[test]
fn smoothed_attack_does_not_degrade_crest_factor_vs_legacy() {
    let threshold = 0.5_f32;
    let make_pulse_train = || -> Vec<f32> {
        // 20 sharp pulses/s (close to a low-rpm firing rate), each a
        // single-sample Dirac at 2x threshold riding on a small noise
        // floor, decaying over ~2 ms to mimic a body-bank ringdown.
        let period = (SR / 20.0) as usize;
        let mut rng = XorShift32::new(0x5EED_0001);
        let mut buf = Vec::with_capacity(SR as usize);
        for i in 0..SR as usize {
            let phase = i % period;
            let decay = (-(phase as f32) / (SR * 0.002)).exp();
            let pulse = if phase == 0 { 1.0 } else { decay * 0.6 };
            buf.push(pulse * threshold * 2.0 * (1.0_f32 / 1.6) + rng.next_white() * 0.02);
        }
        buf
    };
    let crest_db = |buf: &[f32]| -> f64 {
        let peak = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max) as f64;
        let rms = (buf.iter().map(|&s| (s as f64).powi(2)).sum::<f64>() / buf.len() as f64).sqrt();
        20.0 * (peak / rms.max(1e-12)).log10()
    };

    let input = make_pulse_train();
    let mut legacy = PeakLimiter::new(threshold, 0.050, SR);
    let mut smoothed = PeakLimiter::with_attack(threshold, DEFAULT_LIMITER_ATTACK_S, 0.050, SR);
    let legacy_out: Vec<f32> = input.iter().map(|&x| legacy.process(x)).collect();
    let smoothed_out: Vec<f32> = input.iter().map(|&x| smoothed.process(x)).collect();

    let legacy_crest = crest_db(&legacy_out);
    let smoothed_crest = crest_db(&smoothed_out);
    // Allow a small tolerance for numerical/measurement noise, but the
    // smoothed path must not come in meaningfully below the legacy
    // path's crest factor.
    assert!(
        smoothed_crest >= legacy_crest - 0.5,
        "W3 smoothing degraded crest factor: legacy={legacy_crest:.2} dB smoothed={smoothed_crest:.2} dB"
    );
}

/// `StereoPeakLimiter` with `linked: false` must reproduce the pre-W3
/// `main.rs` bug exactly: a transient panned hard to one channel
/// attenuates only that channel, letting the image wobble.
#[test]
fn unlinked_stereo_limiter_lets_one_channel_duck_independently() {
    let threshold = 0.5_f32;
    let mut lim = StereoPeakLimiter::new(threshold, 0.0, 0.050, SR, false);
    // L gets a big transient, R stays at a small constant level.
    let (out_l, out_r) = lim.process(2.0, 0.2);
    assert!(
        (out_l.abs() - threshold).abs() < 1e-4,
        "L channel should be clamped to threshold: {out_l}"
    );
    assert!(
        (out_r - 0.2).abs() < 1e-6,
        "unlinked R channel should pass through completely untouched: {out_r}"
    );
}

/// `StereoPeakLimiter` with `linked: true` must apply the same
/// (more-attenuated) gain to both channels — the W3 fix for image
/// wobble. Feed a hard transient into L only and a steady tone into R
/// only; R must be attenuated by (approximately) the same gain L
/// receives, not passed through untouched.
#[test]
fn linked_stereo_limiter_applies_the_min_gain_to_both_channels() {
    let threshold = 0.5_f32;
    let mut lim = StereoPeakLimiter::new(threshold, DEFAULT_LIMITER_ATTACK_S, 0.050, SR, true);

    // Warm up on silence so both channels start at gain 1.0.
    for _ in 0..10 {
        lim.process(0.0, 0.0);
    }
    let r_in = 0.2_f32;
    let (out_l, out_r) = lim.process(2.0, r_in);
    let applied_gain_l = out_l / 2.0;
    let applied_gain_r = out_r / r_in;
    assert!(
        (applied_gain_l - applied_gain_r).abs() < 1e-6,
        "linked limiter applied different gains to L/R: gain_l={applied_gain_l} gain_r={applied_gain_r}"
    );
    // The linked gain must actually be attenuating (R's own signal
    // alone would never trigger reduction — this checks the link is
    // actually pulling gain down because of L's transient).
    assert!(
        applied_gain_r < 0.999,
        "linked limiter failed to duck the quiet channel alongside the loud one: gain={applied_gain_r}"
    );
}
