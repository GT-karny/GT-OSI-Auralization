//! Phase 7c DFCO / overrun crackle tests.

use super::*;

#[test]
fn dfco_suppresses_harmonic_stack_after_throttle_lift_at_high_rpm() {
    // Phase 7c: driving at high rpm with WOT for a while and
    // then lifting to zero load should trip the DFCO detector,
    // which crossfades the harmonic-stack level toward
    // `dfco_harmonic_scale` with a ~40 ms smoother. Isolate
    // everything that is not combustion-driven so the RMS
    // drop is entirely attributable to the DFCO crossfade:
    // kill intake, mech, combustion and crackle voices.
    // Measure RMS on the harmonic-stack + burst signal before
    // and after the lift.
    let mut cfg = IceConfig::i4_na();
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.crackle_level = 0.0;
    let mut synth = IceAdditiveSynth::new(cfg, SR);

    // 5000 rpm / WOT for 1 s — driver is accelerating hard, so
    // the load-smoother converges to 1.0 and DFCO is gated off.
    let rpm = 5000.0;
    let warmup = SR as usize;
    for _ in 0..warmup {
        synth.tick(rpm, WOT);
    }

    // Sample the on-throttle RMS (last 0.25 s of warmup in a
    // fresh buffer so the comb filter is fully settled).
    let on_samples: Vec<f32> = (0..(SR as usize / 4))
        .map(|_| synth.tick(rpm, WOT))
        .collect();
    let on_rms = signal_rms(&on_samples);

    // Now lift the throttle to zero. Give the DFCO gain
    // smoother a full 0.3 s to settle (~7 τ) before measuring.
    for _ in 0..(SR as usize * 3 / 10) {
        synth.tick(rpm, 0.0);
    }
    assert!(
        synth.in_dfco,
        "DFCO should have engaged after sustained throttle lift"
    );
    let dfco_samples: Vec<f32> = (0..(SR as usize / 4))
        .map(|_| synth.tick(rpm, 0.0))
        .collect();
    let dfco_rms = signal_rms(&dfco_samples);

    // With `dfco_harmonic_scale = 0.50` the harmonic stack is
    // at roughly half of WOT during sustained DFCO. WOT adds a
    // much sharper pulse envelope (α=7, β=1.2) and a tanh
    // saturation lift on top, so the measured on/dfco RMS
    // ratio ends up around 2.5–3×. Require ≥1.5× as a loose
    // floor that verifies DFCO is still audibly quieter
    // without pinning us to an over-aggressive cut.
    assert!(
        dfco_rms * 1.5 < on_rms,
        "DFCO should drop harmonic RMS ≥1.5×: on={on_rms:.4} dfco={dfco_rms:.4}"
    );
}

#[test]
fn dfco_does_not_trigger_below_rpm_threshold() {
    // Phase 7c: lifting the throttle at idle must NOT trigger
    // DFCO, even if the load smoother was recently high. With
    // `dfco_rpm_threshold_norm = 0.45` and `redline = 7000`,
    // anything below ~3150 rpm is outside the DFCO window.
    // Run the synth at 1500 rpm (well below threshold) with
    // the same WOT-then-lift pattern and assert `in_dfco`
    // never becomes true.
    let mut cfg = IceConfig::i4_na();
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.crackle_level = 0.0;
    let mut synth = IceAdditiveSynth::new(cfg, SR);

    for _ in 0..SR as usize {
        synth.tick(1500.0, WOT);
    }
    for _ in 0..SR as usize {
        synth.tick(1500.0, 0.0);
        assert!(
            !synth.in_dfco,
            "DFCO should not trigger below the rpm threshold"
        );
    }
}

#[test]
fn crackle_adds_upper_band_energy_during_dfco() {
    // Phase 7c: the crackle voice fires short band-passed noise
    // pops only during DFCO. The pulse primitive at WOT is
    // already broadband (its sharp `E(φ)` envelope carries
    // content well above 2 kHz), so comparing "on-throttle vs
    // overrun" does not isolate the crackle — DFCO attenuates
    // the pulse and the pulse's 2.5 kHz residue dominates
    // whatever the crackle adds. Instead, compare *DFCO with
    // crackle* vs *DFCO with crackle disabled*: identical
    // state, identical attenuation of the pulse, only the
    // crackle voice differs. The 2.5 kHz band-energy difference
    // is then the pure crackle contribution.
    let mut base = IceConfig::i4_na();
    base.intake_mix = 0.0;
    base.mech_mix = 0.0;
    base.combustion_noise_mix = 0.0;
    base.pulse_burst_mix = 0.0;
    base.exhaust_wet = 0.0;
    base.crackle_rate_hz = 20.0;

    // crackle_level bumped to 1.0 (vs the preset's 0.35) so the
    // pop contribution is clearly above the Phase 7c DFCO
    // harmonic-stack residue at 2.5 kHz. With
    // `dfco_harmonic_scale = 0.50` the pulse primitive's
    // high-frequency tail is louder than it was at 0.20, so a
    // quiet crackle would be dwarfed by the pulse.
    let mut with_crackle = base.clone();
    with_crackle.crackle_level = 1.0;
    let mut without_crackle = base.clone();
    without_crackle.crackle_level = 0.0;

    let rpm = 5000.0;

    let measure_dfco_band = |cfg: IceConfig| -> f64 {
        let mut s = IceAdditiveSynth::new(cfg, SR);
        // Warm up on WOT so the load-smoother saturates.
        for _ in 0..(SR as usize / 2) {
            s.tick(rpm, WOT);
        }
        // Lift and let DFCO engage + crackle settle.
        for _ in 0..(SR as usize * 3 / 10) {
            s.tick(rpm, 0.0);
        }
        assert!(s.in_dfco, "DFCO should have engaged");
        let buf: Vec<f32> = (0..SR as usize).map(|_| s.tick(rpm, 0.0)).collect();
        band_energy(&buf, Biquad::bandpass_0db(2500.0, 3.0, SR))
    };

    let energy_with = measure_dfco_band(with_crackle);
    let energy_without = measure_dfco_band(without_crackle);

    // Threshold relaxed across phases as the DFCO "without
    // crackle" residue in the 2.5 kHz band keeps growing:
    //   - 7c: `dfco_harmonic_scale` bumped 0.20 → 0.50, so more
    //     pulse-primitive high-frequency residue survives
    //     during overrun;
    //   - 7e: `waveshaper_asymmetry` bumped 0.15 → 0.25, which
    //     injects more even-harmonic energy at 2·k·f_fire that
    //     at 5000 rpm on an I4 (f_fire = 166.7 Hz) lands
    //     exactly on the 15th harmonic near 2.5 kHz;
    //   - 9:  the post-mix `tanh` is gone, so DFCO harmonic-
    //     stack residue is no longer compressed at peaks. The
    //     "without crackle" baseline rose proportionally more
    //     than the crackle pops themselves (which are fully
    //     linear in both designs), shrinking the relative lift.
    // 1.15× still comfortably confirms the crackle voice is
    // audibly lifting the band above the noise floor, which is
    // all the test actually needs to check.
    assert!(
        energy_with > energy_without * 1.15,
        "crackle should lift 2.5 kHz band during DFCO: with={energy_with:.4} without={energy_without:.4}"
    );
}
