//! T3 §6.1/§6.2 — rotation-rate-dependent pulse-envelope floor and
//! β (tail-decay) softening, `docs/investigations/engine-order-am-roughness-t3.md`.
//!
//! The gate `w` is a trapezoid over `f_fire` (Hz): flat `0` below
//! `pulse_floor_lo_start_hz`, ramping to `1` by `pulse_floor_lo_full_hz`,
//! flat `1` up to `pulse_floor_hi_full_hz`, ramping back to `0` by
//! `pulse_floor_hi_end_hz`. For the default I4 preset (`cylinders = 4`)
//! those default to 42/50/110/150 Hz, i.e. roughly 1260/1500/3300/4500
//! rpm. The two hard boundary rpm this suite must keep pinned at
//! `w = 0` are 900 rpm (`f_fire = 30 Hz`) and 1200 rpm (`f_fire = 40 Hz`)
//! — both below `lo_start_hz`  — because
//! `phase9_output_clears_impulsive_crest_factor_floor` (tests/phase9.rs)
//! and `pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`
//! (tests/noise_voices.rs, 1200 rpm) both assume the legacy bit-exact
//! envelope at those rpm. (CF-1 widened the phase9 test from 900 rpm
//! alone to an idle-to-redline × 2-load grid, and `crest_factor.rs`
//! records the whole curve — but both still measure the *shipped*
//! preset, in which `use_roughness_pulse_floor` is `false`, so the gate
//! is inert regardless of rpm there.)

use super::*;

/// Isolation helper shared by the bit-identical tests: single
/// integer harmonic (k=1), every other voice silenced, so the only
/// thing that can differ between two synths is the pulse envelope
/// itself. Mirrors the setup in
/// `noise_voices::pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`.
fn isolate_single_harmonic(cfg: &mut IceConfig) {
    for a in cfg.harmonic_amplitudes.iter_mut() {
        *a = 0.0;
    }
    cfg.harmonic_amplitudes[0] = 1.0;
    cfg.half_order_amplitudes = vec![];
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.exhaust_wet = 0.0;
    cfg.amp_jitter_depth = 0.0;
    cfg.freq_jitter_depth = 0.0;
    cfg.cyl_bias_depth = 0.0;
    cfg.waveshaper_asymmetry = 0.0;
    cfg.output_gain = 0.2;
}

/// Run `synth` for `n` samples at fixed `(rpm, load)` and return the
/// resulting buffer.
fn run(synth: &mut IceAdditiveSynth, rpm: f32, load: f32, n: usize) -> Vec<f32> {
    (0..n).map(|_| synth.tick(rpm, load)).collect()
}

#[test]
fn gate_is_zero_and_bit_identical_at_900_and_1200_rpm() {
    // I4 @ 900 rpm -> f_fire = 30 Hz, I4 @ 1200 rpm -> f_fire = 40 Hz.
    // Both are below the default `pulse_floor_lo_start_hz = 42.0`, so
    // the trapezoidal gate must be exactly `w = 0.0` and the T3 code
    // path must collapse to the pre-T3 expression bit-for-bit. This
    // is the load-bearing regression check for
    // `phase9_output_clears_impulsive_crest_factor_floor` and
    // `pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`
    // continuing to pass unmodified.
    for &(rpm, load, warmup_s) in &[(900.0_f32, 0.0_f32, 1.5_f32), (1200.0_f32, WOT, 0.05_f32)] {
        let mut on_cfg = IceConfig::i4_na();
        on_cfg.use_roughness_pulse_floor = true;
        let mut off_cfg = IceConfig::i4_na();
        off_cfg.use_roughness_pulse_floor = false;

        let mut on = IceAdditiveSynth::new(on_cfg, SR);
        let mut off = IceAdditiveSynth::new(off_cfg, SR);

        let warmup = (SR * warmup_s) as usize;
        for _ in 0..warmup {
            on.tick(rpm, load);
            off.tick(rpm, load);
        }

        let n = SR as usize / 4;
        let on_buf = run(&mut on, rpm, load, n);
        let off_buf = run(&mut off, rpm, load, n);
        assert_eq!(
            on_buf,
            off_buf,
            "gate must be exactly 0 at rpm={rpm} (f_fire={:.1} Hz): \
             use_roughness_pulse_floor true/false diverged",
            4.0 * rpm / 120.0
        );
    }
}

#[test]
fn gate_is_zero_and_bit_identical_above_150hz_f_fire() {
    // I4 @ 4500 rpm -> f_fire = 150 Hz = `pulse_floor_hi_end_hz`
    // exactly, which the gate definition places in the `f_fire >=
    // hi_end` branch -> `w = 0`. Confirms the falling ramp fully
    // clears before WOT and that nothing downstream of 4500 rpm is
    // touched by the T3 gate either.
    let rpm = 4500.0_f32;
    let mut on_cfg = IceConfig::i4_na();
    on_cfg.use_roughness_pulse_floor = true;
    let mut off_cfg = IceConfig::i4_na();
    off_cfg.use_roughness_pulse_floor = false;

    let mut on = IceAdditiveSynth::new(on_cfg, SR);
    let mut off = IceAdditiveSynth::new(off_cfg, SR);

    let warmup = (SR * 0.05) as usize;
    for _ in 0..warmup {
        on.tick(rpm, WOT);
        off.tick(rpm, WOT);
    }
    let n = SR as usize / 4;
    let on_buf = run(&mut on, rpm, WOT, n);
    let off_buf = run(&mut off, rpm, WOT, n);
    assert_eq!(
        on_buf, off_buf,
        "gate must be exactly 0 at f_fire = 150 Hz (4500 rpm)"
    );
}

#[test]
fn toggle_off_reproduces_legacy_bit_identically_even_at_full_gate_rpm() {
    // At 1500 rpm (f_fire = 50 Hz) the gate is fully open (`w = 1.0`)
    // when the toggle is on — this is precisely where §6 wants the
    // floor/β-scale to bite. Verify that flipping the master toggle
    // off makes the T3 code path a no-op regardless of `w`, by
    // comparing against a synth whose floor/β-scale parameters are
    // neutralised (`pulse_floor_max = 0`, `pulse_beta_rough_scale =
    // 1.0`) instead of gated off — both must collapse to the exact
    // same legacy expression, so the two must match bit-for-bit.
    let rpm = 1500.0_f32;
    let mut off_cfg = IceConfig::i4_na();
    off_cfg.use_roughness_pulse_floor = false;

    let mut neutralised_cfg = IceConfig::i4_na();
    neutralised_cfg.use_roughness_pulse_floor = true;
    neutralised_cfg.pulse_floor_max = 0.0;
    neutralised_cfg.pulse_beta_rough_scale = 1.0;

    let mut off = IceAdditiveSynth::new(off_cfg, SR);
    let mut neutralised = IceAdditiveSynth::new(neutralised_cfg, SR);

    let warmup = (SR * 0.05) as usize;
    for _ in 0..warmup {
        off.tick(rpm, WOT);
        neutralised.tick(rpm, WOT);
    }
    let n = SR as usize / 4;
    let off_buf = run(&mut off, rpm, WOT, n);
    let neutralised_buf = run(&mut neutralised, rpm, WOT, n);
    assert_eq!(
        off_buf, neutralised_buf,
        "toggle-off must be bit-identical to a fully-neutralised gate at 1500 rpm"
    );
}

#[test]
fn gate_lifts_envelope_trough_and_lowers_peak_to_rms_at_1500_rpm() {
    // I4 @ 1500 rpm -> f_fire = 50 Hz -> gate fully open (`w = 1.0`).
    // Isolate a single harmonic (as in the Phase 7b envelope-shape
    // test) so the measured signal is the pulse envelope times one
    // sine, then compare the on/off legacy toggle.
    let rpm = 1500.0_f32;
    let f_fire = 4.0 * rpm / 120.0;
    let period = (SR / f_fire).round() as usize; // 960 samples

    let mut on_cfg = IceConfig::i4_na();
    isolate_single_harmonic(&mut on_cfg);
    on_cfg.use_roughness_pulse_floor = true;
    let mut off_cfg = IceConfig::i4_na();
    isolate_single_harmonic(&mut off_cfg);
    off_cfg.use_roughness_pulse_floor = false;

    let mut on = IceAdditiveSynth::new(on_cfg, SR);
    let mut off = IceAdditiveSynth::new(off_cfg, SR);

    // A few cycles of warm-up is enough for the control-rate cached
    // peak (`PULSE_FLOOR_CTRL_DIV = 96` samples, i.e. 10 refreshes
    // per 960-sample cycle) to settle.
    let warmup = period * 4;
    for _ in 0..warmup {
        on.tick(rpm, WOT);
        off.tick(rpm, WOT);
    }

    // Measure over several consecutive cycles so the trough
    // measurement does not depend on exactly where the collection
    // window starts relative to a firing boundary.
    let n = period * 4;
    let on_buf = run(&mut on, rpm, WOT, n);
    let off_buf = run(&mut off, rpm, WOT, n);

    // Peak-to-RMS ("crest factor" in linear form): floor raises the
    // trough energy without raising the peak much, so this must
    // drop measurably when the floor is active.
    let peak_of = |b: &[f32]| b.iter().fold(0.0_f32, |m, &s| m.max(s.abs()));
    let rms_of =
        |b: &[f32]| (b.iter().map(|&s| (s as f64).powi(2)).sum::<f64>() / b.len() as f64).sqrt();
    let p2r_on = peak_of(&on_buf) as f64 / rms_of(&on_buf).max(1e-9);
    let p2r_off = peak_of(&off_buf) as f64 / rms_of(&off_buf).max(1e-9);
    assert!(
        p2r_on < p2r_off * 0.95,
        "T3 floor should measurably lower peak/rms at 1500 rpm: on={p2r_on:.3} off={p2r_off:.3}"
    );

    // Envelope trough: rectify and run through a fast-attack /
    // moderate-release follower (bridges the fundamental's own sine
    // zero-crossings at phase 0 and phase pi without smearing away
    // the once-per-cycle pulse shape) to recover an amplitude
    // envelope from the mixed signal, then take the minimum over one
    // full steady-state cycle. The floor should lift this trough
    // substantially — that is the entire point of §6.1.
    let mut env_on = AttackReleaseEnv::new(0.00005, 0.001, SR);
    let mut env_off = AttackReleaseEnv::new(0.00005, 0.001, SR);
    let on_env: Vec<f32> = on_buf.iter().map(|&s| env_on.process(s.abs())).collect();
    let off_env: Vec<f32> = off_buf.iter().map(|&s| env_off.process(s.abs())).collect();
    // Skip the first cycle of the envelope-follower buffer so its
    // own start-up transient (state starts at 0.0) doesn't bias the
    // trough measurement; use the last two cycles instead.
    let tail_on = &on_env[on_env.len() - period * 2..];
    let tail_off = &off_env[off_env.len() - period * 2..];
    let trough_on = tail_on.iter().cloned().fold(f32::INFINITY, f32::min);
    let trough_off = tail_off.iter().cloned().fold(f32::INFINITY, f32::min);
    assert!(
        trough_on > trough_off * 2.0,
        "T3 floor should substantially lift the envelope trough at 1500 rpm: \
         on={trough_on:.6} off={trough_off:.6}"
    );
}

#[test]
fn output_stays_finite_across_rpm_sweep_with_floor_enabled() {
    // Same shape as `base::output_is_finite_and_bounded_across_idle_to_redline_sweep`
    // but with the T3 gate explicitly forced on. NOTE: this is no
    // longer the preset default — MOSQITO measurement found §6.1/§6.2
    // counterproductive (roughness *rose*, e.g. 2.9811 -> 3.1905 asper
    // at cruise100, and the decisive floor=1.0 test gave the worst
    // roughness of any configuration measured, 4.5067 asper) and
    // `IceConfig::i4_na()` now ships with `use_roughness_pulse_floor:
    // false`. See `docs/investigations/engine-order-am-roughness-t3.md`
    // §8. This test still forces the mechanism on explicitly so the
    // gated code path itself (still reachable via `--pulse-floor`)
    // stays covered and finite/bounded across a full rpm sweep.
    let mut cfg = IceConfig::i4_na();
    cfg.use_roughness_pulse_floor = true;
    let mut synth = IceAdditiveSynth::new(cfg.clone(), SR);
    let samples = SR as usize;
    let mut max_abs = 0.0_f32;
    let mut rms = 0.0_f64;
    for i in 0..samples {
        let t = i as f32 / SR;
        let tri = 1.0 - (t * 2.0 - 1.0).abs();
        let rpm = 800.0 + (7000.0 - 800.0) * tri;
        let s = synth.tick(rpm, tri);
        assert!(s.is_finite(), "non-finite sample at frame {i}, rpm={rpm}");
        max_abs = max_abs.max(s.abs());
        rms += (s as f64) * (s as f64);
    }
    rms = (rms / samples as f64).sqrt();
    let gain_ceiling = cfg.output_gain * cfg.limiter_threshold;
    assert!(
        max_abs <= gain_ceiling + 1e-3,
        "peak output {max_abs} exceeds limiter ceiling {gain_ceiling}"
    );
    assert!(rms > 0.04, "RMS {rms:.4} is below the audibility floor");
}

#[test]
fn shipped_preset_default_is_off_bit_identical_to_explicit_legacy_at_1500_rpm() {
    // T3 §8: MOSQITO measurement found §6.1/§6.2 counterproductive
    // (roughness rose instead of fell, e.g. 2.9811 -> 3.1905 asper at
    // cruise100, and the decisive floor=1.0 test gave 4.5067 asper,
    // the worst of any configuration measured), so `IceConfig::
    // i4_na()` now ships with `use_roughness_pulse_floor: false`. This
    // is the regression check for that default: the unmodified preset
    // must match an explicitly-legacy config bit-for-bit at 1500 rpm
    // (f_fire = 50 Hz), which is the rpm where the gate is fully open
    // (`w = 1.0`) when the toggle is on — i.e. exactly the condition
    // that would diverge most if the default ever silently flipped
    // back to `true`.
    let rpm = 1500.0_f32;
    let shipped_cfg = IceConfig::i4_na();
    assert!(
        !shipped_cfg.use_roughness_pulse_floor,
        "IceConfig::i4_na() must default use_roughness_pulse_floor to false \
         (T3 §6.1/§6.2 measured counterproductive, see engine-order-am-roughness-t3.md §8)"
    );

    let mut legacy_cfg = IceConfig::i4_na();
    legacy_cfg.use_roughness_pulse_floor = false;

    let mut shipped = IceAdditiveSynth::new(shipped_cfg, SR);
    let mut legacy = IceAdditiveSynth::new(legacy_cfg, SR);

    let warmup = (SR * 0.05) as usize;
    for _ in 0..warmup {
        shipped.tick(rpm, WOT);
        legacy.tick(rpm, WOT);
    }
    let n = SR as usize / 4;
    let shipped_buf = run(&mut shipped, rpm, WOT, n);
    let legacy_buf = run(&mut legacy, rpm, WOT, n);
    assert_eq!(
        shipped_buf, legacy_buf,
        "shipped IceConfig::i4_na() preset must be bit-identical to an explicitly-legacy \
         config at 1500 rpm — the T3 roughness-floor treatment must default to off"
    );
}
