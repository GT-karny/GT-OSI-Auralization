//! Phase 4–6 base-synthesis sanity tests: preset shape, firing-rate
//! scaling, silent-below-threshold, bounded sweep, load → high-band,
//! combustion-envelope attack, jitter cycle-to-cycle variation, and
//! unusual cylinder counts.

use super::*;

#[test]
fn i4_preset_has_expected_shape() {
    let cfg = IceConfig::i4_na();
    assert_eq!(cfg.cylinders, 4);
    assert_eq!(cfg.harmonic_amplitudes.len(), 10);
    assert!(cfg.harmonic_amplitudes[0] > cfg.harmonic_amplitudes[9]);
    // Phase 7d: exhaust fundamental lowered to ~50 Hz (3–5 m
    // effective passenger-car exhaust run). Bound widened from
    // the old 80–200 Hz motorcycle-muffler window.
    assert!(cfg.exhaust_fundamental_hz > 30.0 && cfg.exhaust_fundamental_hz < 200.0);
    assert!(cfg.exhaust_feedback > 0.0 && cfg.exhaust_feedback < 0.95);
    // Phase 8a: body resonator bank must have at least one
    // mode; every mode must sit in the 25–5000 Hz structural
    // range (widened from the Phase 7d/e 25–300 Hz cabin-boom
    // window to accept the mid + high-band literature tier);
    // every Q / mix must be positive and sane. 5000 Hz upper
    // bound matches Fan 2024 IMF3 at 4500 Hz with a small
    // margin; 40× below Nyquist at 48 kHz keeps the prewarping
    // clamp inactive.
    assert!(!cfg.body_resonances.is_empty());
    for &(f, q, m) in &cfg.body_resonances {
        assert!(f > 25.0 && f < 5000.0, "body mode freq out of range: {f}");
        assert!(q > 0.5 && q < 20.0, "body mode Q out of range: {q}");
        assert!(m > 0.0 && m < 2.0, "body mode mix out of range: {m}");
    }
    assert!(cfg.body_pink_excite_mix >= 0.0 && cfg.body_pink_excite_mix < 0.5);
    assert!(cfg.body_bank_gain > 0.0 && cfg.body_bank_gain <= 1.0);
    assert!(cfg.exhaust_wet > 0.0 && cfg.exhaust_wet <= 1.0);
    assert!(cfg.intake_mix > 0.0 && cfg.mech_mix > 0.0);
    // Phase 8c: mechanical bandpass edges must be positive,
    // ordered, and below Nyquist with margin.
    assert!(cfg.mech_bp_low_hz > 100.0 && cfg.mech_bp_low_hz < cfg.mech_bp_high_hz);
    assert!(cfg.mech_bp_high_hz > cfg.mech_bp_low_hz && cfg.mech_bp_high_hz < 20_000.0);
    assert!(cfg.harmonic_level_floor > 0.0 && cfg.harmonic_level_floor < 1.0);
    assert!(cfg.freq_jitter_depth > 0.0 && cfg.freq_jitter_depth < 0.1);
    assert!(cfg.amp_jitter_depth > 0.0 && cfg.amp_jitter_depth < 0.3);
    assert!(cfg.combustion_noise_mix > 0.0);
    assert!(cfg.combustion_attack_s > 0.0 && cfg.combustion_attack_s < cfg.combustion_release_s);
    // Phase 7b pulse primitive: WOT should always be sharper,
    // longer-tailed, harder-onset, brighter than idle.
    assert!(cfg.pulse_alpha_wot > cfg.pulse_alpha_idle);
    assert!(cfg.pulse_beta_wot < cfg.pulse_beta_idle);
    assert!(cfg.pulse_nu_wot < cfg.pulse_nu_idle);
    assert!(cfg.pulse_lambda_wot < cfg.pulse_lambda_idle);
    assert!(cfg.pulse_alpha_idle > 0.0 && cfg.pulse_beta_idle > 0.0);
    assert!(cfg.pulse_nu_idle > 0.0 && cfg.pulse_nu_idle <= 1.5);
    assert!(cfg.pulse_nu_wot > 0.0 && cfg.pulse_nu_wot <= 1.5);
    assert!(cfg.pulse_lambda_idle > 0.0 && cfg.pulse_lambda_wot > 0.0);
    assert!(cfg.cyl_bias_depth > 0.0 && cfg.cyl_bias_depth < 0.2);
    assert!(cfg.half_order_amplitudes.len() >= 3);
    // Phase 7c DFCO + crackle sanity.
    assert!(cfg.dfco_rpm_threshold_norm > 0.0 && cfg.dfco_rpm_threshold_norm < 1.0);
    assert!(cfg.dfco_harmonic_scale > 0.0 && cfg.dfco_harmonic_scale < 1.0);
    assert!(cfg.crackle_center_hz > 1000.0 && cfg.crackle_center_hz < 5000.0);
    assert!(cfg.crackle_q > 0.5);
    assert!(cfg.crackle_tau_s > 0.0 && cfg.crackle_tau_s < 0.01);
    assert!(cfg.crackle_rate_hz > 1.0 && cfg.crackle_rate_hz < 60.0);
    assert!(cfg.crackle_level > 0.0);
    assert!(cfg.pulse_burst_mix > 0.0);
    assert!(cfg.pulse_burst_tau_s > 0.0 && cfg.pulse_burst_tau_s < 0.005);
    assert!(cfg.waveshaper_asymmetry >= 0.0 && cfg.waveshaper_asymmetry <= 0.5);
    // Phase 7f injector click sanity.
    assert!(cfg.injector_click_center_hz > 2000.0 && cfg.injector_click_center_hz < 6000.0);
    assert!(cfg.injector_click_q > 1.0 && cfg.injector_click_q < 15.0);
    assert!(cfg.injector_click_tau_s > 0.0 && cfg.injector_click_tau_s < 0.003);
    assert!(cfg.injector_click_mix > 0.0 && cfg.injector_click_mix < 0.5);
    // Phase 9 macro modulation sanity. Ranges are literature-
    // grounded so a preset that pushes them out is likely to
    // sound pathological rather than merely unusual.
    assert!(cfg.idle_hunt_hz > 0.1 && cfg.idle_hunt_hz < 5.0);
    assert!(cfg.idle_hunt_depth >= 0.0 && cfg.idle_hunt_depth < 0.1);
    assert!(cfg.slow_am_hz > 0.1 && cfg.slow_am_hz < 20.0);
    assert!(cfg.slow_am_depth >= 0.0 && cfg.slow_am_depth < 0.6);
    assert!(cfg.amp_jitter_ar1_coef >= 0.0 && cfg.amp_jitter_ar1_coef < 0.98);
    // Phase 9 limiter. Threshold must leave some headroom
    // between `output_gain · threshold` and unity so the final
    // signal never saturates the output float; release must be
    // nonzero so `exp(−1/n)` stays finite.
    assert!(cfg.limiter_threshold > 0.0 && cfg.limiter_threshold * cfg.output_gain < 1.0);
    assert!(cfg.limiter_release_s > 0.0 && cfg.limiter_release_s < 1.0);
}

#[test]
fn i4_fires_four_times_per_engine_cycle_at_3000_rpm() {
    // At 3000 rpm: rev/s = 50, engine cycles/s = 25,
    // one engine cycle = 1920 samples @ 48 kHz. With ±1.2% per-cycle
    // freq jitter the observed firing count may land at 3 or 5
    // across any given 1920-sample window, so we average over a
    // longer span and allow a tight tolerance.
    let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    for _ in 0..(SR as usize) {
        synth.tick(3000.0, WOT); // warm up
    }
    let before = synth.total_firings();
    for _ in 0..(SR as usize) {
        synth.tick(3000.0, WOT);
    }
    let delta = synth.total_firings() - before;
    // Expected: cylinders × rpm / 120 = 100 firings/s. Allow ±2 for
    // jitter-induced boundary slop.
    let diff = (delta as i64 - 100).abs();
    assert!(
        diff <= 2,
        "I4 at 3000 rpm expected ~100 firings/s, got {delta}"
    );
}

#[test]
fn firings_scale_linearly_with_rpm_over_one_second() {
    // cylinders × rpm / 120 firings/s. I4 at 6000 rpm → 200 firings/s.
    let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    let before = synth.total_firings();
    for _ in 0..SR as usize {
        synth.tick(6000.0, WOT);
    }
    let fired = synth.total_firings() - before;
    let diff = (fired as i64 - 200).abs();
    assert!(
        diff <= 2,
        "at 6000 rpm expected ~200 firings/s, got {fired}"
    );
}

#[test]
fn engine_off_below_threshold_is_silent_from_fresh_state() {
    let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    for _ in 0..SR as usize {
        let s = synth.tick(10.0, WOT);
        assert_eq!(s, 0.0);
    }
    assert_eq!(synth.total_firings(), 0);
}

#[test]
fn output_is_finite_and_bounded_across_idle_to_redline_sweep() {
    let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    let samples = SR as usize;
    let mut max_abs = 0.0_f32;
    let mut rms = 0.0_f64;
    for i in 0..samples {
        let t = i as f32 / SR;
        let tri = 1.0 - (t * 2.0 - 1.0).abs();
        let rpm = 800.0 + (7000.0 - 800.0) * tri;
        // Sweep load with RPM to exercise the full range.
        let s = synth.tick(rpm, tri);
        assert!(s.is_finite(), "non-finite sample at frame {i}");
        max_abs = max_abs.max(s.abs());
        rms += (s as f64) * (s as f64);
    }
    rms = (rms / samples as f64).sqrt();
    // Phase 9: the post-mix `tanh` that previously pinned output
    // to `output_gain` is gone. The hard ceiling is now
    // `output_gain · limiter_threshold`, provided by the peak
    // limiter in `tick()` (instant-attack, so the bound holds
    // sample-by-sample).
    let cfg = IceConfig::i4_na();
    let gain_ceiling = cfg.output_gain * cfg.limiter_threshold;
    assert!(
        max_abs <= gain_ceiling + 1e-3,
        "peak output {max_abs} exceeds limiter ceiling {gain_ceiling}"
    );
    // Sanity floor: sweep should be clearly audible.
    assert!(rms > 0.04, "RMS {rms:.4} is below the audibility floor");
}

#[test]
fn load_increases_high_band_energy_at_fixed_rpm() {
    // At a fixed RPM the high-band (combustion roar + upper
    // harmonics) must rise substantially from coast → WOT. If it
    // does not, load has no audible effect and we are back to the
    // old RPM-only synth.
    let rpm = 3500.0;
    let warmup = (SR * 0.25) as usize;
    let samples = (SR * 0.5) as usize;

    let mut coast = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    let mut wot = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    for _ in 0..warmup {
        coast.tick(rpm, COAST);
        wot.tick(rpm, WOT);
    }
    let coast_buf: Vec<f32> = (0..samples).map(|_| coast.tick(rpm, COAST)).collect();
    let wot_buf: Vec<f32> = (0..samples).map(|_| wot.tick(rpm, WOT)).collect();

    // 1.2 kHz high-ish band — above most of the harmonic stack
    // energy and centred on the combustion-noise voice.
    let hp_coast = band_energy(&coast_buf, Biquad::highpass(1200.0, 0.707, SR));
    let hp_wot = band_energy(&wot_buf, Biquad::highpass(1200.0, 0.707, SR));
    assert!(
        hp_wot > hp_coast * 2.0,
        "high-band energy barely changes with load: coast={hp_coast:.5} wot={hp_wot:.5}"
    );

    // Total output level should also rise, but by less than the
    // high-band does — i.e. the change really is spectral.
    let rms_coast =
        (coast_buf.iter().map(|&s| (s * s) as f64).sum::<f64>() / samples as f64).sqrt();
    let rms_wot = (wot_buf.iter().map(|&s| (s * s) as f64).sum::<f64>() / samples as f64).sqrt();
    assert!(
        rms_wot > rms_coast,
        "overall level should still grow with load: coast_rms={rms_coast:.4} wot_rms={rms_wot:.4}"
    );
}

#[test]
fn combustion_envelope_responds_faster_than_fifty_ms() {
    // A throttle step from 0 to 1 must raise the combustion-noise
    // envelope past 60% within 50 ms. This locks in the "fast
    // attack" character that makes tip-in feel responsive.
    let mut env = AttackReleaseEnv::new(0.035, 0.28, SR);
    let step_samples = (SR * 0.050) as usize;
    for _ in 0..step_samples {
        env.process(1.0);
    }
    assert!(
        env.state > 0.6,
        "attack envelope is too slow: after 50 ms state = {}",
        env.state
    );
}

#[test]
fn jitter_produces_cycle_to_cycle_variation() {
    // Compare the harmonic-stack-only output of two otherwise
    // identical synths — one with cycle jitter, one without.
    // Disable every stochastic voice (intake/mech/combustion) so
    // that the "no jitter" reference is strictly periodic and any
    // window-to-window diff is purely attributable to the firing
    // jitter itself.
    let cycle_samples = 1920;
    let rpm = 3000.0;

    let silent_noises = |cfg: &mut IceConfig| {
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        // The pulse-burst voice has its own RNG, so it breaks
        // periodicity even without cycle jitter. Half-order
        // content adds a second phase accumulator whose period
        // is *twice* the firing period, so a single firing
        // window is not periodic either. Disable both to make
        // the no-jitter reference strictly repeating.
        cfg.pulse_burst_mix = 0.0;
        cfg.half_order_amplitudes = vec![];
        // Phase 7e: the body resonator bank is driven by its
        // own pink-noise "ground" bed, which is a stochastic
        // source that breaks strict periodicity even with no
        // firing jitter. Kill the pink excitation so the
        // no-jitter reference is purely deterministic.
        cfg.body_pink_excite_mix = 0.0;
        // Phase 7f: the injector click voice is band-passed
        // white noise with its own RNG, so it is also a
        // stochastic source that must be silenced to keep
        // the no-jitter reference strictly periodic.
        cfg.injector_click_mix = 0.0;
        // Phase 9 macro modulation breaks strict periodicity on
        // its own: the 0.7 Hz idle-hunt LFO drifts f_fire across
        // the test window, and the 2.5 Hz slow-AM LFO drifts
        // the continuous-bus amplitude. Zero both so the
        // no-jitter reference is strictly periodic again. AR(1)
        // per-cylinder jitter is also zeroed — with ρ > 0 the
        // first few firings carry residual state even at
        // `amp_jitter_depth = 0`, because the state itself is
        // still updated.
        cfg.idle_hunt_depth = 0.0;
        cfg.slow_am_depth = 0.0;
        cfg.amp_jitter_ar1_coef = 0.0;
    };

    let mut with_cfg = IceConfig::i4_na();
    silent_noises(&mut with_cfg);
    let mut without_cfg = IceConfig::i4_na();
    silent_noises(&mut without_cfg);
    without_cfg.freq_jitter_depth = 0.0;
    without_cfg.amp_jitter_depth = 0.0;

    let mut with_jitter = IceAdditiveSynth::new(with_cfg, SR);
    let mut without = IceAdditiveSynth::new(without_cfg, SR);

    // Warm up past comb buffer fill.
    for _ in 0..(SR as usize) {
        with_jitter.tick(rpm, WOT);
        without.tick(rpm, WOT);
    }

    let collect_two = |s: &mut IceAdditiveSynth| -> (Vec<f32>, Vec<f32>) {
        let a: Vec<f32> = (0..cycle_samples).map(|_| s.tick(rpm, WOT)).collect();
        let b: Vec<f32> = (0..cycle_samples).map(|_| s.tick(rpm, WOT)).collect();
        (a, b)
    };
    let (wa, wb) = collect_two(&mut with_jitter);
    let (na, nb) = collect_two(&mut without);

    let diff_rms_local = |a: &[f32], b: &[f32]| -> f64 {
        let sum: f64 = a
            .iter()
            .zip(b.iter())
            .map(|(&x, &y)| ((x - y) as f64).powi(2))
            .sum();
        (sum / a.len() as f64).sqrt()
    };

    let w_diff = diff_rms_local(&wa, &wb);
    let n_diff = diff_rms_local(&na, &nb);

    // Without jitter the two adjacent cycles should be effectively
    // identical (a few parts in 10^-4 at most from comb transient).
    assert!(
        n_diff < 1e-3,
        "no-jitter reference is unexpectedly non-periodic: {n_diff:.5}"
    );
    assert!(
        w_diff > 0.005,
        "jitter barely changes cycle-to-cycle variation: with={w_diff:.5}"
    );
}

#[test]
fn new_handles_unusual_cylinder_counts_safely() {
    // The per-cylinder arrays are sized by MAX_CYLINDERS; make
    // sure the synth clamps unusual `cylinders` values into
    // `[1, MAX_CYLINDERS]` at construction and still produces
    // audible, finite output for a V12 and for a monocyl.
    for n_cyl in [1_u8, 3, 6, 8, 12] {
        let mut cfg = IceConfig::i4_na();
        cfg.cylinders = n_cyl;
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        assert_eq!(synth.n_cyl, (n_cyl as usize).clamp(1, MAX_CYLINDERS));
        let mut max_abs = 0.0_f32;
        for _ in 0..(SR as usize / 4) {
            let s = synth.tick(3000.0, WOT);
            assert!(s.is_finite(), "non-finite sample for n_cyl={n_cyl}");
            max_abs = max_abs.max(s.abs());
        }
        assert!(
            max_abs > 0.05,
            "synth produced silence for n_cyl={n_cyl}: max_abs={max_abs:.4}"
        );
    }
}
