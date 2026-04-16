//! Phase 5 / 6a / 6c / 7a / 7b — pulse primitive, half-order bank,
//! pulse-burst firing rate, cylinder-bias periodicity, pressure-
//! release envelope shape, load → pulse energy.

use super::*;

/// Escape hatch for tests that want to null the Phase 7b
/// pressure-release envelope: large α and tiny β (so
/// `E(φ) ≈ 1` across the entire cycle) and ν = 1 (no phase
/// bend). Leaves `λ` alone so the test can still control
/// spectral tilt if it wants to.
fn flatten_pulse_envelope(cfg: &mut IceConfig) {
    cfg.pulse_alpha_idle = 200.0;
    cfg.pulse_alpha_wot = 200.0;
    cfg.pulse_beta_idle = 0.001;
    cfg.pulse_beta_wot = 0.001;
    cfg.pulse_nu_idle = 1.0;
    cfg.pulse_nu_wot = 1.0;
}

#[test]
fn default_preset_has_audible_pulse_impulsiveness_at_idle() {
    // At idle the Phase 7b pressure-release pulse should make
    // the harmonic stack distinctly impulsive: peak output
    // meaningfully above the RMS. Compare against a flattened-
    // pulse reference built from the same preset — with the
    // envelope neutralised the signal should be smoother and
    // have a smaller peak-to-average ratio.
    let mut on_cfg = IceConfig::i4_na();
    on_cfg.intake_mix = 0.0;
    on_cfg.mech_mix = 0.0;
    on_cfg.combustion_noise_mix = 0.0;
    let mut off_cfg = on_cfg.clone();
    flatten_pulse_envelope(&mut off_cfg);

    let mut with_env = IceAdditiveSynth::new(on_cfg, SR);
    let mut without = IceAdditiveSynth::new(off_cfg, SR);

    let rpm = 900.0;
    let warmup = (SR * 0.2) as usize;
    for _ in 0..warmup {
        with_env.tick(rpm, WOT);
        without.tick(rpm, WOT);
    }
    let samples = SR as usize;
    let (mut peak_on, mut peak_off) = (0.0_f32, 0.0_f32);
    let (mut rms_on_sq, mut rms_off_sq) = (0.0_f64, 0.0_f64);
    for _ in 0..samples {
        let a = with_env.tick(rpm, WOT);
        let b = without.tick(rpm, WOT);
        peak_on = peak_on.max(a.abs());
        peak_off = peak_off.max(b.abs());
        rms_on_sq += (a as f64) * (a as f64);
        rms_off_sq += (b as f64) * (b as f64);
    }
    let rms_on = (rms_on_sq / samples as f64).sqrt();
    let rms_off = (rms_off_sq / samples as f64).sqrt();
    let p2a_on = peak_on as f64 / rms_on.max(1e-9);
    let p2a_off = peak_off as f64 / rms_off.max(1e-9);
    assert!(
        p2a_on > p2a_off * 1.05,
        "default preset envelope has too little peak-to-average lift: \
         on={p2a_on:.3} off={p2a_off:.3}"
    );
}

#[test]
fn pulse_envelope_creates_impulsive_body_at_idle() {
    // Isolate the harmonic stack by zeroing every noise voice and
    // disabling the exhaust wet/formant path. Also scale the
    // harmonic amplitudes right down so the internal body signal
    // stays inside the near-linear region of the final `tanh`;
    // otherwise soft-clipping flattens the impulsive peaks we are
    // trying to measure.
    let prep = |cfg: &mut IceConfig| {
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.amp_jitter_depth = 0.0;
        cfg.freq_jitter_depth = 0.0;
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a *= 0.1;
        }
    };

    let mut on_cfg = IceConfig::i4_na();
    prep(&mut on_cfg);
    let mut off_cfg = IceConfig::i4_na();
    prep(&mut off_cfg);
    flatten_pulse_envelope(&mut off_cfg);

    let mut with_env = IceAdditiveSynth::new(on_cfg, SR);
    let mut without = IceAdditiveSynth::new(off_cfg, SR);

    // Warm-up then measure 1 s of idle — the interesting range
    // for per-firing chuff.
    let rpm = 900.0;
    let warmup = (SR * 0.1) as usize;
    for _ in 0..warmup {
        with_env.tick(rpm, WOT);
        without.tick(rpm, WOT);
    }
    let samples = SR as usize;
    let (mut peak_on, mut peak_off) = (0.0_f32, 0.0_f32);
    let (mut rms_on_sq, mut rms_off_sq) = (0.0_f64, 0.0_f64);
    for _ in 0..samples {
        let a = with_env.tick(rpm, WOT);
        let b = without.tick(rpm, WOT);
        peak_on = peak_on.max(a.abs());
        peak_off = peak_off.max(b.abs());
        rms_on_sq += (a as f64) * (a as f64);
        rms_off_sq += (b as f64) * (b as f64);
    }
    let rms_on = (rms_on_sq / samples as f64).sqrt();
    let rms_off = (rms_off_sq / samples as f64).sqrt();
    let p2a_on = peak_on as f64 / rms_on.max(1e-9);
    let p2a_off = peak_off as f64 / rms_off.max(1e-9);
    assert!(
        p2a_on > p2a_off * 1.15,
        "firing envelope failed to lift peak-to-average at idle: on={p2a_on:.3} off={p2a_off:.3}"
    );
}

#[test]
fn half_order_content_appears_in_body_spectrum() {
    // Isolate the half-order bank: zero every integer harmonic,
    // every noise voice, the exhaust wet path and the soft clip,
    // then enable a single strong half-order at index 1
    // (3/2 order of f_fire). At 2400 rpm → f_fire = 80 Hz → the
    // target should sit at 120 Hz. A narrow bandpass there must
    // dominate a decoy bandpass at 80 Hz (where the firing
    // fundamental would be if the half-phase accumulator were
    // wrong). If `self.half_phase * (2*i + 1)` were wrong — e.g.
    // rectified half-sine — the 80 Hz bin would dominate instead.
    let mut cfg = IceConfig::i4_na();
    for a in cfg.harmonic_amplitudes.iter_mut() {
        *a = 0.0;
    }
    cfg.half_order_amplitudes = vec![0.0, 1.0, 0.0, 0.0];
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.exhaust_wet = 0.0;
    flatten_pulse_envelope(&mut cfg);
    cfg.pulse_lambda_idle = 0.0;
    cfg.pulse_lambda_wot = 0.0;
    cfg.amp_jitter_depth = 0.0;
    cfg.freq_jitter_depth = 0.0;
    cfg.waveshaper_asymmetry = 0.0;
    // Avoid heavy tanh saturation so the spectral structure
    // reaches the output.
    cfg.output_gain = 0.3;

    let mut synth = IceAdditiveSynth::new(cfg, SR);
    let rpm = 2400.0; // f_fire = 80 Hz → 3/2 order = 120 Hz
    let warmup = (SR * 0.2) as usize;
    for _ in 0..warmup {
        synth.tick(rpm, WOT);
    }
    let samples: Vec<f32> = (0..SR as usize).map(|_| synth.tick(rpm, WOT)).collect();

    let target = band_energy(&samples, Biquad::bandpass_0db(120.0, 6.0, SR));
    let decoy = band_energy(&samples, Biquad::bandpass_0db(80.0, 6.0, SR));
    assert!(
        target > decoy * 4.0,
        "half-order bank energy in wrong band: target(120 Hz)={target:.4} decoy(80 Hz)={decoy:.4}"
    );
}

#[test]
fn pulse_burst_fires_impulse_at_each_firing_boundary() {
    // Strip everything except the per-firing pulse burst and
    // confirm the output is clearly impulsive and synchronised to
    // the firing period. At 1200 rpm I4 → f_fire = 40 Hz →
    // firing period = 25 ms = 1200 samples @ 48 kHz.
    let mut cfg = IceConfig::i4_na();
    for a in cfg.harmonic_amplitudes.iter_mut() {
        *a = 0.0;
    }
    cfg.half_order_amplitudes = vec![];
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.exhaust_wet = 0.0;
    flatten_pulse_envelope(&mut cfg);
    cfg.amp_jitter_depth = 0.0;
    cfg.freq_jitter_depth = 0.0;
    cfg.waveshaper_asymmetry = 0.0;
    cfg.output_gain = 1.0; // pass the burst through untouched

    let mut synth = IceAdditiveSynth::new(cfg, SR);
    let rpm = 1200.0;
    let warmup = (SR * 0.1) as usize;
    for _ in 0..warmup {
        synth.tick(rpm, WOT);
    }
    let samples: Vec<f32> = (0..(SR * 0.5) as usize)
        .map(|_| synth.tick(rpm, WOT))
        .collect();

    let peak = samples.iter().fold(0.0_f32, |m, &s| m.max(s.abs()));
    let avg_abs: f64 = samples.iter().map(|s| s.abs() as f64).sum::<f64>() / samples.len() as f64;
    let p2a = peak as f64 / avg_abs.max(1e-9);
    assert!(
        p2a > 10.0,
        "pulse burst is not impulsive enough: peak={peak:.4} avg={avg_abs:.5} p2a={p2a:.2}"
    );

    // Firing period at 1200 rpm I4 = 25 ms = 1200 samples @
    // 48 kHz. Since every other voice is disabled, the synth is
    // exactly silent between bursts — each burst's ~1.5 ms decay
    // dies well inside one firing period. Chunk the buffer into
    // firing-sized windows and count those with any activity
    // above a tiny floor. Using the global peak as a threshold
    // would wrongly exclude bursts whose bandpass happened to be
    // "quiet" when the RNG rolled.
    let window = 1200_usize;
    let floor = (peak * 0.01).max(1e-6);
    let mut firings = 0_usize;
    let mut i = 0_usize;
    while i < samples.len() {
        let end = (i + window).min(samples.len());
        let window_peak = samples[i..end].iter().fold(0.0_f32, |m, &s| m.max(s.abs()));
        if window_peak > floor {
            firings += 1;
        }
        i += window;
    }
    // Expected: 0.5 s × (1200 rpm / 60 × 4 cyl / 2 strokes) = 20 firings.
    let expected = 20;
    let diff = (firings as i64 - expected).abs();
    assert!(
        diff <= 1,
        "pulse burst fires at wrong rate: got {firings} expected {expected}"
    );
}

#[test]
fn cyl_bias_creates_firing_to_firing_variation_with_engine_cycle_periodicity() {
    // Phase 7a core claim: persistent cyl_bias_depth breaks
    // strict firing-period periodicity (each cylinder has a
    // different peak) but preserves engine-cycle periodicity
    // (the 4-firing pattern repeats unchanged cycle after
    // cycle). Together these produce audible content at
    // f_engine = f_fire / N_cyl that was impossible under the
    // pre-7a single-state scheme.
    //
    // At 2400 rpm I4: f_fire = 80 Hz, firing period = 600
    // samples @ 48 kHz, engine cycle period = 4 firings =
    // 2400 samples.
    let mut biased_cfg = IceConfig::i4_na();
    silence_stochastic(&mut biased_cfg);
    biased_cfg.cyl_bias_depth = 0.08;

    let mut flat_cfg = IceConfig::i4_na();
    silence_stochastic(&mut flat_cfg);
    flat_cfg.cyl_bias_depth = 0.0;

    let rpm = 2400.0;
    let fp = 600_usize;
    let ec = 2400_usize;

    let mut biased = IceAdditiveSynth::new(biased_cfg, SR);
    let mut flat = IceAdditiveSynth::new(flat_cfg, SR);

    // Warm up past any transient so we are measuring steady state.
    for _ in 0..(SR as usize / 2) {
        biased.tick(rpm, WOT);
        flat.tick(rpm, WOT);
    }

    let biased_cycle_a: Vec<f32> = (0..ec).map(|_| biased.tick(rpm, WOT)).collect();
    let biased_cycle_b: Vec<f32> = (0..ec).map(|_| biased.tick(rpm, WOT)).collect();
    let flat_cycle: Vec<f32> = (0..ec).map(|_| flat.tick(rpm, WOT)).collect();

    // 1) With persistent bias, consecutive engine cycles are
    //    near-identical (the bias is drawn once and then frozen).
    let cycle_to_cycle =
        diff_rms(&biased_cycle_a, &biased_cycle_b) / signal_rms(&biased_cycle_a).max(1e-9);
    assert!(
        cycle_to_cycle < 0.10,
        "biased engine cycles should repeat: diff_ratio={cycle_to_cycle:.4}"
    );

    // 2) Within one biased engine cycle, adjacent firing windows
    //    are *not* identical — different cylinders, different
    //    peak amplitudes.
    let biased_fp1 = &biased_cycle_a[0..fp];
    let biased_fp2 = &biased_cycle_a[fp..2 * fp];
    let biased_firing_diff = diff_rms(biased_fp1, biased_fp2) / signal_rms(biased_fp1).max(1e-9);

    // 3) The flat reference (zero bias, zero jitter) preserves
    //    strict firing-period periodicity.
    let flat_fp1 = &flat_cycle[0..fp];
    let flat_fp2 = &flat_cycle[fp..2 * fp];
    let flat_firing_diff = diff_rms(flat_fp1, flat_fp2) / signal_rms(flat_fp1).max(1e-9);

    assert!(
        flat_firing_diff < 0.02,
        "flat reference should be strictly firing-periodic: diff_ratio={flat_firing_diff:.4}"
    );
    assert!(
        biased_firing_diff > flat_firing_diff * 3.0 && biased_firing_diff > 0.05,
        "cyl bias failed to break firing-period periodicity: biased={biased_firing_diff:.4} flat={flat_firing_diff:.4}"
    );
}

#[test]
fn pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle() {
    // Phase 7b core claim: the closed-form pressure-release
    // envelope `E(φ) = (1 − e^(−αφ)) · e^(−βφ)` is impulsive —
    // it starts at exactly zero, rises to a peak very early in
    // the firing cycle, and decays to near zero long before the
    // next firing. Isolate a single integer harmonic so the
    // measurement is dominated by the envelope shape rather
    // than the harmonic sum.
    let mut cfg = IceConfig::i4_na();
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

    let mut synth = IceAdditiveSynth::new(cfg, SR);
    // I4 at 1200 rpm → firing period 1200 samples @ 48 kHz.
    let rpm = 1200.0;
    let period = 1200_usize;
    let buf: Vec<f32> = (0..period).map(|_| synth.tick(rpm, WOT)).collect();

    let (peak_idx, peak_val) =
        buf.iter()
            .enumerate()
            .fold((0_usize, 0.0_f32), |(mi, mv), (i, &s)| {
                if s.abs() > mv.abs() {
                    (i, s)
                } else {
                    (mi, mv)
                }
            });
    let peak_abs = peak_val.abs();

    // First sample: phase is advanced by `dp` before being
    // sampled, so the output is not literally zero — but it is
    // `O(dp²)` and therefore microscopically small relative to
    // the cycle's peak. Assert the sample-0 value is under 5% of
    // the peak, which comfortably covers the phase-offset
    // startup without requiring an exact zero.
    assert!(
        buf[0].abs() < peak_abs * 0.05,
        "pulse should start near 0, got {} (peak={peak_abs})",
        buf[0]
    );

    // Peak should land in the first 40% of the cycle. At idle
    // params (α=4, β=2) the envelope peaks at φ ≈ 0.275 rad →
    // ~4.4% of `TAU`, which in samples is around index ~52. A
    // threshold of 40% gives huge margin against per-harmonic
    // sine phase wobble.
    assert!(
        peak_idx < period * 2 / 5,
        "pulse peak too late in cycle: index={peak_idx} / {period}"
    );

    // Tail: last 10% of the cycle should be well below the peak.
    let tail_start = period * 9 / 10;
    let tail_peak = buf[tail_start..]
        .iter()
        .fold(0.0_f32, |m, &s| m.max(s.abs()));
    assert!(
        tail_peak < peak_abs * 0.2,
        "pulse tail not decaying: tail_peak={tail_peak:.4} cycle_peak={peak_abs:.4}"
    );
}

#[test]
fn load_increases_pulse_energy_via_shape_alone() {
    // Phase 7b: at load=1 the (α, β) pair shifts toward sharper
    // attack and longer tail, which strictly raises the
    // integral of E² over one cycle — the pulse carries more
    // energy. Verify this in isolation: kill the level-floor
    // interpolation so the *only* load-dependent mechanism left
    // is the pulse shape itself, then compare RMS over one
    // firing period. Peak amplitude is not used because it
    // depends on sine-phase alignment with φ_mod, which is
    // also load-dependent and can go either way.
    let prep = |cfg: &mut IceConfig| {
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
        // Remove level interpolation so pulse shape is the
        // only load-dependent mechanism in the signal path.
        cfg.harmonic_level_floor = 1.0;
        cfg.output_gain = 0.1;
        // Phase 9: the WOT pulse primitive peak is ≈3.2 × idle
        // peak (α = 7, β = 1.2 vs α = 4, β = 2). That puts the
        // raw harmonic peak around 2.87 pre-gain, which would
        // trigger the safety-net limiter and compress WOT much
        // harder than idle — destroying the load-ratio this
        // test is trying to measure. Disable the limiter by
        // pushing its threshold above any achievable signal
        // level. This only affects the test synth.
        cfg.limiter_threshold = 1_000_000.0;
        // Phase 9 macro modulation would also add slow drift on
        // top of the pulse primitive. Kill it so the test
        // isolates the (α, β) shape contribution.
        cfg.idle_hunt_depth = 0.0;
        cfg.slow_am_depth = 0.0;
        cfg.amp_jitter_ar1_coef = 0.0;
    };

    let mut cfg_idle = IceConfig::i4_na();
    prep(&mut cfg_idle);
    let cfg_wot = cfg_idle.clone();

    let rpm = 1200.0;
    let period = 1200_usize;

    let mut synth_idle = IceAdditiveSynth::new(cfg_idle, SR);
    let mut synth_wot = IceAdditiveSynth::new(cfg_wot, SR);

    let rms_of = |s: &mut IceAdditiveSynth, load: f32| -> f64 {
        let buf: Vec<f32> = (0..period).map(|_| s.tick(rpm, load)).collect();
        signal_rms(&buf)
    };
    let idle_rms = rms_of(&mut synth_idle, COAST);
    let wot_rms = rms_of(&mut synth_wot, WOT);

    // Analytically: ∫E² dφ is ~0.083 at idle (α=4, β=2) and
    // ~0.265 at WOT (α=7, β=1.2), so the pulse-only RMS ratio
    // is ≈ sqrt(3.18) ≈ 1.78. Allow a 1.3× threshold to cover
    // the sine harmonic-damping factor and the per-sample
    // discretisation.
    assert!(
        wot_rms > idle_rms * 1.3,
        "WOT pulse RMS should exceed idle by ≥1.3×: idle={idle_rms:.4} wot={wot_rms:.4}"
    );
}
