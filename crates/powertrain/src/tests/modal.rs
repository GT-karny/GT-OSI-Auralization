//! Phase 10 modal harmonic bank tests.

use super::*;

/// With `use_modal_harmonic_bank = true`, the integer harmonic
/// content of the tick output must still peak near the expected
/// `k × f_fire` frequencies even with the Phase 10 Step B detune
/// and wobble applied — the ±1 % offset sits well inside the
/// ±(f / Q) bandwidth of the Q ≈ 5 modes, so a Goertzel probe at
/// the exact integer frequency still captures most of the ring
/// energy. Catches wiring errors (impulse not routed, control-
/// rate update off, wrong bank indexing, etc.)
#[test]
fn modal_harmonic_bank_peaks_at_integer_firing_harmonics() {
    let mut cfg = IceConfig::i4_na();
    cfg.use_modal_harmonic_bank = true;
    // Kill every voice that would contaminate Goertzel bins
    // near f_fire / 2·f_fire: noise voices, body bank, exhaust
    // chain, and — crucially — the half-order sine path, which
    // deliberately places strong peaks at 0.5/1.5/2.5/3.5·f
    // and would drown the integer bands we want to measure.
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.injector_click_mix = 0.0;
    cfg.body_bank_gain = 0.0;
    cfg.exhaust_wet = 0.0;
    cfg.half_order_amplitudes = Vec::new();

    let mut synth = IceAdditiveSynth::new(cfg.clone(), SR);
    let rpm = 2400.0_f32;
    let f_fire = cfg.cylinders as f32 * rpm / 120.0; // I4 @ 2400 = 80 Hz

    // Warm up — let the bank reach steady state (several firing
    // periods) and let control-rate retune tick in.
    for _ in 0..8192 {
        let _ = synth.tick(rpm, 0.8);
    }

    // Capture a batch for analysis.
    let n = 16_384_usize;
    let mut buf = Vec::with_capacity(n);
    for _ in 0..n {
        buf.push(synth.tick(rpm, 0.8));
    }

    // Energy at f_fire and 2·f_fire should clearly exceed
    // energy at an off-grid reference (1.7·f_fire is between
    // 1.5 and 2 but not on any half-integer).
    let at_1 = goertzel(&buf, f_fire, SR);
    let at_2 = goertzel(&buf, 2.0 * f_fire, SR);
    let at_off = goertzel(&buf, 1.7 * f_fire, SR);

    assert!(
        at_1 > at_off * 2.0,
        "modal bank: f_fire peak not dominant: at_f={at_1:.3} at_1.7f={at_off:.3}"
    );
    assert!(
        at_2 > at_off * 1.5,
        "modal bank: 2·f_fire peak not dominant: at_2f={at_2:.3} at_1.7f={at_off:.3}"
    );
    // Sanity: overall output must be finite and non-trivial.
    let rms = (buf.iter().map(|x| x * x).sum::<f32>() / buf.len() as f32).sqrt();
    assert!(
        rms.is_finite() && rms > 1e-4,
        "modal bank produced silence or NaN: rms={rms}"
    );
}

/// Flipping the A/B toggle must not change the struct layout or
/// crash the synth at RPM sweeps — guards against the double-
/// envelope bug (`e_phase` multiplied into the modal branch)
/// and against control-rate retune instability over a 200–7000
/// RPM sweep.
#[test]
fn modal_harmonic_bank_is_finite_and_audible_across_rpm_sweep() {
    let mut cfg = IceConfig::i4_na();
    cfg.use_modal_harmonic_bank = true;
    let mut synth = IceAdditiveSynth::new(cfg, SR);

    let total = (SR as usize) * 2; // 2 seconds
    let mut peak = 0.0_f32;
    let mut rms_acc = 0.0_f64;
    for i in 0..total {
        let t = i as f32 / SR;
        // Linear sweep 800 → 6000 RPM over 2 s.
        let rpm = 800.0 + (6000.0 - 800.0) * (t / 2.0);
        let out = synth.tick(rpm, 0.7);
        assert!(out.is_finite(), "non-finite sample at i={i}, rpm={rpm}");
        peak = peak.max(out.abs());
        rms_acc += (out as f64) * (out as f64);
    }
    let rms = (rms_acc / total as f64).sqrt() as f32;
    assert!(peak < 4.0, "modal bank peak exploded: {peak}");
    // Catches the double-envelope bug (modal_sum × e_phase)
    // which silences the bank to < 1e-3.
    assert!(
        rms > 1e-2,
        "modal bank output too quiet — likely double-envelope bug: rms={rms}"
    );
}
