//! Phase 5 / 7d / 7e / 8a / 8c — exhaust chain, body resonator bank,
//! and mechanical-voice bandpass coverage.

use super::*;

#[test]
fn exhaust_chain_meaningfully_changes_output_vs_dry_harmonic_stack() {
    // Build two identical configs but disable the effects chain in
    // one of them by setting exhaust_wet to 0 and zeroing every
    // noise voice. At a fixed RPM and load the two synths should
    // produce clearly different waveforms while both remaining
    // audible — the effects path does not necessarily raise RMS
    // (the comb / formants introduce phase shifts that can lower
    // peaks, making the final tanh() clip less aggressively), but
    // it must audibly change the signal.
    let wet_cfg = IceConfig::i4_na();
    let mut dry_cfg = IceConfig::i4_na();
    dry_cfg.exhaust_wet = 0.0;
    dry_cfg.intake_mix = 0.0;
    dry_cfg.mech_mix = 0.0;
    dry_cfg.combustion_noise_mix = 0.0;

    let mut wet = IceAdditiveSynth::new(wet_cfg, SR);
    let mut dry = IceAdditiveSynth::new(dry_cfg, SR);

    // Warm up both so the comb buffer fills.
    let warmup = (SR * 0.5) as usize;
    for _ in 0..warmup {
        wet.tick(3000.0, WOT);
        dry.tick(3000.0, WOT);
    }

    let samples = (SR * 0.5) as usize;
    let (mut wet_sq, mut dry_sq, mut diff_sq) = (0.0_f64, 0.0_f64, 0.0_f64);
    for _ in 0..samples {
        let w = wet.tick(3000.0, WOT) as f64;
        let d = dry.tick(3000.0, WOT) as f64;
        wet_sq += w * w;
        dry_sq += d * d;
        diff_sq += (w - d) * (w - d);
    }
    let wet_rms = (wet_sq / samples as f64).sqrt();
    let dry_rms = (dry_sq / samples as f64).sqrt();
    let diff_rms = (diff_sq / samples as f64).sqrt();

    assert!(
        wet_rms > 0.05,
        "wet synth is unexpectedly quiet: {wet_rms:.4}"
    );
    assert!(
        dry_rms > 0.05,
        "dry synth is unexpectedly quiet: {dry_rms:.4}"
    );
    // The difference signal between wet and dry should have
    // meaningful energy on its own (comfortably above the ~0.02
    // audibility floor used elsewhere).
    assert!(
        diff_rms > 0.04,
        "effects chain barely alters output: diff_rms={diff_rms:.4} wet_rms={wet_rms:.4} dry_rms={dry_rms:.4}"
    );
}

#[test]
fn body_bank_has_impulsive_per_firing_transients() {
    // Phase 8b: with Dirac excitation the body bank must show
    // sharp transients on each firing event, significantly
    // taller than the inter-firing floor. Zero every non-body
    // voice, zero the pink "ground" bed, and zero the harmonic
    // stack so the final output is literally
    // `body_bank_out * body_bank_gain` and the measurement is
    // the body bank in isolation.
    //
    // With the old Phase 7d/e smooth-envelope drive, the
    // bandpasses tracked `e_phase` so peak/mean ratio sat near
    // ~3. Dirac excitation into a Q≈8 constant-peak-gain
    // bandpass deposits its peak near sample 1 and then decays,
    // so the captured peak/mean ratio across several firing
    // periods should exceed 6. Threshold is conservative —
    // real post-cascade ratios at Q=8, 3000 rpm, 48 kHz land
    // well above 6.
    let mut cfg = IceConfig::i4_na();
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.injector_click_mix = 0.0;
    cfg.crackle_level = 0.0;
    cfg.exhaust_wet = 0.0;
    cfg.body_pink_excite_mix = 0.0;
    for a in cfg.harmonic_amplitudes.iter_mut() {
        *a = 0.0;
    }
    cfg.half_order_amplitudes.clear();

    let rpm = 3000.0;
    let mut synth = IceAdditiveSynth::new(cfg, SR);
    // Warm up long enough for the high-Q body modes to settle
    // into their free-ringing steady state.
    for _ in 0..(SR as usize / 2) {
        synth.tick(rpm, 0.5);
    }
    // I4 at 3000 rpm → firing period = 960 samples at 48 kHz.
    // Capture ~4 firings to reliably include peak + tail.
    let buf: Vec<f32> = (0..960 * 4).map(|_| synth.tick(rpm, 0.5)).collect();

    let max_abs = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
    let mean_abs = buf.iter().map(|s| s.abs()).sum::<f32>() / buf.len() as f32;
    assert!(
        mean_abs > 0.0,
        "body bank output is silent: max={max_abs:.6} mean={mean_abs:.6}"
    );
    assert!(
        max_abs > mean_abs * 6.0,
        "Phase 8b: Dirac excitation should give sharp per-firing transients \
         (max/mean ≥ 6): max={max_abs:.6} mean={mean_abs:.6}"
    );
}

#[test]
fn mech_voice_band_covers_500_to_5000_hz() {
    // Phase 8c: the rebuilt mechanical voice must deposit
    // energy inside 500–3500 Hz (which was zero under the old
    // HPF-at-3500 Hz design) AND still populate the 3500–5000
    // Hz region (so the rework did not just shift the band
    // without widening it). Silence every non-mech voice so
    // the probe sees only the mechanical noise path.
    let mut cfg = IceConfig::i4_na();
    for a in cfg.harmonic_amplitudes.iter_mut() {
        *a = 0.0;
    }
    cfg.half_order_amplitudes.clear();
    cfg.intake_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.injector_click_mix = 0.0;
    cfg.crackle_level = 0.0;
    cfg.exhaust_wet = 0.0;
    cfg.body_pink_excite_mix = 0.0;
    // Drop the body bank to a single tiny mode so the existing
    // non-empty validation assertion passes without the body
    // bank contaminating the mech probe bands. Frequencies
    // above 5 kHz would be rejected by the Phase 8a validation,
    // so picking 45 Hz with a near-zero mix is the cleanest
    // "disable" that still satisfies the invariant.
    cfg.body_resonances = vec![(45.0, 3.5, 1e-6)];

    let mut synth = IceAdditiveSynth::new(cfg, SR);
    for _ in 0..(SR as usize / 2) {
        synth.tick(5000.0, WOT);
    }
    let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(5000.0, WOT)).collect();

    // Probe inside the old stopband (1500 Hz) and above the old
    // HPF corner (4000 Hz). Under the Phase 7 HPF-only design
    // the 1500 Hz probe would measure zero; after Phase 8c the
    // Butterworth passband must carry energy in both.
    let low_band = band_energy(&buf, Biquad::bandpass_0db(1500.0, 1.0, SR));
    let high_band = band_energy(&buf, Biquad::bandpass_0db(4000.0, 1.0, SR));

    assert!(
        low_band > 0.0,
        "Phase 8c: 500–3500 Hz mech band must be populated: {low_band:.6}"
    );
    assert!(
        high_band > 0.0,
        "Phase 8c: 3500–5000 Hz mech band must still be populated: {high_band:.6}"
    );
    // Butterworth passband is roughly flat, so the 1500 Hz probe
    // should be comparable in energy to the 4000 Hz probe.
    // Require at least 25% — the lower edge hits the HP skirt,
    // so the 1500 Hz probe starts with some rolloff vs the
    // 4000 Hz centre of the old band.
    assert!(
        low_band > high_band * 0.25,
        "Phase 8c: low band {low_band:.6} vanishingly small vs high band {high_band:.6}"
    );
}

#[test]
fn body_bank_covers_low_mid_and_high_bands_at_wot() {
    // Phase 8a: confirm the widened body resonator bank puts
    // nonzero energy into every band-triplet from the
    // investigation doc's mode table
    // (`engine-sound-metallic-impulse-response.md`). The three
    // probes cover the 200–750 Hz Dupré formant tier, the
    // 800–1200 Hz oil-pan tier, and the 2–4 kHz metallic/chain
    // tier. Every non-body voice is silenced so the measurement
    // is not contaminated by the combustion roar / crackle /
    // intake content that already lives in the mid band.
    let mut cfg = IceConfig::i4_na();
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.injector_click_mix = 0.0;
    cfg.crackle_level = 0.0;
    cfg.exhaust_wet = 0.0;

    let mut synth = IceAdditiveSynth::new(cfg, SR);
    // Warmup so pulse state and RNGs settle.
    for _ in 0..(SR as usize / 2) {
        synth.tick(4000.0, WOT);
    }
    let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(4000.0, WOT)).collect();

    // Four probe bands centred on the investigation-doc mode
    // triplets. Low (80 Hz) is the legacy cabin-boom tier and
    // must dominate. Each new tier is only required to reach
    // ≥1% of the low-band energy — narrow high-Q bandpasses
    // naturally deposit less total energy in a one-octave probe
    // than the broader Q=3.5 low modes, so 1% is the audibility
    // floor, not a target.
    let low = band_energy(&buf, Biquad::bandpass_0db(80.0, 1.0, SR));
    let mid = band_energy(&buf, Biquad::bandpass_0db(400.0, 1.2, SR));
    let upper_mid = band_energy(&buf, Biquad::bandpass_0db(1050.0, 1.5, SR));
    let high = band_energy(&buf, Biquad::bandpass_0db(3200.0, 1.5, SR));

    assert!(low > 0.0, "low band energy must be nonzero: {low:.6}");
    assert!(
        mid > low * 0.01,
        "Phase 8a mid band (Dupré formants) silent: mid={mid:.6} low={low:.6}"
    );
    assert!(
        upper_mid > low * 0.01,
        "Phase 8a upper-mid band (oil pan) silent: upper_mid={upper_mid:.6} low={low:.6}"
    );
    assert!(
        high > low * 0.01,
        "Phase 8a high band (chain cover) silent: high={high:.6} low={low:.6}"
    );
}
