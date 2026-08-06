//! T3-c — Schroeder-phase harmonic decorrelation,
//! `docs/investigations/engine-order-am-roughness-t3.md` §9.
//!
//! §9 replaces `sin(k·φ_mod)` with `sin(k·φ_mod + θ_k)` for a
//! Schroeder-phase offset array θ_k, on the theory that this is an
//! identity on the *magnitude* spectrum (§9.3) while substantially
//! flattening the *temporal* envelope (§9.2).
//!
//! **Measurement contradicted most of that theory** — see §13 of the
//! investigation document. These tests therefore pin what the code
//! actually does, not what §9 predicted it would do:
//!
//!   1. `Off` must be bit-identical to the pre-T3-c stack — the
//!      whole feature must be a true no-op until opted into.
//!   2. The θ_k generator itself must be correct — checked against
//!      the classic Schroeder (1970) equal-amplitude closed form.
//!      This one passes exactly; the θ_k math is not the problem.
//!   3. The two signs are interchangeable *only* in a linear,
//!      polarity-symmetric regime that this synth does not provide,
//!      and in that clean regime Schroeder phase makes the stack
//!      *more* peaked rather than less — §9.1's "the sum is itself a
//!      pulse train" premise does not hold for the shipped `q^k`
//!      amplitude tilt.
//!   4. The magnitude spectrum is *not* preserved for the sign that
//!      actually lowers roughness, so §9.2's "sharpness cannot move"
//!      acceptance criterion was unsatisfiable as written.

use std::f32::consts::PI;

use super::*;
use crate::synth::schroeder_phase_offsets;
use psychoacoustics::crest::sustained_crest_factor_db;

/// T3-b's "bare harmonic stack" isolation recipe (see
/// `crest_factor::bare_harmonic_stack_crest_factor_is_flat_across_rpm`):
/// every stochastic / transient / exhaust voice silenced and the
/// limiter defeated, so the only thing left in the signal is the
/// phase-locked harmonic stack under its firing envelope. Shared by
/// the crest-factor and magnitude-spectrum tests below so both
/// measure exactly the same signal path, differing only in
/// `harmonic_phase_mode`.
fn bare_harmonic_stack_cfg(harmonic_phase_mode: HarmonicPhaseMode) -> IceConfig {
    let mut cfg = IceConfig::i4_na();
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.body_bank_gain = 0.0;
    cfg.pulse_burst_mix = 0.0;
    cfg.injector_click_mix = 0.0;
    cfg.exhaust_wet = 0.0;
    cfg.body_pink_excite_mix = 0.0;
    cfg.limiter_threshold = 1e6;
    cfg.harmonic_phase_mode = harmonic_phase_mode;
    cfg
}

#[test]
fn off_is_bit_identical_to_pre_t3c_legacy() {
    // Pins the entire point of the `is_empty()` branch in `tick()`'s
    // hot loop: `HarmonicPhaseMode::Off` must not just be numerically
    // close to the pre-T3-c stack, it must be the literal same float
    // expression, bit for bit — at a mid-rpm/partial-load point and
    // an idle/zero-load point, so both the "gate open" and "gate
    // closed" rpm regions of the T3-b machinery this sits next to are
    // covered.
    for &(rpm, load) in &[(1500.0_f32, 0.18_f32), (900.0_f32, 0.0_f32)] {
        let shipped_cfg = IceConfig::i4_na();
        let mut explicit_off_cfg = IceConfig::i4_na();
        explicit_off_cfg.harmonic_phase_mode = HarmonicPhaseMode::Off;

        let mut shipped = IceAdditiveSynth::new(shipped_cfg, SR);
        let mut explicit_off = IceAdditiveSynth::new(explicit_off_cfg, SR);

        let warmup = (SR * 1.5) as usize;
        for _ in 0..warmup {
            shipped.tick(rpm, load);
            explicit_off.tick(rpm, load);
        }

        let n = SR as usize / 4;
        let shipped_buf: Vec<f32> = (0..n).map(|_| shipped.tick(rpm, load)).collect();
        let explicit_buf: Vec<f32> = (0..n).map(|_| explicit_off.tick(rpm, load)).collect();
        assert_eq!(
            shipped_buf, explicit_buf,
            "HarmonicPhaseMode::Off must be bit-identical to the shipped i4_na() preset \
             at rpm={rpm} load={load}"
        );
    }
}

#[test]
fn schroeder_offsets_match_the_closed_form_for_equal_amplitudes() {
    // §9.3's generalized (unequal-power) formula must reduce to the
    // classic Schroeder (1970) equal-amplitude closed form
    // `θ_k = C·π·k·(k-1)/N` when every harmonic carries equal power.
    // Forcing `pulse_lambda_idle == pulse_lambda_wot == 0.0` makes
    // `q_ref == 1.0`, so the *effective* amplitude `A_k = a_k·q_ref^k`
    // really does equal the raw (equal) `a_k` — without this, the
    // spectral tilt would make even a flat `harmonic_amplitudes` array
    // produce unequal effective power and the closed form would not
    // apply. This is the correctness check for both the O(N)
    // prefix-sum accumulation and the general-formula reduction (see
    // `schroeder_phase_offsets`'s doc comment for the derivation).
    const N: usize = 8;
    for &(mode, c) in &[
        (HarmonicPhaseMode::SchroederPos, 1.0_f32),
        (HarmonicPhaseMode::SchroederNeg, -1.0_f32),
    ] {
        let mut cfg = IceConfig::i4_na();
        cfg.harmonic_amplitudes = vec![0.37; N];
        cfg.pulse_lambda_idle = 0.0;
        cfg.pulse_lambda_wot = 0.0;
        cfg.harmonic_phase_mode = mode;

        let offsets = schroeder_phase_offsets(&cfg);
        assert_eq!(
            offsets.len(),
            N,
            "offsets must have exactly one entry per harmonic_amplitudes entry"
        );

        for (i, &theta) in offsets.iter().enumerate() {
            let k = (i + 1) as f32;
            let want = (-c * PI * k * (k - 1.0) / N as f32).rem_euclid(TAU);
            assert!(
                (theta - want).abs() < 1e-4,
                "mode={mode:?} k={k}: got theta_k={theta:.6}, closed form wants {want:.6}"
            );
        }
    }
}

#[test]
fn schroeder_sign_symmetry_holds_only_in_the_linear_symmetric_regime() {
    // §9's design assumed the two Schroeder signs are *physically*
    // interchangeable — same magnitude spectrum, same flat envelope —
    // and differ only in the cochlear internal representation
    // (Hall et al. 2016, quoted in §9.4). That assumption is false in
    // this synth, and this test pins both halves of why.
    //
    // The probe is T3-b's decisive one (§8.3): `pulse_floor_max = 1.0`
    // with `use_roughness_pulse_floor = true` collapses `e_phase` to a
    // constant, leaving nothing impulsive but the sine sum itself.
    // rpm is inside the T3-b gate band (1500 rpm, f_fire = 50 Hz,
    // gate `w == 1.0`) so the override is not silently gated away.
    //
    // The two Schroeder signs satisfy `x⁻(t) = −x⁺(−t)`: they are
    // related by time reversal *combined with* a polarity flip. Crest
    // factor is invariant under both, so the signs are interchangeable
    // only while the chain downstream of the sum is linear, symmetric
    // in polarity, and free of any other time-asymmetric term. This
    // synth violates all three, and each violation is isolated below.
    //
    // Measured 2026-08-06:
    //   ν=1, no halves, symmetric shaper  off=5.413 pos=6.563 neg=6.557
    //   ν=1, no halves, asymmetric shaper           pos=5.628 neg=6.936
    //   shipped config                    off=7.235 pos=5.119 neg=9.458
    //
    // Note what the clean regime says: with nothing to break the
    // symmetry, Schroeder phase *raises* the crest factor (5.413 →
    // 6.56 dB) rather than lowering it. The `q^k` spectral tilt puts
    // ~66 % of the stack's power in the fundamental alone, so the
    // sine-phase sum is already close to a single sinusoid (3.01 dB)
    // and there is essentially no peakiness left to flatten. §9.1's
    // premise — that this sum is "itself a band-limited pulse train" —
    // does not hold for the shipped amplitude distribution. See §13.
    //
    // This is the root cause behind every asymmetry T3-c measured,
    // including the sharpness drift pinned in
    // `schroeder_pos_trades_magnitude_spectrum_for_flatness` below.
    let rpm = 1500.0_f32;
    let load = 0.25_f32;
    let warmup = (SR * 1.5) as usize;
    let n = SR as usize; // 1 s.

    let measure = |mode: HarmonicPhaseMode, nu: Option<f32>, halves: bool, asym: bool| -> f32 {
        let mut cfg = bare_harmonic_stack_cfg(mode);
        cfg.use_roughness_pulse_floor = true;
        cfg.pulse_floor_max = 1.0;
        if let Some(nu) = nu {
            cfg.pulse_nu_idle = nu;
            cfg.pulse_nu_wot = nu;
        }
        if !halves {
            cfg.half_order_amplitudes = Vec::new();
        }
        if !asym {
            cfg.waveshaper_asymmetry = 0.0;
        }
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        for _ in 0..warmup {
            synth.tick(rpm, load);
        }
        let buf: Vec<f32> = (0..n).map(|_| synth.tick(rpm, load)).collect();
        sustained_crest_factor_db(&buf)
    };

    // (a) The clean regime: ν = 1, no half-order term, and a
    //     symmetric waveshaper. Only here are the two signs mirror
    //     images. All three conditions are needed, because
    //     `x⁻(t) = −x⁺(−t)` — the signs are related by time reversal
    //     *and* a polarity flip, so anything time-asymmetric or
    //     polarity-asymmetric downstream separates them.
    let lin_off = measure(HarmonicPhaseMode::Off, Some(1.0), false, false);
    let lin_pos = measure(HarmonicPhaseMode::SchroederPos, Some(1.0), false, false);
    let lin_neg = measure(HarmonicPhaseMode::SchroederNeg, Some(1.0), false, false);
    println!(
        "ν=1, no halves, symmetric shaper  CF: \
         off={lin_off:.3} pos={lin_pos:.3} neg={lin_neg:.3} dB"
    );
    assert!(
        (lin_pos - lin_neg).abs() < 0.25,
        "with ν = 1, no half-order term and a symmetric waveshaper the two Schroeder \
         signs are mirror images and must give the same crest factor: \
         pos={lin_pos:.3} dB neg={lin_neg:.3} dB"
    );

    // (a') Restore the asymmetric waveshaper alone and the symmetry is
    //      already gone. `asymmetric_tanh` is a polarity-asymmetric
    //      nonlinearity sitting on the continuous bus that the tonal
    //      chain feeds (`synth.rs`, `continuous_bus` -> `continuous_sat`),
    //      so it distinguishes `x⁺` from `−x⁺`.
    let shp_pos = measure(HarmonicPhaseMode::SchroederPos, Some(1.0), false, true);
    let shp_neg = measure(HarmonicPhaseMode::SchroederNeg, Some(1.0), false, true);
    println!("ν=1, no halves, asym shaper       CF: pos={shp_pos:.3} neg={shp_neg:.3} dB");
    assert!(
        (shp_pos - shp_neg).abs() > 0.25,
        "the asymmetric waveshaper alone must break the sign symmetry: \
         pos={shp_pos:.3} dB neg={shp_neg:.3} dB"
    );

    // (b) The shipped configuration — ν < 1, half-orders present,
    //     asymmetric shaper. This is the regime every T3-c measurement
    //     was taken in, and it is firmly asymmetric: positive Schroeder
    //     comes out flatter than sine phase, negative comes out
    //     peakier. §9.4's a-priori pick of the negative sign did not
    //     survive this.
    let off = measure(HarmonicPhaseMode::Off, None, true, true);
    let pos = measure(HarmonicPhaseMode::SchroederPos, None, true, true);
    let neg = measure(HarmonicPhaseMode::SchroederNeg, None, true, true);
    println!("shipped config                    CF: off={off:.3} pos={pos:.3} neg={neg:.3} dB");
    assert!(
        pos < off,
        "with the shipped ν, positive Schroeder sweeps *with* the phase bend and must \
         come out flatter than sine phase: off={off:.3} dB pos={pos:.3} dB"
    );
    assert!(
        neg > off,
        "with the shipped ν, negative Schroeder sweeps *against* the phase bend and must \
         come out peakier than sine phase — this is the measured result and the reason \
         §9.4's a-priori pick of the negative sign did not survive measurement: \
         off={off:.3} dB neg={neg:.3} dB"
    );
    assert!(
        (pos - neg).abs() > 1.0,
        "the ν bend must separate the two signs by a wide margin, otherwise (a) and (b) \
         are not really testing different regimes: pos={pos:.3} dB neg={neg:.3} dB"
    );
}

#[test]
fn schroeder_pos_trades_magnitude_spectrum_for_flatness() {
    // §9.2 claimed Schroeder phase leaves the *magnitude* spectrum
    // untouched, and §9's acceptance criteria turned that into
    // "sharpness must not move — if it moves, the implementation is
    // changing amplitudes somewhere". **The premise is wrong, and the
    // implementation is not at fault.** This test pins the real
    // behaviour so the claim cannot quietly reappear.
    //
    // Measured at the first 6 integer firing harmonics of the bare
    // harmonic stack, 1500 rpm / load 0.18 (f_fire = 50 Hz), on
    // 2026-08-06:
    //
    //   k   off        pos ratio   neg ratio
    //   1   820.85     0.505       0.902
    //   2   689.02     0.438       0.963
    //   3   538.86     0.356       0.988
    //   4   410.09     0.294       0.980
    //   5   307.91     0.249       0.958
    //   6   227.15     0.215       0.940
    //
    // `SchroederNeg` is magnitude-preserving to within ~10 %.
    // `SchroederPos` loses 50–78 % of every on-bin magnitude — and it
    // is `SchroederPos` that delivers T3-c's roughness win (§13), so
    // the two halves of §9.2's claim turn out to be in direct
    // opposition rather than being two consequences of one mechanism.
    //
    // Why (verified independently, and *not* a bug in
    // `schroeder_phase_offsets` — the closed-form test above passes):
    // the guarantee "phase rotation cannot change the magnitude
    // spectrum" holds for a harmonic complex whose phases are linear
    // in time and which is not multiplied by anything. Neither holds
    // here. The stack is gated by the pressure-release envelope
    // `e_phase(φ)`, whose spectrum convolves into the sum's, and the
    // Phase 7b `ν` phase-bend (`φ_mod = 2π·(φ/2π)^ν`, shared by every
    // harmonic regardless of `θ_k`) makes the phase ramp nonlinear.
    // Under that product, rotating `θ_k` moves where each harmonic's
    // energy lands relative to the envelope peak, so on-bin magnitude
    // genuinely changes — asymmetrically in the sign of `C`, for the
    // reason pinned in
    // `schroeder_sign_symmetry_holds_only_in_the_linear_symmetric_regime`.
    //
    // The consequence for the product is real and is the reason T3-c
    // is not a free win: MOSQITO sharpness on the engine stem moves
    // +17 – 28 % under `SchroederPos` (§13). That is a genuine timbral
    // change, not a measurement artefact.
    const REL_TOL: f64 = 0.15;
    /// Floor on how far `SchroederPos` must drift, so that if someone
    /// later makes the stack genuinely magnitude-preserving this test
    /// fails loudly and the §13 analysis gets revisited rather than
    /// silently going stale.
    const POS_MIN_DRIFT: f64 = 0.25;

    let rpm = 1500.0_f32;
    let load = 0.18_f32;
    let f_fire = 4.0 * rpm / 120.0;
    let period = (SR / f_fire).round() as usize; // 960 samples.

    let measure = |mode: HarmonicPhaseMode| -> Vec<f64> {
        let cfg = bare_harmonic_stack_cfg(mode);
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        for _ in 0..period * 4 {
            synth.tick(rpm, load);
        }
        let buf: Vec<f32> = (0..period * 20).map(|_| synth.tick(rpm, load)).collect();
        (1..=6)
            .map(|k| goertzel(&buf, k as f32 * f_fire, SR) as f64)
            .collect()
    };

    let off = measure(HarmonicPhaseMode::Off);
    let pos = measure(HarmonicPhaseMode::SchroederPos);
    let neg = measure(HarmonicPhaseMode::SchroederNeg);

    let mut failures = Vec::new();
    for k in 0..6 {
        let ratio_pos = pos[k] / off[k].max(1e-12);
        let ratio_neg = neg[k] / off[k].max(1e-12);
        println!(
            "k={} off={:.6} pos={:.6} (ratio {:.4}) neg={:.6} (ratio {:.4})",
            k + 1,
            off[k],
            pos[k],
            ratio_pos,
            neg[k],
            ratio_neg,
        );
        if (ratio_pos - 1.0).abs() < POS_MIN_DRIFT {
            failures.push(format!(
                "k={}: positive Schroeder magnitude {:.6} is within {:.0}% of Off's {:.6} \
                 — §13 records it as losing 50-78%. If the stack has been made genuinely \
                 magnitude-preserving, the sharpness analysis in §13 needs revisiting.",
                k + 1,
                pos[k],
                POS_MIN_DRIFT * 100.0,
                off[k]
            ));
        }
        if (ratio_neg - 1.0).abs() >= REL_TOL {
            failures.push(format!(
                "k={}: negative Schroeder magnitude {:.6} drifted {:.1}% from Off's {:.6}",
                k + 1,
                neg[k],
                (ratio_neg - 1.0) * 100.0,
                off[k]
            ));
        }
    }
    assert!(
        failures.is_empty(),
        "the measured magnitude-spectrum behaviour recorded in §13 has changed \
         (SchroederNeg must stay within {:.0}%, SchroederPos must drift more than \
         {:.0}%):\n  {}",
        REL_TOL * 100.0,
        POS_MIN_DRIFT * 100.0,
        failures.join("\n  ")
    );
}

/// Not a test — prints θ_k for the shipped `i4_na()` preset, both
/// signs, so the values can be pasted into the T3-c report. Mirrors
/// `crest_factor::print_recorded_crest_factor_table`'s precedent for
/// an `#[ignore]`d measurement helper.
#[test]
#[ignore = "measurement helper: prints theta_k for the shipped preset, asserts nothing"]
fn print_shipped_preset_schroeder_offsets() {
    for &(mode, label) in &[
        (HarmonicPhaseMode::SchroederPos, "schroeder-pos"),
        (HarmonicPhaseMode::SchroederNeg, "schroeder-neg"),
    ] {
        let mut cfg = IceConfig::i4_na();
        cfg.harmonic_phase_mode = mode;
        let offsets = schroeder_phase_offsets(&cfg);
        println!("{label}:");
        for (i, theta) in offsets.iter().enumerate() {
            println!("  k={} theta_k={:.6} rad", i + 1, theta);
        }
    }
}
