//! DSP-primitive tests: pink-noise 1/f slope, biquad Dirac response,
//! and `set_bandpass_0db` delay-line preservation.

use super::*;

#[test]
fn pink_noise_has_roughly_one_over_f_spectrum() {
    // Compare octave-wide bandpass energies centred at 200 Hz and
    // 3200 Hz — four octaves apart. A true 1/f (pink) spectrum
    // gives ~3 dB more energy per octave toward DC, so the low
    // band should carry at least ~3× more energy than the high
    // one. Compare against white from the same RNG to confirm
    // white comes out roughly flat across the same bands.
    let mut pink = PinkNoise::new(0x1234_5678);
    let n = 48_000;
    let pink_samples: Vec<f32> = (0..n).map(|_| pink.next()).collect();

    let mut white_rng = XorShift32::new(0x1234_5678);
    let white_samples: Vec<f32> = (0..n).map(|_| white_rng.next_white()).collect();

    let low_bp = || Biquad::bandpass_0db(200.0, 1.5, SR);
    let high_bp = || Biquad::bandpass_0db(3200.0, 1.5, SR);

    let pink_low = band_energy(&pink_samples, low_bp());
    let pink_high = band_energy(&pink_samples, high_bp());
    let white_low = band_energy(&white_samples, low_bp());
    let white_high = band_energy(&white_samples, high_bp());

    let pink_ratio = pink_low / pink_high;
    let white_ratio = white_low / white_high;

    // Pink should be clearly sloped (low > high); white should be
    // nearly flat. The pink ratio should exceed the white ratio
    // by a healthy margin.
    assert!(
        pink_ratio > 3.0,
        "pink noise has unexpectedly flat spectrum: pink_low={pink_low:.5} pink_high={pink_high:.5} ratio={pink_ratio:.2}"
    );
    assert!(
        pink_ratio > white_ratio * 2.0,
        "pink is not visibly darker than white: pink_ratio={pink_ratio:.2} white_ratio={white_ratio:.2}"
    );
}

/// Feeding a Dirac into a fresh `bandpass_0db` biquad should
/// produce its analytic impulse response: first sample equals
/// `b0 = α/a0`, and subsequent samples are a decaying sinusoid
/// at the centre frequency. Used as a sanity check that the
/// primitive we build the modal bank on actually rings.
#[test]
fn biquad_bandpass_dirac_response_rings_at_centre_frequency() {
    let f0 = 200.0_f32;
    let q = 10.0_f32;
    let mut bp = Biquad::bandpass_0db(f0, q, SR);
    // Analytic first-sample value. RBJ bandpass-0dB:
    // b0 = α/a0, α = sin(ω0)/(2Q), a0 = 1 + α.
    let w0 = std::f32::consts::TAU * f0 / SR;
    let alpha = w0.sin() / (2.0 * q);
    let expected_first = alpha / (1.0 + alpha);

    let mut ir = Vec::with_capacity(4096);
    ir.push(bp.process(1.0));
    for _ in 1..4096 {
        ir.push(bp.process(0.0));
    }

    assert!(
        (ir[0] - expected_first).abs() < 1e-6,
        "first sample of bandpass Dirac response != α/a0: got {}, expected {}",
        ir[0],
        expected_first
    );

    // Should be bounded (Q=10 is stable) and not identically
    // zero after the first sample.
    let non_zero_count = ir.iter().skip(1).filter(|x| x.abs() > 1e-6).count();
    assert!(
        non_zero_count > 100,
        "bandpass did not ring after Dirac: only {non_zero_count} non-zero samples"
    );
    for (i, x) in ir.iter().enumerate() {
        assert!(x.is_finite(), "sample {i} is non-finite: {x}");
        assert!(x.abs() < 1.0, "sample {i} out of bound: {x}");
    }

    // Dominant frequency of the ringing matches `f0`. A Goertzel
    // at f0 and at a detuned reference (f0 × 1.7, non-harmonic)
    // should put clearly more energy at f0 than the detuned bin.
    let at_f0 = goertzel(&ir, f0, SR);
    let at_detuned = goertzel(&ir, f0 * 1.7, SR);
    assert!(
        at_f0 > at_detuned * 5.0,
        "bandpass did not localise energy at centre: at_f0={at_f0:.3} detuned={at_detuned:.3}"
    );
}

/// `set_bandpass_0db` should update coefficients in place and
/// preserve the delay line. Two paths that end with identical
/// coefficients must produce identical future output regardless
/// of what the state variables were doing before the swap.
#[test]
fn set_bandpass_0db_preserves_delay_line() {
    // Path A: freshly constructed at 400 Hz, Q=8.
    let mut a = Biquad::bandpass_0db(400.0, 8.0, SR);
    // Path B: constructed at 200 Hz, Q=10, driven for a few
    // samples so state is non-zero, then retuned to 400 Hz,
    // Q=8. Then driven with the same remaining inputs as A.
    let mut b = Biquad::bandpass_0db(200.0, 10.0, SR);
    for x in [0.3_f32, -0.2, 0.15, 0.05] {
        b.process(x);
    }
    b.set_bandpass_0db(400.0, 8.0, SR);

    // Coefficients must now be identical.
    assert!((a.b0 - b.b0).abs() < 1e-7);
    assert!((a.b1 - b.b1).abs() < 1e-7);
    assert!((a.b2 - b.b2).abs() < 1e-7);
    assert!((a.a1 - b.a1).abs() < 1e-7);
    assert!((a.a2 - b.a2).abs() < 1e-7);

    // B's delay line must be non-zero (precondition for the
    // test to be meaningful).
    assert!(b.x1.abs() + b.x2.abs() + b.y1.abs() + b.y2.abs() > 0.0);

    // Drive A from zero-state and B from its preserved state
    // with the same Dirac input; outputs should differ because
    // of B's retained state. This confirms `set_bandpass_0db`
    // actually preserves the delay line instead of resetting
    // it (which would make a and b produce identical output).
    let a_out = a.process(1.0);
    let b_out = b.process(1.0);
    assert!(
        (a_out - b_out).abs() > 1e-6,
        "delay line was reset by set_bandpass_0db: a_out={a_out} b_out={b_out}"
    );
}
