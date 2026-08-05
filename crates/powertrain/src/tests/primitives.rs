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

// ---- W2: Oversampler4x (waveshaper anti-aliasing) ----------------
//
// docs/investigations/noise-graininess-roughness-sharpness.md §4.4(a)
// / §5.2. `Oversampler4x` wraps a memoryless shaper at 4x the caller's
// rate via a cascade of half-band FIR up/down-sampling stages. These
// tests check the two properties the rest of the codebase leans on:
// low-frequency content survives near-unity gain (so it is safe to
// drop into an existing signal chain), and running a saturating
// shaper at 4x measurably reduces energy that direct (1x) processing
// aliases down to an inharmonic bin.

/// A signal well inside the passband (1 kHz, far below the ~12 kHz
/// half-band cutoff of the innermost stage) should come out the
/// identity-shaped oversampler at close to unity gain. This is a
/// sanity check on the FIR design itself (windowed-sinc, DC-
/// renormalized) independent of the aliasing question the next test
/// covers.
#[test]
fn oversampler_passes_low_frequency_content_near_unity_gain() {
    let f0 = 1000.0_f32;
    let amp = 0.7_f32;
    let n = SR as usize; // 1 s — long enough for a precise DFT bin

    let mut os = Oversampler4x::new(31);
    let mut input = Vec::with_capacity(n);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f32 / SR;
        let x = (TAU * f0 * t).sin() * amp;
        input.push(x);
        out.push(os.process(x, |v| v));
    }

    // Discard the FIR warm-up region (a few filter lengths) before
    // measuring — the startup transient is not part of the steady-
    // state gain being checked here. Compare against `bin_magnitude`
    // of the *input* itself (rather than the raw `amp` constant) so
    // the test does not depend on `bin_magnitude`'s particular DFT
    // normalization convention — only on the oversampler leaving the
    // 1 kHz bin's magnitude unchanged relative to the input.
    let steady_in = &input[2000..];
    let steady_out = &out[2000..];
    let mag_in = bin_magnitude(steady_in, f0, SR);
    let mag_out = bin_magnitude(steady_out, f0, SR);
    let ratio = mag_out / mag_in;
    assert!(
        ratio > 0.9 && ratio < 1.1,
        "identity-shaped oversampler is not unity gain at 1 kHz: in={mag_in:.4} out={mag_out:.4} ratio={ratio:.4}"
    );
}

/// The core W2 acceptance check: driving a saturating waveshaper hard
/// enough to generate high-order harmonics, some of those harmonics
/// sit above Nyquist and fold back as an *inharmonic* alias when the
/// shaper runs directly at 48 kHz. Running the same shaper through
/// `Oversampler4x` should leave much less energy at that alias bin.
///
/// Fundamental 5300 Hz; the 5th harmonic (26500 Hz) is above Nyquist
/// (24000 Hz) and aliases to `48000 - 26500 = 21500 Hz`, which is not
/// an integer multiple of 5300 Hz (21500 / 5300 ≈ 4.06) — so any
/// energy measured there is alias, not legitimate harmonic content.
#[test]
fn oversampled_waveshaper_reduces_aliased_energy() {
    let f0 = 5300.0_f32;
    let amp = 6.0_f32; // large enough to drive `sat_drive=0.25` tanh into saturation
    let sat_drive = 0.25_f32;
    let n = SR as usize;
    let alias_freq = SR - 5.0 * f0; // 21500 Hz

    let shape = |v: f32| asymmetric_tanh(v * sat_drive, sat_drive) / sat_drive;

    let mut direct = Vec::with_capacity(n);
    let mut oversampled = Vec::with_capacity(n);
    let mut os = Oversampler4x::new(31);
    for i in 0..n {
        let t = i as f32 / SR;
        let x = (TAU * f0 * t).sin() * amp;
        direct.push(shape(x));
        oversampled.push(os.process(x, |v| asymmetric_tanh(v * sat_drive, sat_drive) / sat_drive));
    }

    let direct_alias = bin_magnitude(&direct, alias_freq, SR);
    let os_alias = bin_magnitude(&oversampled, alias_freq, SR);

    assert!(
        direct_alias > 1e-4,
        "test setup produced no measurable alias to begin with: direct_alias={direct_alias:.6}"
    );
    assert!(
        os_alias < direct_alias * 0.5,
        "oversampling did not meaningfully reduce aliased energy: direct={direct_alias:.6} os={os_alias:.6}"
    );
}

/// Empirical group delay of the full 4x-oversampling cascade (2
/// half-band interpolation stages + 2 half-band decimation stages),
/// measured directly from an impulse response rather than derived
/// analytically, since it is the number that matters for judging
/// phase impact on the rest of the mix (W2 constraint in
/// `noise-graininess-work-items.md`). With an identity shaper the
/// output should be (to FIR-ripple precision) a scaled, delayed copy
/// of a unit impulse; the sample index of the output peak is the
/// group delay in samples.
#[test]
fn oversampler_group_delay_is_small_and_stable() {
    let mut os = Oversampler4x::new(31);
    let n = 256;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let x = if i == 0 { 1.0_f32 } else { 0.0_f32 };
        out.push(os.process(x, |v| v));
    }
    let (peak_idx, &peak_val) = out
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.abs().partial_cmp(&b.1.abs()).unwrap())
        .unwrap();
    // Four cascaded 31-tap linear-phase half-band stages contribute a
    // fixed, small number of samples of group delay — nowhere near
    // the tens-of-ms territory that would need compensating against
    // other signal paths. 40 samples (~0.83 ms at 48 kHz) is a loose
    // upper bound that still clearly fails if a future change (e.g.
    // a much longer FIR) silently reintroduces a large delay.
    assert!(
        peak_idx < 40,
        "oversampler group delay is larger than expected: peak at sample {peak_idx} (value {peak_val:.4})"
    );
    assert!(
        peak_val.abs() > 0.1,
        "impulse response peak is unexpectedly small: {peak_val:.4}"
    );
}
