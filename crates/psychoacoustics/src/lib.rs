//! Offline psychoacoustic measurement proxies (roughness, sharpness,
//! fluctuation strength, and a Zwicker-style annoyance combination).
//!
//! # Why this crate exists
//!
//! `docs/investigations/noise-graininess-roughness-sharpness.md` (§1, §6)
//! identifies that the subjective "grainy / harsh" complaint about the
//! synthesized cabin noise decomposes into two *independent* quantities:
//!
//! - **Sharpness (S)** — a spectral-centroid-like brightness measure.
//!   A plain lowpass filter reduces this.
//! - **Roughness (R)** — driven by amplitude-envelope modulation in the
//!   15–300 Hz band (peaking around 70 Hz). A lowpass filter does
//!   **not** meaningfully reduce this, because band-limited Gaussian
//!   noise carries envelope fluctuation across that whole range by
//!   construction (see §2 of the investigation doc).
//!
//! Tuning by ear alone conflates these two axes: turning down a
//! lowpass cutoff *feels* like it reduced "grain" because sharpness
//! dropped, while roughness — the actual grain/rasp — is untouched.
//! This module gives a cheap numeric handle on both axes (plus
//! fluctuation strength and a combined annoyance score) so that later
//! work items (LFN tables, wind spectral tilt, limiter smoothing, …)
//! can be judged by "did R drop while S stayed put?" instead of by ear.
//!
//! # These are NOT standard-compliant psychoacoustic metrics
//!
//! **This module does not implement ISO 532-1/2, ECMA-418-2, or any
//! other calibrated loudness/roughness/sharpness standard.** It
//! implements the simplified, FFT-only proxies described in
//! Goswami (2025), "Automotive Sound Quality for EVs: Psychoacoustic
//! Metrics with Reproducible AI/ML Baselines", arXiv:2509.16901 §4,
//! as transcribed in the investigation doc's §6 table:
//!
//! | quantity | proxy used here |
//! |---|---|
//! | roughness R | Hilbert envelope → 15–300 Hz bandpass → RMS |
//! | sharpness S | spectral centroid / 1000 (≈ acum) |
//! | fluctuation strength F | envelope → 20 Hz lowpass → variance |
//! | loudness stand-in N | A-weighted RMS (see note below) |
//! | annoyance PA | `N · [1 + √((S−S₀)² + (R−R₀)² + (F−F₀)²) / 3]` |
//!
//! **Loudness substitution**: a real Zwicker/ISO 532 loudness model
//! (critical-band excitation integrated with the Zwicker loudness
//! function) is out of scope for a first measurement harness. `N` is
//! instead approximated by the **A-weighted RMS** of the signal, which
//! is a standard, well-understood "roughly how loud does this sound to
//! a human" proxy on its own (IEC 61672 A-weighting curve). This is
//! called out here and at the `loudness_proxy` field/function because
//! it is easy to mistake for a calibrated loudness (phon/sone) value.
//!
//! The annoyance formula reproduced above is also the *simplified*
//! version given in the investigation doc, not the full textbook
//! Zwicker PA formula (which uses `N5`, `ωS`, `ωFR` weighting terms
//! tuned against listening-test data). `S0`/`R0`/`F0` are a caller
//! supplied reference/baseline point (defaulting to zero), not a
//! calibrated "just noticeable annoyance" threshold.
//!
//! **Consequently: only use these numbers for relative, within-project
//! A/B comparisons** (e.g. "LFN table vs. white noise", "before/after
//! wind cutoff fix"). Never compare an absolute S/R/F/PA value produced
//! here against a published ISO 532-1/2 or ECMA-418-2 number — the
//! scales are not calibrated to match.
//!
//! # Real-time contract
//!
//! Everything in this crate allocates (FFT buffers, `Vec<f32>`
//! intermediates) and is meant to run **offline**, on a captured buffer
//! of synthesized audio — never inside an RT audio callback. Nothing
//! here should be called from any crate's `tick()` hot path.

pub mod calibration;
pub mod crest;

use rustfft::num_complex::Complex32;
use rustfft::FftPlanner;

/// Roughness sensitivity band (Hz). Per Takada (2019) / Zwicker-Fastl,
/// roughness sensation lives in 15–300 Hz envelope modulation, peaking
/// near 70 Hz for carriers above ~2 kHz.
const ROUGHNESS_BAND_HZ: (f32, f32) = (15.0, 300.0);

/// Fluctuation-strength lowpass cutoff (Hz). Fluctuation strength is
/// driven by envelope modulation at or below ~20 Hz, peaking near 4 Hz.
const FLUCTUATION_CUTOFF_HZ: f32 = 20.0;

/// Reference point for the simplified Zwicker-style annoyance
/// combination, `PA = N·[1 + √((S−S₀)²+(R−R₀)²+(F−F₀)²)/3]`.
///
/// This is **not** a calibrated "just noticeable" threshold from any
/// standard — it is simply the baseline that S/R/F are measured
/// *against* for a given comparison. Defaults to the origin (0,0,0),
/// i.e. plain Euclidean distance of the raw (S,R,F) point from zero.
/// Callers doing a before/after comparison will usually want to pass
/// the "before" measurement's (S,R,F) as the reference so that PA
/// reads as "distance moved away from the baseline".
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnnoyanceReference {
    pub s0: f32,
    pub r0: f32,
    pub f0: f32,
}

impl Default for AnnoyanceReference {
    fn default() -> Self {
        Self {
            s0: 0.0,
            r0: 0.0,
            f0: 0.0,
        }
    }
}

/// Full set of proxy measurements for one signal buffer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnalysisResult {
    /// Roughness proxy R: RMS of the Hilbert envelope after a
    /// 15–300 Hz bandpass. Dimensionless (not asper); only meaningful
    /// relative to another measurement taken the same way.
    pub roughness: f32,
    /// Sharpness proxy S: spectral centroid (Hz) / 1000, i.e. "≈ acum".
    pub sharpness: f32,
    /// Fluctuation-strength proxy F: variance of the Hilbert envelope
    /// after a 20 Hz lowpass. Dimensionless (not vacil).
    pub fluctuation: f32,
    /// Loudness stand-in N: A-weighted RMS of the signal (see module
    /// docs — this is a substitute for a real loudness model, not a
    /// calibrated sone/phon value).
    pub loudness_proxy: f32,
    /// Simplified Zwicker-style psychoacoustic annoyance combination,
    /// computed against the `AnnoyanceReference` passed to
    /// [`analyze_with_reference`] (or the origin, for [`analyze`]).
    pub annoyance: f32,
}

/// Analyze `signal` (a single-channel buffer sampled at `sample_rate`
/// Hz) and return the R/S/F/PA proxies, using the origin (0,0,0) as
/// the annoyance reference point.
///
/// `signal` should span at least a few hundred milliseconds so that
/// the 15 Hz high edge of the roughness band and the 20 Hz fluctuation
/// cutoff have enough low-frequency resolution to be meaningful; 1–3 s
/// is a good default for offline analysis.
pub fn analyze(signal: &[f32], sample_rate: f32) -> AnalysisResult {
    analyze_with_reference(signal, sample_rate, AnnoyanceReference::default())
}

/// Same as [`analyze`], but computes the annoyance term against an
/// explicit baseline `reference` point instead of the origin.
pub fn analyze_with_reference(
    signal: &[f32],
    sample_rate: f32,
    reference: AnnoyanceReference,
) -> AnalysisResult {
    let roughness = roughness_proxy(signal, sample_rate);
    let sharpness = sharpness_proxy(signal, sample_rate);
    let fluctuation = fluctuation_proxy(signal, sample_rate);
    let loudness_proxy = a_weighted_rms(signal, sample_rate);
    let annoyance =
        psychoacoustic_annoyance(loudness_proxy, sharpness, roughness, fluctuation, reference);
    AnalysisResult {
        roughness,
        sharpness,
        fluctuation,
        loudness_proxy,
        annoyance,
    }
}

/// Roughness proxy: Hilbert envelope of `signal`, bandpassed to
/// 15–300 Hz, RMS of the result.
///
/// A steady-envelope signal (no AM in the roughness band) yields a
/// value near zero; a signal with strong ~70 Hz amplitude modulation
/// yields a clearly larger value.
pub fn roughness_proxy(signal: &[f32], sample_rate: f32) -> f32 {
    let envelope = hilbert_envelope(signal);
    let (lo, hi) = ROUGHNESS_BAND_HZ;
    let band = fft_bandpass(&envelope, sample_rate, lo, hi);
    rms(&band)
}

/// Sharpness proxy: spectral centroid of `signal` in Hz, divided by
/// 1000 (so a bright, treble-heavy signal reads "≈ acum"-ish, per the
/// arXiv:2509.16901 simplified proxy).
pub fn sharpness_proxy(signal: &[f32], sample_rate: f32) -> f32 {
    let n = signal.len();
    if n == 0 {
        return 0.0;
    }
    let spectrum = fft_forward(signal);
    let bin_hz = sample_rate / n as f32;
    let half = n / 2;

    let mut weighted_sum = 0.0f64;
    let mut magnitude_sum = 0.0f64;
    for (k, bin) in spectrum.iter().enumerate().take(half + 1) {
        let magnitude = bin.norm() as f64;
        let freq_hz = k as f64 * bin_hz as f64;
        weighted_sum += freq_hz * magnitude;
        magnitude_sum += magnitude;
    }
    if magnitude_sum <= 0.0 {
        return 0.0;
    }
    ((weighted_sum / magnitude_sum) / 1000.0) as f32
}

/// Fluctuation-strength proxy: Hilbert envelope of `signal`, lowpassed
/// to 20 Hz, variance of the result.
pub fn fluctuation_proxy(signal: &[f32], sample_rate: f32) -> f32 {
    let envelope = hilbert_envelope(signal);
    let low = fft_lowpass(&envelope, sample_rate, FLUCTUATION_CUTOFF_HZ);
    variance(&low)
}

/// Simplified Zwicker-style annoyance combination:
/// `PA = N · [1 + √((S−S₀)² + (R−R₀)² + (F−F₀)²) / 3]`.
///
/// See the module docs for why `n` here is an A-weighted-RMS loudness
/// stand-in rather than a calibrated loudness, and why this is the
/// simplified (not textbook) PA formula.
pub fn psychoacoustic_annoyance(
    n: f32,
    s: f32,
    r: f32,
    f: f32,
    reference: AnnoyanceReference,
) -> f32 {
    let ds = s - reference.s0;
    let dr = r - reference.r0;
    let df = f - reference.f0;
    let distance = (ds * ds + dr * dr + df * df).sqrt();
    n * (1.0 + distance / 3.0)
}

/// A-weighted RMS of `signal`, used as a stand-in for loudness `N`
/// (see module docs). A-weighting is applied in the frequency domain
/// (multiply the spectrum by the IEC 61672 A-weighting linear gain,
/// then inverse-FFT and take RMS in the time domain) since this
/// module already has an FFT plumbed in for the other proxies.
pub fn a_weighted_rms(signal: &[f32], sample_rate: f32) -> f32 {
    rms(&a_weight_signal(signal, sample_rate))
}

/// A-weighted copy of `signal` in the time domain — the intermediate
/// [`a_weighted_rms`] takes the RMS of. Exposed publicly (and
/// documented) as [`crate::crest::a_weighted_signal`], which the
/// crest-factor statistics need because they want the weighted
/// *waveform*, not just its RMS.
///
/// Circular: this is FFT-domain filtering, so the response to the tail
/// of the buffer wraps onto its head. See
/// [`crate::crest::a_weighted_signal`]'s docs for the guard-and-trim
/// recipe that keeps that wrap out of a peak measurement.
pub(crate) fn a_weight_signal(signal: &[f32], sample_rate: f32) -> Vec<f32> {
    let n = signal.len();
    if n == 0 {
        return Vec::new();
    }
    let mut spectrum = fft_forward(signal);
    let bin_hz = sample_rate / n as f32;
    for (k, bin) in spectrum.iter_mut().enumerate() {
        let freq_hz = bin_frequency_hz(k, n, bin_hz);
        let gain = a_weight_linear_gain(freq_hz.max(1.0));
        *bin *= gain;
    }
    ifft_real(spectrum)
}

/// IEC 61672 A-weighting curve, linear gain (not dB) at `freq_hz`.
fn a_weight_linear_gain(freq_hz: f32) -> f32 {
    let f2 = (freq_hz as f64).powi(2);
    let ra_numerator = 12194f64.powi(2) * f2 * f2;
    let ra_denominator = (f2 + 20.6f64.powi(2))
        * ((f2 + 107.7f64.powi(2)) * (f2 + 737.9f64.powi(2))).sqrt()
        * (f2 + 12194f64.powi(2));
    let ra = ra_numerator / ra_denominator;
    // Normalized so that A(1000 Hz) == 0 dB, per the standard curve.
    let a_db = 20.0 * ra.log10() + 2.00;
    10f64.powf(a_db / 20.0) as f32
}

/// Discrete-time Hilbert-transform analytic signal of a real input,
/// computed via the standard FFT method: zero the negative-frequency
/// half of the spectrum, double the positive-frequency half (except
/// DC and Nyquist), inverse-FFT.
fn analytic_signal(signal: &[f32]) -> Vec<Complex32> {
    let n = signal.len();
    if n == 0 {
        return Vec::new();
    }
    let mut spectrum = fft_forward(signal);

    // Build the standard Hilbert-transform frequency-domain
    // multiplier: DC and (if n is even) Nyquist keep weight 1, all
    // other positive frequencies get weight 2, negative frequencies
    // get weight 0.
    spectrum[0] *= 1.0;
    if n % 2 == 0 {
        let nyquist = n / 2;
        for bin in spectrum.iter_mut().take(nyquist).skip(1) {
            *bin *= 2.0;
        }
        // spectrum[nyquist] keeps weight 1.
        for bin in spectrum.iter_mut().skip(nyquist + 1) {
            *bin = Complex32::new(0.0, 0.0);
        }
    } else {
        let half = n.div_ceil(2);
        for bin in spectrum.iter_mut().take(half).skip(1) {
            *bin *= 2.0;
        }
        for bin in spectrum.iter_mut().skip(half) {
            *bin = Complex32::new(0.0, 0.0);
        }
    }

    let mut planner = FftPlanner::<f32>::new();
    let ifft = planner.plan_fft_inverse(n);
    ifft.process(&mut spectrum);
    let scale = 1.0 / n as f32;
    for bin in spectrum.iter_mut() {
        *bin *= scale;
    }
    spectrum
}

/// Hilbert envelope (instantaneous amplitude) of `signal`: the
/// magnitude of the analytic signal.
pub fn hilbert_envelope(signal: &[f32]) -> Vec<f32> {
    analytic_signal(signal).iter().map(|c| c.norm()).collect()
}

/// Forward real-to-complex FFT (via a complex FFT with zero
/// imaginary part — simplest correct approach for a general,
/// non-power-of-two buffer length).
fn fft_forward(signal: &[f32]) -> Vec<Complex32> {
    let mut buf: Vec<Complex32> = signal.iter().map(|&v| Complex32::new(v, 0.0)).collect();
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(buf.len().max(1));
    fft.process(&mut buf);
    buf
}

/// Inverse FFT, returning only the real part (imaginary part should
/// be numerically ~0 for a Hermitian-symmetric spectrum built from a
/// real-valued filtering operation on real input).
fn ifft_real(mut spectrum: Vec<Complex32>) -> Vec<f32> {
    let n = spectrum.len();
    if n == 0 {
        return Vec::new();
    }
    let mut planner = FftPlanner::<f32>::new();
    let ifft = planner.plan_fft_inverse(n);
    ifft.process(&mut spectrum);
    let scale = 1.0 / n as f32;
    spectrum.iter().map(|c| c.re * scale).collect()
}

/// Frequency (Hz) represented by FFT bin `k` of an `n`-point transform
/// with per-bin resolution `bin_hz`, folding the upper half back onto
/// negative frequencies (so e.g. bin `n-1` reads as `bin_hz`, not
/// `(n-1)*bin_hz`).
fn bin_frequency_hz(k: usize, n: usize, bin_hz: f32) -> f32 {
    if k <= n / 2 {
        k as f32 * bin_hz
    } else {
        (n - k) as f32 * bin_hz
    }
}

/// Brick-wall FFT bandpass: zero every frequency bin (positive and
/// negative) whose frequency falls outside `[lo_hz, hi_hz]`, then
/// inverse-FFT back to the time domain.
///
/// This is an offline-analysis convenience, not a designed filter —
/// brick-wall FFT filtering has ringing/leakage caveats that don't
/// matter for a relative measurement proxy but would matter for audio
/// production use.
fn fft_bandpass(signal: &[f32], sample_rate: f32, lo_hz: f32, hi_hz: f32) -> Vec<f32> {
    let n = signal.len();
    if n == 0 {
        return Vec::new();
    }
    let mut spectrum = fft_forward(signal);
    let bin_hz = sample_rate / n as f32;
    for (k, bin) in spectrum.iter_mut().enumerate() {
        let freq_hz = bin_frequency_hz(k, n, bin_hz);
        if freq_hz < lo_hz || freq_hz > hi_hz {
            *bin = Complex32::new(0.0, 0.0);
        }
    }
    ifft_real(spectrum)
}

/// Brick-wall FFT lowpass: `fft_bandpass` with a 0 Hz low edge.
fn fft_lowpass(signal: &[f32], sample_rate: f32, cutoff_hz: f32) -> Vec<f32> {
    fft_bandpass(signal, sample_rate, 0.0, cutoff_hz)
}

fn rms(signal: &[f32]) -> f32 {
    if signal.is_empty() {
        return 0.0;
    }
    let sum_sq: f64 = signal.iter().map(|&v| (v as f64) * (v as f64)).sum();
    ((sum_sq / signal.len() as f64).sqrt()) as f32
}

fn variance(signal: &[f32]) -> f32 {
    if signal.is_empty() {
        return 0.0;
    }
    let n = signal.len() as f64;
    let mean: f64 = signal.iter().map(|&v| v as f64).sum::<f64>() / n;
    let sum_sq_dev: f64 = signal
        .iter()
        .map(|&v| {
            let d = v as f64 - mean;
            d * d
        })
        .sum();
    (sum_sq_dev / n) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    const SAMPLE_RATE: f32 = 48_000.0;

    /// Tiny deterministic xorshift32 PRNG for reproducible white-noise
    /// test fixtures (test-only; not RT code, no need to reuse the
    /// per-crate copies used by wind/road/powertrain).
    struct XorShift32 {
        state: u32,
    }

    impl XorShift32 {
        fn new(seed: u32) -> Self {
            Self {
                state: if seed == 0 { 0xDEAD_BEEF } else { seed },
            }
        }

        fn next_white(&mut self) -> f32 {
            let mut x = self.state;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            self.state = x;
            (x as f32 / u32::MAX as f32) * 2.0 - 1.0
        }
    }

    /// `(1 + m·sin(2π·f_mod·t))·sin(2π·f_carrier·t)`, `duration_s`
    /// seconds at `SAMPLE_RATE`. Carrier/modulator frequencies should
    /// be chosen so that `duration_s * f` is an integer, keeping the
    /// buffer an exact whole number of cycles (avoids FFT spectral
    /// leakage confounding the comparisons below).
    fn am_signal(f_carrier: f32, f_mod: f32, depth: f32, duration_s: f32) -> Vec<f32> {
        let n = (SAMPLE_RATE * duration_s) as usize;
        (0..n)
            .map(|i| {
                let t = i as f32 / SAMPLE_RATE;
                let envelope = 1.0 + depth * (2.0 * PI * f_mod * t).sin();
                envelope * (2.0 * PI * f_carrier * t).sin()
            })
            .collect()
    }

    fn white_noise(seed: u32, duration_s: f32) -> Vec<f32> {
        let n = (SAMPLE_RATE * duration_s) as usize;
        let mut rng = XorShift32::new(seed);
        (0..n).map(|_| rng.next_white()).collect()
    }

    #[test]
    fn am_70hz_full_depth_has_much_larger_roughness_than_unmodulated() {
        // 1 kHz carrier, 70 Hz modulation, depth 1 vs depth 0 — the
        // exact reference condition from the investigation doc
        // ("1 kHz carrier, 70 Hz modulation, depth 1 == 1 asper").
        let modulated = am_signal(1000.0, 70.0, 1.0, 1.0);
        let unmodulated = am_signal(1000.0, 70.0, 0.0, 1.0);

        let r_mod = roughness_proxy(&modulated, SAMPLE_RATE);
        let r_unmod = roughness_proxy(&unmodulated, SAMPLE_RATE);

        assert!(
            r_mod > 0.2,
            "expected a clearly non-zero roughness for a fully AM-modulated tone, got {r_mod}"
        );
        assert!(
            r_unmod < r_mod * 0.05,
            "expected the unmodulated carrier's roughness to be near zero \
             relative to the modulated one, got r_unmod={r_unmod} r_mod={r_mod}"
        );
    }

    #[test]
    fn unmodulated_tone_has_near_zero_roughness() {
        let unmodulated = am_signal(1000.0, 70.0, 0.0, 1.0);
        let r = roughness_proxy(&unmodulated, SAMPLE_RATE);
        assert!(r < 0.01, "expected near-zero roughness, got {r}");
    }

    #[test]
    fn lowpass_reduces_sharpness_far_more_than_roughness() {
        // This is the central claim of investigation doc §1.1: a plain
        // lowpass moves sharpness (S) a lot but leaves roughness (R)
        // roughly where it was, because band-limited Gaussian noise
        // carries envelope fluctuation across the whole band it
        // occupies, not just at its (now-removed) high end.
        let white = white_noise(0x1234_5678, 2.0);
        let filtered = fft_lowpass(&white, SAMPLE_RATE, 2_000.0);

        let s_white = sharpness_proxy(&white, SAMPLE_RATE);
        let s_filtered = sharpness_proxy(&filtered, SAMPLE_RATE);
        let r_white = roughness_proxy(&white, SAMPLE_RATE);
        let r_filtered = roughness_proxy(&filtered, SAMPLE_RATE);

        assert!(
            s_filtered < s_white,
            "lowpass should reduce spectral centroid: s_white={s_white} s_filtered={s_filtered}"
        );
        let s_drop_ratio = (s_white - s_filtered) / s_white;
        let r_change_ratio = (r_white - r_filtered).abs() / r_white.max(1e-6);

        assert!(
            s_drop_ratio > 0.3,
            "expected sharpness to drop substantially after lowpassing, \
             s_white={s_white} s_filtered={s_filtered} drop_ratio={s_drop_ratio}"
        );
        assert!(
            r_change_ratio < s_drop_ratio,
            "expected roughness to move far less (in relative terms) than \
             sharpness did: r_white={r_white} r_filtered={r_filtered} \
             r_change_ratio={r_change_ratio} s_drop_ratio={s_drop_ratio}"
        );
    }

    #[test]
    fn fluctuation_strength_distinguishes_4hz_modulation_from_steady_tone() {
        // Fluctuation strength peaks around 4-5 Hz per the
        // investigation doc; confirm 4 Hz AM reads as clearly more
        // "fluctuating" than an unmodulated tone.
        let modulated = am_signal(1000.0, 4.0, 1.0, 2.0);
        let unmodulated = am_signal(1000.0, 4.0, 0.0, 2.0);

        let f_mod = fluctuation_proxy(&modulated, SAMPLE_RATE);
        let f_unmod = fluctuation_proxy(&unmodulated, SAMPLE_RATE);

        assert!(
            f_mod > f_unmod * 10.0,
            "expected 4 Hz AM to have far higher fluctuation strength \
             than an unmodulated tone: f_mod={f_mod} f_unmod={f_unmod}"
        );
    }

    #[test]
    fn analyze_reports_finite_annoyance_for_white_noise() {
        let white = white_noise(0xABCD_EF01, 1.0);
        let result = analyze(&white, SAMPLE_RATE);
        assert!(result.roughness.is_finite());
        assert!(result.sharpness.is_finite());
        assert!(result.fluctuation.is_finite());
        assert!(result.loudness_proxy.is_finite());
        assert!(result.annoyance.is_finite());
        assert!(result.annoyance >= 0.0);
    }
}
