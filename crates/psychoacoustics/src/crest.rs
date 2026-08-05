//! Crest-factor measurement (work item **CF-1**).
//!
//! `docs/investigations/engine-sound-visceral-heft-crest-factor.md` §1
//! cites **two different** crest-factor criteria, and they are not
//! interchangeable. This module implements both explicitly so that a
//! measurement can never be silently compared against the wrong bar:
//!
//! | criterion | definition here | literature |
//! |---|---|---|
//! | **sustained** 12–18 dB | `20·log10(peak / rms)` over the **whole** analysis buffer | Wikipedia "Crest factor" signal-class table (speech ≈ 12 dB, unprocessed drums 16–18 dB), quoted in §1.1 |
//! | **instantaneous** ≥ 15 dB | `20·log10(peak_w / rms_w)` inside a short window `w`, then a distribution over all windows | Starck & Pekkarinen, *Applied Acoustics* 20(4):263–274, 1987 |
//!
//! The sustained figure divides the single loudest sample in the whole
//! recording by the recording's overall RMS, so it says "how peaky is
//! this signal *as a whole*". The instantaneous figure asks the same
//! question **repeatedly, over a short interval**, and the
//! load-bearing statistic Starck & Pekkarinen derive from it is
//! **F15 — the percentage of measurement time during which the peak
//! exceeds the RMS by ≥ 15 dB**. A signal can easily clear 15 dB
//! sustained (one big bang in an otherwise quiet minute) while having
//! F15 ≈ 0, and vice versa.
//!
//! # Which one did an earlier measurement use?
//!
//! [`sustained_crest_factor_db`] is the *whole-buffer, unweighted*
//! definition. That is the one
//! `powertrain::tests::phase9_output_clears_impulsive_crest_factor_floor`
//! has always computed, and therefore the one the rpm figures recorded
//! in `docs/investigations/engine-order-am-roughness-t3.md` §8.5 refer
//! to — despite that test's comment invoking the Starck & Pekkarinen
//! ≥ 15 dB *instantaneous* threshold. See §12 of that document.
//!
//! # A-weighting
//!
//! §1.1's "sustained band-A-weighted crest factor" is A-weighted; the
//! Starck & Pekkarinen definition is A-weighted peak minus A-weighted
//! RMS. [`a_weighted_signal`] produces the weighted time series so
//! either statistic can be taken on it.
//!
//! **The weighting is FFT-domain and therefore circular** — it wraps
//! the end of the buffer onto the beginning, which can plant a
//! spurious transient at both edges. Callers should synthesize guard
//! samples, weight the whole thing, and trim the guard off before
//! measuring; see [`a_weighted_signal`]'s docs.
//!
//! # Real-time contract
//!
//! Offline only, like the rest of this crate. Everything here
//! allocates.

/// Starck & Pekkarinen (1987) industrial-impulsiveness threshold, in
/// dB: an **instantaneous** crest factor at or above this is classed as
/// impulsive, and their F15 statistic is the fraction of time spent
/// there. Not a bar for the sustained whole-buffer figure.
pub const IMPULSIVE_INSTANTANEOUS_CREST_DB: f32 = 15.0;

/// Target range for the **sustained** (whole-buffer) A-weighted crest
/// factor of a realistic in-cabin engine recording, in dB — "between
/// speech-like and drum-like",
/// `docs/investigations/engine-sound-visceral-heft-crest-factor.md`
/// §1.1 / Question 1's actionable finding.
pub const SUSTAINED_CREST_TARGET_DB: (f32, f32) = (12.0, 18.0);

/// Default short-window length for the instantaneous statistic, in
/// seconds. 50 ms is a round number near the IEC 61672 "impulse"
/// time weighting (35 ms) and is long enough that a window is not
/// dominated by a single sample of an individual firing.
///
/// Note this is a **fixed** time, deliberately: the literature metric
/// is defined on a fixed averaging interval, not a rev-synchronous
/// one. The consequence is that a window holds ~1.9 firings at 800 rpm
/// but ~15 firings at 6500 rpm (I4), which is itself part of what the
/// measurement is meant to expose.
pub const DEFAULT_WINDOW_S: f32 = 0.050;

/// Default hop between successive instantaneous windows, in seconds
/// (75 % overlap at [`DEFAULT_WINDOW_S`]).
pub const DEFAULT_HOP_S: f32 = 0.0125;

/// Both crest-factor statistics for one buffer, plus the peak/RMS they
/// were derived from.
///
/// Every dB field is `20·log10(peak/rms)`. `f32::NEG_INFINITY` is
/// returned for a silent buffer rather than `NaN`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrestReport {
    /// **Sustained** crest factor: whole-buffer peak over whole-buffer
    /// RMS, in dB. Compare against [`SUSTAINED_CREST_TARGET_DB`].
    pub sustained_db: f32,
    /// Largest **instantaneous** (per-window) crest factor over the
    /// buffer, in dB.
    pub instantaneous_max_db: f32,
    /// 95th-percentile instantaneous crest factor, in dB. Less
    /// sensitive than the max to a single lucky window.
    pub instantaneous_p95_db: f32,
    /// Median instantaneous crest factor, in dB — the "typical window"
    /// figure. This is the one that should be read as "how impulsive
    /// does this sound moment to moment".
    pub instantaneous_median_db: f32,
    /// **F15**: percentage of windows whose instantaneous crest factor
    /// is at or above [`IMPULSIVE_INSTANTANEOUS_CREST_DB`]. Starck &
    /// Pekkarinen's "fraction of time the signal sounds impulsive".
    pub f15_percent: f32,
    /// Number of windows the instantaneous statistics were taken over.
    pub window_count: usize,
    /// Whole-buffer peak `max|x|`.
    pub peak: f32,
    /// Whole-buffer RMS.
    pub rms: f32,
}

/// Whole-buffer (**sustained**) crest factor in dB: the single largest
/// `|x|` in the buffer over the buffer's RMS.
///
/// Returns [`f32::NEG_INFINITY`] for a silent (or empty) buffer.
pub fn sustained_crest_factor_db(signal: &[f32]) -> f32 {
    let peak = peak_abs(signal);
    let rms = rms(signal);
    crest_db(peak, rms)
}

/// A-weighted copy of `signal`, in the time domain.
///
/// Same IEC 61672 curve and same FFT-domain method
/// [`crate::a_weighted_rms`] uses — that function is exactly
/// `rms(a_weighted_signal(..))` — exposed here because the crest
/// statistics need the weighted *waveform*, not just its RMS.
///
/// # Circular-convolution caveat
///
/// Weighting in the FFT domain is a circular convolution: the filter's
/// response to the end of the buffer wraps around onto the start.
/// For a steady-state buffer whose two ends do not match, that plants
/// a discontinuity-driven transient at both edges which can dominate a
/// peak measurement. Synthesize guard samples, weight, then trim:
///
/// ```no_run
/// # use psychoacoustics::crest::{a_weighted_signal, sustained_crest_factor_db};
/// # let (buf, sr, guard): (Vec<f32>, f32, usize) = (vec![], 48_000.0, 4_800);
/// let weighted = a_weighted_signal(&buf, sr);
/// let trimmed = &weighted[guard..weighted.len() - guard];
/// let cf = sustained_crest_factor_db(trimmed);
/// ```
pub fn a_weighted_signal(signal: &[f32], sample_rate: f32) -> Vec<f32> {
    crate::a_weight_signal(signal, sample_rate)
}

/// Full [`CrestReport`] for `signal`.
///
/// `signal` is taken as-is: pass an A-weighted, guard-trimmed buffer
/// (see [`a_weighted_signal`]) for the A-weighted variant of either
/// criterion, or the raw buffer for the broadband variant. `window_s`
/// / `hop_s` control the instantaneous statistic only; the sustained
/// figure always spans the whole buffer.
///
/// If the buffer is shorter than one window, the instantaneous fields
/// fall back to the single whole-buffer measurement (`window_count`
/// = 1).
pub fn crest_report(signal: &[f32], sample_rate: f32, window_s: f32, hop_s: f32) -> CrestReport {
    let peak = peak_abs(signal);
    let rms_all = rms(signal);
    let sustained_db = crest_db(peak, rms_all);

    let win = ((window_s * sample_rate) as usize).max(1);
    let hop = ((hop_s * sample_rate) as usize).max(1);

    let mut per_window: Vec<f32> = Vec::new();
    if signal.len() >= win {
        let mut start = 0usize;
        while start + win <= signal.len() {
            let w = &signal[start..start + win];
            per_window.push(crest_db(peak_abs(w), rms(w)));
            start += hop;
        }
    }
    if per_window.is_empty() {
        per_window.push(sustained_db);
    }

    let n = per_window.len();
    let f15 = per_window
        .iter()
        .filter(|&&v| v >= IMPULSIVE_INSTANTANEOUS_CREST_DB)
        .count();
    // Sort for the order statistics. `total_cmp` rather than
    // `partial_cmp().unwrap()` so a NEG_INFINITY window (silence
    // inside an otherwise live buffer) sorts instead of panicking.
    per_window.sort_by(f32::total_cmp);

    CrestReport {
        sustained_db,
        instantaneous_max_db: per_window[n - 1],
        instantaneous_p95_db: percentile_sorted(&per_window, 0.95),
        instantaneous_median_db: percentile_sorted(&per_window, 0.50),
        f15_percent: 100.0 * f15 as f32 / n as f32,
        window_count: n,
        peak,
        rms: rms_all,
    }
}

/// [`crest_report`] with [`DEFAULT_WINDOW_S`] / [`DEFAULT_HOP_S`].
pub fn crest_report_default(signal: &[f32], sample_rate: f32) -> CrestReport {
    crest_report(signal, sample_rate, DEFAULT_WINDOW_S, DEFAULT_HOP_S)
}

fn peak_abs(signal: &[f32]) -> f32 {
    signal.iter().fold(0.0_f32, |m, &s| m.max(s.abs()))
}

fn rms(signal: &[f32]) -> f32 {
    if signal.is_empty() {
        return 0.0;
    }
    let sum: f64 = signal.iter().map(|&s| (s as f64) * (s as f64)).sum();
    (sum / signal.len() as f64).sqrt() as f32
}

fn crest_db(peak: f32, rms: f32) -> f32 {
    if rms <= 0.0 || peak <= 0.0 {
        return f32::NEG_INFINITY;
    }
    20.0 * (peak / rms).log10()
}

/// Nearest-rank percentile of an already-ascending slice.
fn percentile_sorted(sorted: &[f32], p: f32) -> f32 {
    if sorted.is_empty() {
        return f32::NEG_INFINITY;
    }
    let idx = ((p * sorted.len() as f32).ceil() as usize).clamp(1, sorted.len()) - 1;
    sorted[idx]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::TAU;

    const SR: f32 = 48_000.0;

    #[test]
    fn sine_reads_the_textbook_3_01_db() {
        // The definitional anchor: a sine's peak/rms is sqrt(2).
        let sine: Vec<f32> = (0..48_000)
            .map(|i| (TAU * 1000.0 * i as f32 / SR).sin())
            .collect();
        let cf = sustained_crest_factor_db(&sine);
        assert!(
            (cf - 3.01).abs() < 0.05,
            "expected the textbook 3.01 dB for a sine, got {cf:.3}"
        );
    }

    #[test]
    fn sustained_and_instantaneous_disagree_on_a_single_isolated_bang() {
        // The whole point of keeping the two criteria separate. One
        // 1-sample bang in 1 s of quiet noise: the sustained figure is
        // enormous (that peak over the whole quiet recording's RMS),
        // but only the handful of windows containing the bang are
        // impulsive, so F15 stays small.
        let n = SR as usize;
        let mut buf: Vec<f32> = (0..n)
            .map(|i| 0.01 * (TAU * 500.0 * i as f32 / SR).sin())
            .collect();
        buf[n / 2] = 1.0;

        let rep = crest_report_default(&buf, SR);
        assert!(
            rep.sustained_db > 40.0,
            "one full-scale sample over a -40 dB bed should read huge, got {:.2}",
            rep.sustained_db
        );
        assert!(
            rep.instantaneous_median_db < 10.0,
            "the typical window contains no bang and should stay sine-like, got {:.2}",
            rep.instantaneous_median_db
        );
        // 50 ms windows hopping 12.5 ms: exactly 4 of them straddle
        // any given sample, out of ~79 windows -> a few percent.
        assert!(
            rep.f15_percent > 0.0 && rep.f15_percent < 20.0,
            "F15 should be small but nonzero for one isolated bang, got {:.2}%",
            rep.f15_percent
        );
    }

    #[test]
    fn a_weighted_signal_rms_matches_a_weighted_rms() {
        // `a_weighted_rms` is documented as `rms(a_weighted_signal(..))`;
        // this pins that the refactor kept them the same function.
        let noise: Vec<f32> = (0..8192)
            .map(|i| ((i as f32 * 12.9898).sin() * 43758.545).fract() * 2.0 - 1.0)
            .collect();
        let via_signal = rms(&a_weighted_signal(&noise, SR));
        let direct = crate::a_weighted_rms(&noise, SR);
        assert!(
            (via_signal - direct).abs() <= 1e-6 * direct.abs().max(1e-6),
            "a_weighted_signal rms {via_signal} != a_weighted_rms {direct}"
        );
    }

    #[test]
    fn silence_reads_as_negative_infinity_rather_than_nan() {
        let rep = crest_report_default(&vec![0.0f32; 4096], SR);
        assert_eq!(rep.sustained_db, f32::NEG_INFINITY);
        assert_eq!(rep.instantaneous_median_db, f32::NEG_INFINITY);
        assert_eq!(rep.f15_percent, 0.0);
    }

    #[test]
    fn percentile_is_nearest_rank() {
        let v = [1.0f32, 2.0, 3.0, 4.0, 5.0];
        assert_eq!(percentile_sorted(&v, 0.5), 3.0);
        assert_eq!(percentile_sorted(&v, 0.95), 5.0);
        assert_eq!(percentile_sorted(&v, 0.0), 1.0);
    }
}
