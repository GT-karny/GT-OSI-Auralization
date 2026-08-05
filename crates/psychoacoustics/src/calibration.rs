//! Absolute-level calibration for standard-compliant psychoacoustic
//! analysis (work item **B2**).
//!
//! # Why a calibration constant is needed at all
//!
//! The proxies in the crate root ([`crate::analyze`]) are scale-free:
//! they only ever get compared against another measurement taken the
//! same way, so "what dB SPL is full scale?" never comes up.
//!
//! ISO 532-1 loudness, DIN 45692 sharpness and Daniel–Weber roughness
//! are **not** scale-free. They take a signal in **pascals** and model
//! the ear's level-dependent behaviour:
//!
//! - loudness is by definition a level-dependent quantity;
//! - DIN 45692 sharpness normalizes the weighted specific-loudness
//!   integral by the *total* loudness, and the specific-loudness
//!   pattern itself changes shape with level;
//! - roughness is level-dependent too, though weakly — roughly a
//!   factor of 3 per 40 dB (see §2.3 of
//!   `docs/investigations/noise-graininess-target-values.md`).
//!
//! So before the synthesized output can be handed to MOSQITO, the
//! project has to declare **what sound pressure level a full-scale
//! (±1.0) sample corresponds to**. That declaration is
//! [`FULL_SCALE_DB_SPL`].
//!
//! # Do not move this constant during an A/B comparison
//!
//! Changing [`FULL_SCALE_DB_SPL`] moves *every* MOSQITO number for
//! *every* condition at once. A W-item A/B (`--noise-mode white` vs.
//! `lfn`, `--wind-lpf-mode legacy` vs. `steep`, …) is only readable if
//! the calibration is held fixed across both legs. Treat this constant
//! as frozen unless you are deliberately re-calibrating, and re-run the
//! whole condition matrix when you do.

/// Sound pressure level, in dB SPL, that a full-scale (amplitude 1.0)
/// sample of this project's synthesized output is declared to
/// represent.
///
/// # ⚠ This is an ASSUMED value, not a measurement
///
/// Nobody has measured this vehicle's cabin. The number comes from the
/// following chain, and every link in it is soft:
///
/// 1. UNECE WP.29/GRB-61-01e ("A noise label for motor vehicles") is
///    reported to state that at **100 km/h steady cruise essentially
///    all passenger cars are at or below 71 dB(A)** in the cabin.
///    **The primary PDF could not be retrieved** — this is a
///    *secondary* source (a search-result summary), recorded as
///    unverified in §2.1 / the appendix of
///    `docs/investigations/noise-graininess-target-values.md`.
/// 2. From that ceiling, **68 dB(A)** was *assumed* for the reference
///    condition, as a "reasonably quiet modern car" sitting a few dB
///    under the stated upper bound. **This is a guess, not data.**
/// 3. The reference condition itself (below) was then synthesized, its
///    A-weighted RMS measured in dBFS, and this constant set so that
///    the two agree.
///
/// Consequently: absolute acum / asper / sone values derived from this
/// constant carry the uncertainty of step 2 (call it ±3 dB at least).
/// They are useful as an **order-of-magnitude anchor** against the
/// published literature — "is our roughness 0.2 asper or 2 asper?" —
/// and not as a claim of absolute accuracy.
///
/// # Reference condition
///
/// ```text
/// source        = mix (engine + road + wind through the master limiter)
/// speed         = 27.8 m/s  (100 km/h)
/// rpm           = 2000      (top-gear cruise)
/// load          = 0.25      (light, steady throttle)
/// wind-lpf-mode = steep     (current default)
/// noise-mode    = lfn       (current default)
/// limiter       = W3 default (smoothed attack, L/R linked)
/// sample-rate   = 48000, seconds = 5
/// assumed level = 68.0 dB(A)
/// ```
///
/// # Re-deriving it
///
/// ```text
/// cargo run -p app --bin psychoacoustics_test -- \
///     --source mix --speed 27.8 --rpm 2000 --load 0.25 --seconds 5 --calibrate
/// ```
///
/// `--calibrate` prints the measured A-weighted dBFS of the buffer and
/// the `FULL_SCALE_DB_SPL` implied by [`REFERENCE_CONDITION_DB_A`],
/// i.e. [`full_scale_db_spl_for`]. Paste the printed value here.
///
/// The current value was derived on 2026-08-06 from that run:
/// the reference buffer measured **-20.03 dBFS(A)**, so
/// `68.0 - (-20.03) = 88.03`.
pub const FULL_SCALE_DB_SPL: f32 = 88.03;

/// The assumed in-cabin A-weighted level of the reference condition
/// (100 km/h cruise, `source=mix`), in dB(A).
///
/// See [`FULL_SCALE_DB_SPL`] — **this is an assumption derived from a
/// secondary source, not a measurement of any real vehicle.**
pub const REFERENCE_CONDITION_DB_A: f32 = 68.0;

/// Reference sound pressure for dB SPL, 20 µPa.
pub const P_REF_PA: f32 = 20e-6;

/// A-weighted level of `signal` in **dBFS**, referenced to an RMS of
/// 1.0 — the convention the §3.3 calibration arithmetic of
/// `docs/investigations/noise-graininess-target-values.md` assumes:
///
/// ```text
/// L_dBFS = 20 * log10(a_weighted_rms(x))
/// ```
///
/// (Note this is *not* the "0 dBFS = full-scale sine" convention, under
/// which a unit sine reads 0 rather than -3.01 dB. The +3 dB offset
/// would land straight in [`FULL_SCALE_DB_SPL`], so the two sides of
/// the calibration must agree; both use RMS-referenced dBFS.)
///
/// Returns [`f32::NEG_INFINITY`] for a silent buffer.
pub fn a_weighted_dbfs(signal: &[f32], sample_rate: f32) -> f32 {
    let rms = crate::a_weighted_rms(signal, sample_rate);
    if rms <= 0.0 {
        return f32::NEG_INFINITY;
    }
    20.0 * rms.log10()
}

/// The `FULL_SCALE_DB_SPL` implied by declaring that a buffer whose
/// A-weighted level is `measured_dbfs` "should be" `target_db_a` dB(A):
///
/// ```text
/// FULL_SCALE_DB_SPL = target_db_a - measured_dbfs
/// ```
pub fn full_scale_db_spl_for(target_db_a: f32, measured_dbfs: f32) -> f32 {
    target_db_a - measured_dbfs
}

/// Linear factor that converts a normalized sample value (±1.0
/// full scale) into pascals under [`FULL_SCALE_DB_SPL`]:
///
/// ```text
/// p[Pa] = x * 20e-6 * 10^(FULL_SCALE_DB_SPL / 20)
/// ```
///
/// The Python side (`tools/psychoacoustics/mosqito_analyze.py`) applies
/// the same formula before handing the buffer to MOSQITO; this function
/// exists so the Rust side can report the factor it wrote into each
/// WAV's sidecar manifest.
pub fn full_scale_to_pascals() -> f32 {
    P_REF_PA * 10f32.powf(FULL_SCALE_DB_SPL / 20.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_scale_db_spl_matches_the_reference_condition_measurement() {
        // The reference condition (mix, 27.8 m/s, 2000 rpm, load 0.25,
        // 5 s) measured -20.03 dBFS(A); declaring it to be 68 dB(A)
        // implies the FULL_SCALE_DB_SPL currently committed. This test
        // is a tripwire: it fails if someone edits the constant without
        // re-running the calibration, which would silently invalidate
        // every absolute acum/asper/sone number in §7 of the
        // target-values doc.
        let implied = full_scale_db_spl_for(REFERENCE_CONDITION_DB_A, -20.03);
        assert!(
            (implied - FULL_SCALE_DB_SPL).abs() < 0.01,
            "FULL_SCALE_DB_SPL={FULL_SCALE_DB_SPL} but the recorded reference \
             measurement implies {implied} — re-run `--calibrate` and update both"
        );
    }

    #[test]
    fn a_weighted_dbfs_of_a_1khz_unit_sine_is_about_minus_3_db() {
        // A-weighting is 0 dB at 1 kHz by definition, so an
        // amplitude-1.0 sine reads its plain RMS, 1/sqrt(2) ≈ -3.01 dBFS.
        let sr = 48_000.0f32;
        let n = 48_000;
        let sine: Vec<f32> = (0..n)
            .map(|i| (2.0 * std::f32::consts::PI * 1000.0 * i as f32 / sr).sin())
            .collect();
        let dbfs = a_weighted_dbfs(&sine, sr);
        assert!(
            (dbfs - (-3.01)).abs() < 0.3,
            "expected ≈ -3.01 dBFS for a unit 1 kHz sine, got {dbfs}"
        );
    }

    #[test]
    fn silence_reads_as_negative_infinity_rather_than_nan() {
        let silence = vec![0.0f32; 1024];
        assert_eq!(a_weighted_dbfs(&silence, 48_000.0), f32::NEG_INFINITY);
    }

    #[test]
    fn pascal_conversion_matches_the_documented_formula() {
        let expected = 20e-6 * 10f32.powf(FULL_SCALE_DB_SPL / 20.0);
        assert!((full_scale_to_pascals() - expected).abs() < 1e-9);
    }
}
