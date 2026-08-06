//! CF-1 — crest factor across an rpm × load grid.
//!
//! `docs/investigations/engine-order-am-roughness-t3.md` §9.7 raised
//! this as an existing defect independent of T3: the only automated
//! crest-factor check in the codebase looked at **900 rpm alone**, so
//! the rpm/load behaviour of the metric was entirely unguarded. §12 of
//! that document is the sweep that fixed the visibility problem; this
//! file is the regression guard built from it.
//!
//! # What these tests do and do NOT assert
//!
//! They assert **the curve recorded in §12 has not degraded**. They do
//! **not** assert the literature target, because the shipped preset
//! does not currently meet it on the broadband figure — writing that
//! bar today would produce a test that fails on the first run and
//! tells nobody anything. See the `TODO(CF-2)` block below for the
//! target and what it would take to enable it.
//!
//! # Two criteria, kept apart
//!
//! `docs/investigations/engine-sound-visceral-heft-crest-factor.md` §1
//! cites two different crest-factor bars and they are not the same
//! measurement:
//!
//! - **sustained** — whole-buffer `peak/rms`; target band 12–18 dB
//!   (§1.1's signal-class table, A-weighted).
//! - **instantaneous** — short-window `peak/rms`; Starck & Pekkarinen
//!   (1987) call ≥ 15 dB impulsive, and their F15 statistic is the
//!   percentage of time spent above it.
//!
//! `psychoacoustics::crest` implements both explicitly. The figures
//! §8.5 of the T3 document reported are the **broadband, unweighted,
//! sustained** variety — that is what the pre-existing 900 rpm test
//! computed, and [`crest_factor_definition_matches_the_recorded_900_rpm_figure`]
//! pins that identification so the provenance can't drift.

use super::*;

use psychoacoustics::crest::{
    a_weighted_signal, crest_report, sustained_crest_factor_db, CrestReport, DEFAULT_HOP_S,
    DEFAULT_WINDOW_S,
};

/// Warm-up seconds discarded before the analysis buffer. Sized by the
/// slowest state in the synth — the Phase 9 idle-mod gate takes ≈ 1 s
/// to rise from a fresh detector at idle. Same value the
/// `crest_sweep` binary defaults to, so the two agree.
const WARMUP_S: f32 = 1.5;

/// Analysis buffer length. Shorter than `crest_sweep`'s 2 s default to
/// keep the suite quick; the *sustained* figure is a running maximum
/// and therefore creeps upward with buffer length (≈ +0.2 dB from 0.5 s
/// to 8 s — measured, see §12), so this constant is load-bearing for
/// the recorded numbers and must not be changed without re-recording
/// [`RECORDED`].
const ANALYSIS_S: f32 = 1.0;

/// Extra audio synthesized on each side of the analysis buffer and
/// trimmed after A-weighting, so the FFT-domain weighting's circular
/// wrap-around cannot plant a spurious peak at an edge. See
/// `psychoacoustics::crest::a_weighted_signal`.
const GUARD_S: f32 = 0.1;

/// One measured grid point.
struct Measured {
    broadband: CrestReport,
    a_weighted: CrestReport,
}

/// Synthesize `(rpm, load)` from a fresh synth built on `cfg` and
/// return both weightings of both criteria.
fn measure(cfg: IceConfig, rpm: f32, load: f32) -> Measured {
    let mut synth = IceAdditiveSynth::new(cfg, SR);
    for _ in 0..((SR * WARMUP_S) as usize) {
        synth.tick(rpm, load);
    }
    let guard_n = (SR * GUARD_S) as usize;
    let core_n = (SR * ANALYSIS_S) as usize;
    let padded: Vec<f32> = (0..core_n + 2 * guard_n)
        .map(|_| synth.tick(rpm, load))
        .collect();

    let weighted = a_weighted_signal(&padded, SR);
    let core = &padded[guard_n..guard_n + core_n];
    let core_a = &weighted[guard_n..guard_n + core_n];

    Measured {
        broadband: crest_report(core, SR, DEFAULT_WINDOW_S, DEFAULT_HOP_S),
        a_weighted: crest_report(core_a, SR, DEFAULT_WINDOW_S, DEFAULT_HOP_S),
    }
}

/// The recorded curve: `(rpm, load, sustained_db, sustained_dba,
/// instantaneous_median_db)` for the shipped `IceConfig::i4_na()`
/// preset, measured with the constants above.
///
/// **Recorded 2026-08-06 from the unmodified preset** — these are
/// *observations of current behaviour*, not targets. §12 of
/// `docs/investigations/engine-order-am-roughness-t3.md` holds the full
/// sweep these eight rpm are a subset of, plus the root-cause analysis.
///
/// Re-record with:
/// ```text
/// cargo test -p powertrain crest_factor -- --ignored --nocapture
/// ```
/// which prints a paste-ready table (see
/// [`print_recorded_crest_factor_table`]).
const RECORDED: &[(f32, f32, f32, f32, f32)] = &[
    // rpm    load   sus_db  sus_dba  inst_med_db
    (800.0, 0.25, 13.144, 16.614, 11.998),
    (1200.0, 0.25, 13.272, 14.392, 12.747),
    (2000.0, 0.25, 13.206, 13.882, 12.486),
    (3000.0, 0.25, 13.133, 14.087, 12.512),
    (4000.0, 0.25, 13.256, 13.529, 12.545),
    (5000.0, 0.25, 12.927, 13.297, 12.534),
    (6000.0, 0.25, 13.492, 14.204, 12.860),
    (7000.0, 0.25, 13.635, 13.905, 12.772),
    (800.0, 1.00, 12.399, 17.764, 11.571),
    (1200.0, 1.00, 12.326, 15.368, 12.243),
    (2000.0, 1.00, 11.807, 14.106, 11.540),
    (3000.0, 1.00, 11.302, 14.662, 11.374),
    (4000.0, 1.00, 11.825, 13.090, 11.868),
    (5000.0, 1.00, 11.708, 12.957, 11.774),
    (6000.0, 1.00, 11.534, 13.737, 11.545),
    (7000.0, 1.00, 11.960, 12.872, 11.942),
];

/// How far below its recorded value a point may drift before the test
/// calls it a regression, in dB. The measurement is deterministic for
/// a given build (every RNG in the synth is fixed-seed), so this is
/// pure headroom for float/codegen differences across platforms — not
/// a tolerance on real behaviour change.
const REGRESSION_MARGIN_DB: f32 = 0.5;

/// How far *above* its recorded value a point may drift before the
/// test calls the recorded table stale. Wider than the regression
/// margin because an improvement is not a defect — this side exists so
/// a deliberate change lands with the table updated instead of
/// silently invalidating §12.
const STALE_MARGIN_DB: f32 = 2.0;

// ============================================================
// TODO(CF-2): the literature targets, deliberately NOT asserted yet.
//
//   sustained (A-weighted)  12–18 dB
//       `engine-sound-visceral-heft-crest-factor.md` §1.1 —
//       "between speech-like and drum-like".
//   instantaneous           ≥ 15 dB
//       Starck & Pekkarinen, Applied Acoustics 20(4):263–274, 1987 —
//       the industrial impulsiveness threshold, with F15 as the
//       "fraction of time it sounds impulsive" statistic.
//
// Status against the recorded curve (§12 of the T3 document):
//
//   - The **A-weighted sustained** figure already clears 12 dB at
//     every point in `RECORDED` (12.9–17.7 dB), i.e. under the
//     definition the literature actually states, the preset is inside
//     the target band. Asserting `>= 12.0` on `sustained_dba` is
//     therefore *already possible* — but it would be asserting a bar
//     the shipped preset clears by as little as 0.9 dB at
//     5000 rpm/WOT, so it wants a deliberate decision about margin
//     rather than being bolted on here.
//   - The **broadband sustained** figure sits at 11.3–13.7 dB and dips
//     under 12 dB across most of the WOT row. That is the figure §8.5
//     reported. It is not the figure the 12–18 dB band was stated
//     for, but it is the one the pre-existing 900 rpm test used.
//   - The **instantaneous** criterion is missed broadly: the median
//     window sits at 11.3–12.8 dB broadband, and broadband F15 is
//     0 % at every point measured. A-weighted F15 is non-zero only
//     below ~1600 rpm at WOT. Closing that gap is an architecture
//     question (§12.6), not a threshold question.
//
// Do not turn any of these into an assertion until the behaviour
// change that meets it has landed and this table has been re-recorded.
// ============================================================

#[test]
fn crest_factor_definition_matches_the_recorded_900_rpm_figure() {
    // Provenance pin. `engine-order-am-roughness-t3.md` §8.5 lists a
    // set of crest-factor figures without stating which of the two
    // literature definitions produced them, and §12's analysis depends
    // on knowing. The answer is "whole-buffer, broadband, unweighted
    // peak/rms" — the same arithmetic
    // `phase9_output_clears_impulsive_crest_factor_floor` has always
    // done — and the 900 rpm / zero-load point reproduces §8.5's
    // 13.820 dB to within a hundredth of a dB.
    //
    // If this ever drifts, §8.5's and §12's figures stop being
    // comparable to anything this repo can currently measure, so the
    // failure message should say so loudly.
    let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
    for _ in 0..((SR * 1.5) as usize) {
        synth.tick(900.0, 0.0);
    }
    let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(900.0, 0.0)).collect();
    let cf = sustained_crest_factor_db(&buf);
    assert!(
        (cf - 13.820).abs() < 0.05,
        "the broadband sustained crest factor at 900 rpm / load 0 is {cf:.3} dB, but \
         engine-order-am-roughness-t3.md §8.5 recorded 13.820 dB for this condition. \
         Either behaviour changed, or §8.5's figures were not this definition — \
         §12's root-cause analysis assumes they were."
    );
}

#[test]
fn recorded_crest_factor_curve_has_not_degraded() {
    // The replacement for "one test at 900 rpm". Every point in
    // `RECORDED` is checked in both weightings of the sustained
    // criterion plus the instantaneous median, so a change that
    // flattens peaks at one end of the rpm range or one load level
    // cannot hide behind an unmeasured operating point any more.
    let mut failures: Vec<String> = Vec::new();
    for &(rpm, load, sus, sus_a, inst_med) in RECORDED {
        let m = measure(IceConfig::i4_na(), rpm, load);
        let checks = [
            ("sustained_db", m.broadband.sustained_db, sus),
            ("sustained_dba", m.a_weighted.sustained_db, sus_a),
            (
                "instantaneous_median_db",
                m.broadband.instantaneous_median_db,
                inst_med,
            ),
        ];
        for (name, got, want) in checks {
            if got < want - REGRESSION_MARGIN_DB {
                failures.push(format!(
                    "REGRESSION rpm={rpm:.0} load={load:.2} {name}: {got:.3} dB is \
                     {:.3} dB below the recorded {want:.3} dB",
                    want - got
                ));
            } else if got > want + STALE_MARGIN_DB {
                failures.push(format!(
                    "STALE rpm={rpm:.0} load={load:.2} {name}: {got:.3} dB is \
                     {:.3} dB above the recorded {want:.3} dB — if this improvement is \
                     intended, re-record RECORDED and update §12",
                    got - want
                ));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "crest factor moved away from the curve recorded in \
         docs/investigations/engine-order-am-roughness-t3.md §12:\n  {}\n\
         Re-record with `cargo test -p powertrain crest_factor -- --ignored --nocapture`.",
        failures.join("\n  ")
    );
}

#[test]
fn built_in_limiter_is_what_caps_the_peak_at_high_load() {
    // §12.4's root-cause finding, pinned as a test so it cannot
    // silently stop being true.
    //
    // Below the load at which the bus first reaches
    // `limiter_threshold`, the `PeakLimiter` never engages and
    // defeating it is a *bit-identical* no-op. Above it, the limiter
    // pins the output peak at exactly `output_gain · limiter_threshold`
    // and the crest factor from then on is just that fixed ceiling
    // divided by a rising RMS. That is the mechanism behind the
    // apparent "crest factor falls with rpm" in §8.5 — the sample
    // points there rose in load as they rose in rpm.
    let shipped = IceConfig::i4_na();
    let ceiling = shipped.output_gain * shipped.limiter_threshold;

    // (a) Light load: limiter inactive, so defeating it changes
    //     nothing at all.
    let mut defeated = IceConfig::i4_na();
    defeated.limiter_threshold = 1e6;
    let rpm = 3000.0;
    let light = 0.20;
    let a = measure(IceConfig::i4_na(), rpm, light);
    let b = measure(defeated.clone(), rpm, light);
    assert!(
        (a.broadband.sustained_db - b.broadband.sustained_db).abs() < 1e-4,
        "at {rpm} rpm / load {light} the limiter must be inactive, but defeating it \
         moved the crest factor {:.4} -> {:.4} dB",
        a.broadband.sustained_db,
        b.broadband.sustained_db
    );

    // (b) Full load: the peak is pinned on the ceiling, and defeating
    //     the limiter both releases the peak and lifts the crest
    //     factor.
    let full = measure(IceConfig::i4_na(), rpm, WOT);
    let unlimited = measure(defeated, rpm, WOT);
    assert!(
        (full.broadband.peak - ceiling).abs() < 1e-4,
        "at {rpm} rpm / WOT the output peak should sit exactly on the limiter ceiling \
         {ceiling:.6}, got {:.6}",
        full.broadband.peak
    );
    assert!(
        unlimited.broadband.peak > ceiling * 1.1,
        "with the limiter defeated the bus should overshoot the {ceiling:.6} ceiling \
         substantially, got {:.6}",
        unlimited.broadband.peak
    );
    assert!(
        unlimited.broadband.sustained_db > full.broadband.sustained_db + 0.5,
        "defeating the limiter at {rpm} rpm / WOT should recover >0.5 dB of crest \
         factor, got {:.3} -> {:.3} dB",
        full.broadband.sustained_db,
        unlimited.broadband.sustained_db
    );
}

#[test]
fn bare_harmonic_stack_crest_factor_is_flat_across_rpm() {
    // §12.5's refutation of hypothesis (a) ("at high rpm the firing
    // interval shrinks so pulses overlap and fill in the troughs").
    //
    // The Phase 7b pulse primitive is a function of the *within-firing
    // phase* φ, not of absolute time, so its duty cycle is rpm-
    // invariant by construction: the envelope stretches and shrinks
    // with the firing period. Strip everything whose time constant is
    // in seconds (the noise voices, the transient bus, the exhaust
    // comb) and defeat the limiter, and what is left is the bare
    // phase-locked stack — whose crest factor must then not slope with
    // rpm at all.
    //
    // This is the load-bearing evidence for "the rpm axis is not the
    // problem", so it is worth a test rather than only a doc table.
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

    let load = 0.25;
    let mut values = Vec::new();
    for &rpm in &[1000.0_f32, 2500.0, 4000.0, 5500.0, 7000.0] {
        let m = measure(cfg.clone(), rpm, load);
        values.push((rpm, m.broadband.sustained_db, m.broadband.rms));
    }

    let min = values.iter().map(|v| v.1).fold(f32::INFINITY, f32::min);
    let max = values.iter().map(|v| v.1).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max - min < 0.6,
        "the bare harmonic stack's crest factor must not slope with rpm \
         (spread {:.3} dB): {values:?}",
        max - min
    );

    // The RMS being flat too is the direct statement that the pulse
    // duty cycle does not change with rpm — if pulses were genuinely
    // overlapping more at redline, the stack's RMS would rise.
    let rms_min = values.iter().map(|v| v.2).fold(f32::INFINITY, f32::min);
    let rms_max = values.iter().map(|v| v.2).fold(0.0_f32, f32::max);
    assert!(
        rms_max / rms_min < 1.02,
        "the bare harmonic stack's RMS must be rpm-invariant (pulse envelope is a \
         function of firing phase, not of time): {values:?}"
    );
}

/// T3-c (`docs/investigations/engine-order-am-roughness-t3.md` §9.5)
/// compensating transient-mix overrides, applied alongside
/// `HarmonicPhaseMode::SchroederNeg` in
/// [`schroeder_pos_holds_the_crest_factor_curve_away_from_idle`].
/// 2.5x the values `IceConfig::i4_na()` ships (0.22 / 0.14), picked
/// by measurement: this is the smallest compensation that restores
/// idle F15(A) to the `Off` baseline (§9.5.1's criterion) under
/// `SchroederPos`. Measured 2026-08-06 at 800 rpm / WOT:
/// 0.22/0.14 -> 67.5 %, 0.44/0.28 -> 87.9 %, **0.55/0.35 -> 94.3 %**,
/// 0.88/0.56 -> 99.4 %, against an `Off` baseline of 91.7 %. Do not
/// change these without re-running the test and reporting the new
/// numbers — they are a measurement input, not a tuned-and-forgotten
/// default.
const T3C_PULSE_BURST_MIX: f32 = 0.55;
const T3C_INJECTOR_CLICK_MIX: f32 = 0.35;

/// Run the `RECORDED` grid against a T3-c Schroeder leg and return the
/// regression lines. Only the REGRESSION (below-recorded) side is
/// checked — the STALE (above-recorded) check does not apply, because
/// `RECORDED` describes the `Off` leg's curve and a Schroeder leg
/// *improving* on it is not a defect to flag.
fn schroeder_leg_regressions(mode: HarmonicPhaseMode, burst: f32, click: f32) -> Vec<String> {
    let mut cfg_base = IceConfig::i4_na();
    cfg_base.harmonic_phase_mode = mode;
    cfg_base.pulse_burst_mix = burst;
    cfg_base.injector_click_mix = click;

    let mut failures: Vec<String> = Vec::new();
    for &(rpm, load, sus, sus_a, inst_med) in RECORDED {
        let m = measure(cfg_base.clone(), rpm, load);
        let checks = [
            ("sustained_db", m.broadband.sustained_db, sus),
            ("sustained_dba", m.a_weighted.sustained_db, sus_a),
            (
                "instantaneous_median_db",
                m.broadband.instantaneous_median_db,
                inst_med,
            ),
        ];
        for (name, got, want) in checks {
            if got < want - REGRESSION_MARGIN_DB {
                failures.push(format!(
                    "REGRESSION {mode:?} rpm={rpm:.0} load={load:.2} {name}: {got:.3} dB is \
                     {:.3} dB below the recorded {want:.3} dB",
                    want - got
                ));
            }
        }
    }
    failures
}

#[test]
fn schroeder_pos_holds_the_crest_factor_curve_away_from_idle() {
    // T3-c's crest-factor acceptance check (§10), stated as what was
    // actually measured rather than as what §9.5 predicted.
    //
    // `SchroederPos` is the sign that delivers T3-c's roughness win
    // (§13) — §9.4's a-priori pick of `SchroederNeg` did not survive
    // measurement, and neither did §9.5's premise that Schroeder phase
    // would flatten the stack and *cost* impulsiveness. What it
    // actually does is drop the stack's own output by ~7.6 dB, which
    // moves the tonal/transient balance.
    //
    // With the §9.5 compensation at [`T3C_PULSE_BURST_MIX`] /
    // [`T3C_INJECTOR_CLICK_MIX`] the curve holds at every point except
    // idle, and there only on the *broadband* instantaneous median.
    // Per §12.7 the literature criterion is A-weighted, and the
    // A-weighted idle statistic is fully restored — that is the second
    // half of this test, and it is the check §9.5.1 actually asks for
    // ("verify idle F15(A) has not fallen").
    let failures = schroeder_leg_regressions(
        HarmonicPhaseMode::SchroederPos,
        T3C_PULSE_BURST_MIX,
        T3C_INJECTOR_CLICK_MIX,
    );
    let off_idle: Vec<&String> = failures.iter().filter(|f| !f.contains("rpm=800")).collect();
    assert!(
        off_idle.is_empty(),
        "SchroederPos + §9.5 compensation must hold the §12 curve everywhere except idle, \
         but it also regressed away from 800 rpm:\n  {}",
        off_idle
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join("\n  ")
    );
    assert!(
        !failures.is_empty(),
        "§13 records SchroederPos as still giving up broadband instantaneous crest factor \
         at idle. If that is no longer true the §13 analysis and \
         [`T3C_PULSE_BURST_MIX`] want revisiting."
    );

    // §9.5.1's stated criterion: idle impulsiveness, A-weighted, must
    // not fall below the `Off` baseline. Compared within this test run
    // rather than against a hard-coded percentage so the two legs
    // always share buffer length and warm-up (§12.2: the sustained
    // figure is a maximum statistic and drifts with buffer length).
    let mut pos = IceConfig::i4_na();
    pos.harmonic_phase_mode = HarmonicPhaseMode::SchroederPos;
    pos.pulse_burst_mix = T3C_PULSE_BURST_MIX;
    pos.injector_click_mix = T3C_INJECTOR_CLICK_MIX;
    for &load in &[0.25_f32, WOT] {
        let base = measure(IceConfig::i4_na(), 800.0, load);
        let comp = measure(pos.clone(), 800.0, load);
        assert!(
            comp.a_weighted.f15_percent >= base.a_weighted.f15_percent,
            "§9.5.1: at idle / load {load} the A-weighted F15 must not fall below the Off \
             baseline once the §9.5 transient compensation is applied, but it went \
             {:.2} % -> {:.2} %",
            base.a_weighted.f15_percent,
            comp.a_weighted.f15_percent
        );
    }
}

/// Not a test — prints the `SchroederNeg` leg's regressions. Kept
/// separate because `SchroederNeg` is not a T3-c candidate: it moves
/// roughness only 10-14 % (under the 15 % JND bar, §13) while
/// regressing crest factor at 18 of 48 grid checks, so there is
/// nothing to gate, only something to record.
#[test]
#[ignore = "measurement helper: prints the SchroederNeg regressions, asserts nothing"]
fn print_schroeder_neg_crest_factor_regressions() {
    let failures = schroeder_leg_regressions(
        HarmonicPhaseMode::SchroederNeg,
        T3C_PULSE_BURST_MIX,
        T3C_INJECTOR_CLICK_MIX,
    );
    println!("SchroederNeg: {} regressions of 48 checks", failures.len());
    for line in &failures {
        println!("  {line}");
    }
}

/// Not a test — sweeps the §9.5 transient-mix compensation to show
/// whether *any* setting recovers the crest factor the Schroeder legs
/// give up. Reports the worst regression per (mode, burst, click).
#[test]
#[ignore = "measurement helper: sweeps T3-c transient compensation, asserts nothing"]
fn print_schroeder_transient_compensation_sweep() {
    for mode in [
        HarmonicPhaseMode::SchroederPos,
        HarmonicPhaseMode::SchroederNeg,
    ] {
        for &(burst, click) in &[
            (0.22_f32, 0.14_f32),
            (0.33, 0.21),
            (0.44, 0.28),
            (0.66, 0.42),
        ] {
            let f = schroeder_leg_regressions(mode, burst, click);
            println!(
                "{mode:?} burst={burst:.2} click={click:.2}: {} regressions of 48 checks",
                f.len()
            );
            for line in f.iter().take(3) {
                println!("    {line}");
            }
        }
    }
}

/// Not a test — the re-recording helper for [`RECORDED`]. Run with
/// `cargo test -p powertrain crest_factor -- --ignored --nocapture`
/// and paste the printed rows back into the table.
#[test]
#[ignore = "measurement helper: prints the RECORDED table, asserts nothing"]
fn print_recorded_crest_factor_table() {
    println!("    // rpm    load   sus_db  sus_dba  inst_med_db");
    for &(rpm, load, _, _, _) in RECORDED {
        let m = measure(IceConfig::i4_na(), rpm, load);
        println!(
            "    ({rpm:.1}, {load:.2}, {:.3}, {:.3}, {:.3}),",
            m.broadband.sustained_db,
            m.a_weighted.sustained_db,
            m.broadband.instantaneous_median_db,
        );
    }
}
