//! CF-1 — crest factor of the ICE synth across an rpm sweep.
//!
//! `docs/investigations/engine-order-am-roughness-t3.md` §8.5/§9.7
//! recorded that the engine's crest factor falls monotonically with
//! rpm and that the shipped (unmodified) preset was already at
//! 12.12 dB at 3000 rpm and 11.50 dB at WOT — under the 12 dB lower
//! bound of the "sustained 12–18 dB" band in
//! `docs/investigations/engine-sound-visceral-heft-crest-factor.md`
//! §1.1. The only automated check in existence looked at **900 rpm
//! alone**, so none of this was visible. This binary is the sweep that
//! makes it visible, and the source of the curve recorded as §12 of the
//! T3 document.
//!
//! # It measures the engine stem, not the mix
//!
//! `IceAdditiveSynth::tick()` output, before the cabin filter, before
//! the spatializer, before the master bus limiter — i.e. exactly the
//! signal `phase9_output_clears_impulsive_crest_factor_floor` looks at,
//! so the numbers here and the numbers that test guards are the same
//! quantity. (`psychoacoustics_test --source engine` would add the
//! master limiter and the binaural pair; that is a different signal.)
//!
//! # Two criteria, never conflated
//!
//! Both statistics from [`psychoacoustics::crest`] are reported for
//! every point, broadband and A-weighted:
//!
//! - `cf_sus_*` — **sustained**: whole-buffer peak / whole-buffer RMS.
//!   Target band 12–18 dB. **This is the definition §8.5's figures
//!   used.**
//! - `cf_inst_*` / `f15_*` — **instantaneous**: per-window peak / RMS
//!   over 50 ms windows, then median / p95 / max and the Starck &
//!   Pekkarinen F15 (percentage of windows at or above 15 dB).
//!
//! # Isolation legs
//!
//! `--legs` selects which configurations to run, which is how §12's
//! root-cause split is done — see [`Leg`] for what each one silences
//! and which hypothesis it addresses.
//!
//! ```text
//! # the two-load baseline curve (this is what §12 tabulates)
//! cargo run --release -p app --bin crest_sweep -- \
//!     --rpm-start 800 --rpm-end 7000 --rpm-step 200 --loads 0.25,1.0
//!
//! # root-cause isolation at the load that shows the problem worst
//! cargo run --release -p app --bin crest_sweep -- \
//!     --loads 1.0 --legs full,no-limiter,no-noise,tonal-only,harmonic-only
//! ```
//!
//! Output is CSV on stdout (`--csv PATH` also writes a copy), so the
//! table can be pasted into the investigation doc directly.

use std::io::Write as _;
use std::path::PathBuf;

use anyhow::{Context, Result};
use clap::{Parser, ValueEnum};
use powertrain::{HarmonicPhaseMode, IceAdditiveSynth, IceConfig};
use psychoacoustics::crest::{a_weighted_signal, crest_report, CrestReport};

/// Which voices/stages a sweep leg keeps. Every leg starts from the
/// shipped `IceConfig::i4_na()` preset and only *removes* things — no
/// leg changes a tuning value, so `Full` is bit-identical to what the
/// app ships and the others are strict ablations of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
enum Leg {
    /// Shipped preset, untouched. The baseline curve.
    Full,
    /// `limiter_threshold` raised out of reach (1e6) so the built-in
    /// `PeakLimiter` can never engage. **Hypothesis (b)**: if the
    /// limiter is what flattens peaks at high rpm, this leg's crest
    /// factor rises there and nowhere else.
    NoLimiter,
    /// `intake_mix = mech_mix = combustion_noise_mix = 0`.
    /// **Hypothesis (c)**: if the broadband noise voices are lifting
    /// RMS faster than peak as rpm climbs, removing them restores the
    /// high-rpm crest factor.
    NoNoise,
    /// Only the intake voice removed (hypothesis (c), per-voice split).
    NoIntake,
    /// Only the valvetrain/mechanical voice removed (hypothesis (c)).
    NoMech,
    /// Only the combustion-roar voice removed (hypothesis (c)).
    NoCombustion,
    /// Transient bus silenced: `body_bank_gain = pulse_burst_mix =
    /// injector_click_mix = 0`. The complement of `TonalOnly` — shows
    /// how much of the peak the per-firing transient carriers own.
    NoTransient,
    /// Noise voices *and* transient bus removed: harmonic stack +
    /// exhaust chain only.
    TonalOnly,
    /// `TonalOnly` plus `exhaust_wet = 0` and no body pink bed — the
    /// bare phase-locked harmonic stack under its firing envelope,
    /// with the limiter also defeated. **Hypothesis (a)**: this is the
    /// structural pulse train itself, with nothing else able to
    /// influence the ratio, so its rpm slope is the slope that is
    /// unavoidable without changing the synthesis architecture.
    HarmonicOnly,
}

impl Leg {
    fn as_str(self) -> &'static str {
        match self {
            Leg::Full => "full",
            Leg::NoLimiter => "no-limiter",
            Leg::NoNoise => "no-noise",
            Leg::NoIntake => "no-intake",
            Leg::NoMech => "no-mech",
            Leg::NoCombustion => "no-combustion",
            Leg::NoTransient => "no-transient",
            Leg::TonalOnly => "tonal-only",
            Leg::HarmonicOnly => "harmonic-only",
        }
    }

    /// Apply the leg's ablation to a fresh shipped preset, after
    /// first applying the T3-c §9 Schroeder-phase A/B overrides. The
    /// overrides go on *before* the ablation match below so a leg
    /// like `harmonic-only` still zeroes `pulse_burst_mix` /
    /// `injector_click_mix` even when the CLI raised them for §9.5
    /// compensation — the leg's ablation is meant to isolate the bare
    /// harmonic stack, and it should stay that way regardless of
    /// which transient-mix values were passed in.
    fn config(
        self,
        harmonic_phase_mode: HarmonicPhaseMode,
        pulse_burst_mix: Option<f32>,
        injector_click_mix: Option<f32>,
    ) -> IceConfig {
        let mut cfg = IceConfig::i4_na();
        cfg.harmonic_phase_mode = harmonic_phase_mode;
        if let Some(v) = pulse_burst_mix {
            cfg.pulse_burst_mix = v;
        }
        if let Some(v) = injector_click_mix {
            cfg.injector_click_mix = v;
        }
        // Raising the threshold this far is equivalent to bypassing
        // the limiter: the legacy (0-attack) path only ever touches a
        // sample when `|x| * gain > threshold`, and the bus never gets
        // within six orders of magnitude of 1e6.
        let defeat_limiter = |c: &mut IceConfig| c.limiter_threshold = 1e6;
        let silence_noise = |c: &mut IceConfig| {
            c.intake_mix = 0.0;
            c.mech_mix = 0.0;
            c.combustion_noise_mix = 0.0;
        };
        let silence_transient = |c: &mut IceConfig| {
            c.body_bank_gain = 0.0;
            c.pulse_burst_mix = 0.0;
            c.injector_click_mix = 0.0;
        };
        match self {
            Leg::Full => {}
            Leg::NoLimiter => defeat_limiter(&mut cfg),
            Leg::NoNoise => silence_noise(&mut cfg),
            Leg::NoIntake => cfg.intake_mix = 0.0,
            Leg::NoMech => cfg.mech_mix = 0.0,
            Leg::NoCombustion => cfg.combustion_noise_mix = 0.0,
            Leg::NoTransient => silence_transient(&mut cfg),
            Leg::TonalOnly => {
                silence_noise(&mut cfg);
                silence_transient(&mut cfg);
            }
            Leg::HarmonicOnly => {
                silence_noise(&mut cfg);
                silence_transient(&mut cfg);
                cfg.exhaust_wet = 0.0;
                cfg.body_pink_excite_mix = 0.0;
                defeat_limiter(&mut cfg);
            }
        }
        cfg
    }
}

/// T3-c (`docs/investigations/engine-order-am-roughness-t3.md` §9)
/// CLI mirror of `powertrain::HarmonicPhaseMode`. `off` reproduces the
/// pre-T3-c sine-phase harmonic stack bit-for-bit; the two Schroeder
/// signs are physically flat but differ in the cochlear internal
/// representation (§9.4), so both must be A/B'd.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum HarmonicPhaseArg {
    Off,
    SchroederPos,
    SchroederNeg,
}

impl From<HarmonicPhaseArg> for HarmonicPhaseMode {
    fn from(v: HarmonicPhaseArg) -> Self {
        match v {
            HarmonicPhaseArg::Off => HarmonicPhaseMode::Off,
            HarmonicPhaseArg::SchroederPos => HarmonicPhaseMode::SchroederPos,
            HarmonicPhaseArg::SchroederNeg => HarmonicPhaseMode::SchroederNeg,
        }
    }
}

impl HarmonicPhaseArg {
    fn as_str(self) -> &'static str {
        match self {
            HarmonicPhaseArg::Off => "off",
            HarmonicPhaseArg::SchroederPos => "schroeder-pos",
            HarmonicPhaseArg::SchroederNeg => "schroeder-neg",
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "crest-sweep",
    about = "CF-1: sustained and instantaneous crest factor of the ICE synth vs. rpm"
)]
struct Args {
    /// First rpm in the sweep (inclusive). Defaults to the preset's
    /// idle.
    #[arg(long, default_value_t = 800.0)]
    rpm_start: f32,

    /// Last rpm in the sweep (inclusive if the step lands on it).
    /// Defaults to the preset's redline.
    #[arg(long, default_value_t = 7000.0)]
    rpm_end: f32,

    /// rpm increment.
    #[arg(long, default_value_t = 200.0)]
    rpm_step: f32,

    /// Comma-separated load levels in [0, 1]. The default pair is the
    /// two the work item asks for: light steady cruise and full
    /// throttle.
    #[arg(long, default_value = "0.25,1.0")]
    loads: String,

    /// Comma-separated isolation legs; see the `Leg` enum.
    #[arg(long, value_delimiter = ',', default_value = "full")]
    legs: Vec<Leg>,

    /// Analysis buffer length per point, in seconds (excludes warm-up
    /// and the A-weighting guard).
    #[arg(long, default_value_t = 2.0)]
    seconds: f32,

    /// Warm-up seconds discarded before the analysis buffer. Needs to
    /// cover the slowest state in the synth, which is the Phase 9
    /// idle-mod gate's rise (≈ 1 s at idle from a fresh detector) —
    /// the same 1.5 s the phase9 crest test uses.
    #[arg(long, default_value_t = 1.5)]
    warmup: f32,

    /// Extra seconds synthesized on each side of the analysis buffer
    /// and trimmed off after A-weighting, so the FFT-domain weighting's
    /// circular wrap-around cannot plant a spurious peak at either
    /// edge. See `psychoacoustics::crest::a_weighted_signal`.
    #[arg(long, default_value_t = 0.1)]
    guard: f32,

    /// Instantaneous-statistic window length, seconds.
    #[arg(long, default_value_t = psychoacoustics::crest::DEFAULT_WINDOW_S)]
    window: f32,

    /// Instantaneous-statistic hop between windows, seconds.
    #[arg(long, default_value_t = psychoacoustics::crest::DEFAULT_HOP_S)]
    hop: f32,

    /// Sample rate (Hz).
    #[arg(long, default_value_t = 48_000.0)]
    sample_rate: f32,

    /// Also write the CSV to this path.
    #[arg(long)]
    csv: Option<PathBuf>,

    /// Also dump each sweep point's guard-trimmed analysis buffer as a
    /// 32-bit-float mono WAV in this directory, named
    /// `<leg>_rpm<r>_load<l>.wav`. These are the exact samples the CSV
    /// row was computed from, so an external tool (scipy, MOSQITO,
    /// ArtemiS) can independently reproduce any number in the table —
    /// which is how the A-weighted column in §12 of
    /// `docs/investigations/engine-order-am-roughness-t3.md` was
    /// cross-checked against a time-domain IEC 61672 filter.
    #[arg(long)]
    wav_dir: Option<PathBuf>,

    /// T3-c (`docs/investigations/engine-order-am-roughness-t3.md`
    /// §9) A/B: Schroeder-phase treatment of the harmonic stack,
    /// applied to the base `IceConfig` before each `--legs` ablation.
    /// `off` (default) reproduces the pre-T3-c sine-phase stack
    /// bit-for-bit.
    #[arg(long, value_enum, default_value_t = HarmonicPhaseArg::Off)]
    harmonic_phase: HarmonicPhaseArg,

    /// §9.5: overrides `IceConfig::pulse_burst_mix` on the base config
    /// before ablation. `None` (default) leaves the preset's own
    /// value untouched.
    #[arg(long)]
    pulse_burst_mix: Option<f32>,

    /// §9.5: overrides `IceConfig::injector_click_mix` on the base
    /// config before ablation. Same rationale as `--pulse-burst-mix`.
    #[arg(long)]
    injector_click_mix: Option<f32>,
}

/// One sweep point: `(leg, rpm, load)` plus both criteria in both
/// weightings.
struct Row {
    leg: &'static str,
    rpm: f32,
    load: f32,
    f_fire_hz: f32,
    broadband: CrestReport,
    a_weighted: CrestReport,
    /// Peak of the pre-`output_gain` bus, recovered as
    /// `peak / output_gain`. Compared against the shipped
    /// `limiter_threshold` (1.62) this says how hard the built-in
    /// limiter is being asked to work — only meaningful on a leg where
    /// the limiter is defeated, since otherwise the limiter is what
    /// produced the peak.
    pre_gain_peak: f32,
    /// Percentage of samples whose pre-`output_gain` magnitude is over
    /// the shipped `limiter_threshold`. Zero by construction on any
    /// leg where the limiter is active (the legacy path guarantees
    /// `|x·gain| <= threshold` sample-by-sample), so read this on
    /// `no-limiter` / `harmonic-only`.
    over_threshold_percent: f32,
    /// T3-c §9: `--harmonic-phase` token (`off` / `schroeder-pos` /
    /// `schroeder-neg`), so a CSV that mixes rows from more than one
    /// `--harmonic-phase` run is still self-describing.
    harmonic_phase: &'static str,
}

const CSV_HEADER: &str = "leg,rpm,load,f_fire_hz,peak,rms,\
cf_sus_db,cf_sus_dba,\
cf_inst_med_db,cf_inst_p95_db,cf_inst_max_db,f15_pct,\
cf_inst_med_dba,cf_inst_p95_dba,cf_inst_max_dba,f15_dba_pct,\
pre_gain_peak,over_thresh_pct,harmonic_phase";

impl Row {
    fn to_csv(&self) -> String {
        format!(
            "{leg},{rpm:.0},{load:.2},{ff:.1},{peak:.6},{rms:.6},\
             {sus:.3},{susa:.3},\
             {med:.3},{p95:.3},{max:.3},{f15:.2},\
             {meda:.3},{p95a:.3},{maxa:.3},{f15a:.2},\
             {pgp:.4},{over:.3},{hp}",
            leg = self.leg,
            rpm = self.rpm,
            load = self.load,
            ff = self.f_fire_hz,
            peak = self.broadband.peak,
            rms = self.broadband.rms,
            sus = self.broadband.sustained_db,
            susa = self.a_weighted.sustained_db,
            med = self.broadband.instantaneous_median_db,
            p95 = self.broadband.instantaneous_p95_db,
            max = self.broadband.instantaneous_max_db,
            f15 = self.broadband.f15_percent,
            meda = self.a_weighted.instantaneous_median_db,
            p95a = self.a_weighted.instantaneous_p95_db,
            maxa = self.a_weighted.instantaneous_max_db,
            f15a = self.a_weighted.f15_percent,
            pgp = self.pre_gain_peak,
            over = self.over_threshold_percent,
            hp = self.harmonic_phase,
        )
    }
}

fn write_wav(path: &std::path::Path, mono: &[f32], sample_rate: f32) -> Result<()> {
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: sample_rate as u32,
        bits_per_sample: 32,
        sample_format: hound::SampleFormat::Float,
    };
    let mut w = hound::WavWriter::create(path, spec)
        .with_context(|| format!("creating WAV {}", path.display()))?;
    for &s in mono {
        w.write_sample(s)?;
    }
    w.finalize().context("finalizing WAV")?;
    Ok(())
}

fn measure(args: &Args, leg: Leg, rpm: f32, load: f32) -> Result<Row> {
    let sr = args.sample_rate;
    let cfg = leg.config(
        args.harmonic_phase.into(),
        args.pulse_burst_mix,
        args.injector_click_mix,
    );
    let output_gain = cfg.output_gain;
    // Always compare against the *shipped* threshold, not the leg's
    // (which is 1e6 on the limiter-defeated legs) — the whole point of
    // those legs is to see how far past the shipped threshold the bus
    // would have gone.
    let shipped_threshold = IceConfig::i4_na().limiter_threshold;
    let f_fire_hz = cfg.cylinders as f32 * rpm / 120.0;

    let mut synth = IceAdditiveSynth::new(cfg, sr);
    for _ in 0..((sr * args.warmup) as usize) {
        synth.tick(rpm, load);
    }

    let guard_n = (sr * args.guard) as usize;
    let core_n = (sr * args.seconds) as usize;
    let total_n = core_n + 2 * guard_n;
    let padded: Vec<f32> = (0..total_n).map(|_| synth.tick(rpm, load)).collect();

    // A-weight the padded buffer, then trim the guard from both ends
    // so the circular wrap-around is gone. The broadband statistics
    // are taken over the *same* sample range, so the two weightings
    // describe identical audio.
    let weighted = a_weighted_signal(&padded, sr);
    let core = &padded[guard_n..guard_n + core_n];
    let core_a = &weighted[guard_n..guard_n + core_n];

    let broadband = crest_report(core, sr, args.window, args.hop);
    let a_weighted = crest_report(core_a, sr, args.window, args.hop);

    let pre_gain_peak = broadband.peak / output_gain;
    let over = core
        .iter()
        .filter(|&&s| (s / output_gain).abs() > shipped_threshold)
        .count();

    if let Some(dir) = args.wav_dir.as_deref() {
        std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
        let name = format!(
            "{}_rpm{:.0}_load{}.wav",
            leg.as_str(),
            rpm,
            format!("{load:.2}").replace('.', "p")
        );
        write_wav(&dir.join(name), core, sr)?;
    }

    Ok(Row {
        leg: leg.as_str(),
        rpm,
        load,
        f_fire_hz,
        broadband,
        a_weighted,
        pre_gain_peak,
        over_threshold_percent: 100.0 * over as f32 / core.len() as f32,
        harmonic_phase: args.harmonic_phase.as_str(),
    })
}

fn parse_loads(s: &str) -> Result<Vec<f32>> {
    s.split(',')
        .map(str::trim)
        .filter(|t| !t.is_empty())
        .map(|t| {
            t.parse::<f32>()
                .with_context(|| format!("parsing load '{t}'"))
                .map(|v| v.clamp(0.0, 1.0))
        })
        .collect()
}

fn main() -> Result<()> {
    let args = Args::parse();
    let loads = parse_loads(&args.loads)?;
    anyhow::ensure!(!loads.is_empty(), "--loads must list at least one value");
    anyhow::ensure!(args.rpm_step > 0.0, "--rpm-step must be positive");

    let mut lines = vec![CSV_HEADER.to_string()];
    println!("{CSV_HEADER}");

    for &leg in &args.legs {
        for &load in &loads {
            let mut rpm = args.rpm_start;
            while rpm <= args.rpm_end + 0.5 {
                let line = measure(&args, leg, rpm, load)?.to_csv();
                println!("{line}");
                lines.push(line);
                rpm += args.rpm_step;
            }
        }
    }

    if let Some(path) = args.csv.as_deref() {
        if let Some(dir) = path.parent() {
            if !dir.as_os_str().is_empty() {
                std::fs::create_dir_all(dir)
                    .with_context(|| format!("creating {}", dir.display()))?;
            }
        }
        let mut f = std::fs::File::create(path)
            .with_context(|| format!("creating CSV {}", path.display()))?;
        for line in &lines {
            writeln!(f, "{line}")?;
        }
        eprintln!("wrote {}", path.display());
    }

    Ok(())
}
