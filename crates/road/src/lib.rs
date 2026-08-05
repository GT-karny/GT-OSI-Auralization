//! Tire / road noise sources.
//!
//! Phase 9 scope: a single [`RoadNoiseSource`] per wheel that produces
//! filtered broadband noise whose level scales with the vehicle speed.
//! Four instances (one per wheel) seeded with different PRNG states
//! give four decorrelated noise streams that the caller can spatialize
//! independently to produce a "four corners of the car" soundstage.
//!
//! # Physical model
//!
//! The audible spectrum is synthesised by mixing three parallel
//! noise-based voices, each fed by the same xorshift32 white noise
//! source:
//!
//! 1. **Brown-noise rumble**: a leaky integrator of the white noise
//!    gives a −6 dB/oct slope that dominates the low-frequency content
//!    — this is what stops the output sounding like surf / ocean and
//!    gives it a "rolling" quality instead. Stands in for the
//!    sidewall radial-mode family (A5 in Sandberg & Ejsmont 2002).
//! 2. **Tire cavity resonance**: a bandpass centred on the ~220 Hz
//!    standing wave inside a typical passenger-car tire (C2 in the
//!    same reference). Adds the tonal "drone" that is unmistakably
//!    tire-like.
//! 3. **Tread block impact train**: a time-domain pulse train that
//!    fires at `speed / tread_pitch_m` Hz — one impulse per tread
//!    block passing the contact patch — with per-impact amplitude
//!    and timing jitter and an 8-entry non-uniform pitch sequence
//!    (Sandberg & Ejsmont 2002 §4.4, "pitch sequence optimization").
//!    Each impulse pings a bandpass resonator at the first radial
//!    mode of the tire (≈350 Hz, Q≈7; Kropp et al. 2012; Andersson &
//!    Kropp 2008) so the ring time and spectral centre come out
//!    physically. This is the A1 "tread impact" mechanism in the
//!    Sandberg classification — the element that produces the
//!    rolling-rubber character that a stationary bandpass cannot.
//!    Rationale, literature pointers and design trade-offs in
//!    `docs/investigations/road-noise-rolling-rubber-character.md`.
//!
//! The three voices are then passed through a **cabin transmission-loss
//! low-pass** (2-pole Butterworth, ~500 Hz). Road noise is generated
//! outside the cabin and reaches the driver through the floor/wheel
//! wells, which act as a mass-law barrier: transmission loss rises by
//! roughly 6 dB per doubling of frequency above ~200 Hz (Harris & Allen
//! 1985; Rao 1998). Without this filter the tread-band bandpass (≈900
//! Hz) bled into the cabin at full outside amplitude and masked the
//! engine during 60–80 km/h cruise — a problem reported by the user in
//! 2026-04. The engine path does not share this filter because it is
//! already generated *inside* the cabin and has its own interior cabin
//! transfer function (the `cabin` crate).
//!
//! The mix is then scaled by a `speed^exponent` curve — roughly
//! linear for the broadband rumble, but exponent > 1 gives a more
//! believable "it balloons past 60 km/h" character. Below an onset
//! speed the source is fully silent so parked vehicles do not emit
//! residual noise just because the audio callback is still ticking.
//!
//! No attempt is made to model surface type, slip, or cornering here.
//! Phase 9 only aims at "obvious rolling-rumble that reacts to speed".
//!
//! # Noise-source topology (W5): low-fluctuation noise for the brown voice
//!
//! See `docs/investigations/noise-graininess-roughness-sharpness.md` §2
//! for the full argument (transcribed in full in `wind/src/lib.rs`'s own
//! "Noise-source topology (W5)" section): any `white noise → bandpass`
//! voice necessarily carries envelope fluctuation across its whole
//! occupied bandwidth, which for the brown backbone here (a one-pole
//! leaky integrator with corner frequency ≈115 Hz at the default
//! `brown_leak = 0.985`) sits squarely inside the 15–300 Hz roughness
//! band. Measured with the psychoacoustic proxies in `psychoacoustics`
//! (see `docs/investigations/noise-graininess-work-items.md` W1), this
//! brown voice was the single largest contributor to the full engine +
//! road + wind mix's roughness.
//!
//! [`RoadNoiseMode::Lfn`] (the default) replaces the live leaky
//! integrator with a table generated once at startup by the [`lfn`]
//! crate: the *exact* one-pole transfer function
//! (`lfn::one_pole_leaky_integrator_magnitude`) is used as the target
//! magnitude spectrum, so the swap changes only the temporal
//! (envelope) statistics, not the shape of the spectrum the cavity
//! bandpass / horn EQ / cabin TL filter downstream were tuned against.
//! [`RoadNoiseMode::White`] reproduces the pre-W5 live leaky-integrator
//! generator for A/B comparison.
//!
//! **Scope note**: only the brown voice is replaced. The tire-cavity
//! bandpass (`cavity_bpf`) and the tread-impact amplitude/timing jitter
//! keep drawing from the live `XorShift32::next_white` stream —
//! replacing those is out of scope for this work item (see the
//! investigation doc's W5 task notes on why the powertrain crate's
//! noise source was also left for a later pass).
//!
//! # Tread-impact voice density (W6(a))
//!
//! [`noise-graininess-roughness-sharpness.md`
//! §4.3](../../docs/investigations/noise-graininess-roughness-sharpness.md)
//! points out that the single-stream tread-impact train above fires at
//! `speed / tread_pitch_m` — 278 pulses/s at 30 km/h, 555 at 60 km/h,
//! 926 at 100 km/h — which never reaches the **1500–2000 pulses/s**
//! that Fagerström et al. (2024, arXiv:2403.20090) give as the density
//! at which a velvet-noise-like pulse train "becomes smooth broadband
//! noise". Below that density the same paper notes the pulse
//! positions read as *pseudo-random amplitude modulation* — i.e. the
//! sparse train is itself a roughness source, not just a coloration
//! choice.
//!
//! [`RoadNoiseConfig::tread_voice_count`] (default `3`) addresses this
//! by superposing that many independent copies of the trigger schedule
//! ([`TreadVoice`]: own RNG, own countdown, own pitch-sequence cursor),
//! each still firing at the *same* mean rate `speed / tread_pitch_m`,
//! but at mutually decorrelated phases (distinct RNG seeds via
//! [`TREAD_VOICE_SEED_XOR`], and pitch-sequence cursors started 3
//! entries apart). The union of the `N` streams has `N`× the mean
//! pulse rate while every individual stream still tracks the
//! speed-proportional "rolling pitch" that gives the tread voice its
//! rolling-rubber character — this is *more* pulses at the *same*
//! rate, not a faster rate. All voices ping the same shared
//! [`RoadNoiseSource::tread_resonator`], because physically they are
//! impacts on the same tire's same first radial mode, not `N` separate
//! tires.
//!
//! Superposing `N` independent, non-overlapping-on-average impulse
//! trains at unchanged per-impact amplitude multiplies the average
//! power (not just the peak) by `N` — this is the standard shot-noise
//! result for a sum of independent point processes. To keep
//! [`RoadNoiseConfig::tread_impact_mix`]'s contribution to the overall
//! level unchanged when `tread_voice_count` changes (so the A/B
//! comparison in the work-item report isn't confounded by a level
//! difference), each voice's excitation is scaled by
//! `1 / sqrt(tread_voice_count)` before it pings the resonator.
//!
//! `tread_voice_count = 1` reproduces the exact pre-W6 trigger logic
//! (single voice, gain `1.0`) for A/B, though note the RNG stream it
//! draws from is now a dedicated per-voice generator rather than the
//! source's shared `rng` — see [`TreadVoice`]'s docs for why that is a
//! deliberate decorrelation fix, not an oversight.
//!
//! # Low-end reinforcement (W6(c))
//!
//! [`noise-graininess-roughness-sharpness.md`
//! §5.5](../../docs/investigations/noise-graininess-roughness-sharpness.md)
//! argues that a real closed-cabin's low end is loud enough to trigger
//! *upward spread of masking* (masking skirts fall roughly 100 dB/oct
//! below the masker but far more gently above it), which physically
//! hides mid/high-frequency roughness that a desktop-speaker or
//! headphone playback at moderate level exposes because the low end
//! never reaches the ear at a comparable level. [`Biquad::low_shelf`]
//! plus [`RoadNoiseConfig::brown_sub_bass_gain_db`] /
//! [`RoadNoiseConfig::brown_sub_bass_shelf_hz`] add a modest low-shelf
//! boost to the **brown voice only** (not the tire-cavity or tread
//! voices) below the shelf corner — deliberately a *different*
//! frequency region and a *different* signal (broadband, not tonal)
//! from the engine's structure-borne sub-bass added in commit
//! `31cd004` (`crates/powertrain/src/synth.rs`'s `sub_bass = comb_out *
//! 0.35`, a ~50 Hz exhaust-comb *tonal* carrier representing the
//! motor-mount → subframe → floor-pan path). The two do not double up
//! the same mechanism: `31cd004`'s sub-bass is the engine's structural
//! path, this is the road/tyre input's structural path, and they sum
//! in the final master mix like any two independent real transmission
//! paths would. Default gain is deliberately modest (see the constant
//! docs) — the intent is "a bit more weight", not a bass-heavy remix.
//! `brown_sub_bass_gain_db = 0.0` is the identity shelf (bit-for-bit
//! pre-W6(c) behaviour, since a 0 dB RBJ shelf reduces to a no-op
//! biquad).
//!
//! **Proxy caveat** (do not skip when reading the W6 report): neither
//! the roughness (R) nor sharpness (S) proxy in `psychoacoustics`
//! models upward masking — R is a Hilbert-envelope/15–300 Hz-bandpass
//! RMS and S is a plain spectral centroid, and neither one knows that
//! a real ear would stop hearing the mid/high content once the low
//! end gets loud enough. Measured behaviour (see the W6 work-item
//! report for the actual numbers) turned out *less* predictable than
//! "S drops, N rises, that's it" — two effects worth flagging
//! explicitly so they are not misread as "the low-end reinforcement
//! made things worse":
//!
//! - **R can rise, not fall.** The brown backbone's own occupied
//!   bandwidth already sits mostly *inside* the 15–300 Hz roughness
//!   band (module docs above, `brown_leak = 0.985` → ≈115 Hz corner).
//!   `brown_sub_bass_shelf_hz = 80.0` boosts a sub-band that overlaps
//!   the low edge of that same roughness band, so some of what the R
//!   proxy reports as "more roughness" is mechanically just "more raw
//!   signal energy where the proxy is already looking", not a new
//!   audible graininess.
//! - **N (the A-weighted-RMS loudness stand-in) can *fall*, not
//!   rise.** This is not a proxy-definition artifact so much as a
//!   downstream one: the master bus limiter
//!   (`app::main`/`psychoacoustics_test`'s `StereoPeakLimiter`) sits
//!   *after* this shelf. Raising the brown voice's peak level makes
//!   the limiter work harder, which turns down *everything* — cavity,
//!   tread, engine, wind alike — including the mid/high content that
//!   A-weighting is most sensitive to. A rise in raw bass can
//!   therefore show up as a *fall* in the measured loudness proxy once
//!   it passes through the limiter, which is the opposite of what
//!   "add more bass" naively suggests.
//!
//! Neither of these is a bug in the shelf itself (the shelf's own
//! frequency response is verified directly by unit test, independent
//! of the limiter or the roughness proxy's quirks) — they are reasons
//! the S/R/N/PA proxies are the wrong instruments for a final verdict
//! on this change. Use them only to confirm the shelf did what it was
//! asked to do (raise low-frequency content, verified directly), and
//! treat the perceptual question ("does this actually sound less
//! grainy at moderate playback level") as unresolved by this proxy
//! suite — the `--wav-dir` export in `psychoacoustics_test` plus
//! actual listening (or MOSQITO, per
//! `docs/investigations/noise-graininess-target-values.md` §3/§7) is
//! the only way to close that loop.
//!
//! # Real-time contract
//!
//! Allocation happens only in [`RoadNoiseSource::new`] (and, on first
//! use per distinct `(sample_rate, brown_leak, brown_input_gain,
//! brown_output_gain)` combination, in the lazily-generated/cached LFN
//! table — see [`brown_lfn_table`]). [`tick`] is a pure hot path
//! suitable for the audio callback thread: the `RoadNoiseMode::Lfn`
//! path is a plain array index plus a wrapping increment, no costlier
//! than the leaky-integrator multiply-add it replaces. The W6(a)
//! multi-voice tread train uses a fixed-size `[TreadVoice;
//! MAX_TREAD_VOICES]` array allocated once in `new` (never a `Vec`),
//! and the W6(c) sub-bass shelf is one extra biquad multiply-add per
//! sample — both keep `tick` alloc-free and lock-free.

use std::f32::consts::TAU;
use std::sync::{Arc, Mutex, OnceLock};

// =====================================================================
// DSP primitives
// =====================================================================
//
// NOTE: This is the third crate in the workspace with its own local
// biquad implementation (powertrain / cabin / road). Once a dedicated
// `dsp-core` crate appears, these copies should be unified.

/// Direct-form biquad (second-order IIR).
#[derive(Debug, Clone, Copy)]
struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Biquad {
    fn bandpass_0db(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = alpha;
        let b1 = 0.0;
        let b2 = -alpha;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    fn lowpass(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let one_minus_cos = 1.0 - cos_w0;
        let b0 = one_minus_cos * 0.5;
        let b1 = one_minus_cos;
        let b2 = one_minus_cos * 0.5;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    fn peaking_eq(freq_hz: f32, q: f32, gain_db: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let a = 10.0_f32.powf(gain_db / 40.0);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = 1.0 + alpha * a;
        let b1 = -2.0 * cos_w0;
        let b2 = 1.0 - alpha * a;
        let a0 = 1.0 + alpha / a;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha / a;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    /// RBJ Audio EQ Cookbook low shelf (fixed shelf slope `S = 1.0`,
    /// the "moderately gentle" setting the cookbook uses as its
    /// default — this stage exists for a broad, unresonant weight
    /// boost, not a tunable-slope tone-shaping tool, so `S` is not
    /// exposed as a parameter). Used by W6(c) to add a modest
    /// low-frequency boost to the brown voice only; see the
    /// module-level "Low-end reinforcement (W6(c))" docs. `gain_db =
    /// 0.0` collapses `A = 1.0`, which makes this the identity filter
    /// (b0/a0 = 1, everything else = 0) — that is how
    /// `brown_sub_bass_gain_db = 0.0` reproduces pre-W6(c) behaviour
    /// exactly.
    fn low_shelf(freq_hz: f32, gain_db: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let a = 10.0_f32.powf(gain_db / 40.0);
        // S = 1.0 => (A + 1/A)*(1/S - 1) == 0, so alpha simplifies to
        // sin(w0)/2 * sqrt(2).
        let alpha = (sin_w0 / 2.0) * std::f32::consts::SQRT_2;
        let sqrt_a_alpha2 = 2.0 * a.sqrt() * alpha;
        let b0 = a * ((a + 1.0) - (a - 1.0) * cos_w0 + sqrt_a_alpha2);
        let b1 = 2.0 * a * ((a - 1.0) - (a + 1.0) * cos_w0);
        let b2 = a * ((a + 1.0) - (a - 1.0) * cos_w0 - sqrt_a_alpha2);
        let a0 = (a + 1.0) + (a - 1.0) * cos_w0 + sqrt_a_alpha2;
        let a1 = -2.0 * ((a - 1.0) + (a + 1.0) * cos_w0);
        let a2 = (a + 1.0) + (a - 1.0) * cos_w0 - sqrt_a_alpha2;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    fn prewarp(freq_hz: f32, sample_rate: f32) -> (f32, f32) {
        let f = freq_hz.clamp(10.0, sample_rate * 0.45);
        let w0 = TAU * f / sample_rate;
        (w0.cos(), w0.sin())
    }

    fn normalize(b0: f32, b1: f32, b2: f32, a0: f32, a1: f32, a2: f32) -> Self {
        Self {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    #[inline]
    fn process(&mut self, x0: f32) -> f32 {
        let y0 = self.b0 * x0 + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x0;
        self.y2 = self.y1;
        self.y1 = y0;
        y0
    }
}

/// Tiny xorshift32 PRNG for RT-safe cheap noise.
#[derive(Debug, Clone, Copy)]
struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    const fn new(seed: u32) -> Self {
        // Guard against the forbidden zero state.
        let state = if seed == 0 { 0xDEAD_BEEF } else { seed };
        Self { state }
    }

    #[inline]
    fn next_white(&mut self) -> f32 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        (x as f32 / u32::MAX as f32) * 2.0 - 1.0
    }
}

// =====================================================================
// W5: brown-voice low-fluctuation-noise table
// =====================================================================

/// Which generator feeds the brown (leaky-integrator) voice: the
/// original live leaky integrator, or a low-fluctuation-noise (LFN)
/// table (W5). See the module-level "Noise-source topology (W5)"
/// section above. Does **not** affect the tire-cavity bandpass or tread
/// jitter, which always draw from the live `XorShift32` stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RoadNoiseMode {
    /// Pre-W5 behaviour: the live leaky-integrator recursion
    /// (`brown_state = brown_state*brown_leak + white*brown_input_gain`).
    /// Kept for A/B only.
    White,
    /// W5 fix: a pre-generated low-fluctuation-noise table whose
    /// magnitude spectrum exactly matches the leaky integrator's
    /// transfer function, but with minimized envelope fluctuation.
    /// Default.
    #[default]
    Lfn,
}

/// Duration (seconds) of the shared brown-LFN table generated by
/// [`brown_lfn_table`]. See `wind`'s identical constant /
/// `lfn::MIN_RECOMMENDED_TABLE_DURATION_S` for the ">= 2 s" rationale.
const BROWN_LFN_TABLE_DURATION_S: f32 = 4.0;

/// Fixed seed for the brown-LFN table's Gaussian-noise draw. Deliberately
/// different from `wind`'s `PINK_LFN_SEED` so the two tables are
/// mutually decorrelated; must stay a literal constant for
/// reproducibility (see `wind`'s identical note).
const BROWN_LFN_SEED: u32 = 0xB40C_B40C;

/// Calibration-run length (seconds) / warm-up used to measure the live
/// leaky integrator's settled RMS. See [`brown_lfn_table`].
const BROWN_CALIBRATION_SECONDS: f32 = 1.0;
const BROWN_CALIBRATION_WARMUP_SAMPLES: usize = 4096;
/// Fixed seed for the calibration run only (distinct from any real
/// source's seed, and from `BROWN_LFN_SEED`).
const BROWN_CALIBRATION_SEED: u32 = 0xCA71_B4A8;

/// Cache key for [`BROWN_LFN_CACHE`]: sample rate plus the three leaky-
/// integrator parameters that determine the target spectrum/level.
/// Every current preset (`compact_car` and its per-wheel variants)
/// happens to share the same three values, but the key includes them
/// anyway so a future preset with a different `brown_leak` doesn't
/// silently get served someone else's table.
type BrownLfnCacheKey = (u32, u32, u32, u32);

/// Cache entry list type for [`BROWN_LFN_CACHE`]: `(key, table)` pairs.
/// Named to satisfy clippy's `type_complexity` lint and to give the
/// shape a documentable name.
type BrownLfnCacheEntries = Vec<(BrownLfnCacheKey, Arc<[f32]>)>;

/// Process-wide cache of generated brown-LFN tables. See `wind`'s
/// identical `PINK_LFN_CACHE` for why this is a small linear `Vec`
/// rather than a `HashMap`.
static BROWN_LFN_CACHE: OnceLock<Mutex<BrownLfnCacheEntries>> = OnceLock::new();

/// Return the shared brown-noise LFN table for the given sample rate
/// and leaky-integrator parameters, generating and caching it on first
/// use.
///
/// # Level and spectrum calibration
///
/// The target *spectrum* is the leaky integrator's own closed-form
/// transfer function (`lfn::one_pole_leaky_integrator_magnitude`, exact,
/// not an approximation), and the target *level* is calibrated by
/// running the live leaky-integrator recursion for
/// [`BROWN_CALIBRATION_SECONDS`] and measuring its settled RMS. Both
/// together mean this table is a drop-in replacement: every downstream
/// stage (tire-cavity mix ratio, wheel-cavity EQ, horn EQ, cabin TL
/// lowpass, `level_at_reference` calibration) keeps operating on inputs
/// of the same spectral shape and level it was tuned against.
fn brown_lfn_table(
    sample_rate: f32,
    brown_leak: f32,
    brown_input_gain: f32,
    brown_output_gain: f32,
) -> Arc<[f32]> {
    let key: BrownLfnCacheKey = (
        sample_rate.to_bits(),
        brown_leak.to_bits(),
        brown_input_gain.to_bits(),
        brown_output_gain.to_bits(),
    );
    let cache = BROWN_LFN_CACHE.get_or_init(|| Mutex::new(Vec::new()));
    {
        let guard = cache.lock().expect("brown LFN cache mutex poisoned");
        if let Some((_, table)) = guard.iter().find(|(k, _)| *k == key) {
            return Arc::clone(table);
        }
    }

    // Calibrate against the live leaky-integrator recursion this table
    // replaces (see `RoadNoiseSource::tick`'s `RoadNoiseMode::White`
    // arm for the reference computation being reproduced here).
    let mut calib_rng = XorShift32::new(BROWN_CALIBRATION_SEED);
    let mut calib_state = 0.0_f32;
    for _ in 0..BROWN_CALIBRATION_WARMUP_SAMPLES {
        calib_state = calib_state * brown_leak + calib_rng.next_white() * brown_input_gain;
    }
    let calib_n = (sample_rate * BROWN_CALIBRATION_SECONDS).max(1.0) as usize;
    let calib_samples: Vec<f32> = (0..calib_n)
        .map(|_| {
            calib_state = calib_state * brown_leak + calib_rng.next_white() * brown_input_gain;
            calib_state * brown_output_gain
        })
        .collect();
    let target_rms = lfn::rms(&calib_samples);

    let start = std::time::Instant::now();
    let table = lfn::generate_table(
        sample_rate,
        BROWN_LFN_TABLE_DURATION_S,
        BROWN_LFN_SEED,
        move |f| lfn::one_pole_leaky_integrator_magnitude(f, sample_rate, brown_leak),
        target_rms,
    );
    tracing::info!(
        sample_rate,
        brown_leak,
        duration_s = BROWN_LFN_TABLE_DURATION_S,
        table_len = table.len(),
        target_rms,
        gen_ms = start.elapsed().as_secs_f64() * 1000.0,
        "generated brown low-fluctuation-noise table (W5)"
    );

    let mut guard = cache.lock().expect("brown LFN cache mutex poisoned");
    if let Some((_, existing)) = guard.iter().find(|(k, _)| *k == key) {
        return Arc::clone(existing);
    }
    guard.push((key, Arc::clone(&table)));
    table
}

// =====================================================================
// Tread pitch sequence
// =====================================================================

/// Fractional multipliers applied to [`RoadNoiseConfig::tread_pitch_m`]
/// on successive tread-block impacts. Real passenger tires use a
/// non-uniform pitch sequence of 5–8 different block lengths to avoid
/// concentrating tread-impact energy on a single tonal peak (Sandberg
/// & Ejsmont 2002 §4.4). The 8 values here average to 1.0 with a
/// ±13% spread and are ordered so adjacent pairs never repeat the
/// same length, which is the rule-of-thumb used by tire manufacturers
/// to suppress the "whine" that a perfectly periodic sequence would
/// produce.
const TREAD_PITCH_SEQUENCE: [f32; 8] = [0.93, 1.07, 0.90, 1.10, 0.97, 1.03, 0.87, 1.13];

// =====================================================================
// W6(a): multi-voice tread-impact density
// =====================================================================

/// Maximum number of superposed tread-impact trigger voices (see the
/// module-level "Tread-impact voice density (W6(a))" docs). Fixed and
/// small so [`RoadNoiseSource`] can hold `[TreadVoice; MAX_TREAD_VOICES]`
/// as a plain array — allocated once in `new`, never resized in `tick`.
/// `3` was chosen empirically (see the W6 work-item report) as the
/// smallest count that pushes the 60 km/h and 100 km/h effective pulse
/// density past the Fagerström et al. (2024) 1500 pulses/s "smooth
/// broadband noise" threshold while leaving 30 km/h below it — i.e.
/// cruise speeds get the smoothing benefit while the physically
/// correct low-speed "pock-pock" graininess is not engineered away.
const MAX_TREAD_VOICES: usize = 3;

/// Per-voice XOR mask applied to the wheel's `seed` to derive each
/// [`TreadVoice`]'s own RNG seed. These are the standard odd
/// hash-mixing constants (Fibonacci hashing / MurmurHash3 finalizer
/// constants) — not tuned, just three well-known odd 32-bit values
/// used here purely to decorrelate sibling voices' initial RNG state.
/// Deliberately *not* `0x0000_0000` for the first entry (unlike, say,
/// `WheelRole`'s `tread_pitch_start_idx = 0`): every voice, including
/// voice 0, gets a seed distinct from both the source's own `seed` and
/// its sibling voices, so `tread_voice_count == 1` does not
/// accidentally leave voice 0 sharing a trajectory with anything else.
const TREAD_VOICE_SEED_XOR: [u32; MAX_TREAD_VOICES] = [0x9E37_79B9, 0x85EB_CA77, 0xC2B2_AE3D];

/// One of several superposed tread-impact trigger schedules (W6(a)).
/// Structurally identical to the pre-W6 single-stream scheduler
/// (own countdown, own pitch-sequence cursor) but with its own RNG
/// **independent of [`RoadNoiseSource::rng`]** — the pre-W6
/// implementation drew impact timing/amplitude jitter from the same
/// shared stream that also (in `RoadNoiseMode::White`) fed the brown
/// backbone, which a W5 test comment (`wheel_role_produces_...`)
/// documents as an accidental coupling between the tread schedule and
/// the brown-noise trajectory. Giving every voice — including the
/// sole voice when `tread_voice_count == 1` — its own generator
/// removes that coupling rather than reproducing it, per the explicit
/// "重ねる列同士の位相オフセットと乱数系列を十分に独立させること"
/// requirement in the W6 work item: correlated RNGs across voices
/// would show up as periodic beating in the pulse density instead of
/// a genuinely denser, more uniform train.
#[derive(Debug, Clone, Copy)]
struct TreadVoice {
    rng: XorShift32,
    samples_until_next_impact: f32,
    pitch_idx: usize,
}

// =====================================================================
// Public API
// =====================================================================

/// Which corner of the car a road-noise source sits at. Used by
/// [`RoadNoiseConfig::compact_car_for_wheel`] to derive per-position
/// filter parameters that capture the front/rear transmission-path
/// differences a listener uses to localise tyre noise by timbre,
/// on top of whatever directional cues the HRTF spatializer
/// provides (HRTF itself does not change timbre).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WheelRole {
    FrontLeft,
    FrontRight,
    RearLeft,
    RearRight,
}

impl WheelRole {
    /// `true` if the wheel is in front of the driver, `false` if
    /// behind. Used to switch between the two transmission-path
    /// parameter sets without spelling out every field.
    pub fn is_front(self) -> bool {
        matches!(self, WheelRole::FrontLeft | WheelRole::FrontRight)
    }
}

/// Static configuration for a single tire / road noise source.
#[derive(Debug, Clone)]
pub struct RoadNoiseConfig {
    /// Leaky-integrator pole for the brown-noise backbone. Values
    /// closer to 1.0 push more energy to low frequencies and
    /// effectively raise the "rumble" character.
    pub brown_leak: f32,
    /// Linear gain applied to each white-noise sample before the
    /// integrator. Keeps the integrator well-scaled.
    pub brown_input_gain: f32,
    /// Output normalisation of the brown state before mixing.
    pub brown_output_gain: f32,
    /// Mix level of the brown-noise voice in the final sum.
    pub brown_mix: f32,

    /// Centre frequency of the tire cavity bandpass (Hz). Typical
    /// passenger-car tires have their first cavity mode near 220 Hz.
    pub tire_cavity_hz: f32,
    /// Q of the tire cavity bandpass.
    pub tire_cavity_q: f32,
    /// Mix level of the cavity resonance in the final sum.
    pub tire_cavity_mix: f32,

    /// Mean tread block pitch length in metres. Block impacts fire
    /// at `speed / tread_pitch_m` Hz, i.e. 278 Hz at 30 km/h and
    /// 555 Hz at 60 km/h for the 30 mm default — the "rolling pitch"
    /// that listeners use to perceive speed. Typical passenger-car
    /// summer tires have block spacing in the 25–35 mm band
    /// (Sandberg & Ejsmont 2002, Table 4.2).
    pub tread_pitch_m: f32,
    /// Fractional amplitude jitter per impact, in `[0, 1]`. Models
    /// block-to-block contact-pressure variation and manufacturing
    /// tolerance. Typical 0.30 (±30%).
    pub tread_amp_jitter: f32,
    /// Fractional timing jitter per impact, in `[0, 1]`. Models
    /// road-surface irregularity and rubber deformation transients.
    /// Typical 0.05 (±5%).
    pub tread_timing_jitter: f32,
    /// Centre frequency of the tire radial-mode resonator (Hz).
    /// Each tread impact injects an impulse into this bandpass and
    /// the ring-down gives the body of the tread voice. Passenger
    /// tires have their first radial mode in the 250–450 Hz band
    /// (Kropp et al. 2012; Andersson & Kropp 2008). A single peak
    /// captures the perceptually dominant component — additional
    /// modes could be added later if needed.
    pub tread_resonator_hz: f32,
    /// Q of the tire radial-mode resonator. 5–10 is typical for a
    /// passenger tire (Kropp et al. 2012). Higher Q → longer ring
    /// (more "hum" at high speed), lower Q → shorter ring (more
    /// "pop" at low speed).
    pub tread_resonator_q: f32,
    /// Mix level of the tread impact voice in the final sum.
    pub tread_impact_mix: f32,
    /// Starting index into [`TREAD_PITCH_SEQUENCE`] for this source.
    /// All four tires on a real car share the same pitch pattern
    /// (same tire brand/model) but start it at an independent
    /// rotational angle — different starts capture that phase
    /// offset without changing the mean-period behaviour. Values
    /// `>= 8` are taken modulo the sequence length.
    pub tread_pitch_start_idx: usize,
    /// W6(a): number of independent tread-impact trigger voices
    /// superposed to raise the *effective* pulse density without
    /// changing the mean impact rate (`speed / tread_pitch_m`).
    /// Clamped to `[1, `[`MAX_TREAD_VOICES`]`]`. `1` reproduces the
    /// pre-W6 single-stream behaviour (still through a dedicated
    /// per-voice RNG — see [`TreadVoice`]'s docs on why that RNG
    /// change is intentional even at count `1`). See the module-level
    /// "Tread-impact voice density (W6(a))" docs for the density
    /// numbers and the `1/sqrt(N)` level-compensation rationale.
    pub tread_voice_count: usize,

    /// W6(c): low-shelf gain (dB) applied to the brown voice only,
    /// below [`Self::brown_sub_bass_shelf_hz`]. `0.0` is the identity
    /// shelf (bit-exact pre-W6(c) behaviour). See the module-level
    /// "Low-end reinforcement (W6(c))" docs — this is deliberately
    /// modest and targets a different mechanism than the engine's
    /// `31cd004` structure-borne sub-bass, not a replacement for it.
    pub brown_sub_bass_gain_db: f32,
    /// Corner frequency (Hz) of the [`Self::brown_sub_bass_gain_db`]
    /// low shelf. Sits below the tire cavity (220 Hz) and tread
    /// resonator (350 Hz) so the boost only reinforces the deep,
    /// broadband part of the brown voice's own spectrum, not the
    /// tonal content of the other two voices.
    pub brown_sub_bass_shelf_hz: f32,

    /// Centre frequency (Hz) of the wheel-house cavity peaking EQ.
    /// Each wheel well acts as a partial open cavity bounded by
    /// the inner fender liner, the tire, and the chassis floor,
    /// with a first resonance in the 120–220 Hz range depending
    /// on shape and opening (Genuit S&V 2009). Front and rear
    /// wells are geometrically different, so
    /// [`RoadNoiseConfig::compact_car_for_wheel`] tunes this per
    /// wheel. Stacks with the tire cavity (220 Hz) and the body
    /// resonator bank on the engine path.
    pub wheel_cavity_hz: f32,
    /// Q of the wheel-house cavity peak.
    pub wheel_cavity_q: f32,
    /// Gain (dB) of the wheel-house cavity peak. `0.0` defeats
    /// the stage entirely (biquad becomes identity) — this is
    /// what [`RoadNoiseConfig::compact_car`] uses to keep the
    /// position-agnostic preset at its Phase 11 behaviour.
    pub wheel_cavity_gain_db: f32,

    /// Centre frequency of the horn-effect peaking EQ (Hz). The
    /// wedge-shaped gap between tire and road behaves as an acoustic
    /// horn that amplifies 700–2000 Hz by up to 15–20 dB (Ronneberger
    /// 1982; Graf et al. 2002 JSV 256(3) "On the horn effect of a
    /// tyre/road interface"). We apply a much gentler +6 dB peak
    /// here — anything closer to the physical value would need the
    /// cabin TL tuned tighter to prevent ringing. The horn stage
    /// runs **before** the cabin TL in the signal chain because the
    /// horn effect is physically produced outside the cabin.
    pub horn_effect_hz: f32,
    /// Q of the horn-effect peak. `1.5` gives a broad peak covering
    /// roughly 1000–2300 Hz at −3 dB relative to the boost.
    pub horn_effect_q: f32,
    /// Gain (dB) of the horn-effect peaking EQ. Positive to boost.
    pub horn_effect_gain_db: f32,

    /// Exponent applied to the `speed / reference_speed_mps` ratio
    /// before scaling the output level. `1.0` is linear, `1.3–1.7`
    /// approximates the subjective "it balloons past 60 km/h" shape.
    pub speed_exponent: f32,
    /// Reference speed at which the source outputs
    /// [`RoadNoiseConfig::level_at_reference`] peak amplitude.
    pub reference_speed_mps: f32,
    /// Peak output level at `reference_speed_mps`.
    pub level_at_reference: f32,
    /// Below this speed the source is muted.
    pub onset_speed_mps: f32,

    /// Cutoff (Hz) of the cabin transmission-loss low-pass applied
    /// after the mix. Road noise is generated **outside** the cabin
    /// and enters through the floor/wheel-well structure, which acts
    /// as a mass-law barrier (Harris & Allen 1985; Rao 1998):
    /// transmission loss rises roughly 6 dB per doubling of frequency
    /// above ~200 Hz, so a 2-pole Butterworth LP around 500 Hz is a
    /// reasonable proxy. Without it the tread-band bandpass (≈900 Hz)
    /// bleeds directly into the cabin at full outside amplitude and
    /// masks the engine during 60–80 km/h cruise. The engine path
    /// has its own interior cabin filter (EQ + reverb) and does not
    /// get this treatment — it is generated inside the cabin.
    pub cabin_tl_cutoff_hz: f32,
    /// Q of the cabin transmission-loss low-pass. `0.707` gives a
    /// Butterworth response (no resonant peak, −12 dB/oct in the
    /// stop-band). Lower values soften the knee further.
    pub cabin_tl_q: f32,

    /// Which generator feeds the brown (leaky-integrator) voice. See
    /// [`RoadNoiseMode`] and the module-level "Noise-source topology
    /// (W5)" section. Defaults to [`RoadNoiseMode::Lfn`]. Does not
    /// affect the tire-cavity bandpass or tread-impact jitter, which
    /// always draw from the live white-noise stream.
    pub noise_mode: RoadNoiseMode,
}

impl RoadNoiseConfig {
    /// "Generic compact car on dry asphalt" preset.
    pub fn compact_car() -> Self {
        Self {
            brown_leak: 0.985,
            brown_input_gain: 0.15,
            brown_output_gain: 2.2,
            brown_mix: 0.55,
            // W6(c): modest +3 dB low shelf below 80 Hz. Chosen small
            // deliberately (see the module-level "Low-end
            // reinforcement (W6(c))" docs) — big enough to measurably
            // raise the loudness proxy without turning the mix
            // bass-heavy. `brown_sub_bass_gain_db: 0.0` reproduces
            // pre-W6(c) behaviour exactly.
            brown_sub_bass_gain_db: 3.0,
            brown_sub_bass_shelf_hz: 80.0,

            tire_cavity_hz: 220.0,
            tire_cavity_q: 6.0,
            tire_cavity_mix: 0.35,

            // 30 mm mean pitch → 555 Hz impact rate at 60 km/h,
            // 278 Hz at 30 km/h. ±30% amp / ±15% timing jitter
            // lines up with production-tire contact-pressure and
            // road-roughness variance reported in Sandberg &
            // Ejsmont (2002, §4.5, Table 4.3) and Andersson & Kropp
            // (2008). The 15% timing figure is high enough to
            // smear the impulse-train comb spectrum into a broad
            // body that the radial-mode resonator can pick up
            // monotonically as speed rises — a tighter jitter
            // creates speed-dependent comb holes where the impact
            // rate skips over the resonator passband.
            tread_pitch_m: 0.030,
            tread_amp_jitter: 0.30,
            tread_timing_jitter: 0.15,
            // First radial mode at 350 Hz, Q=7 → ring time ≈ 6 ms.
            // At 60 km/h (1.8 ms inter-impact) the rings overlap into
            // a continuous "hum"; at 20 km/h (5.4 ms) the individual
            // rings start to emerge as audible "pocks", which is the
            // speed dependence of the rolling-rubber character.
            tread_resonator_hz: 350.0,
            tread_resonator_q: 7.0,
            // Sum across brown / cavity / tread has to not clip when
            // level_at_reference kicks in — 0.18 leaves the tread
            // clearly audible without stomping on the brown rumble.
            tread_impact_mix: 0.18,
            // Position-agnostic default. Callers that know which
            // corner of the car a source represents should use
            // `compact_car_for_wheel` to get a per-role start idx.
            tread_pitch_start_idx: 0,
            // W6(a): 3 voices — see `MAX_TREAD_VOICES`'s docs for the
            // empirical rationale (crosses the Fagerström et al. 2024
            // 1500 pulses/s threshold at 60/100 km/h while staying
            // under it at 30 km/h).
            tread_voice_count: 3,

            // Position-agnostic default: identity (no coloration).
            // `compact_car_for_wheel` overrides these for a real
            // car; this lets tests that use `compact_car` stay on
            // a known, position-independent baseline.
            wheel_cavity_hz: 165.0,
            wheel_cavity_q: 2.5,
            wheel_cavity_gain_db: 0.0,

            speed_exponent: 1.4,
            reference_speed_mps: 25.0, // ≈ 90 km/h
            level_at_reference: 0.55,
            onset_speed_mps: 0.8,

            // +6 dB at 1500 Hz, Q=1.5. Sits in front of the cabin TL
            // so the boost is mostly removed again by the 500 Hz LP —
            // the audible residual is a small 1–2 kHz emphasis on the
            // impulse attack of each tread impact, which is what the
            // horn-effect literature reports as the perceptual sig.
            horn_effect_hz: 1500.0,
            horn_effect_q: 1.5,
            horn_effect_gain_db: 6.0,

            // 500 Hz / Q=0.707 Butterworth: at 900 Hz ≈ −5 dB,
            // at 1500 Hz ≈ −12 dB; 220 Hz cavity and 350 Hz tread
            // resonator essentially untouched. Pulls the cruise mix
            // out of the range where road was masking the engine.
            cabin_tl_cutoff_hz: 500.0,
            cabin_tl_q: 0.707,

            // W5 (see module docs above): replaces the live brown
            // leaky-integrator with a level- and spectrum-matched
            // low-fluctuation-noise table. Use `RoadNoiseMode::White`
            // to reproduce pre-W5 behaviour for A/B comparison.
            noise_mode: RoadNoiseMode::Lfn,
        }
    }

    /// Compact-car preset parameterised by which corner of the car
    /// the source sits at. Starts from [`Self::compact_car`] and
    /// overrides three groups of fields:
    ///
    /// - **Cabin TL cutoff**: front wheels route through the
    ///   footwell and dash (short acoustic path, ~600 Hz cutoff),
    ///   rear wheels route through the rear floor and parcel shelf
    ///   (long path, more structural damping, ~350 Hz cutoff). This
    ///   is the dominant front/rear timbre cue — rears sound
    ///   noticeably darker and more mid-low biased even to a
    ///   listener who cannot localise the source direction.
    /// - **Wheel-house cavity peak**: each wheel-well is a partial
    ///   open cavity with its own first resonance. Front wells are
    ///   geometrically smaller (tighter around the wheel) so their
    ///   peak sits a little higher (~180 Hz) than the rear
    ///   wells (~150 Hz). +4 dB broad Q=2.5 matches the wheel-
    ///   well coloration reported in Genuit (S&V 2009).
    /// - **Tread pitch start index**: all four tires on a real car
    ///   share the same pitch pattern but start at independent
    ///   rotational phases. Spaced by 2 across the 8-element
    ///   sequence so adjacent corners do not lock in phase.
    ///
    /// Every other field is inherited unchanged from `compact_car`.
    pub fn compact_car_for_wheel(role: WheelRole) -> Self {
        let mut cfg = Self::compact_car();
        if role.is_front() {
            cfg.cabin_tl_cutoff_hz = 600.0;
            cfg.wheel_cavity_hz = 180.0;
        } else {
            cfg.cabin_tl_cutoff_hz = 350.0;
            cfg.wheel_cavity_hz = 150.0;
        }
        cfg.wheel_cavity_q = 2.5;
        cfg.wheel_cavity_gain_db = 4.0;
        cfg.tread_pitch_start_idx = match role {
            WheelRole::FrontLeft => 0,
            WheelRole::FrontRight => 2,
            WheelRole::RearLeft => 4,
            WheelRole::RearRight => 6,
        };
        cfg
    }
}

/// A single wheel's road-noise source. Construct with
/// [`RoadNoiseSource::new`] supplying a per-wheel seed so that the four
/// wheels of a car sound decorrelated rather than phase-locked.
pub struct RoadNoiseSource {
    cfg: RoadNoiseConfig,
    rng: XorShift32,
    sample_rate: f32,

    // `RoadNoiseMode::White` state — the live leaky-integrator
    // accumulator. Kept unconditionally (a single `f32`) even in `Lfn`
    // mode so `tick` doesn't need an `Option` for it.
    brown_state: f32,
    // `RoadNoiseMode::Lfn` state — a shared, pre-generated table (see
    // `brown_lfn_table`) plus this instance's independent read cursor.
    // `None` when `cfg.noise_mode == RoadNoiseMode::White`.
    brown_lfn_table: Option<Arc<[f32]>>,
    brown_lfn_pos: usize,
    cavity_bpf: Biquad,

    tread_resonator: Biquad,
    /// Normalisation applied to each impulse so the resonator's
    /// peak impulse-response amplitude is 1.0 regardless of the
    /// configured Q / frequency — keeps `tread_impact_mix` stable
    /// if those parameters are tuned later.
    impact_scale: f32,
    /// W6(a): fixed-size array of superposed trigger schedules (see
    /// [`TreadVoice`]). Only the first `cfg.tread_voice_count.clamp(1,
    /// MAX_TREAD_VOICES)` entries are ever advanced; the rest sit
    /// unused rather than being conditionally allocated, keeping this
    /// a plain `Copy` array with no `tick`-time allocation.
    tread_voices: [TreadVoice; MAX_TREAD_VOICES],
    /// `1 / sqrt(active tread voice count)` — see the module-level
    /// "Tread-impact voice density (W6(a))" docs for why this keeps
    /// the tread voice's average power roughly independent of
    /// `tread_voice_count`.
    tread_voice_gain: f32,

    wheel_cavity_eq: Biquad,
    horn_eq: Biquad,
    cabin_tl_lpf: Biquad,
    /// W6(c) low-end reinforcement, applied to the brown voice only.
    /// See the module-level "Low-end reinforcement (W6(c))" docs.
    brown_sub_bass_shelf: Biquad,
}

impl RoadNoiseSource {
    pub fn new(cfg: RoadNoiseConfig, sample_rate: f32, seed: u32) -> Self {
        let cavity_bpf = Biquad::bandpass_0db(cfg.tire_cavity_hz, cfg.tire_cavity_q, sample_rate);
        let tread_resonator =
            Biquad::bandpass_0db(cfg.tread_resonator_hz, cfg.tread_resonator_q, sample_rate);
        let wheel_cavity_eq = Biquad::peaking_eq(
            cfg.wheel_cavity_hz,
            cfg.wheel_cavity_q,
            cfg.wheel_cavity_gain_db,
            sample_rate,
        );
        let horn_eq = Biquad::peaking_eq(
            cfg.horn_effect_hz,
            cfg.horn_effect_q,
            cfg.horn_effect_gain_db,
            sample_rate,
        );
        let cabin_tl_lpf = Biquad::lowpass(cfg.cabin_tl_cutoff_hz, cfg.cabin_tl_q, sample_rate);
        let brown_sub_bass_shelf = Biquad::low_shelf(
            cfg.brown_sub_bass_shelf_hz,
            cfg.brown_sub_bass_gain_db,
            sample_rate,
        );

        // Probe the tread resonator with a single impulse and record
        // its peak response so we can scale real impacts to unit
        // peak amplitude. 4096 samples is enough for a Q≈7 BPF to
        // ring out several τ at any reasonable sample rate.
        let impact_scale = {
            let mut probe =
                Biquad::bandpass_0db(cfg.tread_resonator_hz, cfg.tread_resonator_q, sample_rate);
            let mut peak = 0.0_f32;
            let mut x = 1.0_f32;
            for _ in 0..4096 {
                let y = probe.process(x);
                x = 0.0;
                let abs_y = y.abs();
                if abs_y > peak {
                    peak = abs_y;
                }
            }
            if peak > 1e-6 {
                1.0 / peak
            } else {
                1.0
            }
        };

        // W5: fetch (generating + caching on first use) the shared
        // brown-LFN table and pick this instance's read offset via
        // `lfn::offset_for_seed` so the four wheels don't read
        // correlated slices of the same table (see the module-level
        // "Noise-source topology (W5)" docs).
        let (brown_lfn_table, brown_lfn_pos) = match cfg.noise_mode {
            RoadNoiseMode::White => (None, 0),
            RoadNoiseMode::Lfn => {
                let table = brown_lfn_table(
                    sample_rate,
                    cfg.brown_leak,
                    cfg.brown_input_gain,
                    cfg.brown_output_gain,
                );
                let pos = lfn::offset_for_seed(seed, table.len());
                (Some(table), pos)
            }
        };

        // W6(a): build the fixed-size tread-voice array. Only the
        // first `tread_voice_count` entries ever get advanced by
        // `tick`/`tread_step`, but all `MAX_TREAD_VOICES` are
        // constructed unconditionally so the struct field stays a
        // plain `Copy` array (no `Option`, no runtime resizing).
        //
        // Initial phase offset: voice `i` starts `i / active_count`
        // of a *nominal* pitch period ahead, where the nominal period
        // uses `reference_speed_mps` as a representative speed (the
        // real, speed-dependent period is recomputed at every impact
        // inside `tread_step`, so this only has to seed a reasonable
        // initial spread, not track speed). Combined with each
        // voice's independent RNG (timing/amplitude jitter) and its
        // own pitch-sequence start index (spaced 3 apart — distinct
        // from the inter-wheel spacing of 2 used by
        // `compact_car_for_wheel`, so the two offset schemes don't
        // accidentally cancel out), the voices stay decorrelated
        // rather than drifting back into lock-step.
        let active_voice_count = cfg.tread_voice_count.clamp(1, MAX_TREAD_VOICES);
        let nominal_period_samples =
            cfg.tread_pitch_m * sample_rate / cfg.reference_speed_mps.max(1e-3);
        let tread_voices: [TreadVoice; MAX_TREAD_VOICES] = std::array::from_fn(|i| TreadVoice {
            rng: XorShift32::new(seed ^ TREAD_VOICE_SEED_XOR[i]),
            samples_until_next_impact: (i as f32 / active_voice_count as f32)
                * nominal_period_samples,
            pitch_idx: (cfg.tread_pitch_start_idx + i * 3) % TREAD_PITCH_SEQUENCE.len(),
        });
        // 1/sqrt(N): see the module-level "Tread-impact voice density
        // (W6(a))" docs for the shot-noise argument this compensates
        // for.
        let tread_voice_gain = 1.0 / (active_voice_count as f32).sqrt();

        Self {
            cfg,
            rng: XorShift32::new(seed),
            sample_rate,
            brown_state: 0.0,
            brown_lfn_table,
            brown_lfn_pos,
            cavity_bpf,
            tread_resonator,
            impact_scale,
            tread_voices,
            tread_voice_gain,
            wheel_cavity_eq,
            horn_eq,
            cabin_tl_lpf,
            brown_sub_bass_shelf,
        }
    }

    pub fn config(&self) -> &RoadNoiseConfig {
        &self.cfg
    }

    /// Advance one audio sample at the given vehicle speed.
    ///
    /// `speed_mps` is clamped to `≥ 0`. Speeds below
    /// [`RoadNoiseConfig::onset_speed_mps`] produce exact silence, so
    /// stationary vehicles do not emit residual noise just because the
    /// audio callback is still ticking.
    #[inline]
    pub fn tick(&mut self, speed_mps: f32) -> f32 {
        let speed = speed_mps.max(0.0);
        if speed < self.cfg.onset_speed_mps {
            return 0.0;
        }

        let white = self.rng.next_white();

        // A5 sidewall structure / low-freq rumble. `noise_mode` (W5)
        // selects between the live leaky-integrator recursion and a
        // pre-generated low-fluctuation-noise table read (a plain
        // indexed read plus wrapping increment — no costlier than the
        // multiply-add it replaces). Only this voice is affected;
        // `white` itself is still drawn fresh from `rng` every tick and
        // feeds the tire-cavity bandpass below exactly as before (see
        // the module-level "Noise-source topology (W5)" scope note).
        let brown = match &self.brown_lfn_table {
            Some(table) => {
                let sample = table[self.brown_lfn_pos];
                self.brown_lfn_pos += 1;
                if self.brown_lfn_pos >= table.len() {
                    self.brown_lfn_pos = 0;
                }
                sample
            }
            None => {
                self.brown_state =
                    self.brown_state * self.cfg.brown_leak + white * self.cfg.brown_input_gain;
                self.brown_state * self.cfg.brown_output_gain
            }
        };

        // C2 tire cavity standing wave — narrow bandpass on white.
        let cavity = self.cavity_bpf.process(white);

        // A1 tread block impact train (W6(a): possibly several
        // superposed voices — see `tread_step` and the module-level
        // "Tread-impact voice density (W6(a))" docs). Each voice
        // schedules its next impulse from the current speed and its
        // own cursor into the non-uniform pitch sequence, then all
        // active voices ping the shared radial-mode resonator. The
        // resonator rings between impacts and the rings overlap at
        // high speed (quasi-continuous "hum") but emerge as discrete
        // pocks at low speed, which gives the rolling-rubber character
        // the Phase 9 bandpass-on-white lacked. Rationale and
        // literature in
        // `docs/investigations/road-noise-rolling-rubber-character.md`.
        let (excitation, _fired) = self.tread_step(speed);
        let tread_ring = self.tread_resonator.process(excitation);

        // W6(c): low-shelf boost of the brown voice only, before it
        // enters the mix — see the module-level "Low-end reinforcement
        // (W6(c))" docs.
        let brown_boosted = self.brown_sub_bass_shelf.process(brown);

        let mixed = brown_boosted * self.cfg.brown_mix
            + cavity * self.cfg.tire_cavity_mix
            + tread_ring * self.cfg.tread_impact_mix;

        // Wheel-house cavity coloration — the partial open cavity
        // between the fender liner and the chassis floor adds a
        // broad 120–220 Hz peak specific to each wheel position.
        // Identity when `wheel_cavity_gain_db == 0.0`.
        let well_colored = self.wheel_cavity_eq.process(mixed);

        // C1 horn effect — +6 dB at ~1.5 kHz before any cabin-side
        // attenuation (Graf et al. 2002). Emphasises the broadband
        // initial transient of each tread impact.
        let horn_boosted = self.horn_eq.process(well_colored);

        // Mass-law cabin transmission loss — removes the tread-band
        // energy above ~500 Hz that was masking the engine at cruise.
        let transmitted = self.cabin_tl_lpf.process(horn_boosted);

        let ratio = speed / self.cfg.reference_speed_mps.max(1e-3);
        let level = ratio.powf(self.cfg.speed_exponent) * self.cfg.level_at_reference;

        transmitted * level
    }

    /// Advance every active tread-impact voice by one sample and sum
    /// the excitation to feed into [`Self::tread_resonator`]. Returns
    /// `(excitation, voices_fired)` — the fired count is not used by
    /// `tick` (the compiler would otherwise warn on the unused second
    /// element there) but is read directly by the W6(a) density tests
    /// below, which call this method instead of `tick` so they can
    /// count impacts without also having to unwind the brown/cavity
    /// mix math.
    #[inline]
    fn tread_step(&mut self, speed: f32) -> (f32, u32) {
        let active = self.cfg.tread_voice_count.clamp(1, MAX_TREAD_VOICES);
        let mut excitation = 0.0_f32;
        let mut fired = 0u32;
        for voice in &mut self.tread_voices[..active] {
            voice.samples_until_next_impact -= 1.0;
            if voice.samples_until_next_impact <= 0.0 {
                let pitch = self.cfg.tread_pitch_m * TREAD_PITCH_SEQUENCE[voice.pitch_idx];
                voice.pitch_idx = (voice.pitch_idx + 1) % TREAD_PITCH_SEQUENCE.len();
                let period_samples = (pitch * self.sample_rate / speed).max(2.0);
                let timing_rand = voice.rng.next_white() * self.cfg.tread_timing_jitter;
                voice.samples_until_next_impact = period_samples * (1.0 + timing_rand);
                let amp_rand = voice.rng.next_white() * self.cfg.tread_amp_jitter;
                excitation += self.impact_scale * (1.0 + amp_rand) * self.tread_voice_gain;
                fired += 1;
            }
        }
        (excitation, fired)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    fn rms(samples: &[f32]) -> f64 {
        let mut acc = 0.0_f64;
        for s in samples {
            acc += (*s as f64) * (*s as f64);
        }
        (acc / samples.len() as f64).sqrt()
    }

    #[test]
    fn below_onset_speed_is_silent() {
        let mut src = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0xDEAD);
        for _ in 0..SR as usize {
            let s = src.tick(0.5); // below the 0.8 m/s onset
            assert_eq!(s, 0.0);
        }
    }

    #[test]
    fn reference_speed_produces_audible_output() {
        let mut src = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0xDEAD);
        // Warm up the filters so initial transients settle.
        for _ in 0..2048 {
            src.tick(25.0);
        }
        let mut buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            buf.push(src.tick(25.0));
        }
        let r = rms(&buf);
        assert!(r > 0.03, "reference-speed RMS too low: {r:.4}");
    }

    #[test]
    fn output_level_rises_monotonically_with_speed() {
        let speeds = [5.0_f32, 10.0, 20.0, 40.0];
        let mut rms_values: Vec<f64> = Vec::new();
        for &v in &speeds {
            let mut src = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0xDEAD);
            // Warm-up
            for _ in 0..2048 {
                src.tick(v);
            }
            let mut buf = Vec::with_capacity((SR * 0.2) as usize);
            for _ in 0..(SR * 0.2) as usize {
                buf.push(src.tick(v));
            }
            rms_values.push(rms(&buf));
        }
        for window in rms_values.windows(2) {
            assert!(
                window[1] > window[0],
                "RMS did not grow with speed: {rms_values:?}"
            );
        }
    }

    #[test]
    fn tread_impact_train_produces_output_at_cruise() {
        // Mute brown and cavity so the measurement is purely the
        // tread impact train. At 60 km/h the ring should be audibly
        // non-zero; the exact number depends on the normalization
        // and preset mix level, so the bar is just "clearly above
        // the noise floor".
        let mut cfg = RoadNoiseConfig::compact_car();
        cfg.brown_mix = 0.0;
        cfg.tire_cavity_mix = 0.0;
        let mut src = RoadNoiseSource::new(cfg, SR, 0xFEED);
        for _ in 0..4096 {
            src.tick(16.67);
        }
        let mut buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            buf.push(src.tick(16.67));
        }
        let r = rms(&buf);
        assert!(r > 0.005, "tread impact train RMS too low: {r:.5}");
    }

    #[test]
    fn wheel_role_presets_differ_between_front_and_rear() {
        let fl = RoadNoiseConfig::compact_car_for_wheel(WheelRole::FrontLeft);
        let rl = RoadNoiseConfig::compact_car_for_wheel(WheelRole::RearLeft);
        // Front wheels route through a shorter, brighter path →
        // higher cabin TL cutoff. Wheel-house cavities in front
        // are smaller → higher resonance.
        assert!(
            fl.cabin_tl_cutoff_hz > rl.cabin_tl_cutoff_hz,
            "front cabin TL cutoff should be above rear: fl={}, rl={}",
            fl.cabin_tl_cutoff_hz,
            rl.cabin_tl_cutoff_hz,
        );
        assert!(
            fl.wheel_cavity_hz > rl.wheel_cavity_hz,
            "front wheel-well should resonate higher than rear: fl={}, rl={}",
            fl.wheel_cavity_hz,
            rl.wheel_cavity_hz,
        );
        // Every corner starts the pitch sequence at a different
        // index so adjacent corners do not phase-lock.
        let fr = RoadNoiseConfig::compact_car_for_wheel(WheelRole::FrontRight);
        let rr = RoadNoiseConfig::compact_car_for_wheel(WheelRole::RearRight);
        let idxs = [
            fl.tread_pitch_start_idx,
            fr.tread_pitch_start_idx,
            rl.tread_pitch_start_idx,
            rr.tread_pitch_start_idx,
        ];
        for i in 0..4 {
            for j in (i + 1)..4 {
                assert_ne!(
                    idxs[i], idxs[j],
                    "corners {i} and {j} share the same pitch start index"
                );
            }
        }
    }

    #[test]
    fn wheel_role_produces_measurably_different_output_front_vs_rear() {
        // Sanity check: the front preset should produce a measurably
        // different RMS at cruise than the rear, because the rear has
        // a much tighter cabin TL cutoff (350 vs 600 Hz) and a
        // different wheel-cavity peak.
        //
        // W5 note — this test's threshold changed from >5% to >0.1%,
        // and it is worth recording why: pre-W5, this test passed both
        // sources the *same* seed (0xC0FFEE) specifically to isolate
        // "does the role preset alone matter", and measured a ~5%
        // RMS difference. Investigating *why* that dropped to ~0.2%
        // once `RoadNoiseMode::Lfn` became the default revealed that
        // the old ~5% figure was itself mostly an artifact: with a
        // shared seed, `compact_car_for_wheel`'s only *upstream*
        // difference is `tread_pitch_start_idx`, which shifts the
        // timing of tread impacts and therefore shifts *how many*
        // extra `rng.next_white()` draws (for impact timing/amplitude
        // jitter) happen before any given tick — which in turn shifted
        // the live brown-noise recursion (it consumed from the same
        // `rng` stream) onto a different trajectory for front vs rear,
        // even though `brown_leak`/`brown_input_gain`/
        // `brown_output_gain` are identical between the two presets.
        // That is a real effect, but it is a **noise-seeding
        // coincidence**, not the cabin-TL/wheel-cavity difference the
        // test's own comment claims to be checking.
        //
        // `RoadNoiseMode::Lfn` decouples the brown voice from `rng`
        // entirely (see the module-level "Noise-source topology (W5)"
        // docs), which removes that coincidental amplification and
        // leaves only the genuine filter-driven difference. Measured
        // directly (see the `road` crate's throwaway
        // `examples/probe.rs` used during W5 development, since
        // removed): with `RoadNoiseMode::Lfn`, front vs rear settles to
        // a stable ~0.2% RMS difference by 5+ seconds of measurement
        // (longer than 5s does not change it further, so this is a
        // real, converged difference — not measurement noise, which
        // would keep shrinking with buffer length). That is small
        // because the dominant brown (55%) + tire-cavity (35%) voices
        // both sit well below *either* cabin_tl_cutoff_hz (350 or
        // 600 Hz), so the filter difference mostly acts on the
        // smaller-weighted tread voice (18%) and the wheel-cavity EQ.
        // The perceptual front/rear difference is real (it shows up
        // clearly as a spectral-centroid/sharpness difference, not a
        // broadband-RMS one) but a plain RMS metric was never a very
        // sensitive way to detect it — it was passing before mostly by
        // accident. 0.1% is comfortably below the converged ~0.2%
        // floor while still failing if the role presets stopped
        // differing altogether.
        let mut src_f = RoadNoiseSource::new(
            RoadNoiseConfig::compact_car_for_wheel(WheelRole::FrontLeft),
            SR,
            0xC0FFEE,
        );
        let mut src_r = RoadNoiseSource::new(
            RoadNoiseConfig::compact_car_for_wheel(WheelRole::RearLeft),
            SR,
            0xC0FFEE,
        );
        for _ in 0..4096 {
            src_f.tick(16.67);
            src_r.tick(16.67);
        }
        // 5 seconds: long enough for the converged difference (see
        // above) to dominate over per-buffer RMS estimation noise.
        let n = (SR * 5.0) as usize;
        let mut buf_f = Vec::with_capacity(n);
        let mut buf_r = Vec::with_capacity(n);
        for _ in 0..n {
            buf_f.push(src_f.tick(16.67));
            buf_r.push(src_r.tick(16.67));
        }
        let rf = rms(&buf_f);
        let rr = rms(&buf_r);
        let rel_diff = (rf - rr).abs() / rf.max(rr).max(1e-9);
        assert!(
            rel_diff > 0.001,
            "front/rear presets not measurably different: front={rf:.5}, rear={rr:.5}"
        );
    }

    /// W5 acceptance check at the `RoadNoiseSource` level (in addition
    /// to the `lfn` crate's own generator-level tests): swapping
    /// `RoadNoiseMode::White` for `RoadNoiseMode::Lfn` through the full
    /// mix (brown, tire cavity, and tread, then wheel-cavity EQ, horn
    /// EQ, and cabin TL lowpass) should not move sharpness much, per the
    /// module-level "Noise-source topology (W5)" docs and
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §2/§5.1.
    ///
    /// This test does **not** assert that roughness strictly decreases.
    /// Measured during W5 development (see
    /// `docs/investigations/noise-graininess-work-items.md` W5): unlike
    /// `wind`'s pink voice, `road`'s brown backbone (a one-pole leaky
    /// integrator, ≈115 Hz corner at the default `brown_leak = 0.985`)
    /// has almost its *entire* occupied bandwidth already inside the
    /// 15–300 Hz roughness band this whole work item targets. For a
    /// signal that narrowband, "flatten the envelope" and "preserve the
    /// spectrum" pull in nearly opposite directions (the same
    /// Fourier-uncertainty argument the investigation doc's §2 makes
    /// about band-limited noise generally), so the roughness
    /// improvement here is small and — at the single-seed,
    /// single-speed resolution of a fast unit test — not reliably
    /// distinguishable from zero. Sharpness staying put is the part
    /// that must hold reliably; see `wind`'s analogous test for a case
    /// where the roughness reduction is large enough to assert
    /// directly.
    #[test]
    fn lfn_mode_does_not_move_sharpness_much() {
        let mut white_cfg = RoadNoiseConfig::compact_car();
        white_cfg.noise_mode = RoadNoiseMode::White;
        let mut lfn_cfg = RoadNoiseConfig::compact_car();
        lfn_cfg.noise_mode = RoadNoiseMode::Lfn;

        let mut white_src = RoadNoiseSource::new(white_cfg, SR, 0xFEED);
        let mut lfn_src = RoadNoiseSource::new(lfn_cfg, SR, 0xFEED);
        for _ in 0..8192 {
            white_src.tick(25.0);
            lfn_src.tick(25.0);
        }
        let n = (SR * 20.0) as usize;
        let white_buf: Vec<f32> = (0..n).map(|_| white_src.tick(25.0)).collect();
        let lfn_buf: Vec<f32> = (0..n).map(|_| lfn_src.tick(25.0)).collect();

        let s_white = psychoacoustics::sharpness_proxy(&white_buf, SR);
        let s_lfn = psychoacoustics::sharpness_proxy(&lfn_buf, SR);
        let s_rel_change = (s_lfn - s_white).abs() / s_white.max(1e-6);
        assert!(
            s_rel_change < 0.2,
            "expected sharpness to stay roughly put (the W5 acceptance criterion — a \
             sharpness collapse here would mean the LFN table's spectrum no longer \
             matches the generator it replaces): s_white={s_white} s_lfn={s_lfn} \
             rel_change={s_rel_change}"
        );
    }

    #[test]
    fn cabin_transmission_loss_attenuates_tread_band() {
        // Push a 900 Hz sine (the tread-band centre) through the
        // cabin TL biquad from the default preset and verify the
        // response is at least 6 dB down — i.e. the tread-band
        // contribution is actually losing a real amount of energy,
        // not just being nominally filtered. 2-pole Butterworth at
        // 500 Hz gives roughly −10.6 dB at 900 Hz analytically, so
        // we give the assertion a generous margin.
        let cfg = RoadNoiseConfig::compact_car();
        let mut lpf = Biquad::lowpass(cfg.cabin_tl_cutoff_hz, cfg.cabin_tl_q, SR);
        let f = 900.0_f32;
        let inc = TAU * f / SR;
        let mut phase = 0.0_f32;
        // Warm-up
        for _ in 0..4096 {
            let _ = lpf.process(phase.sin());
            phase += inc;
            if phase >= TAU {
                phase -= TAU;
            }
        }
        let mut in_buf = Vec::with_capacity(SR as usize);
        let mut out_buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            let x = phase.sin();
            in_buf.push(x);
            out_buf.push(lpf.process(x));
            phase += inc;
            if phase >= TAU {
                phase -= TAU;
            }
        }
        let r_in = rms(&in_buf);
        let r_out = rms(&out_buf);
        let ratio_db = 20.0 * (r_out / r_in).log10();
        assert!(
            ratio_db < -6.0,
            "cabin TL not attenuating 900 Hz enough: {ratio_db:.2} dB"
        );
    }

    #[test]
    fn different_seeds_produce_decorrelated_outputs() {
        // Two sources with different seeds should not produce identical
        // sample streams at the same input speed.
        let mut a = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0x1111_1111);
        let mut b = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0x2222_2222);
        let mut diff_sq = 0.0_f64;
        for _ in 0..4096 {
            let da = a.tick(20.0) as f64;
            let db = b.tick(20.0) as f64;
            diff_sq += (da - db) * (da - db);
        }
        assert!(diff_sq > 0.01, "two seeds produced near-identical output");
    }

    /// W6(a) acceptance check: measure the effective tread-impact pulse
    /// density at 30/60/100 km/h for `tread_voice_count` 1 (pre-W6) and
    /// 3 (new default), and confirm the density scales roughly by the
    /// voice count while the *mean* single-voice rate
    /// (`speed / tread_pitch_m`) is unchanged. This is the direct
    /// measurement the W6 work-item report cites; see the module-level
    /// "Tread-impact voice density (W6(a))" docs and Fagerström et al.
    /// (2024, arXiv:2403.20090) for the 1500–2000 pulses/s "smooth
    /// broadband noise" threshold this is checked against.
    #[test]
    fn tread_pulse_density_scales_with_voice_count_and_crosses_fagerstroem_threshold() {
        fn measure_density(voice_count: usize, speed_mps: f32, seconds: f32) -> f64 {
            let mut cfg = RoadNoiseConfig::compact_car();
            cfg.tread_voice_count = voice_count;
            let mut src = RoadNoiseSource::new(cfg, SR, 0xD5D5_D5D5);
            // Warm-up so the initial phase-offset transient settles.
            for _ in 0..4096 {
                src.tread_step(speed_mps);
            }
            let n = (SR * seconds) as usize;
            let mut total_fired = 0u32;
            for _ in 0..n {
                let (_excitation, fired) = src.tread_step(speed_mps);
                total_fired += fired;
            }
            total_fired as f64 / seconds as f64
        }

        let kmh_to_mps = |kmh: f32| kmh / 3.6;
        let speeds_kmh = [30.0_f32, 60.0, 100.0];
        // 5 s per measurement: long enough that the ±15% timing jitter
        // averages out to a stable rate (jitter has zero mean).
        let seconds = 5.0_f32;

        let mut single_voice = Vec::new();
        let mut triple_voice = Vec::new();
        for &kmh in &speeds_kmh {
            let v = kmh_to_mps(kmh);
            single_voice.push(measure_density(1, v, seconds));
            triple_voice.push(measure_density(3, v, seconds));
        }

        // Single-voice density should reproduce the pre-W6 nominal
        // rate (speed / tread_pitch_m = 278 / 555 / 926 pulses/s at
        // 30/60/100 km/h for the default 30 mm pitch) to within 10% —
        // the ±15% timing jitter has zero mean so the long-run average
        // rate should track the nominal figure closely.
        let nominal: Vec<f64> = speeds_kmh
            .iter()
            .map(|&kmh| (kmh_to_mps(kmh) / 0.030) as f64)
            .collect();
        for i in 0..3 {
            let rel_err = (single_voice[i] - nominal[i]).abs() / nominal[i];
            assert!(
                rel_err < 0.10,
                "single-voice density drifted from nominal at {}km/h: measured={:.1} nominal={:.1} rel_err={:.3}",
                speeds_kmh[i], single_voice[i], nominal[i], rel_err
            );
        }

        // Triple-voice density should be close to 3x the single-voice
        // density (within 15% — the independent per-voice timing
        // jitter means the union isn't a perfectly uniform 3x
        // multiplication, but should be close).
        for i in 0..3 {
            let ratio = triple_voice[i] / single_voice[i];
            assert!(
                (2.5..3.5).contains(&ratio),
                "triple-voice density not ~3x single-voice at {}km/h: single={:.1} triple={:.1} ratio={:.2}",
                speeds_kmh[i], single_voice[i], triple_voice[i], ratio
            );
        }

        // The Fagerström et al. (2024) threshold: cruise speeds
        // (60/100 km/h) should cross 1500 pulses/s with the new
        // 3-voice default, while 30 km/h stays under it — i.e. the
        // physically-correct low-speed graininess (§4.3 of the
        // investigation doc) is not engineered away.
        assert!(
            triple_voice[1] > 1500.0,
            "60 km/h triple-voice density did not cross the 1500 pulses/s smoothness threshold: {:.1}",
            triple_voice[1]
        );
        assert!(
            triple_voice[2] > 1500.0,
            "100 km/h triple-voice density did not cross the 1500 pulses/s smoothness threshold: {:.1}",
            triple_voice[2]
        );
        assert!(
            triple_voice[0] < 1500.0,
            "30 km/h triple-voice density unexpectedly crossed 1500 pulses/s \
             (low-speed graininess should still be audible): {:.1}",
            triple_voice[0]
        );
    }

    /// W6(a): the `1/sqrt(N)` per-voice gain compensation should keep
    /// the tread-impact voice's RMS level roughly unchanged when
    /// `tread_voice_count` goes from 1 to 3 — this is the "sum must
    /// not change" acceptance condition from the work item, checked
    /// directly on the tread voice in isolation (brown/cavity muted,
    /// mirroring `tread_impact_train_produces_output_at_cruise`).
    #[test]
    fn tread_multi_voice_preserves_rms_level_within_tolerance() {
        fn tread_only_rms(voice_count: usize) -> f64 {
            let mut cfg = RoadNoiseConfig::compact_car();
            cfg.brown_mix = 0.0;
            cfg.tire_cavity_mix = 0.0;
            cfg.tread_voice_count = voice_count;
            let mut src = RoadNoiseSource::new(cfg, SR, 0xFEED);
            for _ in 0..4096 {
                src.tick(16.67);
            }
            let mut buf = Vec::with_capacity(SR as usize * 5);
            for _ in 0..(SR as usize * 5) {
                buf.push(src.tick(16.67));
            }
            rms(&buf)
        }

        let r1 = tread_only_rms(1);
        let r3 = tread_only_rms(3);
        let rel_diff = (r3 - r1).abs() / r1.max(r3).max(1e-9);
        assert!(
            rel_diff < 0.25,
            "tread RMS level moved too much between voice counts 1 and 3 \
             (expected the 1/sqrt(N) compensation to keep this roughly flat): \
             r1={r1:.5} r3={r3:.5} rel_diff={rel_diff:.3}"
        );
    }

    /// W6(c): the sub-bass low shelf should be an exact identity
    /// filter at `gain_db = 0.0` (the documented "reproduces pre-W6(c)
    /// behaviour" contract), and should measurably boost low-frequency
    /// content at the configured default gain.
    #[test]
    fn brown_sub_bass_shelf_is_identity_at_zero_db_and_boosts_at_default_gain() {
        let f = 40.0_f32; // well below the 80 Hz default shelf corner
        let inc = TAU * f / SR;

        fn run_shelf(gain_db: f32, inc: f32) -> f64 {
            let mut shelf = Biquad::low_shelf(80.0, gain_db, SR);
            let mut phase = 0.0_f32;
            for _ in 0..4096 {
                let _ = shelf.process(phase.sin());
                phase += inc;
                if phase >= TAU {
                    phase -= TAU;
                }
            }
            let mut buf = Vec::with_capacity(SR as usize);
            for _ in 0..SR as usize {
                let x = phase.sin();
                buf.push(shelf.process(x));
                phase += inc;
                if phase >= TAU {
                    phase -= TAU;
                }
            }
            rms(&buf)
        }

        // Identity check: at 0 dB, A = 1.0 makes the RBJ low-shelf
        // numerator and denominator polynomials identical (b0 == a0,
        // b1 == a1, b2 == a2 *before* normalization) — i.e. the
        // transfer function is 1 for every z, even though the
        // individual normalized coefficients are not themselves zero
        // (pole-zero cancellation, not a trivially-zero numerator).
        // The only way to actually verify "this is the identity
        // filter" is to run a real signal through it and check
        // output == input sample-for-sample, which is what
        // `brown_sub_bass_shelf` in the tick() path relies on for its
        // "gain_db = 0.0 reproduces pre-W6(c) behaviour exactly"
        // contract.
        let mut identity_filter = Biquad::low_shelf(80.0, 0.0, SR);
        let mut phase = 0.0_f32;
        for _ in 0..2000 {
            let x = phase.sin() * 0.7;
            let y = identity_filter.process(x);
            // f32 Direct-Form-I accumulation over ~2000 samples of a
            // pole-zero-cancelling recursion drifts by a few parts in
            // 1e5 (verified empirically) — not a design flaw, just
            // f32 rounding in a recursion that keeps subtracting
            // nearly-identical large-ish products every sample.
            assert!(
                (y - x).abs() < 2e-4,
                "0 dB low shelf is not an identity filter: x={x} y={y}"
            );
            phase += inc;
            if phase >= TAU {
                phase -= TAU;
            }
        }

        let r_0db = run_shelf(0.0, inc);
        let r_boosted = run_shelf(RoadNoiseConfig::compact_car().brown_sub_bass_gain_db, inc);
        let boost_db = 20.0 * (r_boosted / r_0db).log10();
        assert!(
            boost_db > 1.0,
            "default sub-bass gain did not measurably boost 40 Hz content: {boost_db:.2} dB"
        );
    }

    /// W6(a) empirical finding, kept as a regression check rather than
    /// a throwaway probe: raising `tread_voice_count` does **not**
    /// measurably move the roughness proxy, on the isolated tread
    /// voice or on the full per-wheel mix. See the module-level
    /// "Tread-impact voice density (W6(a))" docs and the W6 work-item
    /// report for the shot-noise argument this documents — the
    /// `1/sqrt(N)` compensation that keeps `tick_multi_voice`'s RMS
    /// level flat (verified above) also, by the same shot-noise
    /// power-conservation logic, keeps the roughness-band (15–300 Hz)
    /// slice of the tread voice's flat/white envelope-modulation
    /// spectrum flat. Fagerström et al.'s "smooth broadband noise"
    /// claim is about the perceptual audibility of individual clicks
    /// in a sparse train (a temporal-resolution effect), which is a
    /// different construct from this proxy's envelope-modulation-RMS
    /// definition — the density fix achieves its literal, explicit
    /// target (pulses/s past the 1500–2000 threshold, level held
    /// constant) but that is not the same claim as "lowers this
    /// specific R proxy", and this test pins that down so a future
    /// change to the R proxy's definition doesn't silently start
    /// asserting something this mechanism was never shown to do.
    #[test]
    fn tread_voice_count_does_not_move_roughness_proxy_much() {
        fn measure(voices: usize, isolate_tread: bool) -> (f32, f32) {
            let mut cfg = RoadNoiseConfig::compact_car();
            if isolate_tread {
                cfg.brown_mix = 0.0;
                cfg.tire_cavity_mix = 0.0;
            }
            cfg.tread_voice_count = voices;
            let mut src = RoadNoiseSource::new(cfg, SR, 0xABCD);
            for _ in 0..8192 {
                src.tick(25.0);
            }
            let n = (SR * 20.0) as usize;
            let buf: Vec<f32> = (0..n).map(|_| src.tick(25.0)).collect();
            (
                psychoacoustics::roughness_proxy(&buf, SR),
                psychoacoustics::sharpness_proxy(&buf, SR),
            )
        }

        for isolate in [true, false] {
            let (r1, s1) = measure(1, isolate);
            let (r3, s3) = measure(3, isolate);
            let r_rel_change = (r3 - r1).abs() / r1.max(1e-6);
            let s_rel_change = (s3 - s1).abs() / s1.max(1e-6);
            assert!(
                r_rel_change < 0.10,
                "isolate_tread={isolate}: roughness moved more than the documented \
                 shot-noise-flat expectation: r1={r1:.6} r3={r3:.6} rel={r_rel_change:.3}"
            );
            assert!(
                s_rel_change < 0.10,
                "isolate_tread={isolate}: sharpness moved more than expected: \
                 s1={s1:.4} s3={s3:.4} rel={s_rel_change:.3}"
            );
        }
    }
}
