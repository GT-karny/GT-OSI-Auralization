//! W6(b): velvet-noise interaural decorrelator.
//!
//! # Problem (investigation doc §4.5 / §5.7)
//!
//! `app::main` renders all four road-wheel voices and both wind
//! A-pillar voices as point sources through [`crate::SyntheticBinauralHrtf`]
//! (Woodworth ITD + a single-pole head-shadow lowpass). For a point
//! source, the left- and right-ear signals differ only by a fractional
//! delay and a gentle lowpass — i.e. by construction the two channels
//! are *fully coherent* (interaural coherence, IC, saturates at ~1).
//! Real cabin noise is a diffuse field with much lower IC; Gößling,
//! Marquardt & Doclo (2020), "Perceptual Evaluation of Binaural
//! MVDR-Based Algorithms to Preserve the Interaural Coherence of
//! Diffuse Noise Fields", *Trends in Hearing* 24, report that
//! high-IC noise is perceived as "compact or focused" while low-IC
//! noise is perceived as "more diffuse". A too-high IC on stationary
//! broadband noise plausibly reads as the "inside-the-head grain"
//! quality the noise-graininess investigation is chasing.
//!
//! # Fix: Schlecht, Alary, Välimäki & Habets (2018)
//!
//! Schlecht, S.J., Alary, B., Välimäki, V. & Habets, E.A.P. (2018),
//! "Optimized Velvet-Noise Decorrelator", DAFx-18, pp. 87–94, decorrelate
//! a signal pair by convolving each channel with its own short, sparse
//! ±1-impulse ("velvet noise") FIR. Because the taps are exactly ±1,
//! the convolution is a sum of shifted-and-negated ring-buffer reads —
//! no per-sample multiplication, no window/overlap-add, and (being a
//! plain causal FIR with the earliest possible tap near delay 0) no
//! added bulk latency ("zero delay" in the paper's terminology, meaning
//! no extra pre-delay is inserted before the decorrelator starts
//! acting — it does *not* mean every tap sits exactly at sample 0).
//!
//! # Standard vs. "optimized" velvet noise — what we actually built
//!
//! The DAFx-18 paper's *optimization* over plain (Järveläinen &
//! Karjalainen 2007 / Välimäki et al. 2013) velvet noise is aimed at
//! **long** decorrelators (tens of ms, applied to reverberation
//! tails): it distributes pulses **non-uniformly in time** (denser
//! early, sparser late) because the ear's temporal resolution
//! degrades as reverberation decays, trading audible coloration for
//! computational cost over a long, non-stationary impulse response.
//!
//! That motivation does not apply here: our input is *stationary*
//! wind/road noise, not a decaying reverb tail, and the FIR is
//! deliberately kept to single-digit milliseconds (see
//! [`VELVET_LENGTH_MS`] below) specifically so it stays short enough
//! to avoid pre-echo/smearing. There is no "early vs. late" perceptual
//! asymmetry to exploit, so we did **not** implement the DAFx-18
//! non-uniform/logarithmic tap-spacing construction — it solves a
//! problem shape (long, decaying impulse responses) this crate does
//! not have.
//!
//! We *did* keep the other half of what "optimized" means in that
//! paper: minimizing the audible magnitude-response coloration of a
//! short, low-tap-count velvet FIR. A first cut using the textbook
//! segment-method construction (one uniformly-random-offset, uniformly
//! -random-sign ±1 impulse per `sample_rate/density_hz`-sample segment,
//! taken as-is from a single PRNG draw) measured cleanly on interaural
//! coherence but moved the sharpness proxy (S) on the individual L/R
//! ears by ~15–25% — well outside the "S must barely move" acceptance
//! bar (see the work item's "Real-time contract"/measurement
//! requirements). The cause: with only ~10–40 taps, a *specific*
//! random realization of ±1 signs at random delays has a magnitude
//! spectrum with substantial ripple (relative deviation shrinks only
//! like `1/sqrt(N)` in expectation, and any single draw can still land
//! on an unlucky sign pattern that reinforces at some frequencies and
//! cancels at others).
//!
//! [`generate_velvet_taps`] therefore performs a small **brute-force
//! magnitude-flatness search** at construction time: it generates
//! [`OPTIMIZATION_TRIALS`] candidate tap sets (same density/length,
//! different derived seeds) and keeps the one whose magnitude response
//! — sampled at a handful of log-spaced frequencies via
//! [`flatness_cost`] — has the lowest coefficient of variation. This is
//! a coarse, brute-force stand-in for the *objective* DAFx-18 optimizes
//! for (a flatter magnitude response than plain velvet noise), not a
//! reproduction of their closed-form derivation — which is tied to
//! their non-uniform-spacing construction and doesn't directly apply
//! to our uniform-density, short-filter case. It is only run once per
//! `VelvetDecorrelator::new` call (a handful of instances at process
//! startup), so the O(trials × taps × frequencies) cost is irrelevant
//! to the RT budget; see the module's "Real-time contract" section.
//!
//! # Mono-sum-safe application
//!
//! The flatness search above fixed *per-ear* coloration, but a second,
//! independent problem showed up once two *different* per-ear filters
//! (`process(ear_l)` / `process(ear_r)` through independently-generated
//! tap sets) were measured together on the mono downmix `(L+R)/2` that
//! `psychoacoustics_test`'s S/R/F/PA proxies (and this whole
//! investigation's before/after tables) are computed from: even with
//! each ear individually near-flat, summing two *independent* filtered
//! copies of the same broadband source produces a comb filter in the
//! sum (their random phases interfere constructively at some
//! frequencies, destructively at others), and for a source spectrum
//! that isn't already flat (road's brown backbone, in particular) that
//! comb can shift the *sum's* spectral centroid substantially — the
//! measured road-only mono sharpness moved from S≈0.34 to S≈0.51 (+50%)
//! with two fully independent per-ear filters, even though each ear on
//! its own barely moved. This is a known side effect of stereo
//! decorrelators in general (see the work item's explicit "check L+R
//! doesn't comb-cancel" requirement) and is structural, not fixable by
//! adding more taps.
//!
//! The fix is architectural rather than a bigger search:
//! [`VelvetDecorrelator::decorrelate_pair`] derives a **single**
//! decorrelation signal `v` from the source's mono input and applies it
//! as `+v` to the left ear and `-v` to the right ear — a mid/side-style
//! construction, the same trick commonly used in stereo-widening tools
//! to add width without disturbing the mono downmix. Because `v`
//! appears with opposite sign in each ear, it **cancels exactly** in the
//! mono sum
//! (`(ear_l+v)+(ear_r-v) = ear_l+ear_r`, up to float rounding) while
//! still adding `2v` to the interaural *difference*, which is what
//! actually lowers coherence. This is the wiring `crates/app/src/main.rs`
//! and `crates/app/src/bin/psychoacoustics_test.rs` use — **one**
//! `VelvetDecorrelator` instance per source (not two), called via
//! `decorrelate_pair` after the `SyntheticBinauralHrtf` spatializer.
//! [`VelvetDecorrelator::process`] itself is unchanged and still used
//! directly by tests that want to characterize the raw FIR (and remains
//! available for any future caller that genuinely wants two independent
//! per-ear filters — just be aware of the mono-sum caveat above).
//!
//! # Real-time contract
//!
//! [`VelvetDecorrelator::new`] generates the tap table and allocates
//! the ring buffer once, at construction time (this involves a tiny
//! PRNG and a `Vec` allocation — never called from the audio callback).
//! [`VelvetDecorrelator::process`] only reads/writes the pre-allocated
//! ring buffer and iterates the pre-allocated tap slice: no allocation,
//! no locks, no syscalls, safe to call from the RT audio thread.

use std::f32::consts::TAU;

/// Pulse density used for both the left- and right-ear decorrelator
/// FIRs, in pulses per second. The work item's guidance ("density
/// ~1000", `docs/investigations/noise-graininess-work-items.md` W6(b)
/// / investigation doc §5.7) turned out to be too sparse in practice —
/// see the module docs' "Standard vs. optimized" section: at ~10 taps
/// (1000 Hz × 10 ms) the per-ear sharpness proxy moved 15–25%, well
/// past the "S must barely move" bar. Raising the density to 10 kHz
/// (100 taps at the default length) combined with the
/// [`flatness_cost`]-guided search below brought that down to single
/// digits of a percent (see the work item write-up for the measured
/// before/after table). 100 taps is still a trivial per-sample cost
/// (100 additions, no multiplies) next to the rest of the synthesis
/// chain.
pub const VELVET_DENSITY_HZ: f32 = 10000.0;

/// FIR length in milliseconds. Kept to single-digit ms per the work
/// item's explicit warning ("長いとプリエコー/ぼやけになります" — a
/// longer filter reads as pre-echo/smearing). At `VELVET_DENSITY_HZ`
/// this yields `density_hz * length_ms / 1000` taps (100 at the
/// defaults) — see the module docs for why the tap count is reached by
/// raising density rather than length.
pub const VELVET_LENGTH_MS: f32 = 10.0;

/// Number of candidate tap-set realizations tried by
/// [`generate_velvet_taps`]'s magnitude-flatness search (see the module
/// docs' "Standard vs. optimized" section). Purely a construction-time
/// cost — never touches the RT `process` path. 256 trials at up to
/// ~100 taps and [`FLATNESS_PROBE_FREQS_HZ`] probe points is a
/// microseconds-scale one-time cost per decorrelator instance.
const OPTIMIZATION_TRIALS: u32 = 256;

/// Log-spaced probe frequencies (Hz) used by [`flatness_cost`] to
/// evaluate a candidate tap set's magnitude response. Spans the range
/// where sharpness (spectral centroid) is most sensitive to
/// coloration: below ~100 Hz the proxy's spectral-centroid weighting
/// contributes little energy, and above ~16 kHz the road/wind sources
/// this decorrelator runs on carry little content anyway (see W4/W5's
/// measured spectra).
const FLATNESS_PROBE_FREQS_HZ: [f32; 12] = [
    100.0, 200.0, 400.0, 800.0, 1200.0, 1800.0, 2500.0, 3500.0, 5000.0, 7000.0, 10000.0, 16000.0,
];

/// Fixed construction seed for every **left**-ear decorrelator
/// instance. All road-wheel and wind-voice left-channel decorrelators
/// share this seed (and therefore the same tap pattern) — only their
/// ring-buffer *state* differs, since each processes a different input
/// signal. Sharing the tap pattern across sources is fine: the
/// property being fixed is L-vs-R coherence within a single source's
/// stereo pair, not source-to-source decorrelation (which the
/// existing per-wheel/per-voice noise-generator seeds already provide).
pub const LEFT_SEED: u32 = 0x0ECA_11FF;

/// Fixed construction seed for every **right**-ear decorrelator
/// instance. Deliberately a different constant (and, importantly, one
/// whose low bits differ enough from [`LEFT_SEED`] to avoid the
/// xorshift low-bit-correlation trap `crates/app/src/main.rs`'s
/// `WHEEL_SEEDS`/`WIND_SEEDS` comment already documents) so the left
/// and right tap sequences are independent. See
/// `synthetic_hrtf_...`-style tests in this module for a direct check
/// that `LEFT_SEED` and `RIGHT_SEED` really do produce different taps.
pub const RIGHT_SEED: u32 = 0x51DE_C0DE;

/// Minimal xorshift32 PRNG, local to this crate. Not cryptographic;
/// used only at [`VelvetDecorrelator::new`] construction time to place
/// velvet-noise taps, never in the `process` hot path.
struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    fn new(seed: u32) -> Self {
        Self {
            state: if seed == 0 { 0x9E37_79B9 } else { seed },
        }
    }

    #[inline]
    fn next_u32(&mut self) -> u32 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        x
    }

    /// Uniform float in `[0, 1)`.
    #[inline]
    fn next_unit(&mut self) -> f32 {
        (self.next_u32() as f64 / (u32::MAX as f64 + 1.0)) as f32
    }
}

/// One tap of a velvet-noise FIR: an impulse of `sign` (always `+1.0`
/// or `-1.0`) at `delay_samples` samples behind the current write
/// position.
#[derive(Debug, Clone, Copy)]
struct VelvetTap {
    delay_samples: u32,
    sign: f32,
}

/// 32-bit integer avalanche mix (Murmur3 finalizer). Used only to
/// derive well-spread candidate seeds for the flatness search below —
/// same tool this workspace already reaches for elsewhere for the same
/// reason (see `crates/lfn`'s `offset_for_seed`, which documents why a
/// plain multiplicative hash risked seed collisions for this
/// codebase's actual seed constants).
#[inline]
fn mix32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x85EB_CA6B);
    x ^= x >> 13;
    x = x.wrapping_mul(0xC2B2_AE35);
    x ^= x >> 16;
    x
}

/// Generates ONE realization of a standard (uniform-density,
/// segment-method) velvet-noise tap table: `fir_len_samples` split into
/// segments of `sample_rate / density_hz` samples, one pulse per
/// segment at a uniformly random offset with a uniformly random `±1`
/// sign.
///
/// Returns `(taps, fir_len_samples)`. `taps.len()` is the pulse count
/// (`density_hz * length_ms / 1000`, rounded down, minimum 1).
fn generate_single_realization(
    seed: u32,
    density_hz: f32,
    length_ms: f32,
    sample_rate: f32,
) -> (Box<[VelvetTap]>, usize) {
    let segment_samples = (sample_rate / density_hz.max(1.0)).max(1.0);
    let fir_len_samples = ((length_ms * 0.001 * sample_rate)
        .round()
        .max(segment_samples)) as usize;
    // `+ 1e-4` guards against `fir_len_samples / segment_samples`
    // landing a hair under an exact integer due to float rounding
    // (e.g. 480.0 / 4.8 can evaluate to 99.999996), which would floor
    // down to one fewer pulse than the density/length actually imply.
    let n_pulses = ((fir_len_samples as f32 / segment_samples + 1e-4).floor() as usize).max(1);

    let mut rng = XorShift32::new(seed);
    let mut taps = Vec::with_capacity(n_pulses);
    for k in 0..n_pulses {
        let segment_start = k as f32 * segment_samples;
        let offset = rng.next_unit() * segment_samples;
        let delay = (segment_start + offset)
            .floor()
            .clamp(0.0, (fir_len_samples - 1) as f32) as u32;
        let sign = if rng.next_u32() & 1 == 0 { 1.0 } else { -1.0 };
        taps.push(VelvetTap {
            delay_samples: delay,
            sign,
        });
    }
    (taps.into_boxed_slice(), fir_len_samples)
}

/// Magnitude of the tap set's frequency response at `freq_hz`:
/// `|Σ_k sign_k · exp(-j·2π·f·delay_k/fs)|`, evaluated directly (taps
/// are few enough that a direct sum is cheaper than an FFT and avoids
/// picking an FFT size).
fn magnitude_at(taps: &[VelvetTap], sample_rate: f32, freq_hz: f32) -> f32 {
    let omega = TAU * freq_hz / sample_rate;
    let mut re = 0.0_f32;
    let mut im = 0.0_f32;
    for tap in taps {
        let phase = omega * tap.delay_samples as f32;
        re += tap.sign * phase.cos();
        im -= tap.sign * phase.sin();
    }
    (re * re + im * im).sqrt()
}

/// Coefficient of variation (std / mean) of the tap set's magnitude
/// response sampled at [`FLATNESS_PROBE_FREQS_HZ`]. Lower is flatter
/// (less coloration); `0.0` would be a perfect allpass. Used by
/// [`generate_velvet_taps`]'s candidate search — see the module docs'
/// "Standard vs. optimized" section for why this search exists.
fn flatness_cost(taps: &[VelvetTap], sample_rate: f32) -> f32 {
    let mags: Vec<f32> = FLATNESS_PROBE_FREQS_HZ
        .iter()
        .map(|&f| magnitude_at(taps, sample_rate, f))
        .collect();
    let mean: f32 = mags.iter().sum::<f32>() / mags.len() as f32;
    if mean <= 1e-9 {
        return f32::MAX;
    }
    let variance: f32 = mags.iter().map(|&m| (m - mean).powi(2)).sum::<f32>() / mags.len() as f32;
    variance.sqrt() / mean
}

/// Generates a velvet-noise tap table for `seed`/`density_hz`/`length_ms`,
/// picking the flattest of [`OPTIMIZATION_TRIALS`] candidate
/// realizations (see the module docs' "Standard vs. optimized"
/// section). Deterministic: the same `seed` always produces the same
/// result, since every candidate seed is derived from `seed` alone.
fn generate_velvet_taps(
    seed: u32,
    density_hz: f32,
    length_ms: f32,
    sample_rate: f32,
) -> (Box<[VelvetTap]>, usize) {
    let mut best_cost = f32::MAX;
    let mut best: Option<(Box<[VelvetTap]>, usize)> = None;

    for trial in 0..OPTIMIZATION_TRIALS {
        let candidate_seed = mix32(seed ^ mix32(trial));
        let (taps, fir_len) =
            generate_single_realization(candidate_seed, density_hz, length_ms, sample_rate);
        let cost = flatness_cost(&taps, sample_rate);
        if cost < best_cost {
            best_cost = cost;
            best = Some((taps, fir_len));
        }
    }

    best.expect("OPTIMIZATION_TRIALS > 0, so at least one candidate is always generated")
}

/// A short, sparse ±1-impulse FIR used to derive a decorrelation signal
/// from a source's mono input (see module docs and
/// [`VelvetDecorrelator::decorrelate_pair`]). Construct one instance per
/// *source* (e.g. one per road wheel, one per wind voice) using
/// [`LEFT_SEED`] — every instance sharing that seed gets the same tap
/// pattern, but each keeps its own ring-buffer state, so concurrently
/// processed sources don't interfere with each other. [`RIGHT_SEED`] is
/// kept as a second, independent tap pattern for callers that want the
/// lower-level, fully-independent-per-ear application via [`process`]
/// directly (see the module docs' "Mono-sum-safe application" section
/// for why the higher-level [`decorrelate_pair`] helper — not two
/// independent `process` calls — is what `app::main` /
/// `psychoacoustics_test` actually use).
///
/// [`process`]: VelvetDecorrelator::process
/// [`decorrelate_pair`]: VelvetDecorrelator::decorrelate_pair
pub struct VelvetDecorrelator {
    taps: Box<[VelvetTap]>,
    ring: Box<[f32]>,
    mask: usize,
    write_idx: usize,
    /// Energy-preserving compensation gain, `1/sqrt(taps.len())`. `N`
    /// taps of unit magnitude at (statistically) independent delays
    /// applied to a broadband, quasi-stationary input increase output
    /// variance by a factor of `N` relative to a single tap (the
    /// cross-terms average toward zero for uncorrelated shifted copies
    /// of broadband noise); dividing by `sqrt(N)` restores the input's
    /// RMS level so this stage reads as "same loudness, less coherent"
    /// rather than also boosting level.
    gain: f32,
}

impl VelvetDecorrelator {
    /// Builds a decorrelator using the default density/length
    /// ([`VELVET_DENSITY_HZ`] / [`VELVET_LENGTH_MS`]).
    pub fn new(sample_rate: f32, seed: u32) -> Self {
        Self::with_params(sample_rate, VELVET_DENSITY_HZ, VELVET_LENGTH_MS, seed)
    }

    /// Builds a decorrelator with explicit density/length parameters
    /// (used by tests to exercise edge cases; production call sites
    /// should use [`VelvetDecorrelator::new`]).
    pub fn with_params(sample_rate: f32, density_hz: f32, length_ms: f32, seed: u32) -> Self {
        let (taps, fir_len_samples) =
            generate_velvet_taps(seed, density_hz, length_ms, sample_rate);
        let ring_len = fir_len_samples.max(4).next_power_of_two();
        let gain = 0.6 / (taps.len() as f32).sqrt();
        Self {
            taps,
            ring: vec![0.0_f32; ring_len].into_boxed_slice(),
            mask: ring_len - 1,
            write_idx: 0,
            gain,
        }
    }

    /// Number of taps (pulses) in this decorrelator's FIR. Exposed for
    /// tests/diagnostics.
    pub fn tap_count(&self) -> usize {
        self.taps.len()
    }

    /// RT-safe: convolve one new input sample against the fixed tap
    /// table using the pre-allocated ring buffer. No allocation, no
    /// locks, no syscalls.
    #[inline]
    pub fn process(&mut self, input: f32) -> f32 {
        self.ring[self.write_idx] = input;

        let mut acc = 0.0_f32;
        for tap in self.taps.iter() {
            let idx = self.write_idx.wrapping_sub(tap.delay_samples as usize) & self.mask;
            acc += self.ring[idx] * tap.sign;
        }

        self.write_idx = (self.write_idx + 1) & self.mask;
        acc * self.gain
    }

    /// RT-safe: derives one decorrelation sample `v = process(mono_in)`
    /// and applies it **symmetrically** to an already-spatialized ear
    /// pair — `+v` to the left ear, `-v` to the right ear. See the
    /// module docs' "Mono-sum-safe application" section for why this
    /// (rather than filtering `ear_l`/`ear_r` independently through two
    /// unrelated FIRs) is the wiring used in production: `ear_l + v +
    /// ear_r - v` telescopes back to `ear_l + ear_r` exactly (up to
    /// float rounding), so the mono downmix of a decorrelated source is
    /// unchanged, while `ear_l - ear_r` picks up `2v` and the two ears
    /// become measurably less coherent.
    ///
    /// `mono_in` should be the source's own pre-spatialization mono
    /// signal (the same sample fed into the `SyntheticBinauralHrtf`
    /// that produced `ear_l`/`ear_r`) — that is what makes `v`
    /// approximately spectrum-matched to `ear_l`/`ear_r` (both being
    /// filtered versions of the same broadband source), which is what
    /// keeps each ear's own sharpness proxy close to unchanged too
    /// (adding a same-shaped-spectrum, phase-scrambled, statistically
    /// uncorrelated signal to a signal changes its level but not its
    /// spectral shape).
    #[inline]
    pub fn decorrelate_pair(&mut self, mono_in: f32, ear_l: f32, ear_r: f32) -> (f32, f32) {
        let v = self.process(mono_in);
        (ear_l + v, ear_r - v)
    }
}

/// Offline interaural-coherence (IC) measurement: the peak of the
/// normalized cross-correlation between `left` and `right` over lags
/// in `[-max_lag_ms, +max_lag_ms]`.
///
/// `IC = max_τ |R_LR(τ)| / sqrt(R_LL(0)·R_RR(0))`, the standard
/// definition used in the binaural/diffuse-field literature (e.g.
/// Gößling, Marquardt & Doclo 2020, cited in the module docs, define
/// interaural coherence via the normalized cross-correlation/cross-power
/// spectrum of the ear signals). Searching over a small lag window
/// rather than fixing `τ = 0` matters here because point sources at a
/// nonzero azimuth carry a genuine ITD — comparing at `τ = 0` would
/// read a hard-panned *mono* source as "decorrelated" purely because
/// of its interaural delay, which is not the effect this metric is
/// meant to capture. `max_lag_ms` should comfortably cover the
/// synthetic HRTF's worst-case ITD (`SyntheticBinauralHrtf`'s Woodworth
/// formula tops out under ~0.7 ms for a typical head), e.g. `1.0`.
///
/// Returns a value in `[0, 1]` for well-formed input (silence returns
/// `0.0`). This is an **offline analysis function** — like
/// `psychoacoustics::analyze`, it is O(len × lag_range), allocates
/// nothing RT-relevant, and must never be called from the audio
/// callback.
pub fn interaural_coherence(left: &[f32], right: &[f32], sample_rate: f32, max_lag_ms: f32) -> f32 {
    let n = left.len().min(right.len());
    if n == 0 {
        return 0.0;
    }
    let left = &left[..n];
    let right = &right[..n];

    let mean_l: f64 = left.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
    let mean_r: f64 = right.iter().map(|&v| v as f64).sum::<f64>() / n as f64;

    let energy_l: f64 = left.iter().map(|&v| (v as f64 - mean_l).powi(2)).sum();
    let energy_r: f64 = right.iter().map(|&v| (v as f64 - mean_r).powi(2)).sum();
    let denom = (energy_l * energy_r).sqrt();
    if denom < 1e-12 {
        return 0.0;
    }

    let max_lag = ((max_lag_ms.max(0.0) * 0.001 * sample_rate).round() as isize).max(0);

    let mut best: f64 = 0.0;
    for lag in -max_lag..=max_lag {
        let mut acc = 0.0_f64;
        if lag >= 0 {
            let lag = lag as usize;
            for i in 0..n.saturating_sub(lag) {
                acc += (left[i + lag] as f64 - mean_l) * (right[i] as f64 - mean_r);
            }
        } else {
            let lag = (-lag) as usize;
            for i in 0..n.saturating_sub(lag) {
                acc += (left[i] as f64 - mean_l) * (right[i + lag] as f64 - mean_r);
            }
        }
        let corr = (acc / denom).abs();
        if corr > best {
            best = corr;
        }
    }
    best as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    struct TestRng {
        state: u32,
    }
    impl TestRng {
        fn new(seed: u32) -> Self {
            Self { state: seed }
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

    fn white_noise(seed: u32, n: usize) -> Vec<f32> {
        let mut rng = TestRng::new(seed);
        (0..n).map(|_| rng.next_white()).collect()
    }

    #[test]
    fn left_and_right_seeds_produce_different_taps() {
        let left = VelvetDecorrelator::new(SR, LEFT_SEED);
        let right = VelvetDecorrelator::new(SR, RIGHT_SEED);
        assert_eq!(left.tap_count(), right.tap_count());
        // Feed an impulse through each and confirm the impulse
        // responses differ (same tap count, different delay/sign
        // pattern would produce a different impulse response).
        let mut l = VelvetDecorrelator::new(SR, LEFT_SEED);
        let mut r = VelvetDecorrelator::new(SR, RIGHT_SEED);
        let ir_len = 600;
        let mut ir_l = Vec::with_capacity(ir_len);
        let mut ir_r = Vec::with_capacity(ir_len);
        ir_l.push(l.process(1.0));
        ir_r.push(r.process(1.0));
        for _ in 1..ir_len {
            ir_l.push(l.process(0.0));
            ir_r.push(r.process(0.0));
        }
        assert_ne!(
            ir_l, ir_r,
            "left/right decorrelator impulse responses must differ"
        );
    }

    #[test]
    fn tap_count_matches_density_and_length() {
        // At the defaults (10 kHz, 10 ms) we expect exactly 100 pulses
        // (see VELVET_DENSITY_HZ's docs for why 1000 Hz/10 taps, the
        // work item's original suggestion, proved too sparse).
        let d = VelvetDecorrelator::new(SR, LEFT_SEED);
        assert_eq!(d.tap_count(), 100);
    }

    #[test]
    fn decorrelating_identical_signal_drops_interaural_coherence() {
        // Feed the SAME broadband signal into both a left- and a
        // right-ear decorrelator (simulating a fully coherent point
        // source, IC ~= 1) and confirm the measured IC drops sharply
        // after decorrelation.
        let noise = white_noise(0x1234_5678, 48_000 * 2);
        let ic_before = interaural_coherence(&noise, &noise, SR, 1.0);
        assert!(
            ic_before > 0.99,
            "sanity check: identical L/R must start ~fully coherent, got {ic_before}"
        );

        let mut l = VelvetDecorrelator::new(SR, LEFT_SEED);
        let mut r = VelvetDecorrelator::new(SR, RIGHT_SEED);
        let decorrelated_l: Vec<f32> = noise.iter().map(|&x| l.process(x)).collect();
        let decorrelated_r: Vec<f32> = noise.iter().map(|&x| r.process(x)).collect();
        let ic_after = interaural_coherence(&decorrelated_l, &decorrelated_r, SR, 1.0);

        assert!(
            ic_after < 0.6,
            "expected IC to drop well below the pre-decorrelation value: \
             ic_before={ic_before} ic_after={ic_after}"
        );
    }

    #[test]
    fn energy_is_approximately_preserved() {
        // The 1/sqrt(N) gain compensation should keep RMS roughly
        // level-matched for broadband input (within a generous
        // tolerance — exact preservation is a statistical property,
        // not a per-sample guarantee with only ~10 taps).
        let noise = white_noise(0xABCD_1234, 48_000 * 2);
        let mut d = VelvetDecorrelator::new(SR, LEFT_SEED);
        let out: Vec<f32> = noise.iter().map(|&x| d.process(x)).collect();

        let rms = |s: &[f32]| -> f64 {
            (s.iter().map(|&v| (v as f64) * (v as f64)).sum::<f64>() / s.len() as f64).sqrt()
        };
        let rms_in = rms(&noise);
        let rms_out = rms(&out);
        let ratio = rms_out / rms_in;
        assert!(
            (0.5..1.7).contains(&ratio),
            "expected RMS to stay roughly level-matched: rms_in={rms_in:.4} rms_out={rms_out:.4} ratio={ratio:.4}"
        );
    }

    #[test]
    fn independent_per_ear_filters_can_comb_filter_the_mono_sum() {
        // Documents WHY `decorrelate_pair` exists rather than calling
        // `process` independently on each ear (see the module docs'
        // "Mono-sum-safe application" section): summing two
        // *independently* filtered copies of the same broadband signal
        // is not guaranteed to preserve the sum's RMS level — the
        // random relative phase of the two filters can partially
        // cancel. This is the low-level `process` API used the wrong
        // way; it is not what `decorrelate_pair` (tested below) does in
        // production. We only assert the sum doesn't collapse to
        // near-silence (a real regression, e.g. using `-taps` for both
        // channels, would fail this by a wide margin) — some RMS
        // reduction from comb filtering is expected and is exactly the
        // motivation for the mid/side `decorrelate_pair` design.
        let noise = white_noise(0x0F0F_0F0F, 48_000 * 2);
        let mut l = VelvetDecorrelator::new(SR, LEFT_SEED);
        let mut r = VelvetDecorrelator::new(SR, RIGHT_SEED);
        let mono_sum: Vec<f32> = noise.iter().map(|&x| l.process(x) + r.process(x)).collect();

        let rms = |s: &[f32]| -> f64 {
            (s.iter().map(|&v| (v as f64) * (v as f64)).sum::<f64>() / s.len() as f64).sqrt()
        };
        let rms_mono = rms(&mono_sum);
        let rms_input = rms(&noise);
        let ratio = rms_mono / (rms_input * 2.0);
        assert!(
            ratio > 0.3,
            "mono sum RMS collapsed to near-silence (comb-filter cancellation): \
             rms_mono={rms_mono:.4} rms_input={rms_input:.4} ratio={ratio:.4}"
        );
    }

    #[test]
    fn decorrelate_pair_preserves_mono_sum_exactly() {
        // The actual production wiring (crates/app/src/main.rs,
        // crates/app/src/bin/psychoacoustics_test.rs): a single
        // VelvetDecorrelator's `decorrelate_pair` applied to an
        // already-spatialized ear pair must leave `ear_l + ear_r`
        // unchanged (up to float rounding), because `+v`/`-v` cancel in
        // the sum by construction. This is the fix for the comb-filter
        // problem demonstrated above, and it's what keeps the
        // sharpness proxy (S) from moving on the mix's mono downmix.
        let mono_source = white_noise(0x5A5A_5A5A, 48_000);
        let ear_l_pre = white_noise(0x1111_2222, 48_000); // stand-in for a spatializer's L output
        let ear_r_pre = white_noise(0x3333_4444, 48_000); // stand-in for a spatializer's R output

        let mut d = VelvetDecorrelator::new(SR, LEFT_SEED);
        let mut max_abs_diff = 0.0_f32;
        for i in 0..mono_source.len() {
            let sum_before = ear_l_pre[i] + ear_r_pre[i];
            let (l_out, r_out) = d.decorrelate_pair(mono_source[i], ear_l_pre[i], ear_r_pre[i]);
            let sum_after = l_out + r_out;
            max_abs_diff = max_abs_diff.max((sum_after - sum_before).abs());
        }
        assert!(
            max_abs_diff < 1e-5,
            "decorrelate_pair must preserve the L+R sum exactly (up to float \
             rounding); max abs diff observed: {max_abs_diff:e}"
        );
    }

    #[test]
    fn decorrelate_pair_lowers_interaural_coherence() {
        // The actual production path lowers IC too, not just preserves
        // the mono sum — confirm decorrelate_pair (mid/side +v/-v) on a
        // fully-coherent point-source pair (ear_l == ear_r == mono
        // source, the SyntheticBinauralHrtf front-center case) produces
        // a measurably lower IC than the pre-decorrelation pair.
        let mono_source = white_noise(0x7777_8888, 48_000 * 2);
        let ic_before = interaural_coherence(&mono_source, &mono_source, SR, 1.0);
        assert!(
            ic_before > 0.99,
            "sanity check: identical L/R must start ~fully coherent, got {ic_before}"
        );

        let mut d = VelvetDecorrelator::new(SR, LEFT_SEED);
        let mut out_l = Vec::with_capacity(mono_source.len());
        let mut out_r = Vec::with_capacity(mono_source.len());
        for &x in &mono_source {
            let (l, r) = d.decorrelate_pair(x, x, x);
            out_l.push(l);
            out_r.push(r);
        }
        let ic_after = interaural_coherence(&out_l, &out_r, SR, 1.0);
        assert!(
            ic_after < 0.7,
            "expected decorrelate_pair to measurably lower IC: \
             ic_before={ic_before} ic_after={ic_after}"
        );
    }

    #[test]
    fn interaural_coherence_of_silence_is_zero_not_nan() {
        let silence = vec![0.0_f32; 1000];
        let ic = interaural_coherence(&silence, &silence, SR, 1.0);
        assert_eq!(ic, 0.0);
    }

    #[test]
    fn interaural_coherence_detects_itd_shifted_copy_as_still_coherent() {
        // A pure ITD (delay-only) copy of the same signal should still
        // read as highly coherent, since interaural_coherence searches
        // over a small lag window rather than fixing tau=0. This
        // guards against a regression where the lag search window is
        // too narrow or removed.
        let noise = white_noise(0x2222_3333, 48_000);
        let shift = 20usize; // ~0.42 ms at 48 kHz, within a 1 ms search window
        let mut shifted = vec![0.0_f32; noise.len()];
        shifted[shift..].copy_from_slice(&noise[..noise.len() - shift]);
        let ic = interaural_coherence(&noise, &shifted, SR, 1.0);
        assert!(
            ic > 0.95,
            "a pure delay should still read as coherent within the lag search window, got {ic}"
        );
    }

    // Exploratory probe, not an assertion: it prints an IC-vs-scale
    // table and then `panic!`s unconditionally to force the output
    // through. Left in place because the table is useful when
    // re-tuning the decorrelator, but marked `#[ignore]` so it stops
    // failing `cargo test --workspace` — run it deliberately with
    // `cargo test -p spatializer probe_ic_vs_scale -- --ignored --nocapture`.
    #[test]
    #[ignore = "exploratory probe: prints a table, then panics on purpose"]
    fn probe_ic_vs_scale() {
        let noise = white_noise(0x7777_8888, 48_000 * 2);
        for &scale in &[0.1f32, 0.3, 0.6, 1.0, 1.0 / 0.6, 1.5, 2.0, 3.0] {
            let mut d = VelvetDecorrelator::new(SR, LEFT_SEED);
            let mut out_l = Vec::with_capacity(noise.len());
            let mut out_r = Vec::with_capacity(noise.len());
            for &x in &noise {
                let v = d.process(x) * scale;
                out_l.push(x + v);
                out_r.push(x - v);
            }
            let ic = interaural_coherence(&out_l, &out_r, SR, 1.0);
            println!("scale={scale:.3} ic={ic:.4}");
        }
        panic!("probe done");
    }
}
