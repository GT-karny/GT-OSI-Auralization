//! Shared DSP primitives used by the powertrain voices.
//!
//! Biquad, feedback comb, XorShift32 PRNG, Voss-McCartney pink-noise
//! generator, asymmetric tanh soft clipper, attack/release envelope
//! follower, and a true-peak limiter. Everything here is `pub` to the
//! crate so `crate::synth` and `crate::tests` can share it, but the
//! module itself is declared private in `lib.rs` so none of this leaks
//! as part of the public crate API.

use std::f32::consts::TAU;

/// Direct-form biquad (second-order IIR) used for LP / HP / BP shaping.
#[derive(Debug, Clone, Copy)]
pub struct Biquad {
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub a1: f32,
    pub a2: f32,
    pub x1: f32,
    pub x2: f32,
    pub y1: f32,
    pub y2: f32,
}

impl Biquad {
    /// RBJ cookbook low-pass.
    pub fn lowpass(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = (1.0 - cos_w0) * 0.5;
        let b1 = 1.0 - cos_w0;
        let b2 = (1.0 - cos_w0) * 0.5;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    /// RBJ cookbook high-pass.
    pub fn highpass(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = (1.0 + cos_w0) * 0.5;
        let b1 = -(1.0 + cos_w0);
        let b2 = (1.0 + cos_w0) * 0.5;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    /// RBJ cookbook bandpass with constant 0 dB peak gain: the frequency
    /// response has unity magnitude at `freq_hz` regardless of `q`.
    pub fn bandpass_0db(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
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

    /// Recompute RBJ bandpass-0dB coefficients in place without touching
    /// the delay line (x1/x2/y1/y2). Used by the Phase 10 modal harmonic
    /// bank, whose per-mode centre frequencies have to track `f_fire` as
    /// RPM changes. Updating coefficients at ~500 Hz while preserving
    /// state avoids the cold-start click of rebuilding the biquad, and
    /// RBJ bandpass is unconditionally stable (pole magnitude
    /// `|p|² = (1-α)/(1+α) < 1` for any α > 0).
    #[inline]
    pub fn set_bandpass_0db(&mut self, freq_hz: f32, q: f32, sample_rate: f32) {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let a0 = 1.0 + alpha;
        self.b0 = alpha / a0;
        self.b1 = 0.0;
        self.b2 = -alpha / a0;
        self.a1 = -2.0 * cos_w0 / a0;
        self.a2 = (1.0 - alpha) / a0;
        // x1/x2/y1/y2 intentionally preserved so the filter rings
        // across the coefficient swap instead of glitching.
    }

    fn prewarp(freq_hz: f32, sample_rate: f32) -> (f32, f32) {
        // Clamp to a sensible range to keep the biquad stable even when
        // a preset accidentally asks for something daft.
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
    pub fn process(&mut self, x0: f32) -> f32 {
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

/// Feedback comb used as a 1D standing-wave exhaust-pipe model. The
/// transfer function is `H(z) = 1 / (1 - g · z^-D)`; it produces
/// harmonic peaks at `k · sample_rate / D` and decays with a Q of
/// `~1 / (1 - g)` at each peak.
#[derive(Debug)]
pub struct FeedbackComb {
    buffer: Box<[f32]>,
    write_idx: usize,
    feedback: f32,
}

impl FeedbackComb {
    pub fn new(delay_samples: usize, feedback: f32) -> Self {
        let n = delay_samples.max(2);
        Self {
            buffer: vec![0.0; n].into_boxed_slice(),
            write_idx: 0,
            feedback: feedback.clamp(0.0, 0.95),
        }
    }

    #[inline]
    pub fn process(&mut self, input: f32) -> f32 {
        let delayed = self.buffer[self.write_idx];
        let out = input + self.feedback * delayed;
        self.buffer[self.write_idx] = out;
        self.write_idx += 1;
        if self.write_idx >= self.buffer.len() {
            self.write_idx = 0;
        }
        out
    }
}

/// Tiny xorshift32 PRNG for RT-safe cheap noise.
#[derive(Debug, Clone, Copy)]
pub struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    pub const fn new(seed: u32) -> Self {
        Self { state: seed }
    }

    #[inline]
    pub fn next_u32(&mut self) -> u32 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        x
    }

    #[inline]
    pub fn next_white(&mut self) -> f32 {
        (self.next_u32() as f32 / u32::MAX as f32) * 2.0 - 1.0
    }
}

/// Paul Kellet's "economy" pink-noise filter: three parallel 1-pole
/// sections driven from a common white source, summed with a direct
/// white feed-through. Produces an approximate -3 dB/oct slope across
/// roughly nine audible octaves, which is much closer to the 1/f
/// spectrum of real turbulent intake / combustion noise than flat
/// white noise at essentially the same cost as a Voss-McCartney
/// generator.
///
/// Source: Paul Kellet, music-dsp mailing list archive
/// (<http://www.firstpr.com.au/dsp/pink-noise/#Filtering>).
#[derive(Debug)]
pub struct PinkNoise {
    rng: XorShift32,
    b0: f32,
    b1: f32,
    b2: f32,
}

impl PinkNoise {
    pub fn new(seed: u32) -> Self {
        Self {
            rng: XorShift32::new(seed),
            b0: 0.0,
            b1: 0.0,
            b2: 0.0,
        }
    }

    #[inline]
    pub fn next(&mut self) -> f32 {
        let white = self.rng.next_white();
        self.b0 = 0.99886 * self.b0 + white * 0.0555179;
        self.b1 = 0.99332 * self.b1 + white * 0.0750759;
        self.b2 = 0.969 * self.b2 + white * 0.153_852;
        // Unity-RMS scaling: the raw Kellet sum peaks around ±3.5 on
        // stationary white input; divide by ~3.5 so the output sits in
        // the same [-1, 1] ballpark as `XorShift32::next_white`.
        let pink = self.b0 + self.b1 + self.b2 + white * 0.5362;
        pink * (1.0 / 3.5)
    }
}

/// Asymmetric soft clipper: pure `tanh` with a positive-half pre-gain
/// of `1 + asym`. Positive inputs saturate earlier than negative ones,
/// so the harmonic content gains a 2·f / 4·f / … even-harmonic
/// contribution on top of the usual odd-only `tanh` distortion. At
/// `asym = 0` this is identical to `x.tanh()`. The output magnitude
/// is still bounded in `[-1, 1]` because both branches pass through
/// `tanh`, so callers that rely on `|output| ≤ 1` still hold.
#[inline]
pub fn asymmetric_tanh(x: f32, asym: f32) -> f32 {
    let k = if x >= 0.0 { 1.0 + asym } else { 1.0 };
    (x * k).tanh()
}

/// Windowed-sinc half-band low-pass FIR, normalized so its cutoff
/// sits at exactly one quarter of whatever rate it is clocked at —
/// i.e. the Nyquist frequency of the *original* (non-oversampled)
/// signal when used as the anti-imaging / anti-aliasing filter of a
/// 2x up/down-sampling stage.
///
/// The half-band property (every second tap away from the centre is
/// numerically zero) falls out of the ideal-sinc math for free:
/// `h(n) = 0.5 · sinc(n/2)`, and `sin(n·π/2) == 0` at every even,
/// non-zero integer `n`. A window only scales the envelope — it never
/// moves sinc's zero crossings, so the zero taps survive windowing
/// exactly (up to floating-point `π` truncation). This is the
/// standard cascaded-half-band architecture used for cheap 2ᴺ-times
/// audio oversampling; see e.g. Vaidyanathan, *Multirate Systems and
/// Filter Banks* §4.3, or the DAFx-16 remark (Parker, Zavalishin & Le
/// Bivic, §3) that a "reasonable" oversampling implementation for
/// this kind of A/B is exactly this: a cascade of half-band
/// interpolation/decimation stages around the nonlinearity.
///
/// Used by [`Oversampler4x`] — see that type for why this exists
/// (`docs/investigations/noise-graininess-roughness-sharpness.md`
/// §4.4(a) / §5.2, W2 in `noise-graininess-work-items.md`).
#[derive(Debug, Clone)]
struct HalfbandFir {
    /// Symmetric FIR taps, DC-normalized to unity gain. Allocated
    /// once in `new`; never resized afterward.
    taps: Box<[f32]>,
    /// Circular delay line, same length as `taps`.
    line: Box<[f32]>,
    pos: usize,
}

impl HalfbandFir {
    /// `n_taps` is rounded up to the next odd number (a half-band
    /// design needs an odd, centred tap count). 31 taps with a
    /// Blackman window gives comfortably more stopband attenuation
    /// than is needed to keep the resampling stages themselves from
    /// becoming the dominant alias source in `Oversampler4x` — see
    /// the CPU/quality trade-off note on that type.
    fn new(n_taps: usize) -> Self {
        let n_taps = if n_taps % 2 == 0 { n_taps + 1 } else { n_taps }.max(3);
        let m = (n_taps - 1) as f32;
        let center = m / 2.0;
        let mut taps = vec![0.0_f32; n_taps];
        for (i, t) in taps.iter_mut().enumerate() {
            let n = i as f32 - center;
            // Ideal half-band sinc: exactly zero at even, non-zero n.
            let sinc = if n.abs() < 1e-6 {
                0.5
            } else {
                (0.5 * std::f32::consts::PI * n).sin() / (std::f32::consts::PI * n)
            };
            // Blackman window (~58 dB theoretical stopband for the
            // window alone; the truncated-sinc product does a bit
            // better in practice at 31 taps).
            let w =
                0.42 - 0.5 * (TAU * i as f32 / m).cos() + 0.08 * (2.0 * TAU * i as f32 / m).cos();
            *t = sinc * w;
        }
        // Renormalize DC gain to exactly 1.0 — the window perturbs
        // the ideal sinc's unity DC gain by a small amount.
        let dc: f32 = taps.iter().sum();
        if dc.abs() > 1e-9 {
            for t in taps.iter_mut() {
                *t /= dc;
            }
        }
        Self {
            taps: taps.into_boxed_slice(),
            line: vec![0.0_f32; n_taps].into_boxed_slice(),
            pos: 0,
        }
    }

    /// Push one new sample into the ring buffer and evaluate the FIR
    /// dot product. RT-safe: fixed tap count, no allocation.
    ///
    /// `taps[k]` pairs with the sample `k` steps in the past (`k = 0`
    /// is the sample just written). Because the taps are symmetric
    /// this convention is interchangeable with the mirror-image one —
    /// both produce the identical (linear-phase) filter.
    #[inline]
    fn push_and_dot(&mut self, x: f32) -> f32 {
        let n = self.taps.len();
        self.line[self.pos] = x;
        let mut acc = 0.0_f32;
        let mut idx = self.pos;
        for &t in self.taps.iter() {
            acc += t * self.line[idx];
            idx = if idx == 0 { n - 1 } else { idx - 1 };
        }
        self.pos += 1;
        if self.pos == n {
            self.pos = 0;
        }
        acc
    }
}

/// W2 anti-aliasing: 4x-oversampled wrapper around a memoryless
/// waveshaper.
///
/// `asymmetric_tanh` is applied to the continuous engine bus at a
/// drive high enough to meaningfully saturate (see the call sites in
/// `synth.rs`), and because `tanh` has infinite-order harmonic
/// content, every harmonic pushed above Nyquist folds back down as an
/// *inharmonic* alias — a distortion class real engine acoustics
/// never produce, and one Parker, Zavalishin & Le Bivic (DAFx-16)
/// describe as "generally perceived to be disturbing or unpleasant".
/// `docs/investigations/noise-graininess-roughness-sharpness.md`
/// §4.4(a) traces this as one of the few "pure win, no trade-off"
/// items on the graininess punch list, since removing it cannot make
/// the signal *less* realistic.
///
/// Architecture: two cascaded half-band 2x stages bring the shaper's
/// operating rate to 4x (a cheaper alternative to a single big FIR or
/// a true polyphase implementation); the shaper runs once per
/// oversampled sample; two more half-band stages decimate back down.
/// Per DAFx-16 Table 1, naive (no-antialiasing) waveshaping needs a
/// 12x rate to reach the SNR a triangular-kernel ADAA reaches at 3x —
/// so 4x here is an intentionally cheap first cut, meant to establish
/// *whether antialiasing matters at all* for this signal before
/// paying ADAA's extra complexity (persistent state, the `x ≈
/// x_prev` numerical edge case, and a fixed sub-sample delay). See W2
/// in `noise-graininess-work-items.md` for the decision this produced.
pub struct Oversampler4x {
    up_a: HalfbandFir,
    up_b: HalfbandFir,
    down_b: HalfbandFir,
    down_a: HalfbandFir,
}

impl Oversampler4x {
    /// `n_taps` sets the length of each of the four half-band stages
    /// (see `HalfbandFir::new`). Every buffer this type owns is
    /// allocated here — `process` never allocates, locks, or makes a
    /// syscall, so it is safe to call from the RT audio callback.
    pub fn new(n_taps: usize) -> Self {
        Self {
            up_a: HalfbandFir::new(n_taps),
            up_b: HalfbandFir::new(n_taps),
            down_b: HalfbandFir::new(n_taps),
            down_a: HalfbandFir::new(n_taps),
        }
    }

    /// Run `shaper` at 4x the caller's sample rate on one input
    /// sample, returning one anti-aliased, decimated output sample.
    #[inline]
    pub fn process(&mut self, x: f32, mut shaper: impl FnMut(f32) -> f32) -> f32 {
        // ---- Upsample 1x -> 2x -> 4x (zero-stuff + half-band LPF) --
        // Each stage's LPF removes the spectral image the zero-stuff
        // creates above the *original* Nyquist — exactly the
        // half-band cutoff (operating_rate / 4). The `x2.0` gain
        // compensates for the average-energy loss zero-stuffing
        // introduces (half the samples in the upsampled stream are
        // silence).
        let a0 = self.up_a.push_and_dot(x * 2.0);
        let a1 = self.up_a.push_and_dot(0.0);
        let b0 = self.up_b.push_and_dot(a0 * 2.0);
        let b1 = self.up_b.push_and_dot(0.0);
        let b2 = self.up_b.push_and_dot(a1 * 2.0);
        let b3 = self.up_b.push_and_dot(0.0);

        // ---- Shape at 4x rate ----
        let c0 = shaper(b0);
        let c1 = shaper(b1);
        let c2 = shaper(b2);
        let c3 = shaper(b3);

        // ---- Downsample 4x -> 2x -> 1x (half-band LPF + decimate) --
        // Anti-alias filter at the half-band cutoff, then keep every
        // other filtered sample (standard "filter then decimate").
        self.down_b.push_and_dot(c0);
        let d0 = self.down_b.push_and_dot(c1);
        self.down_b.push_and_dot(c2);
        let d1 = self.down_b.push_and_dot(c3);

        self.down_a.push_and_dot(d0);
        self.down_a.push_and_dot(d1)
    }
}

/// Simple attack/release envelope follower used to shape the
/// combustion-noise voice from a load signal. Attack and release time
/// constants are expressed in seconds and converted to one-pole
/// coefficients at construction.
#[derive(Debug, Clone, Copy)]
pub struct AttackReleaseEnv {
    attack_alpha: f32,
    release_alpha: f32,
    pub state: f32,
}

impl AttackReleaseEnv {
    pub fn new(attack_s: f32, release_s: f32, sample_rate: f32) -> Self {
        let alpha_from = |tau_s: f32| {
            let tau_samples = (tau_s * sample_rate).max(1.0);
            1.0 - (-1.0 / tau_samples).exp()
        };
        Self {
            attack_alpha: alpha_from(attack_s),
            release_alpha: alpha_from(release_s),
            state: 0.0,
        }
    }

    #[inline]
    pub fn process(&mut self, target: f32) -> f32 {
        let alpha = if target > self.state {
            self.attack_alpha
        } else {
            self.release_alpha
        };
        self.state += (target - self.state) * alpha;
        self.state
    }
}

/// Phase 9 — true-peak safety-net limiter that replaces the post-mix
/// `asymmetric_tanh` on the ICE signal path. Unlike `tanh`, which
/// progressively compresses everything above ≈0.3 and therefore
/// squashes per-firing transients into a continuous loaf (Dupré 2023;
/// Dörfler PTR 2026; Starck & Pekkarinen impulsive-percept threshold
/// of ≥15 dB crest factor), a peak limiter is fully linear below its
/// threshold and only engages on samples that would otherwise exceed
/// it — preserving the peak-to-RMS ratio of the underlying firings.
///
/// ## W3 — attack-side smoothing (`docs/investigations/`
/// `noise-graininess-roughness-sharpness.md` §4.4(b) / §5.3,
/// `noise-graininess-work-items.md` W3)
///
/// The original design (kept exactly, bit-for-bit, when `attack_s <=
/// 0.0` — see [`PeakLimiter::new`]) drops the gain to `threshold/|x|`
/// on the very sample that exceeds it: a single-sample jump in the
/// gain trajectory. That jump is itself a step discontinuity injected
/// into every downstream sample multiplicatively, which is a
/// broadband event — it splatters energy across the spectrum the same
/// way any other 1-sample edge does, independent of the *audio*
/// content being limited. This is the IMD source the investigation
/// doc's §4.4(b) flags.
///
/// [`PeakLimiter::with_attack`] replaces the jump with a one-pole
/// smoother on the *gain*, using a fast coefficient while more
/// reduction is needed ("attack") and the existing slow coefficient
/// while recovering ("release"). This is the standard attack/release
/// envelope-follower structure used by essentially every hardware and
/// software compressor/limiter; the only design decision is the
/// attack time constant, and that decision is a genuine trade-off:
///
/// - **Too fast** (→ 0, i.e. the legacy instant jump): keeps the
///   brick-wall "output never exceeds threshold" invariant exactly,
///   but re-creates the discontinuity this change exists to remove.
/// - **Too slow**: a limiter that takes many milliseconds to react
///   stops being a *peak* limiter and starts being a slow compressor
///   — exactly the failure mode `engine-sound-visceral-heft-crest-
///   factor.md` diagnosed in the pre-Phase-9 bus `tanh` (a nonlinearity
///   that reacts to *sustained* level rather than true peaks squashes
///   the peak-to-RMS ratio the whole Phase 9 rewrite exists to
///   protect). A slow attack also cannot fully react within a firing
///   transient's rise time, so gain keeps sliding for several
///   consecutive loud firings, over-correcting and audibly pumping.
///
/// Because there is no look-ahead (RT-safe, matches the original
/// design's allocation-free contract), smoothing the attack side
/// necessarily trades away the exact zero-overshoot guarantee: for a
/// transient whose rise is faster than the attack time constant, the
/// gain has not yet reached `threshold/|x|` by the time that sample is
/// output, so `|output|` can briefly exceed `threshold` by a bounded
/// amount before the smoother catches up. [`DEFAULT_LIMITER_ATTACK_S`]
/// (0.05 ms ≈ 2.4 samples @ 48 kHz) sits at the fast end of the
/// 0.1–1 ms range the investigation doc suggests, and faster still —
/// empirically, the *master bus* limiter (`app::main` /
/// `psychoacoustics_test`, threshold 0.95) is not the rare-transient
/// safety net the internal per-engine limiter is: summing engine +
/// 4 wheels + 2 wind sources routinely produces pre-limiter peaks at
/// 1.6–2x threshold (measured while building this change — see W3 in
/// `noise-graininess-work-items.md`), so it is reducing gain on
/// essentially every buffer, not just occasional stacked transients.
/// A gentler constant (e.g. the 0.3 ms first tried) let real WOT
/// content overshoot by several dB; 0.05 ms keeps that same
/// worst-case measured overshoot under ~1.5 dB while still smoothing
/// away the single-sample gain jump. [`HARD_CEILING_MULTIPLE`] adds a
/// second, absolute backstop on top of this for content hotter than
/// anything measured. A look-ahead limiter would restore the exact
/// zero-overshoot guarantee while still smoothing the gain trajectory,
/// at the cost of a fixed output delay and a pre-emptive gain
/// reduction on samples that are individually below threshold — see
/// `noise-graininess-work-items.md` W3 for why that alternative was
/// not chosen here (it also touches otherwise-linear content ahead of
/// a peak, which conflicts more directly with "below threshold ⇒
/// fully linear" than a bounded overshoot plus a hard backstop does).
///
/// `PeakLimiter::new` is unchanged (attack_s = 0, legacy instant jump)
/// so every existing call site — including the `IceAdditiveSynth`
/// internal engine limiter and its crest-factor-critical tests in
/// `crates/powertrain/src/tests/{base,phase9}.rs` — keeps its exact
/// pre-W3 behavior. W3's smoothing is opt-in via
/// [`PeakLimiter::with_attack`] / [`StereoPeakLimiter`], used by the
/// *master* bus limiter in `app::main` and `psychoacoustics_test`
/// (the site the investigation doc actually diagnoses), gated by the
/// `--limiter-legacy` CLI flag there.
#[derive(Debug, Clone, Copy)]
pub struct PeakLimiter {
    gain: f32,
    attack_coef: f32,
    release_coef: f32,
    threshold: f32,
}

/// W3 default attack-side smoothing time constant, in seconds. See the
/// trade-off discussion on [`PeakLimiter`] for why this sits at the
/// fast end of the literature-suggested 0.1–1 ms range.
pub const DEFAULT_LIMITER_ATTACK_S: f32 = 0.00005;

impl PeakLimiter {
    /// Legacy constructor: instantaneous attack, bit-for-bit identical
    /// to the pre-W3 limiter. Every pre-existing call site uses this.
    pub fn new(threshold: f32, release_s: f32, sample_rate: f32) -> Self {
        Self::with_attack(threshold, 0.0, release_s, sample_rate)
    }

    /// W3: same limiter with an attack-side one-pole smoothing time
    /// constant. `attack_s <= 0.0` reproduces the exact legacy
    /// instant-jump code path (see `process`'s `attack_coef <= 0.0`
    /// branch) — this is what `--limiter-legacy` selects.
    pub fn with_attack(threshold: f32, attack_s: f32, release_s: f32, sample_rate: f32) -> Self {
        let release_samples = (release_s * sample_rate).max(1.0);
        let attack_coef = if attack_s > 0.0 {
            let attack_samples = (attack_s * sample_rate).max(1.0);
            1.0 - (-1.0 / attack_samples).exp()
        } else {
            0.0
        };
        Self {
            gain: 1.0,
            attack_coef,
            release_coef: (-1.0 / release_samples).exp(),
            threshold: threshold.max(1e-6),
        }
    }

    /// Advance the internal gain state for one sample and return the
    /// gain that applies to it, without multiplying it into the
    /// signal. Shared by `process` (mono use) and
    /// [`StereoPeakLimiter`] (which needs each channel's independent
    /// gain *before* deciding how to link L/R).
    #[inline]
    fn update_gain(&mut self, x: f32) -> f32 {
        let abs_x = x.abs();
        if self.attack_coef <= 0.0 {
            // ---- Legacy path: bit-for-bit identical to pre-W3 ----
            if abs_x * self.gain > self.threshold {
                self.gain = self.threshold / abs_x.max(1e-9);
            }
            let g = self.gain;
            // Exponential release toward unity gain, computed for the
            // *next* call — does not affect this sample's output.
            self.gain = 1.0 + (self.gain - 1.0) * self.release_coef;
            g
        } else {
            // ---- W3: smoothed attack ----
            // Instantaneous "fully corrected" target: whatever gain
            // would put this raw sample exactly at (not over) the
            // threshold; 1.0 when already under threshold.
            let instant_gain = if abs_x > self.threshold {
                self.threshold / abs_x.max(1e-9)
            } else {
                1.0
            };
            if instant_gain < self.gain {
                // Need more reduction: move fast (attack).
                self.gain += (instant_gain - self.gain) * self.attack_coef;
            } else {
                // Recovering: move slow (release), same formula as
                // the legacy path's unconditional release step.
                self.gain = 1.0 + (self.gain - 1.0) * self.release_coef;
            }
            self.gain
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let gain = self.update_gain(x);
        clamp_to_hard_ceiling(x, gain, self.threshold)
    }
}

/// W3 defense-in-depth: an absolute, instantaneous output ceiling at
/// `threshold * HARD_CEILING_MULTIPLE`, applied on top of whichever
/// gain the (possibly smoothed) attack path computed. The legacy path
/// (`attack_coef <= 0.0`) already guarantees `|x * gain| <= threshold`
/// on every sample (see the invariant proof in `update_gain`'s legacy
/// branch), so for legacy this can never engage — it exists purely for
/// the smoothed path.
///
/// This system's master bus limiter turned out, empirically (measured
/// while building this change — see work item W3 in
/// `noise-graininess-work-items.md`), to be a poor fit for "rare
/// safety net" framing: summing engine + 4 wheels + 2 wind sources
/// routinely produces pre-limiter peaks at 1.6–2x `threshold`, so it
/// is *continuously* reducing gain rather than only catching
/// occasional stacked transients. In that regime, a smoothed attack's
/// bounded overshoot (see [`PeakLimiter`]'s docs) is not a rare edge
/// case either — it happens on essentially every buffer. This ceiling
/// is what keeps that routine overshoot from ever reaching genuinely
/// unsafe territory (e.g. well past digital full scale) regardless of
/// how hot the input gets, while sitting comfortably above the
/// smoothed path's typical overshoot (empirically ≤ ~18% at the
/// hottest WOT + full-mix condition measured with the shipped attack
/// constant) so it stays a backstop rather than becoming the primary
/// shaping mechanism.
pub(crate) const HARD_CEILING_MULTIPLE: f32 = 1.3;

#[inline]
fn clamp_to_hard_ceiling(x: f32, gain: f32, threshold: f32) -> f32 {
    let out = x * gain;
    let ceiling = threshold * HARD_CEILING_MULTIPLE;
    out.clamp(-ceiling, ceiling)
}

/// Extra (<= 1.0) gain multiplier needed to keep `x * gain` within the
/// hard ceiling; 1.0 when already inside it. Kept separate from
/// [`clamp_to_hard_ceiling`] so [`StereoPeakLimiter`] can compute this
/// per channel, take the `min` across L/R, and apply *one* extra
/// multiplier to both — otherwise the hard ceiling itself (an absolute
/// cap, not a ratio) would reintroduce the L/R-independence bug this
/// whole change exists to fix whenever the two channels' raw
/// amplitudes differ enough that only one of them reaches the ceiling.
#[inline]
fn ceiling_headroom_ratio(x: f32, gain: f32, threshold: f32) -> f32 {
    let out = (x * gain).abs();
    let ceiling = threshold * HARD_CEILING_MULTIPLE;
    if out > ceiling {
        ceiling / out.max(1e-9)
    } else {
        1.0
    }
}

/// W3 — stereo-linked wrapper around two [`PeakLimiter`]s.
///
/// Each channel still tracks its own gain from its own signal (an
/// engine transient panned hard to one ear should not have to fight a
/// silent opposite channel to trigger reduction), but the gain
/// actually *applied* to a given sample is `min(gain_l, gain_r)` on
/// **both** channels — i.e. whichever channel needs more attenuation
/// this sample determines the attenuation for the pair. Without this,
/// two independent limiters (the pre-W3 `main.rs` / `psychoacoustics_
/// test.rs` construction) let one channel duck on its own, which
/// shifts the interaural level difference sample-by-sample and makes
/// the image wobble on every transient that engages the limiter (see
/// `noise-graininess-roughness-sharpness.md` §4.4(b)).
///
/// `linked = false` reproduces the pre-W3 behavior exactly (two
/// independent `PeakLimiter`s, each processed on its own) for the
/// `--limiter-legacy` A/B path.
#[derive(Debug, Clone, Copy)]
pub struct StereoPeakLimiter {
    l: PeakLimiter,
    r: PeakLimiter,
    linked: bool,
}

impl StereoPeakLimiter {
    pub fn new(
        threshold: f32,
        attack_s: f32,
        release_s: f32,
        sample_rate: f32,
        linked: bool,
    ) -> Self {
        Self {
            l: PeakLimiter::with_attack(threshold, attack_s, release_s, sample_rate),
            r: PeakLimiter::with_attack(threshold, attack_s, release_s, sample_rate),
            linked,
        }
    }

    #[inline]
    pub fn process(&mut self, l: f32, r: f32) -> (f32, f32) {
        if !self.linked {
            return (self.l.process(l), self.r.process(r));
        }
        let gain_l = self.l.update_gain(l);
        let gain_r = self.r.update_gain(r);
        let gain = gain_l.min(gain_r);
        // The hard ceiling itself must stay linked too: it is an
        // absolute cap, not a ratio, so applying it independently per
        // channel would reintroduce exactly the L/R-independence bug
        // this type exists to fix whenever the raw L/R amplitudes
        // differ enough that only one channel reaches the ceiling
        // (e.g. a transient panned hard to one side). Instead, work
        // out how much *extra* attenuation each channel would need to
        // respect the ceiling, and apply the more severe of the two
        // (the smaller ratio) to both.
        let threshold = self.l.threshold;
        let extra = ceiling_headroom_ratio(l, gain, threshold)
            .min(ceiling_headroom_ratio(r, gain, threshold));
        let final_gain = gain * extra;
        (l * final_gain, r * final_gain)
    }
}
