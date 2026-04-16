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
/// Instant-attack / exponential-release design: when `|x| > threshold`
/// the gain is dropped to `threshold/|x|` on the same sample, then
/// released back toward 1.0 with a slow IIR. There is no look-ahead,
/// so the limiter is RT-safe and allocation-free.
#[derive(Debug, Clone, Copy)]
pub struct PeakLimiter {
    gain: f32,
    release_coef: f32,
    threshold: f32,
}

impl PeakLimiter {
    pub fn new(threshold: f32, release_s: f32, sample_rate: f32) -> Self {
        let release_samples = (release_s * sample_rate).max(1.0);
        Self {
            gain: 1.0,
            release_coef: (-1.0 / release_samples).exp(),
            threshold: threshold.max(1e-6),
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let abs_x = x.abs();
        if abs_x * self.gain > self.threshold {
            self.gain = self.threshold / abs_x.max(1e-9);
        }
        let out = x * self.gain;
        // Exponential release toward unity gain. On samples where the
        // attack branch did not fire, `self.gain` creeps back up toward
        // 1.0 with the chosen time constant.
        self.gain = 1.0 + (self.gain - 1.0) * self.release_coef;
        out
    }
}
