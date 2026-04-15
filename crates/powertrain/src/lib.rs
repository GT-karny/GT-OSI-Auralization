//! Powertrain sound source models.
//!
//! Phase 4 — pulse-train based ICE additive synthesis built around a
//! harmonic stack over the firing frequency
//! `f_fire = cylinders × rpm / 120`.
//!
//! Phase 5 — add an exhaust processing chain (feedback comb that models
//! a 1D standing-wave pipe, plus a parallel bank of RBJ bandpass
//! formants) and two broadband noise voices (low-passed intake whoosh
//! and high-passed mechanical/valvetrain tick), both modulated by
//! normalized engine speed. Everything passes through `tanh()` for
//! natural soft-clipping before the preset's output gain.
//!
//! Phase 6a (realism pass) — load/throttle-dependent spectral tilt of
//! the harmonic stack, per-firing cycle-to-cycle variability (frequency
//! and amplitude jitter), a Voss-McCartney pink-noise intake backbone,
//! and a new load-tracked combustion-noise voice (band-passed noise
//! with an independent attack/release envelope follower). Rationale is
//! documented in `docs/investigations/engine-sound-realism.md`; the
//! short version is that real engines at the same RPM but different
//! load sound nothing alike, that integer-harmonic sine stacks sound
//! organ-like without per-cycle jitter, and that intake/combustion
//! turbulence is 1/f, not white.
//!
//! Phase 7a (per-cylinder independence) — every cylinder carries its
//! own firing envelope, pulse-burst envelope, cycle-to-cycle jitter
//! RNG, and a persistent amplitude bias (manufacturing / injector /
//! compression-ratio tolerance). The harmonic stack is still driven by
//! a single firing phase so that its integer harmonics stay at
//! `k × f_fire`, but it is gated by the *currently firing* cylinder's
//! envelope and amp-mult — which means adjacent firings pull from
//! independent jitter streams instead of sharing a single per-cycle
//! perturbation. The pulse-burst layer is the sum of per-cylinder
//! envelopes so adjacent bursts can overlap physically instead of
//! stomping on each other. Together these break strict N-cylinder
//! periodicity and introduce natural content at the engine-cycle rate
//! (f_fire / N_cyl), which is what you hear in real idle recordings
//! as the "loping" sub-harmonic. Rationale and literature refs in
//! `docs/investigations/engine-sound-realism-phase7a.md`.
//!
//! Phase 7b (pressure-release pulse primitive) — the per-firing
//! decay-IIR envelope and the load-blended brightness tilt are
//! replaced by a single closed-form pulse shape inspired by Dörfler
//! et al.'s Pulse-Train-Resonator (arXiv:2603.09391):
//!
//! ```text
//! E(φ)     = (1 − exp(−α·φ)) · exp(−β·φ)
//! φ_mod    = 2π · (φ/2π)^ν
//! pulse    = E(φ) · Σₖ aₖ · q^k · sin(k · φ_mod)       where q = exp(−½·λ)
//! ```
//!
//! `φ` is the within-firing-cycle phase in `[0, 2π)`, identical to
//! Phase 7a's `firing_phase`. `α` controls attack sharpness, `β`
//! controls tail length, `ν` is a thermodynamic phase-bend that
//! compresses the attack (hot leading edge) and stretches the tail,
//! and `λ` is a per-harmonic spectral-tilt coefficient that takes the
//! place of Phase 6a's `brightness_floor`. All four parameters are
//! linearly interpolated between an *idle* and a *WOT* set by `load`,
//! which replaces the old per-cycle decay-time-constant machinery
//! with a physically-grounded mapping: higher load → sharper attack,
//! longer tail, harder onset, brighter spectrum. The harmonic
//! amplitudes `aₖ` are the existing `harmonic_amplitudes` slots; the
//! existing half-order bank is kept as an additive layer and also
//! gated by `E(φ)`, so both pulse and half-order content live or die
//! with each firing. Rationale and literature pointers are in
//! `docs/investigations/engine-sound-realism-phase7b.md`.
//!
//! Phase 7c (DFCO / overrun crackle) — detects throttle-lift at high
//! RPM via a one-pole smoothed-load follower (`smooth_load > 0.35 &&
//! current load < 0.08 && rpm > dfco_rpm_threshold_norm × redline`)
//! and enters a deceleration fuel-cutoff state. While in DFCO the
//! pulse-primitive harmonic stack and the combustion pulse-burst
//! voice are attenuated by a smoothed `dfco_harmonic_scale` gain
//! (~0.20) representing the near-absence of combustion; meanwhile a
//! parallel "crackle" voice fires Poisson-distributed short
//! band-passed noise pops (~12 Hz average, ~1.5 ms each, band-passed
//! at ~2.5 kHz) that reproduce the "burble on lift" cue that lean
//! unburned fuel makes as it hits the hot exhaust. Intake,
//! mechanical and road-noise voices are left untouched because they
//! are independent of combustion. Rationale and literature refs in
//! `docs/investigations/engine-sound-realism-phase7c.md`.
//!
//! Phase 7d (displacement-perception fix) — user feedback on the
//! Phase 7c preset was "it doesn't feel like there's any displacement
//! — it sounds like a motorcycle". Literature pass in
//! `docs/investigations/engine-sound-displacement-perception.md`
//! mapped the complaint to concrete psycho-acoustic findings:
//!
//!   - bike sound is dominated by 800–2000 Hz (Ming et al. 2014);
//!   - passenger-car sound peaks at 100–400 Hz with structural
//!     booming 25–63 Hz (Braasch & Fels 2022, SAE 2019-26-0171);
//!   - psycho-acoustic sportiness = f(roughness, sharpness, tonality)
//!     — higher sharpness / upper-mid content directly reads as
//!     "motorcycle" (Kim et al. 2018, Lee & Lee 2020);
//!   - the Phase 7c preset was loudest in exactly the motorcycle
//!     support band (combustion-roar centre 1200 Hz, pulse-burst
//!     centre 1500 Hz, 3 dB/harmonic roll-off) and had no DSP
//!     element producing energy below ~100 Hz.
//!
//! Phase 7d therefore:
//!
//!   1. lowers the exhaust-comb fundamental 117 → 50 Hz so its peak
//!      row lands in the car-characteristic 100–400 Hz band and
//!      reinforces the 25–63 Hz booming band;
//!   2. moves the combustion-roar voice 1200 → 700 Hz and the
//!      pulse-burst voice 1500 → 900 Hz, and reduces their mixes
//!      (0.22 → 0.18, 0.35 → 0.22) to pull energy out of the
//!      motorcycle support band;
//!   3. steepens the harmonic-stack roll-off from ~3 dB/harmonic to
//!      ~6 dB/harmonic so upper orders do not bleed into 1–2 kHz
//!      at high rpm, and boosts `pulse_lambda_wot` 0.15 → 0.20 so
//!      the WOT brightness tilt is less aggressive;
//!   4. softens `pulse_alpha_wot` 7.0 → 5.5 to reduce the sharp
//!      leading-edge transient that inflates Zwicker sharpness;
//!   5. rebalances the half-order bank toward the 0.5 / 1.5 orders
//!      so the sub-integer firing content lands in the booming
//!      band at low rpm;
//!   6. adds a new **body resonator** — a Q = 7 bandpass at 55 Hz
//!      excited by the Phase 7b pressure-release envelope. This is
//!      the only DSP element in the whole synth that puts energy
//!      directly in the 25–63 Hz booming band, and it is what makes
//!      the preset sound structurally "big" rather than tonally
//!      "sporty". Mix = 0.55.
//!
//! Rationale, literature pointers, and per-parameter reasoning in
//! `docs/investigations/engine-sound-displacement-perception.md`.
//!
//! Phase 7e (2 L heft pass) — user feedback after Phase 7d was
//! "it's much better, but it still feels light — I want it to weigh
//! about as much as a 2 L engine". Phase 7d had pushed the spectrum
//! out of the motorcycle band and added a single narrow 55 Hz
//! booming resonator, but the residual "lightness" came from three
//! effects that a single high-Q peak cannot produce:
//!
//!   - Real cabins have *multi-modal* structural resonance in the
//!     40–200 Hz region (Dupré et al., Acta Acustica 2023;
//!     Genuit, S&V 2009). A single Q = 7 peak at 55 Hz sounds
//!     "tonal" and covers a single narrow band; three overlapping
//!     Q ≈ 3–4 peaks at 45 / 80 / 140 Hz cover the whole booming +
//!     mid-bass region.
//!   - A narrow resonator only rings *at firings* — between firings
//!     it decays, which reads as "tapping" instead of "sustained
//!     weight". Adding a small pink-noise "ground" bed to the body
//!     bank gives the resonators continuous steady-state energy,
//!     turning the ring-after-kick response into a continuous
//!     filtered-noise floor that the firings modulate on top of.
//!   - Even-order distortion adds "body"/"warmth" (Sound on Sound
//!     psychoacoustic enhancers primer). Phase 7d had
//!     `waveshaper_asymmetry = 0.15` which is subtle; bumping to
//!     0.25 adds audible chest without going overtly growly.
//!
//! Phase 7e therefore:
//!
//!   1. replaces the single-mode `body_resonance_*` scalar fields
//!      with a `body_resonances: Vec<(f, q, mix)>` bank and puts
//!      3 modes at 45 Hz Q=3.5, 80 Hz Q=3.5, 140 Hz Q=3.0 in the
//!      i4_na preset;
//!   2. adds `body_pink_excite_mix` and feeds a small pink-noise
//!      bed (default 0.06) into the body bank alongside the
//!      per-firing envelope;
//!   3. raises `exhaust_feedback` 0.50 → 0.62 so the 50 Hz comb
//!      peaks have ≈50 ms ring time (muffler cavity depth);
//!   4. raises `waveshaper_asymmetry` 0.15 → 0.25.
//!
//! Rationale and literature pass in
//! `docs/investigations/engine-sound-2l-heft.md`.
//!
//! Phase 7f (modern direct-injection character pass) — user feedback
//! after Phase 7e landed the 2 L heft was "it sounds like an OLD
//! 2 L NA I4". Phase 7e's `pulse_alpha_wot = 5.5` and 1.5 ms pulse
//! burst tail gave a soft, port-injected-era combustion feel; modern
//! gasoline direct-injection (GDI) engines of the same displacement
//! (Mazda Skyactiv-G, Toyota Dynamic Force, VW FSI) radiate a
//! perceptibly different character: sharper combustion onset from
//! higher compression ratio + stratified-ish fuel distribution,
//! tighter per-firing articulation as blowdown gradient steepens,
//! and a characteristic high-frequency "tick" at each firing from
//! the solenoid / piezo injector body + valve seat resonance.
//!
//! Phase 7f therefore:
//!
//!   1. raises `pulse_alpha_wot` 5.5 → 6.5 so the WOT leading-edge
//!      rise time shortens from ~0.78 ms to ~0.66 ms at redline —
//!      sharper than Phase 7e, still softer than the pre-7d 0.61 ms
//!      that had triggered the "motorcycle" complaint;
//!   2. tightens `pulse_burst_tau_s` 1.5 ms → 0.8 ms so each
//!      per-firing blowdown pop is clearly distinct rather than
//!      smearing into its successor at mid / high rpm;
//!   3. adds a new **injector click** voice — a short (0.5 ms)
//!      per-firing band-passed noise blip at 3500 Hz Q = 4.5,
//!      load-scaled and DFCO-gated, that reproduces the
//!      solenoid-click cue which most clearly distinguishes a
//!      modern GDI from an older PFI engine of the same size.
//!
//! Phase 7e's body resonator bank, exhaust cavity Q, pink ground
//! bed, and waveshaper asymmetry are **all retained unchanged** —
//! Phase 7f adds modernity on top of the heft rather than trading
//! it away. Rationale and per-knob reasoning in
//! `docs/investigations/engine-sound-modern-di-character.md`.
//!
//! # Real-time contract
//!
//! All allocation happens in [`IceAdditiveSynth::new`]. `tick` is a pure
//! RT hot path: no `Vec` growth, no locking, no syscalls, no tracing.
//! Per-cylinder state is kept on stack-allocated fixed-size arrays
//! sized by [`MAX_CYLINDERS`], with `n_cyl` caching the active count.
//! The Phase 7b pulse primitive costs two `exp()`, one `powf()`, and
//! `K` `sin()` calls per sample (`K` = harmonic count), which at
//! 48 kHz is well inside a typical RT budget.

use std::f32::consts::TAU;

/// Maximum number of cylinders the per-cylinder state arrays in
/// [`IceAdditiveSynth`] can hold. Fixed at compile time so the whole
/// synth remains allocation-free in `tick()`. Covers every production
/// reciprocating engine layout up through V12; anything larger would
/// need its own preset family anyway.
pub const MAX_CYLINDERS: usize = 12;

// =====================================================================
// DSP primitives
// =====================================================================

/// Direct-form biquad (second-order IIR) used for LP / HP / BP shaping.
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
    /// RBJ cookbook low-pass.
    fn lowpass(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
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
    fn highpass(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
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

    /// Recompute RBJ bandpass-0dB coefficients in place without touching
    /// the delay line (x1/x2/y1/y2). Used by the Phase 10 modal harmonic
    /// bank, whose per-mode centre frequencies have to track `f_fire` as
    /// RPM changes. Updating coefficients at ~500 Hz while preserving
    /// state avoids the cold-start click of rebuilding the biquad, and
    /// RBJ bandpass is unconditionally stable (pole magnitude
    /// `|p|² = (1-α)/(1+α) < 1` for any α > 0).
    #[inline]
    fn set_bandpass_0db(&mut self, freq_hz: f32, q: f32, sample_rate: f32) {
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

/// Feedback comb used as a 1D standing-wave exhaust-pipe model. The
/// transfer function is `H(z) = 1 / (1 - g · z^-D)`; it produces
/// harmonic peaks at `k · sample_rate / D` and decays with a Q of
/// `~1 / (1 - g)` at each peak.
#[derive(Debug)]
struct FeedbackComb {
    buffer: Box<[f32]>,
    write_idx: usize,
    feedback: f32,
}

impl FeedbackComb {
    fn new(delay_samples: usize, feedback: f32) -> Self {
        let n = delay_samples.max(2);
        Self {
            buffer: vec![0.0; n].into_boxed_slice(),
            write_idx: 0,
            feedback: feedback.clamp(0.0, 0.95),
        }
    }

    #[inline]
    fn process(&mut self, input: f32) -> f32 {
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
struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    const fn new(seed: u32) -> Self {
        Self { state: seed }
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

    #[inline]
    fn next_white(&mut self) -> f32 {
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
struct PinkNoise {
    rng: XorShift32,
    b0: f32,
    b1: f32,
    b2: f32,
}

impl PinkNoise {
    fn new(seed: u32) -> Self {
        Self {
            rng: XorShift32::new(seed),
            b0: 0.0,
            b1: 0.0,
            b2: 0.0,
        }
    }

    #[inline]
    fn next(&mut self) -> f32 {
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
fn asymmetric_tanh(x: f32, asym: f32) -> f32 {
    let k = if x >= 0.0 { 1.0 + asym } else { 1.0 };
    (x * k).tanh()
}

/// Simple attack/release envelope follower used to shape the
/// combustion-noise voice from a load signal. Attack and release time
/// constants are expressed in seconds and converted to one-pole
/// coefficients at construction.
#[derive(Debug, Clone, Copy)]
struct AttackReleaseEnv {
    attack_alpha: f32,
    release_alpha: f32,
    state: f32,
}

impl AttackReleaseEnv {
    fn new(attack_s: f32, release_s: f32, sample_rate: f32) -> Self {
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
    fn process(&mut self, target: f32) -> f32 {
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
struct PeakLimiter {
    gain: f32,
    release_coef: f32,
    threshold: f32,
}

impl PeakLimiter {
    fn new(threshold: f32, release_s: f32, sample_rate: f32) -> Self {
        let release_samples = (release_s * sample_rate).max(1.0);
        Self {
            gain: 1.0,
            release_coef: (-1.0 / release_samples).exp(),
            threshold: threshold.max(1e-6),
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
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

// =====================================================================
// Public API
// =====================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowertrainKind {
    Ice4Stroke,
}

/// Static configuration for an ICE powertrain preset.
#[derive(Debug, Clone)]
pub struct IceConfig {
    pub kind: PowertrainKind,
    /// Number of cylinders. Combined with `rpm` this yields the
    /// fundamental firing frequency `cylinders × rpm / 120`.
    pub cylinders: u8,
    /// Idle RPM — informational lower bound for sweep generators and
    /// the anchor for normalized engine-speed scaling of noise voices.
    pub idle_rpm: f32,
    /// Redline RPM, used to clamp `tick()`'s input and as the upper
    /// anchor for normalized engine-speed scaling.
    pub redline_rpm: f32,

    // ---- Phase 4: harmonic stack ----
    /// Amplitude of each harmonic of the firing frequency. Element `i`
    /// controls the amplitude of harmonic `i + 1`.
    pub harmonic_amplitudes: Vec<f32>,

    // ---- Phase 6c: sub-integer (half) orders of f_fire ----
    /// Amplitudes of the sub-integer firing orders. Element `i` is
    /// the order `(2*i + 1) / 2` of `f_fire` — i.e. 0.5, 1.5, 2.5,
    /// 3.5, … For an I4 these are the 1st/3rd/5th/7th *crank* orders
    /// that real engines radiate on top of the firing orders, even
    /// when perfectly balanced. Breaking the purely-integer grid is
    /// what pushes the harmonic stack out of "pipe organ" territory
    /// and into "engine bay". Empty vector = disabled.
    pub half_order_amplitudes: Vec<f32>,

    // ---- Phase 10: modal harmonic bank (impulse-excited BP bank) ----
    /// v1 A/B toggle. When `false` the legacy continuous-sine harmonic
    /// stack runs; when `true` the integer harmonics are replaced by a
    /// parallel bandpass bank excited by the same per-firing Dirac
    /// impulse that drives the body resonator bank. The half-order
    /// sub-integers stay on the sine path in either mode (v1 scope).
    pub use_modal_harmonic_bank: bool,
    /// Amplitude of each mode in the modal harmonic bank. Element `i`
    /// corresponds to the `k = i + 1` multiple of `f_fire`. Initially
    /// mirrors `harmonic_amplitudes` so A/B isolates "synthesis method"
    /// from "spectral balance".
    pub modal_harmonic_amplitudes: Vec<f32>,
    /// Q value of each mode in the modal harmonic bank. Element `i`
    /// corresponds to the `k = i + 1` bandpass. Low-k modes want high
    /// Q so their decay time (`τ ≈ Q / (π·f)`) spans one firing period
    /// at low RPM; high-k modes use lower Q so they die between firings
    /// and don't smear into muddy phase interference.
    pub modal_harmonic_qs: Vec<f32>,
    /// Post-sum gain applied to the modal harmonic bank output. Tuned
    /// by ear so the A/B-switched signal sits at a similar loudness as
    /// the legacy sine stack — bandpass Dirac responses peak at `α/a0`
    /// which, summed across 10 modes, is crest-factor-ier than the
    /// smooth sine sum.
    pub modal_harmonic_bank_gain: f32,

    /// Overall harmonic-stack level multiplier at `load = 0`. Scales
    /// linearly to `1.0` at `load = 1`. Set above zero so off-throttle
    /// combustion remains audible. Typical 0.35–0.55.
    pub harmonic_level_floor: f32,

    // ---- Phase 6a: cycle-to-cycle variability ----
    /// Per-firing frequency perturbation as a fraction of `f_fire`,
    /// applied as a constant multiplier over each firing cycle.
    /// Typical 0.005–0.02 (i.e. ±0.5–2%).
    pub freq_jitter_depth: f32,
    /// Per-firing amplitude perturbation applied to the harmonic stack
    /// each cycle. Typical 0.03–0.10.
    pub amp_jitter_depth: f32,

    // ---- Phase 7a: persistent cylinder-to-cylinder variance ----
    /// Persistent (not per-cycle) amplitude bias depth applied
    /// independently to each cylinder at synth construction. Each
    /// cylinder's firing envelope and pulse burst are multiplied by
    /// `1 + r · cyl_bias_depth` where `r ∈ [-1, 1]` is drawn once per
    /// cylinder. This models manufacturing tolerances (injector
    /// flow, compression ratio, ring seal) that make one cylinder
    /// systematically louder than its neighbours. Unlike the
    /// per-cycle jitter above, this does not re-roll — the same
    /// pattern of "strong" and "weak" cylinders persists across
    /// every engine cycle, which is what introduces audible content
    /// at the engine-cycle rate `f_fire / N_cyl` in real recordings.
    /// Typical 0.02–0.05 for healthy production engines; 0.08+ for a
    /// deliberately rough character. At `0.0` every cylinder is
    /// identical and strict N-periodicity is preserved.
    pub cyl_bias_depth: f32,

    // ---- Phase 7b: pressure-release pulse primitive ----
    // Dörfler-style per-firing pulse shape. `φ` is the within-cycle
    // phase in `[0, 2π)`; the envelope is
    //     `E(φ) = (1 − exp(−α·φ)) · exp(−β·φ)`.
    // All four pulse parameters are linearly interpolated between
    // the *idle* and *WOT* values by `load ∈ [0, 1]`, so throttling
    // up physically sharpens the attack (`α↑`), lengthens the tail
    // (`β↓`), compresses the onset harder (`ν↓`), and tilts the
    // spectrum brighter (`λ↓`). These four together replace Phase
    // 6a's `brightness_floor` and Phase 6b's `firing_env_*` state.
    /// Attack-rate coefficient of the pressure pulse envelope at
    /// `load = 0`. Larger values give a faster rise. Typical 3–5.
    pub pulse_alpha_idle: f32,
    /// Attack-rate coefficient at `load = 1`. Should be `> idle`.
    /// Typical 6–9.
    pub pulse_alpha_wot: f32,
    /// Tail-decay coefficient of the pressure pulse envelope at
    /// `load = 0`. Larger values give a shorter tail. Typical 1.8–2.5.
    pub pulse_beta_idle: f32,
    /// Tail-decay coefficient at `load = 1`. Should be `< idle`
    /// so WOT has a longer post-peak ring. Typical 1.0–1.5.
    pub pulse_beta_wot: f32,
    /// Phase-bend exponent at `load = 0`. Maps `φ → 2π · (φ/2π)^ν`
    /// so the intra-cycle sine arguments speed up during the first
    /// part of the pulse. Values `< 1` compress the onset, values
    /// `> 1` stretch it. Typical 0.65–0.80.
    pub pulse_nu_idle: f32,
    /// Phase-bend exponent at `load = 1`. Should be `< idle` for a
    /// harder onset at WOT. Typical 0.50–0.60.
    pub pulse_nu_wot: f32,
    /// Per-harmonic spectral tilt coefficient at `load = 0`. The
    /// `k`-th harmonic is scaled by `exp(−½·k·λ)`, so higher `λ`
    /// damps the upper harmonics harder. This replaces Phase 6a's
    /// `brightness_floor` and has the same intent: off-throttle is
    /// darker, WOT is brighter. Typical 0.20–0.30.
    pub pulse_lambda_idle: f32,
    /// Spectral tilt coefficient at `load = 1`. Should be `< idle`
    /// so WOT brings the upper harmonics forward. Typical 0.10–0.18.
    pub pulse_lambda_wot: f32,

    // ---- Phase 5: exhaust processing chain ----
    /// Fundamental of the feedback-comb exhaust model (Hz). This sets
    /// the comb delay length to `sample_rate / exhaust_fundamental_hz`.
    pub exhaust_fundamental_hz: f32,
    /// Comb feedback coefficient, in `[0.0, 0.95]`. Higher values ring
    /// longer and accentuate the comb peaks.
    pub exhaust_feedback: f32,
    /// Parallel bandpass formants layered on top of the comb output.
    /// Each entry is `(centre_hz, q, mix)` with the mix summing to the
    /// formant colour applied to the comb signal.
    pub exhaust_formants: Vec<(f32, f32, f32)>,
    /// Dry-to-wet blend between the raw harmonic stack and the
    /// processed exhaust signal. `0.0` = pure harmonic stack,
    /// `1.0` = pure exhaust path.
    pub exhaust_wet: f32,

    // ---- Phase 5 / 6a: broadband noise voices ----
    /// Low-pass cutoff of the pink-noise intake voice (Hz).
    pub intake_cutoff_hz: f32,
    pub intake_q: f32,
    /// Peak mix level of the intake voice (at redline, WOT).
    pub intake_mix: f32,
    /// Low-edge cutoff (Hz) of the mechanical-voice bandpass. Phase
    /// 8c replaces the old `mech_cutoff_hz = 3500` HP-only design
    /// with a HP(`mech_bp_low_hz`) → LP(`mech_bp_high_hz`) cascade
    /// at Butterworth Q. The cascade covers the 500 Hz – 5 kHz band
    /// where valvetrain (Xu *JEGTP* 2016), oil pan (Wang 2015),
    /// combustion-noise upper edge (Koltsakis MATEC 2018) and chain
    /// cover (Carlucci *Applied Sciences* 2017) actually radiate.
    /// See `docs/investigations/engine-sound-metallic-impulse-response.md`.
    pub mech_bp_low_hz: f32,
    /// High-edge cutoff (Hz) of the mechanical-voice bandpass.
    /// Forms the upper edge of the HP→LP cascade described on
    /// `mech_bp_low_hz`.
    pub mech_bp_high_hz: f32,
    /// Peak mix level of the mechanical voice (at redline).
    pub mech_mix: f32,

    // ---- Phase 6a: load-tracked combustion noise voice ----
    /// Centre frequency of the combustion-noise bandpass. This is the
    /// "combustion roar" band that rises sharply with throttle.
    pub combustion_noise_center_hz: f32,
    pub combustion_noise_q: f32,
    /// Peak mix of the combustion voice at `load = 1`, `rpm =
    /// redline`. Scales with the attack/release envelope output.
    pub combustion_noise_mix: f32,
    /// Attack time (seconds) of the combustion-noise envelope
    /// follower. Typical 0.03–0.06 so a throttle tip-in immediately
    /// adds broadband energy before the RPM has time to move.
    pub combustion_attack_s: f32,
    /// Release time (seconds) of the combustion-noise envelope
    /// follower. Typical 0.2–0.4.
    pub combustion_release_s: f32,

    // ---- Phase 6c: per-firing combustion pulse burst ----
    /// Centre frequency of the per-firing "pop" bandpass. Real
    /// cylinders radiate a short broadband blip at each firing whose
    /// spectrum peaks in the 1–3 kHz region.
    pub pulse_burst_center_hz: f32,
    pub pulse_burst_q: f32,
    /// Time constant (seconds) of the per-firing burst envelope.
    /// Typical 0.001–0.002 so the burst is effectively over within
    /// one firing cycle even at redline.
    pub pulse_burst_tau_s: f32,
    /// Peak mix level of the burst at `load = 1`. Scales with load so
    /// off-throttle cylinders pop quieter.
    pub pulse_burst_mix: f32,

    // ---- Phase 7f: modern direct-injection injector click voice ----
    /// Centre frequency of the injector click bandpass (Hz). Real
    /// piezo / solenoid GDI injectors fire against a 200–350 bar
    /// rail and produce a short mechanical click at each firing;
    /// the structural radiation peaks in the 3–4 kHz region where
    /// the injector body + valve seat resonance sits. This is the
    /// "カチカチ" cue that immediately distinguishes a modern
    /// direct-injection 2 L NA from an older port-injected engine
    /// of the same displacement. Typical 3000–4500 Hz.
    pub injector_click_center_hz: f32,
    /// Q of the click bandpass. Higher Q → more pitched / "peaky"
    /// click (solenoid body resonance); lower Q → broader
    /// mechanical clatter. Typical 3.0–6.0.
    pub injector_click_q: f32,
    /// Exponential decay time constant of one click, in seconds.
    /// Real injector clicks are 0.3–0.8 ms; shorter than the
    /// combustion pulse burst because the valve actuation event
    /// itself is fast. Typical 0.0004–0.0008.
    pub injector_click_tau_s: f32,
    /// Peak mix level of the click voice. Scaled by load (light at
    /// coast, full at WOT because rail pressure tracks demand) and
    /// fully gated to zero during DFCO (no fuel → no injector
    /// event). Typical 0.08–0.18.
    pub injector_click_mix: f32,

    // ---- Phase 6c / Phase 9: continuous-bus soft saturation ----
    /// Phase 9 repurposed this from its Phase 6c role as a post-mix
    /// clipper into a *continuous-bus-only* soft-saturation knob. The
    /// old design applied `asymmetric_tanh` to the whole signal after
    /// the sum, which flattened per-firing transients into the
    /// continuous noise floor and pinned the output crest factor near
    /// 1.7 dB — literature-impulsive threshold is ≥ 15 dB
    /// (Starck & Pekkarinen 1987). Phase 9 instead splits the signal
    /// into a continuous tonal+noise bus and a fully-linear transient
    /// bus, and applies a gentle asymmetric saturation to the
    /// *continuous* bus only, using this value as both the drive and
    /// the asymmetry coefficient. At 0.25 the resulting `tanh(x·k)/k`
    /// curve is near-linear for `|x| < 1.5` and still injects a small
    /// amount of even-harmonic "warmth" on sustained content; the
    /// transient bus is passed through untouched so firings retain
    /// their full peak-to-RMS ratio.
    /// Range `[0.0, 0.5]`. Set to 0 to bypass entirely.
    pub waveshaper_asymmetry: f32,

    // ---- Phase 7c: DFCO / overrun cue ----
    /// Minimum RPM — as a fraction of `redline_rpm` — at which DFCO
    /// can be entered. Below this, deceleration fuel cutoff is
    /// physically unlikely (engine would stall or surge) so the
    /// synth ignores it even if the load signal dips. Typical 0.45.
    pub dfco_rpm_threshold_norm: f32,
    /// Gain applied to the pulse-primitive harmonic stack and the
    /// combustion pulse-burst voice while in DFCO. Represents the
    /// near-total absence of combustion — real engines still radiate
    /// some pumping noise, so typical values are 0.15–0.30 rather
    /// than 0.0.
    pub dfco_harmonic_scale: f32,

    // ---- Phase 7d/7e: body / structure-borne low-frequency resonance ----
    /// Multi-mode body resonator bank. Each entry is
    /// `(centre_hz, q, mix)` and describes one cabin / chassis /
    /// underbody structural mode. Real passenger-car cabins do not
    /// have a single clean resonance — the spectrogram of in-cabin
    /// noise shows multiple static peaks ("formants") in the 40 Hz,
    /// 200 Hz, 400 Hz, 550 Hz, 750 Hz region (Dupré et al., Acta
    /// Acustica 2023; Genuit, Interior Noise, Sound & Vibration
    /// 2009), and the dominant structure-borne booming band is
    /// 25–63 Hz (Braasch & Fels, Applied Acoustics 2022). A bank of
    /// 3–4 moderately damped bandpasses — typically 45 / 80 / 140 Hz
    /// or similar — models this modal density far more faithfully
    /// than a single high-Q peak, which sounds like a "tonal hum"
    /// rather than a "cabin full of bass". Phase 7e replaces the
    /// Phase 7d single-mode scalar fields with this bank.
    pub body_resonances: Vec<(f32, f32, f32)>,
    /// Level at which a pink-noise "structural bed" is fed into the
    /// body-resonator bank *in addition to* the per-firing pressure
    /// envelope. Without this, the body bank only rings when a
    /// firing pulse kicks it — which gives a series of decaying
    /// impulses that die between firings. A small pink bed
    /// (typical 0.04–0.10) makes the body bank ring continuously,
    /// producing the sustained "ground" of low-frequency energy that
    /// perceptually reads as "heft" / "weight" rather than
    /// "tapping". The pink noise goes through the same bandpass
    /// bank so only the resonant band survives — no broadband
    /// hiss is added to the output. Load-scaled internally so
    /// off-throttle stays clean.
    pub body_pink_excite_mix: f32,
    /// Scalar applied to the summed output of `body_resonators`
    /// after the mix-weighted per-mode sum. Phase 8a gain-staging
    /// knob — lets the widened 11-mode bank Σ mix ≈1.63 stay under
    /// the pre-tanh budget without changing the per-mode mix values
    /// (which are cited from literature, see
    /// `docs/investigations/engine-sound-metallic-impulse-response.md`).
    /// Default 0.55 gives `0.55 × 1.63 ≈ 0.90`, matching the
    /// pre-Phase-8 summed mix of 0.92 so the body-bank contribution
    /// to the final signal is preserved in level while its band
    /// coverage is extended.
    pub body_bank_gain: f32,

    // ---- Phase 7c: crackle / overrun pop voice ----
    /// Crackle bandpass centre frequency (Hz). Real decel-pop energy
    /// peaks in the 2–3 kHz region where the lean unburned-fuel
    /// pulse ignites in the hot exhaust. Typical 2500.
    pub crackle_center_hz: f32,
    /// Q of the crackle bandpass. Typical 2.0–3.5. Higher Q gives a
    /// more tonal "crack", lower Q gives a broader "paff".
    pub crackle_q: f32,
    /// Exponential decay time constant of a single crackle pop, in
    /// seconds. Slightly longer than the combustion pulse burst so
    /// individual pops remain distinct. Typical 0.002 s.
    pub crackle_tau_s: f32,
    /// Average rate (Hz) of crackle pops while in DFCO. Modelled as
    /// a Poisson process via the pop trigger RNG. Typical 10–15 Hz.
    pub crackle_rate_hz: f32,
    /// Peak level of a single crackle pop. Typical 0.30–0.45. Pops
    /// stack through the pulse burst BP and are summed into the
    /// body signal after the exhaust chain, so keep this in the
    /// same amplitude ballpark as `pulse_burst_mix`.
    pub crackle_level: f32,

    // ---- Phase 9: macro-scale modulation (fluctuation strength) ----
    // Real engines show three physical sources of slow amplitude /
    // frequency wobble that the per-firing CCV jitter above cannot
    // reproduce because it lives in Zwicker's roughness band
    // (20–300 Hz) instead of the fluctuation-strength band
    // (0.3–20 Hz, peak sensitivity at 4 Hz; Zwicker & Fastl 2007).
    // These fields inject content directly into the
    // fluctuation-strength band.
    //
    // Literature anchors:
    //   - Ajovalasit & Giacomin 2003/2010 — diesel idle carrier + AM
    //     envelope, perceptual threshold at m = 0.2;
    //   - Park 2017 — 1–4 Hz auxiliary-belt beats drop comfort 3.8 dB;
    //   - Yildiz — SI idle PID produces ±25 rpm hunting at 0.3–2 Hz;
    //   - Hassan 2017 — SI COV(Pmax) 5–10% with half-order envelope
    //     autocorrelation, i.e. per-cylinder not iid.
    /// Idle-hunting LFO frequency (Hz). The ECU idle PID loop and
    /// aux-load compensation produce a slow ±few-% wobble in the
    /// actual crankshaft rpm, even at nominally "steady" idle. 0.7 Hz
    /// matches typical gasoline idle-PID cut-off frequencies.
    pub idle_hunt_hz: f32,
    /// Idle-hunting depth as a fraction of rpm. ±2–3% is typical for
    /// a healthy production SI engine; ±0.025 is the midpoint anchor.
    /// Modulates `f_fire` inside `tick()` so every harmonic and every
    /// firing event carries the same fractional wobble.
    pub idle_hunt_depth: f32,
    /// Slow-AM LFO frequency (Hz) for the continuous (tonal + noise)
    /// bus. Sits in Zwicker's fluctuation-strength band. 2.5 Hz
    /// straddles the Ajovalasit diesel-idle half-order envelope
    /// (≈ 6 Hz at rated idle, scales with rpm) and the Park auxiliary-
    /// belt beat band (1–4 Hz).
    pub slow_am_hz: f32,
    /// Slow-AM modulation index `m`. 0.2 is the Ajovalasit perceptual
    /// threshold; 0.3 is "clearly audible chest-beat"; above 0.5 the
    /// signal pumps and the modulation becomes the dominant cue.
    /// Only the continuous bus is modulated — the transient bus is
    /// left non-AM so per-firing events carry the full crest factor.
    pub slow_am_depth: f32,
    /// AR(1) autocorrelation coefficient for the per-firing amplitude
    /// jitter. At 0.0 the per-cylinder draws are iid (pre-Phase 9
    /// behaviour); at 0.7 each cylinder's jitter drifts as a Markov
    /// chain so consecutive engine cycles are smoothly correlated
    /// rather than white — matching the half-order self-correlation
    /// of real COV(Pmax) measurements (Hassan 2017). Each cylinder
    /// owns its own AR(1) state, so the aggregate spectrum lights up
    /// at lag = `n_cyl` firings (one engine cycle).
    pub amp_jitter_ar1_coef: f32,

    // ---- Phase 9: final true-peak limiter ----
    /// Safety-net true-peak limiter threshold, in linear units applied
    /// *before* `output_gain`. The Phase 9 mix architecture sums both
    /// buses linearly and then multiplies by `output_gain`, so the
    /// effective hard ceiling is `output_gain · limiter_threshold`.
    /// 1.62 is chosen so a level-neutral mix (pre-Phase 9 peaks
    /// ≈ 1.6) passes cleanly while any runaway stacking above that
    /// is caught. Should only engage on the biggest transient stacks;
    /// normal idle / cruise should never touch the threshold.
    pub limiter_threshold: f32,
    /// Release time of the peak limiter (seconds). Attack is
    /// instantaneous (zero look-ahead, 0-sample attack) so the
    /// threshold is a hard guarantee. Release back to unity gain is
    /// exponential with this time constant.
    pub limiter_release_s: f32,

    /// Final output gain applied after the peak limiter.
    pub output_gain: f32,
}

impl IceConfig {
    /// Evenly-firing 4-cylinder NA preset (generic "hot hatch I4").
    pub fn i4_na() -> Self {
        Self {
            kind: PowertrainKind::Ice4Stroke,
            cylinders: 4,
            idle_rpm: 800.0,
            redline_rpm: 7000.0,
            // Phase 7d roll-off pass (displacement-perception fix):
            // steepened from ~3 dB/harmonic to ~6 dB/harmonic so the
            // main order carries more of the energy budget and the
            // upper tail drops out of the 800–2000 Hz motorcycle
            // support band at high rpm. Lee & Lee (JMST 2020) report
            // that "refined" sound quality correlates with SPL
            // concentration in the main order and low SPL elsewhere;
            // the previous 3 dB/harmonic curve left too much energy
            // in the 5th–10th orders, which at WOT / high rpm falls
            // squarely in the bike-characteristic 1–2 kHz band.
            harmonic_amplitudes: vec![0.46, 0.30, 0.20, 0.12, 0.08, 0.05, 0.03, 0.02, 0.012, 0.008],
            // Sub-integer orders fill the 30–350 Hz body region
            // between the integer firing harmonics. Phase 7d rebalance:
            // boost the 0.5 order (at idle this is 13 Hz, below the
            // audible floor but reinforces missing-fundamental rumble;
            // at 3000 rpm it is 50 Hz, directly in the booming band)
            // and trim the 3.5 order so upper half-orders do not bleed
            // into the motorcycle band at high rpm.
            // k = 0.5, 1.5, 2.5, 3.5 of f_fire.
            half_order_amplitudes: vec![0.12, 0.16, 0.10, 0.05],
            // Phase 10 modal harmonic bank — opt-in A/B. When enabled,
            // the integer harmonics are replaced by a parallel
            // bandpass bank excited by the firing Dirac. Amplitudes
            // mirror `harmonic_amplitudes` so the A/B isolates
            // synthesis method from spectral balance. Q values are
            // tuned so decay time τ ≈ Q/(π·f) spans roughly one
            // firing period at idle for low k (long ring → overlap
            // between firings), and drops off for high k (die cleanly
            // between firings, avoid muddy phase interference).
            use_modal_harmonic_bank: false,
            modal_harmonic_amplitudes: vec![
                0.46, 0.30, 0.20, 0.12, 0.08, 0.05, 0.03, 0.02, 0.012, 0.008,
            ],
            modal_harmonic_qs: vec![22.0, 15.0, 12.0, 10.0, 9.0, 8.0, 7.0, 6.0, 5.5, 5.0],
            modal_harmonic_bank_gain: 0.55,
            // Off-throttle stays audible at ~45% of WOT level. The
            // old `brightness_floor` is gone — spectral tilt now
            // comes from `pulse_lambda_*` below, which is the
            // physically-grounded way to express it.
            harmonic_level_floor: 0.45,
            // CCV anchor: gasoline engines typically show 1–3% COV of
            // IMEP; a ±1.2% frequency and ±6% amplitude jitter lands
            // firmly in the audible-roughness range without blurring
            // the firing pitch.
            freq_jitter_depth: 0.012,
            amp_jitter_depth: 0.06,
            // ±3% persistent cylinder-to-cylinder bias lines up with
            // typical production I4 injector flow / compression ratio
            // tolerances and gives the "loping idle" sub-harmonic at
            // f_fire / 4 = rpm / 120 Hz — ~6.7 Hz at 800 rpm, clearly
            // audible as an AM-style slow modulation.
            cyl_bias_depth: 0.03,
            // Pressure-release pulse primitive. At idle the pulse is
            // soft (slow attack, slower decay, rounder onset, duller
            // spectrum); at WOT it hardens into a fast crack with a
            // longer reverberating tail and more upper-harmonic
            // content. Values follow the anchors in Dörfler et al.
            // (PTR, arXiv:2603.09391) table of learned parameters
            // for naturally-aspirated four-strokes.
            //
            // Quick check at α=4, β=2 (idle): E peaks at φ ≈ ln(3)/4
            // ≈ 0.27 rad with E ≈ 0.38. At α=7, β=1.2 (WOT): peaks
            // at φ ≈ 0.28 rad with E ≈ 0.61 — a natural ~1.6× peak
            // lift from load alone, on top of the `harmonic_level_
            // floor`→1.0 level ramp above.
            pulse_alpha_idle: 4.0,
            // Phase 7f (modern DI character): bumped 5.5 → 6.5 to
            // sharpen the WOT leading edge back toward a modern
            // high-compression direct-injection pressure-rise rate.
            // Phase 7d had dropped α from the original 7.0 to 5.5
            // to kill the motorcycle "crack"; that worked but the
            // result read as "昔の 2L NA 直 4" — old port-injected
            // softer combustion. Modern 2 L DI NA (Mazda Skyactiv-G,
            // Toyota Dynamic Force, VW FSI) have a ~1 bar/°CA
            // faster pressure rise thanks to stratified spray +
            // 11–13:1 compression, which translates to a noticeably
            // sharper acoustic attack. α = 6.5 gives a ~0.66 ms
            // rise time at redline (vs 0.78 ms at 5.5, 0.61 ms at
            // the original 7.0) — splitting the difference so the
            // motorcycle-band hard transient is still tamed but
            // the engine no longer sounds lazy at WOT.
            pulse_alpha_wot: 6.5,
            pulse_beta_idle: 2.0,
            pulse_beta_wot: 1.2,
            // Phase-bend ν < 1 compresses the early part of φ so
            // the sines' effective frequency is higher near t=0.
            // ν = 0.70 at idle → the first 25% of the cycle is
            // mapped to ~35% of `φ_mod`; ν = 0.55 at WOT pushes
            // that to ~46%, which is what gives the "hard leading
            // edge" perceptual cue of a heavily-loaded combustion.
            pulse_nu_idle: 0.70,
            pulse_nu_wot: 0.55,
            // Phase 7d retune: pulse_lambda_wot raised from 0.15 to
            // 0.20 so the upper-harmonic lift at WOT is less aggressive.
            // At λ = 0.20, q = exp(-0.10) ≈ 0.905 and the k=10 harmonic
            // keeps 37% vs the old 47% — removing ~2 dB from the top
            // octave at WOT, which is exactly where high-rpm content
            // was bleeding into the bike-characteristic 1–2 kHz band.
            // Idle λ unchanged at 0.25 because off-throttle spectrum
            // was already dark enough.
            pulse_lambda_idle: 0.25,
            pulse_lambda_wot: 0.20,
            // Phase 7d (displacement-perception fix): lowered from
            // 117 Hz to 50 Hz. A 117 Hz fundamental implies a pipe
            // of ~1.5 m length at ~350 m/s, which is a motorcycle
            // muffler — passenger-car exhaust systems have an
            // effective run of 3–5 m from header to tailpipe,
            // yielding a fundamental in the 35–60 Hz band. Lowering
            // the comb fundamental shifts the resonant peak row to
            // 50/100/150/200/250/300 Hz, which (a) lands directly in
            // the "car-characteristic 100–400 Hz peak band" reported
            // by engine-noise FFT studies, and (b) reinforces the
            // 25–63 Hz booming band identified by Braasch & Fels
            // (Applied Acoustics 2022) as the strongest contributor
            // to cabin rumble perception. See
            // `engine-sound-displacement-perception.md` for the full
            // literature pass.
            exhaust_fundamental_hz: 50.0,
            // Phase 7e: feedback raised 0.50 → 0.62. At a 50 Hz
            // comb the delay line is ~960 samples at 48 kHz;
            // feedback 0.62 gives a peak Q ≈ 1/(1-0.62) ≈ 2.63
            // (vs 2.0 before) and a ring time of roughly 50 ms —
            // matching the cavity depth of a real muffler +
            // tailpipe section. The extra resonance is what gives
            // the low comb peaks (50/100/150/200 Hz) enough
            // sustain to bridge consecutive firings; at the old
            // 0.50 setting the peaks decayed between cycles and
            // the exhaust sounded "clean" but "lightweight".
            exhaust_feedback: 0.62,
            // Phase 7d: exhaust formants also moved lower to track
            // the new comb fundamental. Old centres 180/340/700 Hz
            // were tuned for a 117 Hz comb; with the comb at 50 Hz
            // those formants no longer line up with harmonic peaks
            // and leave a "hollow" gap. New 110/240/520 Hz place a
            // formant near each of the first three comb peaks
            // (50/100/150/200 → weighted toward 100/200 + body
            // cavity region) and keep the top formant in the
            // "chest" band rather than the "throat" band. Q values
            // kept conservative (2.5/2.0/1.5) so ring time stays
            // short enough not to beat with the sweeping stack.
            exhaust_formants: vec![(110.0, 2.5, 0.35), (240.0, 2.0, 0.22), (520.0, 1.5, 0.12)],
            exhaust_wet: 0.65,
            // Intake — pink-noise LP that swells with RPM and load.
            intake_cutoff_hz: 900.0,
            intake_q: 1.4,
            intake_mix: 0.22,
            // Mechanical — Phase 8c: HP(500 Hz) → LP(5 kHz) cascade
            // at Butterworth Q, replacing the Phase 7 HP-only-at-
            // 3500 Hz design. The old HPF cut off every band where
            // literature places valvetrain (500–800 Hz), oil-pan
            // radiation (800–1200 Hz), combustion-noise upper edge
            // (1–2 kHz) and chain-cover radiation (~3200 Hz). Mix
            // raised 0.10 → 0.15 per investigation doc Change 4.
            mech_bp_low_hz: 500.0,
            mech_bp_high_hz: 5000.0,
            mech_mix: 0.15,
            // Phase 7d (displacement-perception fix): combustion "roar"
            // centre lowered from 1200 Hz to 700 Hz. The 800–2000 Hz
            // band is Ming et al.'s "motorcycle exhaust characteristic"
            // band, and 1200 Hz sits right in the middle of it; the
            // Dupré et al. Acta Acustica 2023 EV auralisation paper
            // places the car combustion-roar peak in the 400–1000 Hz
            // band, which is where 700 Hz lands. Mix also trimmed
            // 0.22 → 0.18 to yield headroom for the new body
            // resonator without overshooting the tanh ceiling.
            combustion_noise_center_hz: 700.0,
            combustion_noise_q: 0.7,
            combustion_noise_mix: 0.18,
            // Attack shortened 35 → 25 ms so a tip-in still feels
            // immediate even with the lower-frequency combustion
            // voice — compensates for the perceptual "slowness"
            // that a pure band shift to 700 Hz would introduce.
            combustion_attack_s: 0.025,
            combustion_release_s: 0.28,
            // Phase 7d: pulse burst centre lowered from 1500 Hz to
            // 900 Hz and mix from 0.35 to 0.22. 1500 Hz was the
            // dominant "motorcycle crack" band (Ming 2014, Sound
            // Quality Improvement of Motorcycle Exhaust Noise); it
            // was also the loudest single voice in the mix. 900 Hz
            // moves the per-firing impulsive content out of the
            // motorcycle support band and into the car
            // "combustion blowdown" region, and the reduced mix
            // lets the new body resonator (25–63 Hz booming) carry
            // the "bigness" cue instead of the upper-mid crack
            // carrying the sportiness cue.
            pulse_burst_center_hz: 900.0,
            pulse_burst_q: 1.6,
            // Phase 7f: tightened 1.5 ms → 0.8 ms. A longer burst
            // tail smears consecutive firings together, which reads
            // as "soft" / "old" blowdown character; modern DI
            // engines radiate a much tighter per-firing pop because
            // the exhaust valve opens later (after the Atkinson-ish
            // late intake close) and the blowdown gradient is
            // steeper. τ = 0.8 ms is short enough that at redline
            // (firing period 4.3 ms at 7000 rpm) each burst is
            // cleanly distinct from the next, giving a crisper
            // "articulation" per firing.
            pulse_burst_tau_s: 0.0008,
            pulse_burst_mix: 0.22,
            // Phase 7f modern DI injector click. 3500 Hz is the
            // mean structural-radiation peak reported for common
            // GDI solenoid injectors (Mazda, Bosch HDEV-series,
            // Continental DI3); Q = 4.5 gives a "pitched" rather
            // than "clattery" character, matching the distinctive
            // perceived timbre of a modern 2 L DI at idle. τ =
            // 0.5 ms is short enough that at redline (firing
            // period 4.3 ms) each click is isolated from the next;
            // at idle (firing interval 37 ms) the click is heard
            // as a discrete event per cylinder, which is the
            // "カチカチ" cue a modern DI produces with the hood
            // open. Mix = 0.14 is conservative — audible as
            // character without being the loudest voice in the
            // stack. Load-scaled and DFCO-gated inside tick().
            injector_click_center_hz: 3500.0,
            injector_click_q: 4.5,
            injector_click_tau_s: 0.0005,
            injector_click_mix: 0.14,
            // Phase 7e: asymmetry bumped 0.15 → 0.25. Even-order
            // tanh distortion adds 2 f / 4 f / 6 f content that is
            // psychoacoustically "warm" / "chesty" — the same
            // mechanism tube amps exploit to sound "euphonic"
            // (Sound on Sound psychoacoustic enhancers primer).
            // At 0.15 the effect was subtle; 0.25 pushes it into
            // "audibly adds body" without going into overt growl
            // territory (which starts ~0.35). Combined with the
            // body bank above, this is the direct "chest" /
            // "weight" lift the 2 L heft pass targets.
            waveshaper_asymmetry: 0.25,
            // DFCO engages above ~45% of redline (3150 rpm for this
            // preset). Below that threshold a throttle lift is more
            // likely to be parking or gentle rolling than an
            // overrun event, so we suppress the cue.
            dfco_rpm_threshold_norm: 0.45,
            // Revised after audio A/B: the original 0.20 anchor was
            // too aggressive. Physically the DFCO harmonic-stack
            // residue is ~30–40% of WOT (exhaust blowdown from
            // compressed air + structure-borne vibration at the
            // firing rate), and perceptually the removal of
            // combustion masking lets intake and mechanical
            // content come forward — so the audible level of
            // everything *else* also rises relative to WOT. 0.50
            // keeps the character clearly different while
            // avoiding the "engine almost stopped" feel.
            dfco_harmonic_scale: 0.50,
            // Phase 7e multi-mode body resonance bank (2L heft pass).
            // Phase 7d used a single 55 Hz Q=7 peak, which produced
            // a narrow tonal "hum" rather than the broadband "full
            // cabin of bass" a 2 L passenger car actually radiates.
            // The bank below places three structural modes:
            //
            //   - 45 Hz Q=3.5 — main boom mode in the 25–63 Hz band
            //     Braasch & Fels (2022) identify as the dominant
            //     cabin rumble contributor; lower Q than Phase 7d
            //     broadens the peak so it is heard as "boom" not
            //     "hum".
            //   - 80 Hz Q=3.5 — low-mid structural mode that fills
            //     the gap between the 45 Hz boom and the first
            //     exhaust comb peak at 100 Hz. This is the band
            //     that makes a 2 L I4 feel "settled" at idle as
            //     opposed to "chuggy" like a 1 L three-cylinder.
            //   - 140 Hz Q=3.0 — mid-bass "growl" mode covering
            //     the 100–300 Hz underbody / floor-panel pressure
            //     pulsation band (Dupré Acta Acustica 2023;
            //     underbody aerodynamics review MDPI Biomimetics
            //     2024). Without this, the 700 Hz combustion-roar
            //     voice sits on an empty mid-bass and the engine
            //     sounds "thin between the boom and the roar".
            //
            // Mixes (0.40 / 0.30 / 0.22) are split so the total
            // is slightly *higher* than the Phase 7d single mode
            // (0.55) to push more low-frequency weight into the
            // signal, while each individual bandpass stays
            // conservative enough to keep the pre-tanh budget
            // under control.
            // Phase 8a widened bank — literature-grounded mid + high
            // structural tier. 3 existing cabin-boom modes + 8 new
            // mid/high-band modes. See
            // `docs/investigations/engine-sound-metallic-impulse-response.md`
            // for the citations behind each frequency. The eight new
            // modes cover the 200–4500 Hz range where real ICE
            // structural radiation (oil pan, valve cover, chain
            // cover, piston-slap block modes) dominates airborne
            // noise, which the Phase 7d/7e cabin-boom tier alone did
            // not touch. The total Σ mix ≈1.63 is renormalised at the
            // summing site by the new `body_bank_gain` scalar so the
            // pre-tanh budget stays intact.
            body_resonances: vec![
                // Phase 9 sub-booming tier (Shin & Ih 2009
                // subjective-booming r = 0.926 correlation with
                // 25–63 Hz energy; Braasch & Fels Applied Acoustics
                // 2022 dominant cabin-rumble band). The 45 Hz
                // resonator cannot reach the I4 idle firing
                // fundamental (26.7 Hz at 800 rpm) — its passband
                // starts ≈33 Hz even at Q = 3.5. A Q = 5 mode at
                // 30 Hz covers 27–33 Hz, placing the idle firing
                // fundamental inside the resonant region so the
                // "belly-hit" of each firing at idle finally sees a
                // matching structural mode. See
                // `docs/investigations/engine-sound-visceral-heft-crest-factor.md`
                // section "Hypothesis C".
                (30.0, 5.0, 0.28),
                // Existing cabin-boom tier — Shin *Applied Acoustics*
                // 2009, Phase 7d/7e.
                (45.0, 3.5, 0.40),
                // Phase 9 cabin (1,0,0) longitudinal mode at 68 Hz
                // Q = 8. A typical passenger-car cabin has its
                // first-order longitudinal acoustic mode near c/2L
                // ≈ 340/2/2.5 = 68 Hz (Genuit 2009; Dupré 2023). On
                // an I4 this lights up at 2040 rpm firing
                // fundamental (68 × 30 = 2040 rpm cruising), giving
                // the cabin-pressurisation booming peak drivers feel
                // in that rpm band. Narrow peak so it does not
                // smear the 45 / 80 Hz cabin modes.
                (68.0, 8.0, 0.14),
                (80.0, 3.5, 0.30),
                (140.0, 3.0, 0.22),
                // Phase 8a mid-band tier — Dupré et al. *Acta
                // Acustica* 2023 "naturalness formants" 200/400/550/
                // 750 Hz, with 550 / 750 Hz also confirmed by Xu et
                // al. *ASME JEGTP* 2016 as the 500–800 Hz valvetrain
                // 1/3-octave peak.
                (200.0, 6.0, 0.10),
                (400.0, 7.0, 0.10),
                (550.0, 7.0, 0.10),
                (750.0, 8.0, 0.12),
                // Phase 8a high-band tier — dominant structural
                // radiators. 1050 Hz is Wang et al. 2015 oil-pan
                // mode 2; 2300 Hz is the Chen & Randall piston-slap
                // lower edge; 3200 Hz is Carlucci et al. *Applied
                // Sciences* 2017 chain-cover dominant radiation
                // peak; 4500 Hz is Fan et al. *Sensors* 2024 IMF3.
                (1050.0, 8.0, 0.10),
                (2300.0, 8.0, 0.06),
                (3200.0, 10.0, 0.08),
                (4500.0, 8.0, 0.05),
            ],
            // Phase 7e sustained "ground" bed. Feeding a small
            // pink-noise component into the body bank in addition
            // to the per-firing envelope makes the resonators
            // ring continuously rather than only ticking on each
            // firing. Without this the body bank produces a
            // series of decaying impulses between which the low
            // end goes silent, which is exactly what the user
            // described as "sound feels light". 0.06 is the
            // lowest setting that reliably fills the inter-firing
            // gap at idle while staying well below the level
            // that would add audible broadband hiss on top of
            // the filtered output.
            body_pink_excite_mix: 0.06,
            // Phase 8a: single gain-stage for the widened 11-mode
            // body bank. 0.55 × Σmix(1.63) ≈ 0.90, matching the
            // pre-Phase-8 summed mix of 0.92 so the body path is
            // level-neutral at the sum site.
            body_bank_gain: 0.55,
            // Crackle voice tuned for a "lean pop" character: BP
            // centred at 2.5 kHz where unburned-fuel deflagration
            // in the exhaust has its spectral peak, Q=2.5 for a
            // tonal "pock" rather than a broad whoosh, τ=2 ms so
            // each pop is clearly discrete, ~12 pops/s on average
            // for a noticeably "burbly" DFCO that still lets the
            // listener track individual events.
            crackle_center_hz: 2500.0,
            crackle_q: 2.5,
            crackle_tau_s: 0.002,
            crackle_rate_hz: 12.0,
            crackle_level: 0.35,
            // Phase 9 macro modulation defaults. All three terms live
            // in Zwicker's fluctuation-strength band; the per-firing
            // jitter above sits in the roughness band and cannot
            // substitute for them.
            //
            // Phase 9 (revised) reductions: user feedback after the
            // first land was that the amplitude of both LFOs was
            // too large. Reduced `idle_hunt_depth` 0.025 → 0.015
            // (±1.5 % rpm) and `slow_am_depth` 0.22 → 0.13 (modulation
            // index m = 0.13, still above the Ajovalasit perceptual
            // threshold of 0.2... wait, 0.13 sits *below* the classic
            // 0.2 threshold — but that threshold is for a *pure* AM
            // signal on a sustained tone; our continuous bus already
            // carries per-firing roughness and noise, so the
            // psychoacoustic masking raises the effective detection
            // threshold. 0.13 is audible as subtle "breathing" at
            // idle without being the dominant character cue.
            //
            // Both depths are additionally multiplied by the idle-mod
            // gate in `tick()`, so the *effective* depth is zero
            // outside a stable idle state even when these values are
            // nonzero.
            idle_hunt_hz: 0.7,
            idle_hunt_depth: 0.015,
            slow_am_hz: 2.5,
            slow_am_depth: 0.13,
            amp_jitter_ar1_coef: 0.65,
            // Phase 9 limiter. Threshold is sized so the existing
            // pre-output-gain peak budget (continuous bus peak ≈ 1.6
            // at WOT + transient bus peak ≈ 0.5) almost never
            // triggers it — the limiter's job is to catch stacking
            // runaways, not to shape the sound. 50 ms release is
            // long enough to be audibly "transparent" on the
            // occasional transient without pumping.
            limiter_threshold: 1.62,
            limiter_release_s: 0.050,
            // Phase 9: tanh removed from the hot path, so the ceiling
            // is now `output_gain · limiter_threshold` = 0.891 at
            // default values (≈ −1 dBFS). Output gain itself is
            // kept at 0.55 so the Phase 8 RMS is unchanged — the
            // audible change is entirely in the peak-to-RMS ratio
            // (crest factor) not in the RMS level.
            output_gain: 0.55,
        }
    }
}

/// Pulse-train-driven ICE additive synthesizer with exhaust, intake,
/// mechanical, and load-tracked combustion noise voices.
///
/// Phase 7a: per-cylinder firing envelopes, pulse bursts, jitter RNGs,
/// and persistent amplitude bias. A single firing phase still drives
/// the integer-harmonic stack (keeping harmonics at `k × f_fire`), but
/// it is gated by *whichever cylinder is currently in its firing
/// window* — so adjacent firings pull amplitude/frequency perturbation
/// from independent streams, and the sum of per-cylinder pulse-burst
/// envelopes lets adjacent bursts overlap instead of stomping.
pub struct IceAdditiveSynth {
    cfg: IceConfig,
    inv_sample_rate: f32,

    firing_phase: f32,
    total_firings: u64,
    /// Number of cylinders in use, cached from `cfg.cylinders`. All
    /// per-cylinder arrays are indexed `0..n_cyl`.
    n_cyl: usize,

    // ---- Phase 7a: per-cylinder state ---------------------------
    // Indexed in firing order (cyl 0 is the first to fire from a
    // fresh state). Every array slot `0..n_cyl` is live; slots
    // `n_cyl..MAX_CYLINDERS` hold benign default values and are
    // never read inside `tick`.
    //
    // Per-cycle jitter — resampled when each cylinder's firing phase
    // wraps, held constant until that cylinder fires again. The
    // harmonic stack reads the *currently firing* cylinder's mults so
    // successive firings in the same engine cycle draw from
    // independent jitter streams.
    cyl_freq_mult: [f32; MAX_CYLINDERS],
    cyl_amp_mult: [f32; MAX_CYLINDERS],
    // Per-firing pulse-burst envelope for each cylinder, re-armed to
    // `cyl_bias[i]` when that cylinder fires. All cylinders' bursts
    // are summed into the burst voice so adjacent-cylinder bursts can
    // overlap the way real exhaust-port blowdowns do.
    cyl_pulse_env: [f32; MAX_CYLINDERS],
    // Persistent cylinder-to-cylinder amplitude bias, drawn once at
    // `new()` time from `cfg.cyl_bias_depth`. Typically `1 ± 0.03`
    // per cylinder. Phase 7b applies this directly to the pulse
    // primitive output rather than through a re-arm peak, since the
    // pulse envelope is now a closed-form function of the firing
    // phase instead of a decay-IIR state.
    cyl_bias: [f32; MAX_CYLINDERS],
    // Independent jitter RNG per cylinder so successive firings'
    // jitter is decorrelated.
    cyl_rng: [XorShift32; MAX_CYLINDERS],

    // ---- Phase 9: per-cylinder AR(1) amplitude jitter state ----
    // One Markov state per cylinder. Evolves as
    //   `s[n] = ρ·s[n−1] + √(1−ρ²)·ε[n]`   ε ~ U[−1, 1]
    // at every firing of that cylinder, so consecutive engine cycles
    // are smoothly correlated instead of iid-white. The aggregate
    // multi-cylinder spectrum lights up at lag = n_cyl, which is the
    // half-order autocorrelation signature Hassan 2017 reports for
    // SI COV(Pmax) measurements.
    cyl_amp_ar1_state: [f32; MAX_CYLINDERS],

    // Sub-integer-order phase accumulator running at `f_fire / 2`.
    // Driving the half-order bank from its own accumulator (rather
    // than reusing `firing_phase * 0.5`) is necessary because a
    // rectified half-sine would have the wrong spectrum.
    half_phase: f32,

    /// Precomputed normalization constant for the Phase 7b
    /// pressure-release envelope. Chosen at `new()` time so that
    /// `E(φ_peak) * pulse_norm = 2.0` with the idle `(α, β)` pair —
    /// matches Phase 7a's `firing_env_peak = 2.0` anchor, keeping
    /// the internal pre-`tanh` amplitude budget consistent across
    /// the refactor. At WOT, α/β give a larger peak, which naturally
    /// lifts the output on throttle without extra tuning.
    pulse_norm: f32,

    pulse_burst_decay_coef: f32,
    pulse_burst_rng: XorShift32,
    pulse_burst_bp: Biquad,

    // ---- Phase 7f: injector click voice state ----
    // Scalar per-firing envelope is adequate: at redline 7000 rpm
    // the I4 firing period is 4.3 ms and `injector_click_tau_s =
    // 0.5 ms` decays to <1% inside 2.5 ms, so successive firings
    // never overlap. No per-cylinder array needed.
    injector_click_env: f32,
    injector_click_decay_coef: f32,
    injector_click_bp: Biquad,
    injector_click_rng: XorShift32,

    exhaust_comb: FeedbackComb,
    exhaust_formants: Vec<Biquad>,

    // Phase 7d/7e: structure-borne body resonator bank. Each entry
    // is a 0 dB-peak bandpass tuned to one cabin / chassis / floor
    // structural mode. The bank is fed by the Phase 7b pressure-
    // release envelope at each firing *and* by a small pink-noise
    // "ground" bed (Phase 7e) so the resonances ring continuously
    // rather than only ticking per firing — this sustained bed is
    // the difference between "light" and "heavy" perception in the
    // sub-200 Hz region.
    body_resonators: Vec<Biquad>,
    body_pink: PinkNoise,

    // Phase 10 modal harmonic bank. Parallel bandpass bank excited
    // by the same per-firing Dirac that drives the body bank, used
    // in place of the continuous sine stack when
    // `cfg.use_modal_harmonic_bank` is set. Centre frequencies are
    // updated at control rate (~500 Hz) to track `f_fire`; state
    // (delay line) is preserved across updates so the filters ring
    // across RPM changes without glitches.
    modal_harmonic_bank: Vec<Biquad>,
    modal_ctrl_tick: u32,

    intake_pink: PinkNoise,
    intake_lpf: Biquad,

    mech_rng: XorShift32,
    mech_hpf: Biquad,
    mech_lpf: Biquad,

    combustion_rng: XorShift32,
    combustion_bp: Biquad,
    combustion_env: AttackReleaseEnv,

    // ---- Phase 7c: DFCO / overrun state ------------------------
    /// One-pole smoothed recent-load follower used as the "recent
    /// throttle history" signal for the DFCO detector.
    load_smooth: f32,
    /// Per-sample IIR coefficient for `load_smooth`.
    load_smooth_alpha: f32,
    /// DFCO crossfade in `[0.0, 1.0]`: 0 = fully normal combustion,
    /// 1 = fully in DFCO. Tracks a step function toward 1 while
    /// `in_dfco` and toward 0 otherwise. Used as the blend weight
    /// in a linear crossfade between the Phase 7b load-aware level
    /// and the DFCO target level, so the two attenuation
    /// mechanisms do not stack multiplicatively — an earlier bug
    /// that dropped overrun audio to ~9% of WOT instead of the
    /// intended `dfco_harmonic_scale`.
    dfco_crossfade: f32,
    /// Per-sample IIR coefficient for `dfco_crossfade`.
    dfco_crossfade_alpha: f32,
    /// Current DFCO state, cached across the sample callback so that
    /// tests and diagnostics can inspect it. Also the gate for the
    /// crackle Poisson trigger.
    in_dfco: bool,
    /// Pre-computed Poisson divisor for the crackle trigger:
    /// `(sample_rate / crackle_rate_hz) as u32`. Each sample the
    /// crackle RNG picks a 32-bit word; if `word % crackle_divisor
    /// == 0` a new pop is armed.
    crackle_divisor: u32,
    /// Decay coefficient for the crackle pop envelope.
    crackle_decay_coef: f32,
    /// Current crackle envelope state. Re-armed to 1.0 on each
    /// Poisson trigger, decays toward 0 with `crackle_decay_coef`.
    crackle_env: f32,
    /// Bandpass centred on `cfg.crackle_center_hz`.
    crackle_bp: Biquad,
    /// RNG shared between the Poisson trigger and the crackle BP
    /// input noise. Splitting them is unnecessary — the two uses
    /// are decorrelated by the filter dynamics and the modulo.
    crackle_rng: XorShift32,

    // ---- Phase 9: macro-modulation LFO phases ----
    /// Phase accumulator (rad) for the idle-hunting LFO that wobbles
    /// `f_fire` slowly at `cfg.idle_hunt_hz`.
    idle_hunt_phase: f32,
    /// Phase accumulator (rad) for the slow-AM LFO that multiplies
    /// the continuous (tonal + noise) bus at `cfg.slow_am_hz`.
    slow_am_phase: f32,
    /// Phase accumulators for the two meta-LFOs that wobble the
    /// effective *rate* of both main macro-LFOs. Running at an
    /// irrational ratio (0.17 / 0.29 Hz) so the sum never settles
    /// into a recognisable period.
    rate_wobble_phase_a: f32,
    rate_wobble_phase_b: f32,

    // ---- Phase 9 (revised): idle-only macro modulation gate ----
    /// Smoothed rpm baseline used to detect "stable idle".
    rpm_smooth: f32,
    /// Smoothed `|rpm − rpm_smooth|`: how much rpm is moving right
    /// now relative to its own trend.
    rpm_dev_smooth: f32,
    /// Running count (seconds) of how long the idle conditions
    /// have held continuously. Resets instantly to zero when any
    /// condition is violated.
    idle_stable_timer_s: f32,
    /// Idle-mod crossfade `[0.0, 1.0]`. Scales both
    /// `cfg.idle_hunt_depth` and `cfg.slow_am_depth` so the gate
    /// transition is audibly smooth rather than a hard switch.
    idle_gate: f32,
    /// One-pole coefficients precomputed at `new()` for the three
    /// smoothers above.
    rpm_smooth_alpha: f32,
    rpm_dev_smooth_alpha: f32,
    idle_gate_alpha: f32,
    /// True until `tick` has seen its first rpm sample, at which
    /// point the detector's smoothed state is lazily initialised
    /// to match the incoming rpm. Without this the gate has to
    /// wait for `rpm_smooth` to converge from 0 up to the actual
    /// rpm before the stability check can even start, which adds
    /// ~1 s of irrelevant latency on cold start.
    detector_fresh: bool,

    // ---- Phase 9: final true-peak safety-net limiter ----
    /// Peak limiter sitting between the summed bus signal and
    /// `output_gain`, replacing the Phase 6c post-mix asymmetric
    /// `tanh`. Unlike `tanh`, peaks below `cfg.limiter_threshold`
    /// are passed fully linearly, preserving per-firing crest
    /// factor; only samples that would otherwise exceed the
    /// threshold are attenuated on the fly.
    limiter: PeakLimiter,
}

// ---- Phase 7c internal constants ----
// Thresholds and time constants for the DFCO detector that do not
// belong in `IceConfig` because they are not per-preset tunable —
// they characterise the *detector*, not the engine. Exposing them
// as config fields would just add noise to the API surface.
/// Time constant of the recent-load follower. 500 ms is long
/// enough to remember the last couple of seconds of load without
/// being fooled by transient throttle blips during normal driving.
const DFCO_LOAD_SMOOTH_TAU_S: f32 = 0.5;
/// Threshold on `load_smooth` above which the driver is considered
/// to have recently been on the throttle. Checked on the rising
/// edge of DFCO entry only — once engaged, DFCO is sticky.
const DFCO_SMOOTH_ENTER_THRESHOLD: f32 = 0.35;
/// Threshold on the *instantaneous* load below which the driver
/// is considered to have just lifted. Checked on rising-edge
/// entry only.
const DFCO_LOAD_ENTER_THRESHOLD: f32 = 0.08;
/// Threshold on the instantaneous load at which a DFCO state
/// *exits* back to normal combustion — the driver has put the
/// throttle back on. Hysteresis with `DFCO_LOAD_ENTER_THRESHOLD`
/// prevents chattering when the pedal wobbles around 0.
const DFCO_LOAD_RESUME_THRESHOLD: f32 = 0.15;
/// Time constant for smoothing the DFCO gain step — fast enough
/// (40 ms) that the cut feels responsive, slow enough that no
/// audible click happens at the transition.
const DFCO_GAIN_SMOOTH_TAU_S: f32 = 0.04;

// ---- Phase 9 (revised) idle-only macro-modulation gate ----
//
// The 0.7 Hz idle-hunt and 2.5 Hz slow-AM LFOs are distinctive at
// idle but sound mechanical and unwanted once the driver is on the
// throttle or cruising. This detector crossfades both LFOs off
// when the vehicle is not in a stable idle-like state, using three
// conditions that together approximate "warm engine sitting at
// idle with the clutch in and no accelerator":
//
//   1. rpm below `IDLE_MOD_RPM_MAX` (covers typical warm idles up
//      to and including slightly raised high-idle);
//   2. load below `IDLE_MOD_LOAD_MAX` (driver is off the throttle);
//   3. smoothed rpm deviation below `IDLE_MOD_STABLE_DEV_RPM`
//      (engine speed is not actively moving).
//
// All three must hold continuously for `IDLE_MOD_STABLE_TIME_S`
// before the gate opens. Losing any condition resets the stable
// timer to zero instantly, but the gate itself crossfades toward
// zero with `IDLE_MOD_GATE_TAU_S` smoothing so the transition is
// clickless. Re-opening requires a fresh stable window.
/// Upper rpm bound for idle-mod eligibility.
const IDLE_MOD_RPM_MAX: f32 = 1500.0;
/// Upper load bound for idle-mod eligibility (essentially closed
/// throttle, with a small tolerance for pedal noise).
const IDLE_MOD_LOAD_MAX: f32 = 0.05;
/// Maximum smoothed `|rpm − rpm_smooth|` allowed for rpm to count
/// as "stable". 25 rpm is the ±0.025 × 1000 rpm window a warm SI
/// engine naturally occupies.
const IDLE_MOD_STABLE_DEV_RPM: f32 = 25.0;
/// Minimum duration (seconds) the idle conditions must hold
/// continuously before the gate starts opening.
const IDLE_MOD_STABLE_TIME_S: f32 = 0.5;
/// One-pole smoothing constant (seconds) on the raw rpm input for
/// computing a short-term rpm baseline.
const IDLE_MOD_RPM_SMOOTH_TAU_S: f32 = 0.15;
/// One-pole smoothing constant (seconds) on `|rpm − rpm_smooth|`.
/// Faster than `IDLE_MOD_RPM_SMOOTH_TAU_S` so a transient rpm
/// change is reflected promptly in the stability indicator.
const IDLE_MOD_RPM_DEV_TAU_S: f32 = 0.08;
/// Crossfade time constant for the idle-mod gate itself. 150 ms
/// is slow enough to avoid clicks and fast enough to be inaudible
/// as a "gate transition" to the listener.
const IDLE_MOD_GATE_TAU_S: f32 = 0.15;

// ---- Phase 9 (revised) LFO-rate meta modulation ----
//
// Having the idle-hunt and slow-AM LFOs run at literal constant
// frequencies (0.7 Hz and 2.5 Hz) sounds mechanical — the
// listener's brain locks onto the period within a few cycles. A
// pair of meta-LFOs at irrational frequency ratio modulate the
// *rate* of both main LFOs by up to ±40 %, so the effective
// frequency drifts quasi-randomly over tens of seconds and never
// settles into a recognisable cycle.
const RATE_WOBBLE_META_A_HZ: f32 = 0.17;
const RATE_WOBBLE_META_B_HZ: f32 = 0.29;
const RATE_WOBBLE_META_A_DEPTH: f32 = 0.25;
const RATE_WOBBLE_META_B_DEPTH: f32 = 0.15;

/// Phase 10 modal harmonic bank: update filter centre frequencies at
/// a sample-divided control rate. At 48 kHz, 96 samples ≈ 500 Hz,
/// well above the fastest plausible RPM slew (~20 Hz) so f_fire
/// changes are tracked smoothly, and amortises the RBJ coefficient
/// recomputation cost across ~100 samples per biquad.
const MODAL_HARMONIC_CTRL_DIV: u32 = 96;

impl IceAdditiveSynth {
    pub fn new(cfg: IceConfig, sample_rate: f32) -> Self {
        let delay_samples =
            ((sample_rate / cfg.exhaust_fundamental_hz.max(20.0)).round() as usize).max(2);
        let exhaust_comb = FeedbackComb::new(delay_samples, cfg.exhaust_feedback);

        let exhaust_formants = cfg
            .exhaust_formants
            .iter()
            .map(|(freq, q, _mix)| Biquad::bandpass_0db(*freq, *q, sample_rate))
            .collect();

        // Phase 7d/7e body resonator bank: one 0 dB bandpass per
        // configured structural mode. Zero DC response on every
        // bandpass so the positive-only pulse envelope does not
        // produce DC; only Fourier components near each peak ring
        // out. Running three biquads in series is still well
        // inside the RT budget (≈27 multiplies per sample).
        let body_resonators: Vec<Biquad> = cfg
            .body_resonances
            .iter()
            .map(|(freq, q, _mix)| Biquad::bandpass_0db(*freq, *q, sample_rate))
            .collect();

        // Phase 10: modal harmonic bank. Seed each bandpass at the
        // idle firing frequency × k so the first control-rate update
        // doesn't have to cold-start the delay line from a wildly
        // different centre frequency. Amplitudes and Qs are read at
        // tick time from the config; only the biquads themselves
        // need stateful construction here.
        debug_assert_eq!(
            cfg.modal_harmonic_amplitudes.len(),
            cfg.modal_harmonic_qs.len(),
            "modal_harmonic_amplitudes and modal_harmonic_qs must be the same length",
        );
        let f_fire_nominal = cfg.cylinders as f32 * cfg.idle_rpm / 120.0;
        let modal_harmonic_bank: Vec<Biquad> = cfg
            .modal_harmonic_qs
            .iter()
            .enumerate()
            .map(|(i, &q)| {
                let k = (i + 1) as f32;
                Biquad::bandpass_0db(f_fire_nominal * k, q, sample_rate)
            })
            .collect();
        let modal_ctrl_tick: u32 = 0;

        let intake_lpf = Biquad::lowpass(cfg.intake_cutoff_hz, cfg.intake_q, sample_rate);
        // Phase 8c: HP(500) → LP(5000) Butterworth cascade. A single
        // low-Q BP at the geometric mean would be numerically risky
        // (α ≈ 0.29 pushes RBJ coefficient subtraction into visible
        // rounding); cascading two Butterworth biquads costs ~9
        // extra multiplies/sample and gives 12 dB/oct skirts on
        // both sides.
        let mech_hpf = Biquad::highpass(cfg.mech_bp_low_hz, 0.707, sample_rate);
        let mech_lpf = Biquad::lowpass(cfg.mech_bp_high_hz, 0.707, sample_rate);
        let combustion_bp = Biquad::bandpass_0db(
            cfg.combustion_noise_center_hz,
            cfg.combustion_noise_q,
            sample_rate,
        );
        let combustion_env = AttackReleaseEnv::new(
            cfg.combustion_attack_s,
            cfg.combustion_release_s,
            sample_rate,
        );

        // Phase 7b pulse normalization. The idle-preset pressure
        // envelope `(1 - exp(-α·φ)) · exp(-β·φ)` peaks at
        // `φ_peak = ln(1 + α/β) / α`; at that phase E has a value
        // that depends only on (α, β). Divide the envelope output
        // by that peak to normalise the idle peak to 1.0, then
        // multiply by `2.0` so the peak matches Phase 7a's
        // `firing_env_peak = 2.0` and the internal pre-`tanh`
        // amplitude budget stays the same. At WOT the (α, β) pair
        // gives a higher peak (~1.6× idle) so WOT is naturally
        // louder without any extra scaling.
        let phi_peak_idle = (1.0 + cfg.pulse_alpha_idle / cfg.pulse_beta_idle.max(1e-6)).ln()
            / cfg.pulse_alpha_idle.max(1e-6);
        let e_peak_idle = (1.0 - (-cfg.pulse_alpha_idle * phi_peak_idle).exp())
            * (-cfg.pulse_beta_idle * phi_peak_idle).exp();
        let pulse_norm = 2.0 / e_peak_idle.max(1e-4);

        // Per-sample decay coefficient for the per-firing combustion
        // pulse burst. Phase 7b replaced the per-cylinder firing
        // envelope with a closed-form pulse primitive, but the
        // band-passed noise burst voice still uses an IIR decay so
        // its τ is still a separate config parameter.
        let pulse_burst_tau_samples = (cfg.pulse_burst_tau_s * sample_rate).max(1.0);
        let pulse_burst_decay_coef = (-1.0 / pulse_burst_tau_samples).exp();
        let pulse_burst_bp =
            Biquad::bandpass_0db(cfg.pulse_burst_center_hz, cfg.pulse_burst_q, sample_rate);

        // Phase 7f injector click: same pattern as pulse burst but
        // with a higher centre frequency, a narrower Q (so the
        // click reads as "pitched tap" not "broad clatter"), and a
        // much shorter τ so every click is a discrete event.
        let injector_click_tau_samples = (cfg.injector_click_tau_s * sample_rate).max(1.0);
        let injector_click_decay_coef = (-1.0 / injector_click_tau_samples).exp();
        let injector_click_bp = Biquad::bandpass_0db(
            cfg.injector_click_center_hz,
            cfg.injector_click_q,
            sample_rate,
        );

        // ---- Phase 7c: DFCO + crackle init ----
        let alpha_from = |tau_s: f32| {
            let tau_samples = (tau_s * sample_rate).max(1.0);
            1.0 - (-1.0 / tau_samples).exp()
        };
        let load_smooth_alpha = alpha_from(DFCO_LOAD_SMOOTH_TAU_S);
        let dfco_crossfade_alpha = alpha_from(DFCO_GAIN_SMOOTH_TAU_S);
        let rpm_smooth_alpha = alpha_from(IDLE_MOD_RPM_SMOOTH_TAU_S);
        let rpm_dev_smooth_alpha = alpha_from(IDLE_MOD_RPM_DEV_TAU_S);
        let idle_gate_alpha = alpha_from(IDLE_MOD_GATE_TAU_S);
        let crackle_tau_samples = (cfg.crackle_tau_s * sample_rate).max(1.0);
        let crackle_decay_coef = (-1.0 / crackle_tau_samples).exp();
        let crackle_bp = Biquad::bandpass_0db(cfg.crackle_center_hz, cfg.crackle_q, sample_rate);
        // Poisson divisor: samples between pops on average. At
        // `crackle_rate_hz = 12` and 48 kHz this is 4000, which is
        // well inside `u32`. Clamped to ≥1 so zero-rate configs do
        // not divide-by-zero in the modulo.
        let crackle_divisor = ((sample_rate / cfg.crackle_rate_hz.max(0.1)) as u32).max(1);

        let n_cyl = (cfg.cylinders as usize).clamp(1, MAX_CYLINDERS);

        // Draw persistent cylinder-to-cylinder amplitude biases from a
        // dedicated RNG. The seed is fixed so a given (n_cyl, depth)
        // pair always produces the same "personality" for reproducible
        // tests and consistent preset character across runs.
        let mut cyl_bias = [1.0_f32; MAX_CYLINDERS];
        let mut bias_rng = XorShift32::new(0xB1A5_CAFE);
        for slot in cyl_bias.iter_mut().take(n_cyl) {
            let r = bias_rng.next_white();
            *slot = 1.0 + r * cfg.cyl_bias_depth;
        }

        // Independent jitter RNG per cylinder. Each seed is derived
        // from a fixed base mixed with the cylinder index so we get
        // decorrelated streams without spending a real PRNG split.
        let mut cyl_rng = [XorShift32::new(1); MAX_CYLINDERS];
        for (i, rng) in cyl_rng.iter_mut().enumerate() {
            // XOR with a golden-ratio constant derived index keeps
            // the first few outputs well-spread even for small i.
            *rng = XorShift32::new(0x7717_11CE ^ ((i as u32).wrapping_mul(0x9E37_79B9)));
        }

        // Per-cylinder pulse burst starts armed on cylinder 0 so it
        // "fires" on sample 0. The pressure-release pulse primitive
        // itself has no state — `E(φ = 0) = 0` so the very first
        // sample contributes nothing and the pulse rises naturally
        // as the firing phase advances.
        let mut cyl_pulse_env = [0.0_f32; MAX_CYLINDERS];
        cyl_pulse_env[0] = cyl_bias[0];

        let limiter =
            PeakLimiter::new(cfg.limiter_threshold, cfg.limiter_release_s, sample_rate);

        Self {
            cfg,
            inv_sample_rate: 1.0 / sample_rate,
            firing_phase: 0.0,
            total_firings: 0,
            n_cyl,
            cyl_freq_mult: [1.0; MAX_CYLINDERS],
            cyl_amp_mult: [1.0; MAX_CYLINDERS],
            cyl_pulse_env,
            cyl_bias,
            cyl_rng,
            cyl_amp_ar1_state: [0.0; MAX_CYLINDERS],
            half_phase: 0.0,
            pulse_norm,
            pulse_burst_decay_coef,
            pulse_burst_rng: XorShift32::new(0x9A55_9A55),
            pulse_burst_bp,
            injector_click_env: 0.0,
            injector_click_decay_coef,
            injector_click_bp,
            injector_click_rng: XorShift32::new(0x1C17_3CC5),
            exhaust_comb,
            exhaust_formants,
            body_resonators,
            body_pink: PinkNoise::new(0x8ACE_B00D),
            modal_harmonic_bank,
            modal_ctrl_tick,
            intake_pink: PinkNoise::new(0xBEEF_CAFE),
            intake_lpf,
            mech_rng: XorShift32::new(0xDEAD_F00D),
            mech_hpf,
            mech_lpf,
            combustion_rng: XorShift32::new(0xC0FF_EE5E),
            combustion_bp,
            combustion_env,
            load_smooth: 0.0,
            load_smooth_alpha,
            dfco_crossfade: 0.0,
            dfco_crossfade_alpha,
            in_dfco: false,
            crackle_divisor,
            crackle_decay_coef,
            crackle_env: 0.0,
            crackle_bp,
            crackle_rng: XorShift32::new(0xCA4B_1E77),
            idle_hunt_phase: 0.0,
            slow_am_phase: 0.0,
            rate_wobble_phase_a: 0.0,
            rate_wobble_phase_b: 0.0,
            rpm_smooth: 0.0,
            rpm_dev_smooth: 0.0,
            idle_stable_timer_s: 0.0,
            idle_gate: 0.0,
            rpm_smooth_alpha,
            rpm_dev_smooth_alpha,
            idle_gate_alpha,
            detector_fresh: true,
            limiter,
        }
    }

    pub fn config(&self) -> &IceConfig {
        &self.cfg
    }

    pub fn total_firings(&self) -> u64 {
        self.total_firings
    }

    /// Advance one audio sample and return the mono output.
    ///
    /// `rpm` is clamped to `[0.0, redline_rpm]`. RPMs below 50 are
    /// treated as "engine off" and produce silence. `load` is the
    /// throttle / accelerator-pedal position in `[0.0, 1.0]` and
    /// drives spectral tilt, harmonic level, intake prominence, and
    /// the combustion-noise envelope.
    #[inline]
    pub fn tick(&mut self, rpm: f32, load: f32) -> f32 {
        let rpm = rpm.clamp(0.0, self.cfg.redline_rpm);
        if rpm < 50.0 {
            return 0.0;
        }
        let load = load.clamp(0.0, 1.0);

        // ---- Phase 7c: DFCO / overrun detection ----------------
        // Track a recent-load follower (slow one-pole IIR). DFCO is
        // a sticky rising-edge state machine: enter when the
        // follower remembers we were recently on the throttle AND
        // the current load has dropped into the enter band AND
        // rpm is in the cutoff window; exit only when the driver
        // re-applies meaningful throttle or rpm drops out of the
        // window. Hysteresis between ENTER and RESUME thresholds
        // keeps the state clean through pedal noise.
        self.load_smooth += self.load_smooth_alpha * (load - self.load_smooth);
        let rpm_norm_redline = rpm / self.cfg.redline_rpm.max(1.0);
        let rpm_in_range = rpm_norm_redline > self.cfg.dfco_rpm_threshold_norm;
        if self.in_dfco {
            if load > DFCO_LOAD_RESUME_THRESHOLD || !rpm_in_range {
                self.in_dfco = false;
            }
        } else if self.load_smooth > DFCO_SMOOTH_ENTER_THRESHOLD
            && load < DFCO_LOAD_ENTER_THRESHOLD
            && rpm_in_range
        {
            self.in_dfco = true;
        }
        // Crossfade: 0 = fully normal combustion, 1 = fully in
        // DFCO. Tracks a step toward `{0, 1}` with a 40 ms IIR so
        // the transition does not click. This replaces the
        // previous multiplicative `dfco_gain_smooth` approach,
        // which stacked with the Phase 7b load-level floor and
        // dropped overrun audio to ~9% of WOT (0.45 × 0.20)
        // instead of the intended `dfco_harmonic_scale` ≈ 20%.
        let dfco_target = if self.in_dfco { 1.0_f32 } else { 0.0_f32 };
        self.dfco_crossfade += self.dfco_crossfade_alpha * (dfco_target - self.dfco_crossfade);
        let dfco_crossfade = self.dfco_crossfade;

        // ---- Phase 9 (revised): idle-only macro modulation --------
        // User feedback after the first Phase 9 land was that the
        // 0.7 Hz idle-hunt + 2.5 Hz slow-AM sounded (a) too deep,
        // (b) too mechanically constant in frequency, and (c)
        // present even during driving when they should only belong
        // to idle. This block fixes all three:
        //
        //   1. `idle_gate` crossfades both LFO depths off when the
        //      synth is not in a stable idle-like state (low rpm,
        //      closed throttle, rpm not moving).
        //   2. Two meta-LFOs at irrational frequency ratio
        //      (0.17 / 0.29 Hz) wobble the *rates* of the main LFOs
        //      by up to ±40 %, so the effective frequency drifts
        //      quasi-randomly instead of sitting at a literal
        //      constant Hz.
        //   3. Smaller default `idle_hunt_depth` / `slow_am_depth`
        //      in `IceConfig::i4_na()` keep the audible amplitude
        //      modest even when the gate is fully open.
        //
        // --- Idle detector ---
        if self.detector_fresh {
            // Lazy init on the first rpm sample so `rpm_smooth`
            // does not have to climb from 0. Without this the gate
            // sits closed for ~1 s on every cold start.
            self.rpm_smooth = rpm;
            self.rpm_dev_smooth = 0.0;
            self.detector_fresh = false;
        }
        self.rpm_smooth += self.rpm_smooth_alpha * (rpm - self.rpm_smooth);
        let rpm_inst_dev = (rpm - self.rpm_smooth).abs();
        self.rpm_dev_smooth += self.rpm_dev_smooth_alpha * (rpm_inst_dev - self.rpm_dev_smooth);
        let idle_conditions = rpm < IDLE_MOD_RPM_MAX
            && load < IDLE_MOD_LOAD_MAX
            && self.rpm_dev_smooth < IDLE_MOD_STABLE_DEV_RPM;
        if idle_conditions {
            // Cap the timer at 2× the stable-time threshold so it
            // never overflows on long idle sessions.
            self.idle_stable_timer_s =
                (self.idle_stable_timer_s + self.inv_sample_rate).min(IDLE_MOD_STABLE_TIME_S * 2.0);
        } else {
            self.idle_stable_timer_s = 0.0;
        }
        let gate_target = if self.idle_stable_timer_s >= IDLE_MOD_STABLE_TIME_S {
            1.0
        } else {
            0.0
        };
        self.idle_gate += self.idle_gate_alpha * (gate_target - self.idle_gate);
        let idle_gate = self.idle_gate;

        // --- Rate wobble meta-LFOs ---
        // Sum of two irrational-ratio sines gives a quasi-random
        // drift over the 0.17 / 0.29 Hz periods (~6 s and ~3.5 s).
        // Total peak range ±(0.25 + 0.15) = ±0.40, so the main LFO
        // rates swing between 60 % and 140 % of their nominal Hz.
        let meta_a = self.rate_wobble_phase_a.sin();
        let meta_b = self.rate_wobble_phase_b.sin();
        let rate_scale = 1.0 + meta_a * RATE_WOBBLE_META_A_DEPTH + meta_b * RATE_WOBBLE_META_B_DEPTH;
        self.rate_wobble_phase_a += TAU * RATE_WOBBLE_META_A_HZ * self.inv_sample_rate;
        if self.rate_wobble_phase_a >= TAU {
            self.rate_wobble_phase_a -= TAU;
        }
        self.rate_wobble_phase_b += TAU * RATE_WOBBLE_META_B_HZ * self.inv_sample_rate;
        if self.rate_wobble_phase_b >= TAU {
            self.rate_wobble_phase_b -= TAU;
        }

        // --- Idle-hunt LFO (advance phase at rate-wobbled rate) ---
        // ECU idle PID + aux-load compensation produce a slow ±few-%
        // wobble in the actual crankshaft rpm at idle (Yildiz;
        // Ajovalasit 2003). We modulate `f_fire` so every harmonic,
        // every firing, carries the same fractional drift. The
        // effective depth is `cfg.idle_hunt_depth × idle_gate`, so
        // the modulation fully bypasses on anything that is not a
        // stable warm idle.
        let idle_hunt_lfo = self.idle_hunt_phase.sin();
        let hunt_factor = 1.0 + idle_hunt_lfo * self.cfg.idle_hunt_depth * idle_gate;
        self.idle_hunt_phase += TAU * self.cfg.idle_hunt_hz * rate_scale * self.inv_sample_rate;
        if self.idle_hunt_phase >= TAU {
            self.idle_hunt_phase -= TAU;
        } else if self.idle_hunt_phase < 0.0 {
            // Rate wobble can push the effective rate negative if
            // depth > 1; keep the phase in `[0, TAU)` regardless.
            self.idle_hunt_phase += TAU;
        }

        // ---- Phase 7b pressure-release pulse over f_fire --------
        // A single phase accumulator drives the pulse primitive so
        // its integer harmonics land at `k × f_fire`, jittered by
        // the currently-firing cylinder's freq-mult (Phase 7a).
        let n_cyl = self.n_cyl;
        let f_fire = self.cfg.cylinders as f32 * rpm / 120.0 * hunt_factor;
        let current_cyl = (self.total_firings as usize) % n_cyl;
        let dp = TAU * f_fire * self.inv_sample_rate * self.cyl_freq_mult[current_cyl];

        // Phase 10: modal harmonic bank — control-rate retune. Every
        // `MODAL_HARMONIC_CTRL_DIV` samples, recompute each mode's
        // bandpass centre to track `f_fire × cyl_freq_mult` and its
        // per-mode Q. State (delay line) is preserved by
        // `set_bandpass_0db`, so the filters keep ringing across the
        // swap. No-op when the modal bank is disabled.
        if self.cfg.use_modal_harmonic_bank {
            self.modal_ctrl_tick = self.modal_ctrl_tick.wrapping_add(1);
            if self.modal_ctrl_tick >= MODAL_HARMONIC_CTRL_DIV {
                self.modal_ctrl_tick = 0;
                let f_base = f_fire * self.cyl_freq_mult[current_cyl];
                let sample_rate = 1.0 / self.inv_sample_rate;
                for (i, bp) in self.modal_harmonic_bank.iter_mut().enumerate() {
                    let f_k = f_base * (i + 1) as f32;
                    let q_k = self.cfg.modal_harmonic_qs[i];
                    bp.set_bandpass_0db(f_k, q_k, sample_rate);
                }
            }
        }

        let mut phase = self.firing_phase + dp;
        let mut firing_cyl = current_cyl;
        // Phase 8b: body-bank Dirac exciter. Non-zero only on the
        // one sample where the firing phase wraps, so the modal
        // resonator bank sees a true broadband impulse on each
        // firing event (Dörfler PTR 2026; Cook PhISEM 2000;
        // Verron/Aramaki DAFx — a smooth envelope driving a
        // constant-peak-gain bandpass just tracks the envelope
        // instead of ringing).
        let mut body_impulse = 0.0_f32;
        if phase >= TAU {
            phase -= TAU;
            self.total_firings += 1;
            // The next cylinder in firing order just fired. Re-roll
            // its independent jitter stream and re-arm its
            // pulse-burst envelope (the pressure-release pulse
            // itself needs no re-arm — `E(φ = 0) = 0` and the
            // firing phase has just wrapped to 0, so the primitive
            // starts a fresh envelope automatically).
            let next_cyl = (self.total_firings as usize) % n_cyl;
            let jf = self.cyl_rng[next_cyl].next_white();
            self.cyl_freq_mult[next_cyl] = 1.0 + jf * self.cfg.freq_jitter_depth;
            // Phase 9: AR(1) per-cylinder amplitude jitter. Drawing
            // the innovation from the same RNG and evolving a
            // persistent state per cylinder gives a half-order
            // autocorrelation signature that matches real
            // COV(Pmax) measurements on four-stroke SI engines
            // (Hassan 2017). `ρ = 0` collapses to the Phase 6a
            // iid-white jitter so legacy tests that expect
            // deterministic per-cylinder draws still work.
            let ja = self.cyl_rng[next_cyl].next_white();
            let rho = self.cfg.amp_jitter_ar1_coef.clamp(0.0, 0.98);
            let innov_scale = (1.0 - rho * rho).max(0.0).sqrt();
            let new_state =
                rho * self.cyl_amp_ar1_state[next_cyl] + innov_scale * ja;
            self.cyl_amp_ar1_state[next_cyl] = new_state;
            self.cyl_amp_mult[next_cyl] = 1.0 + new_state * self.cfg.amp_jitter_depth;
            self.cyl_pulse_env[next_cyl] = self.cyl_bias[next_cyl];
            // Phase 7f: re-arm the injector click envelope on every
            // firing boundary. Multiplying by `cyl_bias[next_cyl]`
            // gives each cylinder its own click loudness — real
            // injectors have flow-rate tolerances that translate
            // into small per-cylinder click-level variations.
            self.injector_click_env = self.cyl_bias[next_cyl];
            firing_cyl = next_cyl;
            body_impulse = 1.0;
        }
        self.firing_phase = phase;

        // Half-phase accumulator runs at half the firing rate so that
        // its integer harmonics correspond to (2*i + 1)/2 orders of
        // f_fire: 0.5, 1.5, 2.5, 3.5, … Driven from the *unjittered*
        // dp would de-correlate with the main stack; reusing the
        // jittered dp keeps both banks tracking the same CCV.
        self.half_phase += dp * 0.5;
        if self.half_phase >= TAU {
            self.half_phase -= TAU;
        }

        // Load-interpolated pulse-shape parameters. Linear blend
        // between the `_idle` and `_wot` anchors is the simplest
        // faithful mapping that stays monotone in load — higher
        // load always means sharper attack (α↑), longer tail (β↓),
        // harder onset (ν↓), brighter spectrum (λ↓).
        let alpha = self.cfg.pulse_alpha_idle
            + (self.cfg.pulse_alpha_wot - self.cfg.pulse_alpha_idle) * load;
        let beta =
            self.cfg.pulse_beta_idle + (self.cfg.pulse_beta_wot - self.cfg.pulse_beta_idle) * load;
        let nu = self.cfg.pulse_nu_idle + (self.cfg.pulse_nu_wot - self.cfg.pulse_nu_idle) * load;
        let lambda = self.cfg.pulse_lambda_idle
            + (self.cfg.pulse_lambda_wot - self.cfg.pulse_lambda_idle) * load;

        // Closed-form pressure-release envelope
        //     E(φ) = (1 − exp(−α·φ)) · exp(−β·φ)
        // scaled by the precomputed `pulse_norm` so the idle-preset
        // peak is 2.0 — matches Phase 7a's `firing_env_peak` anchor.
        // At φ = 0 this is exactly 0, so the first sample of every
        // cycle is silent and the pulse rises naturally — the sign
        // of a real pressure-gradient discontinuity.
        let e_phase = (1.0 - (-alpha * phase).exp()) * (-beta * phase).exp() * self.pulse_norm;

        // Thermodynamic phase-bend: maps φ ∈ [0, 2π] onto itself
        // with a power-law curvature. `ν < 1` compresses the early
        // part of the cycle (faster early sines) and stretches the
        // tail. The `TAU` factor preserves the range so `φ_mod`
        // still spans `[0, 2π]`.
        let phi_ratio = (phase / TAU).clamp(0.0, 1.0);
        let phi_mod = TAU * phi_ratio.powf(nu);

        // Phase 7b load-aware level (off-throttle floor → WOT). At
        // full load = 1.0; off-throttle idle combustion = roughly
        // `harmonic_level_floor`. Hoisted above the synthesis
        // branches so both the legacy sine stack and the Phase 10
        // modal bank use the same load-shaped scalar.
        let level_normal =
            self.cfg.harmonic_level_floor + (1.0 - self.cfg.harmonic_level_floor) * load;
        // Linear crossfade between the Phase 7b level and the
        // Phase 7c DFCO target. At `dfco_crossfade = 0` this is
        // exactly `level_normal`; at `dfco_crossfade = 1` this is
        // exactly `dfco_harmonic_scale`. No multiplicative stacking
        // with the load-level floor.
        let effective_level =
            level_normal * (1.0 - dfco_crossfade) + self.cfg.dfco_harmonic_scale * dfco_crossfade;

        // Per-harmonic damping via a running product: the `k`-th
        // harmonic is multiplied by `q^k` where `q = exp(−½·λ)`.
        // Used by the legacy sine stack below; also supplies the
        // half-order tilt in the modal branch.
        let q = (-0.5 * lambda).exp();

        let harmonic_sum = if self.cfg.use_modal_harmonic_bank {
            // ---- Phase 10: modal harmonic bank ----------------
            // Impulse-excited parallel bandpass bank replacing the
            // continuous sine stack. The per-firing Dirac
            // (`body_impulse`, non-zero only on the firing-phase
            // wrap sample) is scaled by the AR(1) amplitude jitter
            // and persistent per-cylinder bias — exactly the same
            // pre-multiplications the legacy stack does, but
            // reinterpreted as *impulse strength* rather than
            // per-sample amplitude. Each bandpass rings freely
            // from its own state; its phase evolves independently
            // of the others, so harmonic phase-coherence (the
            // Hammond-organ / chiptune signature of the legacy
            // stack) is structurally absent. Crucially the
            // pressure-release envelope `e_phase` is *not*
            // applied: the bandpass impulse response already is
            // the envelope, and multiplying by e_phase on top
            // would double-envelope the signal and nearly
            // silence the bank.
            let modal_impulse = body_impulse
                * effective_level
                * self.cyl_amp_mult[firing_cyl]
                * self.cyl_bias[firing_cyl];
            let mut modal_sum = 0.0_f32;
            for (bp, &amp) in self
                .modal_harmonic_bank
                .iter_mut()
                .zip(self.cfg.modal_harmonic_amplitudes.iter())
            {
                modal_sum += bp.process(modal_impulse) * amp;
            }

            // Half-order sub-integers (0.5f, 1.5f, 2.5f, 3.5f)
            // stay on the legacy sine path in v1. They are *not*
            // the dominant offender for the chiptune signature;
            // modalising them cleanly requires a second parallel
            // bank with its own impulse train, which is v2 work.
            let mut half_sum = 0.0_f32;
            for (i, &amp) in self.cfg.half_order_amplitudes.iter().enumerate() {
                let k_half = (2 * i + 1) as f32 * 0.5;
                let damp = (-0.5 * k_half * lambda).exp();
                let k_sine = (2 * i + 1) as f32;
                half_sum += amp * damp * (self.half_phase * k_sine).sin();
            }
            // Half-orders get the legacy envelope chain so they
            // behave exactly as before.
            let half_scaled = half_sum
                * effective_level
                * self.cyl_amp_mult[firing_cyl]
                * self.cyl_bias[firing_cyl]
                * e_phase;

            modal_sum * self.cfg.modal_harmonic_bank_gain + half_scaled
        } else {
            // ---- Legacy Phase 4/7b sine stack ------------------
            // Sum of sin(k·φ_mod) at integer harmonics of f_fire,
            // spectrally tilted by `q^k`, then gated by the
            // pressure-release pulse envelope `e_phase`.
            let mut harmonic_damp = q;
            let mut legacy_sum = 0.0_f32;
            for (i, &amp) in self.cfg.harmonic_amplitudes.iter().enumerate() {
                let k = (i + 1) as f32;
                legacy_sum += amp * harmonic_damp * (phi_mod * k).sin();
                harmonic_damp *= q;
            }

            // Sub-integer orders — (2*i + 1)/2 × f_fire. Same
            // `q^k` spectral tilt (using the *half-order* k so the
            // damping tracks the actual frequency, not the
            // index), driven from its own half-phase accumulator
            // so the sub-integer spacing stays correct. Gated by
            // the same `E(phase)` envelope as the integer stack
            // so pulse and half-order content live and die
            // together on each firing.
            let mut half_sum = 0.0_f32;
            for (i, &amp) in self.cfg.half_order_amplitudes.iter().enumerate() {
                let k_half = (2 * i + 1) as f32 * 0.5;
                let damp = (-0.5 * k_half * lambda).exp();
                let k_sine = (2 * i + 1) as f32;
                half_sum += amp * damp * (self.half_phase * k_sine).sin();
            }
            legacy_sum += half_sum;

            legacy_sum
                * effective_level
                * self.cyl_amp_mult[firing_cyl]
                * self.cyl_bias[firing_cyl]
                * e_phase
        };

        // ---- Exhaust: feedback comb → parallel formant bank ----
        let comb_out = self.exhaust_comb.process(harmonic_sum);
        let mut formant_sum = 0.0_f32;
        for (bp, (_f, _q, mix)) in self
            .exhaust_formants
            .iter_mut()
            .zip(&self.cfg.exhaust_formants)
        {
            formant_sum += bp.process(comb_out) * *mix;
        }
        let exhaust_out = comb_out * 0.45 + formant_sum;
        let wet = self.cfg.exhaust_wet.clamp(0.0, 1.0);
        // Phase 9: the combined harmonic-stack + exhaust signal is the
        // tonal "continuous" voice — it sits in the continuous bus
        // below alongside the stochastic noise voices, and is
        // **not** fed through to the transient-bus chain. The old
        // single-variable `body` accumulator merged tonal, transient,
        // and noise sources together before applying a post-mix
        // `tanh`; that post-mix squashed per-firing transients into
        // the continuous noise floor and pinned the output crest
        // factor near 1.7 dB. Phase 9 keeps them separated.
        let tonal_out = harmonic_sum * (1.0 - wet) + exhaust_out * wet;

        // ---- Phase 7d/7e body / structure-borne resonance ---------
        // Multi-mode cabin/chassis resonator bank. Two excitation
        // paths drive every bandpass in parallel:
        //
        //   (1) Phase 8b per-firing Dirac impulse (`body_impulse`),
        //       scaled by level/bias/amp like the harmonic stack so
        //       coast/overrun attenuate the boom. An impulse is
        //       spectrally flat 0–Nyquist; the bandpasses then ring
        //       freely through their own decay. This replaces the
        //       Phase 7d/7e smooth `e_phase` envelope, which was an
        //       anti-pattern for modal synthesis — a 0-dB bandpass
        //       driven by a slow envelope tracks the envelope
        //       instead of resonating, erasing the per-firing
        //       transient that carries "impact / heft" (Dörfler &
        //       Wyse PTR arXiv:2603.09391; Cook PhISEM 2000;
        //       Verron/Aramaki DAFx).
        //   (2) a small pink-noise "ground" bed scaled by
        //       `body_pink_excite_mix × effective_level`, the
        //       continuous steady-state exciter matching the
        //       exciter+resonator topology in PhISEM. Keeps the
        //       bank ringing between firings.
        //
        // `e_phase` itself is still computed above (it still drives
        // the harmonic stack and the combustion-roar voice) — only
        // the body bank's pulse drive is switched to impulsive.
        //
        // Each bandpass is 0 dB at resonance so its output is
        // summed with its per-mode mix; the bank output then goes
        // into the `body` signal path. No DC bleed because every
        // bandpass rejects DC by construction.
        let body_pulse_excite = body_impulse
            * effective_level
            * self.cyl_amp_mult[firing_cyl]
            * self.cyl_bias[firing_cyl];
        let body_pink_sample = self.body_pink.next();
        let body_pink_excite = body_pink_sample * self.cfg.body_pink_excite_mix * effective_level;
        let body_excite = body_pulse_excite + body_pink_excite;
        let mut body_bank_out = 0.0_f32;
        for (bp, (_f, _q, mix)) in self
            .body_resonators
            .iter_mut()
            .zip(&self.cfg.body_resonances)
        {
            body_bank_out += bp.process(body_excite) * *mix;
        }
        // Phase 9: the body-bank output is the *transient* carrier of
        // the firing events (Dirac-excited modal ring). It goes into
        // the fully-linear transient bus, never through the
        // continuous-bus soft saturation.
        let mut transient_bus = body_bank_out * self.cfg.body_bank_gain;

        // Per-firing combustion-pulse burst: band-passed white noise
        // gated by the *sum* of per-cylinder burst envelopes, so
        // overlapping decays from neighbouring firings contribute
        // physically instead of the single most-recent firing
        // overwriting everything (as in Phase 6c's scalar env). At
        // low rpm the sum is dominated by the just-fired cyl with
        // the others sitting near zero; at high rpm adjacent tails
        // overlap and the summed level rises naturally, which is
        // why a real engine gets "harder" in the upper midband as
        // it approaches redline.
        let burst_white = self.pulse_burst_rng.next_white();
        let burst_bp = self.pulse_burst_bp.process(burst_white);
        let mut burst_env_sum = 0.0_f32;
        for &e in self.cyl_pulse_env[..n_cyl].iter() {
            burst_env_sum += e;
        }
        // Same crossfade approach as the harmonic stack: the
        // Phase 6c load ramp (`0.30 + 0.70 * load`) is blended
        // toward the Phase 7c DFCO target via `dfco_crossfade`
        // instead of being multiplied by a DFCO gain. During
        // sustained DFCO the effective level is exactly
        // `dfco_harmonic_scale`, not the product of the two.
        let burst_level_normal = 0.30 + 0.70 * load;
        let burst_effective_level = burst_level_normal * (1.0 - dfco_crossfade)
            + self.cfg.dfco_harmonic_scale * dfco_crossfade;
        let burst = burst_bp * burst_env_sum * self.cfg.pulse_burst_mix * burst_effective_level;
        let pulse_decay = self.pulse_burst_decay_coef;
        for e in self.cyl_pulse_env[..n_cyl].iter_mut() {
            *e *= pulse_decay;
        }
        transient_bus += burst;

        // ---- Phase 7f injector click --------------------------
        // Band-passed white noise gated by the per-firing click
        // envelope (re-armed at every firing wrap above). The
        // envelope is scalar because τ = 0.5 ms decays to <1%
        // inside 2.5 ms — well under even the redline firing
        // interval (4.3 ms @ 7000 rpm) — so no per-cylinder array
        // is needed.
        //
        // Load scaling: `(0.15 + 0.85 × load)` means off-throttle
        // produces a ~15% click (rail pressure is still nonzero
        // at idle) and WOT produces the full click. DFCO gating:
        // the click is fully muted by `(1.0 - dfco_crossfade)`
        // because a real engine cuts fuel during DFCO → no
        // injector events at all, not just attenuated ones.
        let click_white = self.injector_click_rng.next_white();
        let click_bp_out = self.injector_click_bp.process(click_white);
        let click_load_factor = 0.15 + 0.85 * load;
        let click_dfco_gate = 1.0 - dfco_crossfade;
        let click = click_bp_out
            * self.injector_click_env
            * self.cfg.injector_click_mix
            * click_load_factor
            * click_dfco_gate;
        self.injector_click_env *= self.injector_click_decay_coef;
        transient_bus += click;

        // Phase 7c crackle voice. A parallel band-passed noise
        // source gated by an exponentially-decaying envelope. While
        // in DFCO a Poisson trigger (integer modulo on the crackle
        // RNG) re-arms the envelope at an average rate of
        // `crackle_rate_hz`; outside DFCO no re-arms happen so the
        // voice is silent as soon as the last pop decays. Added to
        // `body` *after* the exhaust chain so the comb does not
        // smear the impulsive envelope, exactly like the pulse
        // burst above.
        if self.in_dfco && self.crackle_rng.next_u32() % self.crackle_divisor == 0 {
            self.crackle_env = 1.0;
        }
        let crackle_noise = self.crackle_rng.next_white();
        let crackle_bp_out = self.crackle_bp.process(crackle_noise);
        let crackle = crackle_bp_out * self.crackle_env * self.cfg.crackle_level;
        self.crackle_env *= self.crackle_decay_coef;
        transient_bus += crackle;

        // ---- Normalized engine-speed scaling for noise voices ----
        let span = (self.cfg.redline_rpm - self.cfg.idle_rpm).max(1.0);
        let rpm_norm = ((rpm - self.cfg.idle_rpm) / span).clamp(0.0, 1.0);

        // Intake: pink-noise LP, swept with RPM and reined in
        // off-throttle. Phase 7c: during DFCO the closed throttle
        // creates maximum manifold vacuum, so the induction / air
        // column noise is at least as loud as on-throttle — not
        // reduced. Crossfade the load-scaling factor toward 1.0
        // while `dfco_crossfade` is high so the "shooshhh" stays
        // audible during overrun.
        let intake_pink = self.intake_pink.next();
        let intake_lp = self.intake_lpf.process(intake_pink);
        let intake_load_factor_normal = 0.35 + 0.65 * load;
        let intake_load_factor =
            intake_load_factor_normal * (1.0 - dfco_crossfade) + 1.0 * dfco_crossfade;
        let intake_level =
            self.cfg.intake_mix * (0.20 + 0.80 * rpm_norm.sqrt()) * intake_load_factor;
        let intake = intake_lp * intake_level;

        // Mechanical / valvetrain: HP white noise, strongly weighted
        // toward high RPM where tick/clatter dominates. Mostly
        // load-independent — valvetrain clatter keeps whirring.
        // Phase 7c masking-release compensation: on-throttle
        // combustion masks a lot of this band, so when combustion
        // is cut the mech layer perceptually comes forward even
        // though its physical level is unchanged. Boost by ~30%
        // during DFCO to simulate the release from masking.
        let mech_white = self.mech_rng.next_white();
        // Phase 8c: cascade HP then LP so the noise lands in the
        // 500–5000 Hz mechanical-radiator band.
        let mech_bp = self.mech_lpf.process(self.mech_hpf.process(mech_white));
        let mech_dfco_boost = 1.0 + 0.3 * dfco_crossfade;
        let mech_level = self.cfg.mech_mix * (0.10 + 0.90 * rpm_norm * rpm_norm) * mech_dfco_boost;
        let mech = mech_bp * mech_level;

        // Combustion roar: band-passed white noise gated by an
        // attack/release follower on (load × rpm_norm^0.5). The fast
        // attack produces the "immediate brightness" of a tip-in that
        // a pure-sine harmonic stack can never deliver on its own.
        let combustion_white = self.combustion_rng.next_white();
        let combustion_bp = self.combustion_bp.process(combustion_white);
        let combustion_target = load * (0.30 + 0.70 * rpm_norm.sqrt());
        let combustion_env = self.combustion_env.process(combustion_target);
        let combustion = combustion_bp * combustion_env * self.cfg.combustion_noise_mix;

        // ---- Phase 9: two-bus mix → limiter → output gain ---------
        //
        // Continuous tonal + broadband noise bus. All sources here
        // carry "steady-state" content (harmonic stack, exhaust
        // chain, intake pink LP, valvetrain HP noise, combustion
        // roar attack/release). They share a common slow-AM LFO
        // (`slow_am_phase`, 1–4 Hz band) that models the Ajovalasit
        // half-order fluctuation-strength envelope — m = 0.22 sits
        // just above the perceptual threshold. The bus is then
        // passed through a gentle asymmetric soft-saturation that
        // also injects even-harmonic warmth; at small |x| the
        // curve is near-linear so the AM remains audible, while
        // runaway stochastic spikes are tamed before the limiter.
        let continuous_bus = tonal_out + intake + mech + combustion;
        let slow_am_lfo = self.slow_am_phase.sin();
        // Gated and rate-wobbled slow-AM. `idle_gate` and
        // `rate_scale` are both computed at the top of `tick()`.
        let am_gain = 1.0 + slow_am_lfo * self.cfg.slow_am_depth * idle_gate;
        self.slow_am_phase += TAU * self.cfg.slow_am_hz * rate_scale * self.inv_sample_rate;
        if self.slow_am_phase >= TAU {
            self.slow_am_phase -= TAU;
        } else if self.slow_am_phase < 0.0 {
            self.slow_am_phase += TAU;
        }
        let continuous_am = continuous_bus * am_gain;
        let sat_drive = self.cfg.waveshaper_asymmetry.max(0.0);
        let continuous_sat = if sat_drive > 1e-6 {
            asymmetric_tanh(continuous_am * sat_drive, sat_drive) / sat_drive
        } else {
            continuous_am
        };
        //
        // Transient bus — per-firing body-bank Dirac ring, combustion
        // pulse burst, injector click, DFCO crackle. Fully linear, no
        // AM, no saturation. This is the half of the mix that owns
        // the peak-to-RMS ratio; any nonlinearity here would squash
        // the very transients Phase 9 is trying to restore.
        //
        // Final output: sum the two buses, pass through the true-
        // peak safety-net limiter, then apply the preset output gain.
        // Running the limiter *before* `output_gain` means the
        // threshold is expressed in pre-gain (bus) units and the
        // final hard ceiling is `output_gain · limiter_threshold`.
        // The limiter is sized so idle / cruise never hits it —
        // only the biggest WOT transient stacks do.
        let mixed = continuous_sat + transient_bus;
        self.limiter.process(mixed) * self.cfg.output_gain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;
    const WOT: f32 = 1.0;
    const COAST: f32 = 0.0;

    #[test]
    fn i4_preset_has_expected_shape() {
        let cfg = IceConfig::i4_na();
        assert_eq!(cfg.cylinders, 4);
        assert_eq!(cfg.harmonic_amplitudes.len(), 10);
        assert!(cfg.harmonic_amplitudes[0] > cfg.harmonic_amplitudes[9]);
        // Phase 7d: exhaust fundamental lowered to ~50 Hz (3–5 m
        // effective passenger-car exhaust run). Bound widened from
        // the old 80–200 Hz motorcycle-muffler window.
        assert!(cfg.exhaust_fundamental_hz > 30.0 && cfg.exhaust_fundamental_hz < 200.0);
        assert!(cfg.exhaust_feedback > 0.0 && cfg.exhaust_feedback < 0.95);
        // Phase 8a: body resonator bank must have at least one
        // mode; every mode must sit in the 25–5000 Hz structural
        // range (widened from the Phase 7d/e 25–300 Hz cabin-boom
        // window to accept the mid + high-band literature tier);
        // every Q / mix must be positive and sane. 5000 Hz upper
        // bound matches Fan 2024 IMF3 at 4500 Hz with a small
        // margin; 40× below Nyquist at 48 kHz keeps the prewarping
        // clamp inactive.
        assert!(!cfg.body_resonances.is_empty());
        for &(f, q, m) in &cfg.body_resonances {
            assert!(f > 25.0 && f < 5000.0, "body mode freq out of range: {f}");
            assert!(q > 0.5 && q < 20.0, "body mode Q out of range: {q}");
            assert!(m > 0.0 && m < 2.0, "body mode mix out of range: {m}");
        }
        assert!(cfg.body_pink_excite_mix >= 0.0 && cfg.body_pink_excite_mix < 0.5);
        assert!(cfg.body_bank_gain > 0.0 && cfg.body_bank_gain <= 1.0);
        assert!(cfg.exhaust_wet > 0.0 && cfg.exhaust_wet <= 1.0);
        assert!(cfg.intake_mix > 0.0 && cfg.mech_mix > 0.0);
        // Phase 8c: mechanical bandpass edges must be positive,
        // ordered, and below Nyquist with margin.
        assert!(cfg.mech_bp_low_hz > 100.0 && cfg.mech_bp_low_hz < cfg.mech_bp_high_hz);
        assert!(cfg.mech_bp_high_hz > cfg.mech_bp_low_hz && cfg.mech_bp_high_hz < 20_000.0);
        assert!(cfg.harmonic_level_floor > 0.0 && cfg.harmonic_level_floor < 1.0);
        assert!(cfg.freq_jitter_depth > 0.0 && cfg.freq_jitter_depth < 0.1);
        assert!(cfg.amp_jitter_depth > 0.0 && cfg.amp_jitter_depth < 0.3);
        assert!(cfg.combustion_noise_mix > 0.0);
        assert!(
            cfg.combustion_attack_s > 0.0 && cfg.combustion_attack_s < cfg.combustion_release_s
        );
        // Phase 7b pulse primitive: WOT should always be sharper,
        // longer-tailed, harder-onset, brighter than idle.
        assert!(cfg.pulse_alpha_wot > cfg.pulse_alpha_idle);
        assert!(cfg.pulse_beta_wot < cfg.pulse_beta_idle);
        assert!(cfg.pulse_nu_wot < cfg.pulse_nu_idle);
        assert!(cfg.pulse_lambda_wot < cfg.pulse_lambda_idle);
        assert!(cfg.pulse_alpha_idle > 0.0 && cfg.pulse_beta_idle > 0.0);
        assert!(cfg.pulse_nu_idle > 0.0 && cfg.pulse_nu_idle <= 1.5);
        assert!(cfg.pulse_nu_wot > 0.0 && cfg.pulse_nu_wot <= 1.5);
        assert!(cfg.pulse_lambda_idle > 0.0 && cfg.pulse_lambda_wot > 0.0);
        assert!(cfg.cyl_bias_depth > 0.0 && cfg.cyl_bias_depth < 0.2);
        assert!(cfg.half_order_amplitudes.len() >= 3);
        // Phase 7c DFCO + crackle sanity.
        assert!(cfg.dfco_rpm_threshold_norm > 0.0 && cfg.dfco_rpm_threshold_norm < 1.0);
        assert!(cfg.dfco_harmonic_scale > 0.0 && cfg.dfco_harmonic_scale < 1.0);
        assert!(cfg.crackle_center_hz > 1000.0 && cfg.crackle_center_hz < 5000.0);
        assert!(cfg.crackle_q > 0.5);
        assert!(cfg.crackle_tau_s > 0.0 && cfg.crackle_tau_s < 0.01);
        assert!(cfg.crackle_rate_hz > 1.0 && cfg.crackle_rate_hz < 60.0);
        assert!(cfg.crackle_level > 0.0);
        assert!(cfg.pulse_burst_mix > 0.0);
        assert!(cfg.pulse_burst_tau_s > 0.0 && cfg.pulse_burst_tau_s < 0.005);
        assert!(cfg.waveshaper_asymmetry >= 0.0 && cfg.waveshaper_asymmetry <= 0.5);
        // Phase 7f injector click sanity.
        assert!(cfg.injector_click_center_hz > 2000.0 && cfg.injector_click_center_hz < 6000.0);
        assert!(cfg.injector_click_q > 1.0 && cfg.injector_click_q < 15.0);
        assert!(cfg.injector_click_tau_s > 0.0 && cfg.injector_click_tau_s < 0.003);
        assert!(cfg.injector_click_mix > 0.0 && cfg.injector_click_mix < 0.5);
        // Phase 9 macro modulation sanity. Ranges are literature-
        // grounded so a preset that pushes them out is likely to
        // sound pathological rather than merely unusual.
        assert!(cfg.idle_hunt_hz > 0.1 && cfg.idle_hunt_hz < 5.0);
        assert!(cfg.idle_hunt_depth >= 0.0 && cfg.idle_hunt_depth < 0.1);
        assert!(cfg.slow_am_hz > 0.1 && cfg.slow_am_hz < 20.0);
        assert!(cfg.slow_am_depth >= 0.0 && cfg.slow_am_depth < 0.6);
        assert!(cfg.amp_jitter_ar1_coef >= 0.0 && cfg.amp_jitter_ar1_coef < 0.98);
        // Phase 9 limiter. Threshold must leave some headroom
        // between `output_gain · threshold` and unity so the final
        // signal never saturates the output float; release must be
        // nonzero so `exp(−1/n)` stays finite.
        assert!(cfg.limiter_threshold > 0.0 && cfg.limiter_threshold * cfg.output_gain < 1.0);
        assert!(cfg.limiter_release_s > 0.0 && cfg.limiter_release_s < 1.0);
    }

    #[test]
    fn i4_fires_four_times_per_engine_cycle_at_3000_rpm() {
        // At 3000 rpm: rev/s = 50, engine cycles/s = 25,
        // one engine cycle = 1920 samples @ 48 kHz. With ±1.2% per-cycle
        // freq jitter the observed firing count may land at 3 or 5
        // across any given 1920-sample window, so we average over a
        // longer span and allow a tight tolerance.
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        for _ in 0..(SR as usize) {
            synth.tick(3000.0, WOT); // warm up
        }
        let before = synth.total_firings();
        for _ in 0..(SR as usize) {
            synth.tick(3000.0, WOT);
        }
        let delta = synth.total_firings() - before;
        // Expected: cylinders × rpm / 120 = 100 firings/s. Allow ±2 for
        // jitter-induced boundary slop.
        let diff = (delta as i64 - 100).abs();
        assert!(
            diff <= 2,
            "I4 at 3000 rpm expected ~100 firings/s, got {delta}"
        );
    }

    #[test]
    fn firings_scale_linearly_with_rpm_over_one_second() {
        // cylinders × rpm / 120 firings/s. I4 at 6000 rpm → 200 firings/s.
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        let before = synth.total_firings();
        for _ in 0..SR as usize {
            synth.tick(6000.0, WOT);
        }
        let fired = synth.total_firings() - before;
        let diff = (fired as i64 - 200).abs();
        assert!(
            diff <= 2,
            "at 6000 rpm expected ~200 firings/s, got {fired}"
        );
    }

    #[test]
    fn engine_off_below_threshold_is_silent_from_fresh_state() {
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        for _ in 0..SR as usize {
            let s = synth.tick(10.0, WOT);
            assert_eq!(s, 0.0);
        }
        assert_eq!(synth.total_firings(), 0);
    }

    #[test]
    fn output_is_finite_and_bounded_across_idle_to_redline_sweep() {
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        let samples = SR as usize;
        let mut max_abs = 0.0_f32;
        let mut rms = 0.0_f64;
        for i in 0..samples {
            let t = i as f32 / SR;
            let tri = 1.0 - (t * 2.0 - 1.0).abs();
            let rpm = 800.0 + (7000.0 - 800.0) * tri;
            // Sweep load with RPM to exercise the full range.
            let s = synth.tick(rpm, tri);
            assert!(s.is_finite(), "non-finite sample at frame {i}");
            max_abs = max_abs.max(s.abs());
            rms += (s as f64) * (s as f64);
        }
        rms = (rms / samples as f64).sqrt();
        // Phase 9: the post-mix `tanh` that previously pinned output
        // to `output_gain` is gone. The hard ceiling is now
        // `output_gain · limiter_threshold`, provided by the peak
        // limiter in `tick()` (instant-attack, so the bound holds
        // sample-by-sample).
        let cfg = IceConfig::i4_na();
        let gain_ceiling = cfg.output_gain * cfg.limiter_threshold;
        assert!(
            max_abs <= gain_ceiling + 1e-3,
            "peak output {max_abs} exceeds limiter ceiling {gain_ceiling}"
        );
        // Sanity floor: sweep should be clearly audible.
        assert!(rms > 0.04, "RMS {rms:.4} is below the audibility floor");
    }

    #[test]
    fn exhaust_chain_meaningfully_changes_output_vs_dry_harmonic_stack() {
        // Build two identical configs but disable the effects chain in
        // one of them by setting exhaust_wet to 0 and zeroing every
        // noise voice. At a fixed RPM and load the two synths should
        // produce clearly different waveforms while both remaining
        // audible — the effects path does not necessarily raise RMS
        // (the comb / formants introduce phase shifts that can lower
        // peaks, making the final tanh() clip less aggressively), but
        // it must audibly change the signal.
        let wet_cfg = IceConfig::i4_na();
        let mut dry_cfg = IceConfig::i4_na();
        dry_cfg.exhaust_wet = 0.0;
        dry_cfg.intake_mix = 0.0;
        dry_cfg.mech_mix = 0.0;
        dry_cfg.combustion_noise_mix = 0.0;

        let mut wet = IceAdditiveSynth::new(wet_cfg, SR);
        let mut dry = IceAdditiveSynth::new(dry_cfg, SR);

        // Warm up both so the comb buffer fills.
        let warmup = (SR * 0.5) as usize;
        for _ in 0..warmup {
            wet.tick(3000.0, WOT);
            dry.tick(3000.0, WOT);
        }

        let samples = (SR * 0.5) as usize;
        let (mut wet_sq, mut dry_sq, mut diff_sq) = (0.0_f64, 0.0_f64, 0.0_f64);
        for _ in 0..samples {
            let w = wet.tick(3000.0, WOT) as f64;
            let d = dry.tick(3000.0, WOT) as f64;
            wet_sq += w * w;
            dry_sq += d * d;
            diff_sq += (w - d) * (w - d);
        }
        let wet_rms = (wet_sq / samples as f64).sqrt();
        let dry_rms = (dry_sq / samples as f64).sqrt();
        let diff_rms = (diff_sq / samples as f64).sqrt();

        assert!(
            wet_rms > 0.05,
            "wet synth is unexpectedly quiet: {wet_rms:.4}"
        );
        assert!(
            dry_rms > 0.05,
            "dry synth is unexpectedly quiet: {dry_rms:.4}"
        );
        // The difference signal between wet and dry should have
        // meaningful energy on its own (comfortably above the ~0.02
        // audibility floor used elsewhere).
        assert!(
            diff_rms > 0.04,
            "effects chain barely alters output: diff_rms={diff_rms:.4} wet_rms={wet_rms:.4} dry_rms={dry_rms:.4}"
        );
    }

    /// Measure sub-band energy by applying a single biquad and summing
    /// squared outputs. Used to check that load changes the spectral
    /// tilt in the expected direction.
    fn band_energy(samples: &[f32], mut bp: Biquad) -> f64 {
        let mut acc = 0.0_f64;
        for &s in samples {
            let y = bp.process(s) as f64;
            acc += y * y;
        }
        acc
    }

    #[test]
    fn load_increases_high_band_energy_at_fixed_rpm() {
        // At a fixed RPM the high-band (combustion roar + upper
        // harmonics) must rise substantially from coast → WOT. If it
        // does not, load has no audible effect and we are back to the
        // old RPM-only synth.
        let rpm = 3500.0;
        let warmup = (SR * 0.25) as usize;
        let samples = (SR * 0.5) as usize;

        let mut coast = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        let mut wot = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        for _ in 0..warmup {
            coast.tick(rpm, COAST);
            wot.tick(rpm, WOT);
        }
        let coast_buf: Vec<f32> = (0..samples).map(|_| coast.tick(rpm, COAST)).collect();
        let wot_buf: Vec<f32> = (0..samples).map(|_| wot.tick(rpm, WOT)).collect();

        // 1.2 kHz high-ish band — above most of the harmonic stack
        // energy and centred on the combustion-noise voice.
        let hp_coast = band_energy(&coast_buf, Biquad::highpass(1200.0, 0.707, SR));
        let hp_wot = band_energy(&wot_buf, Biquad::highpass(1200.0, 0.707, SR));
        assert!(
            hp_wot > hp_coast * 2.0,
            "high-band energy barely changes with load: coast={hp_coast:.5} wot={hp_wot:.5}"
        );

        // Total output level should also rise, but by less than the
        // high-band does — i.e. the change really is spectral.
        let rms_coast =
            (coast_buf.iter().map(|&s| (s * s) as f64).sum::<f64>() / samples as f64).sqrt();
        let rms_wot =
            (wot_buf.iter().map(|&s| (s * s) as f64).sum::<f64>() / samples as f64).sqrt();
        assert!(
            rms_wot > rms_coast,
            "overall level should still grow with load: coast_rms={rms_coast:.4} wot_rms={rms_wot:.4}"
        );
    }

    #[test]
    fn combustion_envelope_responds_faster_than_fifty_ms() {
        // A throttle step from 0 to 1 must raise the combustion-noise
        // envelope past 60% within 50 ms. This locks in the "fast
        // attack" character that makes tip-in feel responsive.
        let mut env = AttackReleaseEnv::new(0.035, 0.28, SR);
        let step_samples = (SR * 0.050) as usize;
        for _ in 0..step_samples {
            env.process(1.0);
        }
        assert!(
            env.state > 0.6,
            "attack envelope is too slow: after 50 ms state = {}",
            env.state
        );
    }

    #[test]
    fn jitter_produces_cycle_to_cycle_variation() {
        // Compare the harmonic-stack-only output of two otherwise
        // identical synths — one with cycle jitter, one without.
        // Disable every stochastic voice (intake/mech/combustion) so
        // that the "no jitter" reference is strictly periodic and any
        // window-to-window diff is purely attributable to the firing
        // jitter itself.
        let cycle_samples = 1920;
        let rpm = 3000.0;

        let silent_noises = |cfg: &mut IceConfig| {
            cfg.intake_mix = 0.0;
            cfg.mech_mix = 0.0;
            cfg.combustion_noise_mix = 0.0;
            // The pulse-burst voice has its own RNG, so it breaks
            // periodicity even without cycle jitter. Half-order
            // content adds a second phase accumulator whose period
            // is *twice* the firing period, so a single firing
            // window is not periodic either. Disable both to make
            // the no-jitter reference strictly repeating.
            cfg.pulse_burst_mix = 0.0;
            cfg.half_order_amplitudes = vec![];
            // Phase 7e: the body resonator bank is driven by its
            // own pink-noise "ground" bed, which is a stochastic
            // source that breaks strict periodicity even with no
            // firing jitter. Kill the pink excitation so the
            // no-jitter reference is purely deterministic.
            cfg.body_pink_excite_mix = 0.0;
            // Phase 7f: the injector click voice is band-passed
            // white noise with its own RNG, so it is also a
            // stochastic source that must be silenced to keep
            // the no-jitter reference strictly periodic.
            cfg.injector_click_mix = 0.0;
            // Phase 9 macro modulation breaks strict periodicity on
            // its own: the 0.7 Hz idle-hunt LFO drifts f_fire across
            // the test window, and the 2.5 Hz slow-AM LFO drifts
            // the continuous-bus amplitude. Zero both so the
            // no-jitter reference is strictly periodic again. AR(1)
            // per-cylinder jitter is also zeroed — with ρ > 0 the
            // first few firings carry residual state even at
            // `amp_jitter_depth = 0`, because the state itself is
            // still updated.
            cfg.idle_hunt_depth = 0.0;
            cfg.slow_am_depth = 0.0;
            cfg.amp_jitter_ar1_coef = 0.0;
        };

        let mut with_cfg = IceConfig::i4_na();
        silent_noises(&mut with_cfg);
        let mut without_cfg = IceConfig::i4_na();
        silent_noises(&mut without_cfg);
        without_cfg.freq_jitter_depth = 0.0;
        without_cfg.amp_jitter_depth = 0.0;

        let mut with_jitter = IceAdditiveSynth::new(with_cfg, SR);
        let mut without = IceAdditiveSynth::new(without_cfg, SR);

        // Warm up past comb buffer fill.
        for _ in 0..(SR as usize) {
            with_jitter.tick(rpm, WOT);
            without.tick(rpm, WOT);
        }

        let collect_two = |s: &mut IceAdditiveSynth| -> (Vec<f32>, Vec<f32>) {
            let a: Vec<f32> = (0..cycle_samples).map(|_| s.tick(rpm, WOT)).collect();
            let b: Vec<f32> = (0..cycle_samples).map(|_| s.tick(rpm, WOT)).collect();
            (a, b)
        };
        let (wa, wb) = collect_two(&mut with_jitter);
        let (na, nb) = collect_two(&mut without);

        let diff_rms = |a: &[f32], b: &[f32]| -> f64 {
            let sum: f64 = a
                .iter()
                .zip(b.iter())
                .map(|(&x, &y)| ((x - y) as f64).powi(2))
                .sum();
            (sum / a.len() as f64).sqrt()
        };

        let w_diff = diff_rms(&wa, &wb);
        let n_diff = diff_rms(&na, &nb);

        // Without jitter the two adjacent cycles should be effectively
        // identical (a few parts in 10^-4 at most from comb transient).
        assert!(
            n_diff < 1e-3,
            "no-jitter reference is unexpectedly non-periodic: {n_diff:.5}"
        );
        assert!(
            w_diff > 0.005,
            "jitter barely changes cycle-to-cycle variation: with={w_diff:.5}"
        );
    }

    /// Escape hatch for tests that want to null the Phase 7b
    /// pressure-release envelope: large α and tiny β (so
    /// `E(φ) ≈ 1` across the entire cycle) and ν = 1 (no phase
    /// bend). Leaves `λ` alone so the test can still control
    /// spectral tilt if it wants to.
    fn flatten_pulse_envelope(cfg: &mut IceConfig) {
        cfg.pulse_alpha_idle = 200.0;
        cfg.pulse_alpha_wot = 200.0;
        cfg.pulse_beta_idle = 0.001;
        cfg.pulse_beta_wot = 0.001;
        cfg.pulse_nu_idle = 1.0;
        cfg.pulse_nu_wot = 1.0;
    }

    #[test]
    fn default_preset_has_audible_pulse_impulsiveness_at_idle() {
        // At idle the Phase 7b pressure-release pulse should make
        // the harmonic stack distinctly impulsive: peak output
        // meaningfully above the RMS. Compare against a flattened-
        // pulse reference built from the same preset — with the
        // envelope neutralised the signal should be smoother and
        // have a smaller peak-to-average ratio.
        let mut on_cfg = IceConfig::i4_na();
        on_cfg.intake_mix = 0.0;
        on_cfg.mech_mix = 0.0;
        on_cfg.combustion_noise_mix = 0.0;
        let mut off_cfg = on_cfg.clone();
        flatten_pulse_envelope(&mut off_cfg);

        let mut with_env = IceAdditiveSynth::new(on_cfg, SR);
        let mut without = IceAdditiveSynth::new(off_cfg, SR);

        let rpm = 900.0;
        let warmup = (SR * 0.2) as usize;
        for _ in 0..warmup {
            with_env.tick(rpm, WOT);
            without.tick(rpm, WOT);
        }
        let samples = SR as usize;
        let (mut peak_on, mut peak_off) = (0.0_f32, 0.0_f32);
        let (mut rms_on_sq, mut rms_off_sq) = (0.0_f64, 0.0_f64);
        for _ in 0..samples {
            let a = with_env.tick(rpm, WOT);
            let b = without.tick(rpm, WOT);
            peak_on = peak_on.max(a.abs());
            peak_off = peak_off.max(b.abs());
            rms_on_sq += (a as f64) * (a as f64);
            rms_off_sq += (b as f64) * (b as f64);
        }
        let rms_on = (rms_on_sq / samples as f64).sqrt();
        let rms_off = (rms_off_sq / samples as f64).sqrt();
        let p2a_on = peak_on as f64 / rms_on.max(1e-9);
        let p2a_off = peak_off as f64 / rms_off.max(1e-9);
        assert!(
            p2a_on > p2a_off * 1.05,
            "default preset envelope has too little peak-to-average lift: \
             on={p2a_on:.3} off={p2a_off:.3}"
        );
    }

    #[test]
    fn pulse_envelope_creates_impulsive_body_at_idle() {
        // Isolate the harmonic stack by zeroing every noise voice and
        // disabling the exhaust wet/formant path. Also scale the
        // harmonic amplitudes right down so the internal body signal
        // stays inside the near-linear region of the final `tanh`;
        // otherwise soft-clipping flattens the impulsive peaks we are
        // trying to measure.
        let prep = |cfg: &mut IceConfig| {
            cfg.intake_mix = 0.0;
            cfg.mech_mix = 0.0;
            cfg.combustion_noise_mix = 0.0;
            cfg.exhaust_wet = 0.0;
            cfg.amp_jitter_depth = 0.0;
            cfg.freq_jitter_depth = 0.0;
            for a in cfg.harmonic_amplitudes.iter_mut() {
                *a *= 0.1;
            }
        };

        let mut on_cfg = IceConfig::i4_na();
        prep(&mut on_cfg);
        let mut off_cfg = IceConfig::i4_na();
        prep(&mut off_cfg);
        flatten_pulse_envelope(&mut off_cfg);

        let mut with_env = IceAdditiveSynth::new(on_cfg, SR);
        let mut without = IceAdditiveSynth::new(off_cfg, SR);

        // Warm-up then measure 1 s of idle — the interesting range
        // for per-firing chuff.
        let rpm = 900.0;
        let warmup = (SR * 0.1) as usize;
        for _ in 0..warmup {
            with_env.tick(rpm, WOT);
            without.tick(rpm, WOT);
        }
        let samples = SR as usize;
        let (mut peak_on, mut peak_off) = (0.0_f32, 0.0_f32);
        let (mut rms_on_sq, mut rms_off_sq) = (0.0_f64, 0.0_f64);
        for _ in 0..samples {
            let a = with_env.tick(rpm, WOT);
            let b = without.tick(rpm, WOT);
            peak_on = peak_on.max(a.abs());
            peak_off = peak_off.max(b.abs());
            rms_on_sq += (a as f64) * (a as f64);
            rms_off_sq += (b as f64) * (b as f64);
        }
        let rms_on = (rms_on_sq / samples as f64).sqrt();
        let rms_off = (rms_off_sq / samples as f64).sqrt();
        let p2a_on = peak_on as f64 / rms_on.max(1e-9);
        let p2a_off = peak_off as f64 / rms_off.max(1e-9);
        assert!(
            p2a_on > p2a_off * 1.15,
            "firing envelope failed to lift peak-to-average at idle: on={p2a_on:.3} off={p2a_off:.3}"
        );
    }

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

    #[test]
    fn half_order_content_appears_in_body_spectrum() {
        // Isolate the half-order bank: zero every integer harmonic,
        // every noise voice, the exhaust wet path and the soft clip,
        // then enable a single strong half-order at index 1
        // (3/2 order of f_fire). At 2400 rpm → f_fire = 80 Hz → the
        // target should sit at 120 Hz. A narrow bandpass there must
        // dominate a decoy bandpass at 80 Hz (where the firing
        // fundamental would be if the half-phase accumulator were
        // wrong). If `self.half_phase * (2*i + 1)` were wrong — e.g.
        // rectified half-sine — the 80 Hz bin would dominate instead.
        let mut cfg = IceConfig::i4_na();
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.half_order_amplitudes = vec![0.0, 1.0, 0.0, 0.0];
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.exhaust_wet = 0.0;
        flatten_pulse_envelope(&mut cfg);
        cfg.pulse_lambda_idle = 0.0;
        cfg.pulse_lambda_wot = 0.0;
        cfg.amp_jitter_depth = 0.0;
        cfg.freq_jitter_depth = 0.0;
        cfg.waveshaper_asymmetry = 0.0;
        // Avoid heavy tanh saturation so the spectral structure
        // reaches the output.
        cfg.output_gain = 0.3;

        let mut synth = IceAdditiveSynth::new(cfg, SR);
        let rpm = 2400.0; // f_fire = 80 Hz → 3/2 order = 120 Hz
        let warmup = (SR * 0.2) as usize;
        for _ in 0..warmup {
            synth.tick(rpm, WOT);
        }
        let samples: Vec<f32> = (0..SR as usize).map(|_| synth.tick(rpm, WOT)).collect();

        let target = band_energy(&samples, Biquad::bandpass_0db(120.0, 6.0, SR));
        let decoy = band_energy(&samples, Biquad::bandpass_0db(80.0, 6.0, SR));
        assert!(
            target > decoy * 4.0,
            "half-order bank energy in wrong band: target(120 Hz)={target:.4} decoy(80 Hz)={decoy:.4}"
        );
    }

    #[test]
    fn pulse_burst_fires_impulse_at_each_firing_boundary() {
        // Strip everything except the per-firing pulse burst and
        // confirm the output is clearly impulsive and synchronised to
        // the firing period. At 1200 rpm I4 → f_fire = 40 Hz →
        // firing period = 25 ms = 1200 samples @ 48 kHz.
        let mut cfg = IceConfig::i4_na();
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.half_order_amplitudes = vec![];
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.exhaust_wet = 0.0;
        flatten_pulse_envelope(&mut cfg);
        cfg.amp_jitter_depth = 0.0;
        cfg.freq_jitter_depth = 0.0;
        cfg.waveshaper_asymmetry = 0.0;
        cfg.output_gain = 1.0; // pass the burst through untouched

        let mut synth = IceAdditiveSynth::new(cfg, SR);
        let rpm = 1200.0;
        let warmup = (SR * 0.1) as usize;
        for _ in 0..warmup {
            synth.tick(rpm, WOT);
        }
        let samples: Vec<f32> = (0..(SR * 0.5) as usize)
            .map(|_| synth.tick(rpm, WOT))
            .collect();

        let peak = samples.iter().fold(0.0_f32, |m, &s| m.max(s.abs()));
        let avg_abs: f64 =
            samples.iter().map(|s| s.abs() as f64).sum::<f64>() / samples.len() as f64;
        let p2a = peak as f64 / avg_abs.max(1e-9);
        assert!(
            p2a > 10.0,
            "pulse burst is not impulsive enough: peak={peak:.4} avg={avg_abs:.5} p2a={p2a:.2}"
        );

        // Firing period at 1200 rpm I4 = 25 ms = 1200 samples @
        // 48 kHz. Since every other voice is disabled, the synth is
        // exactly silent between bursts — each burst's ~1.5 ms decay
        // dies well inside one firing period. Chunk the buffer into
        // firing-sized windows and count those with any activity
        // above a tiny floor. Using the global peak as a threshold
        // would wrongly exclude bursts whose bandpass happened to be
        // "quiet" when the RNG rolled.
        let window = 1200_usize;
        let floor = (peak * 0.01).max(1e-6);
        let mut firings = 0_usize;
        let mut i = 0_usize;
        while i < samples.len() {
            let end = (i + window).min(samples.len());
            let window_peak = samples[i..end].iter().fold(0.0_f32, |m, &s| m.max(s.abs()));
            if window_peak > floor {
                firings += 1;
            }
            i += window;
        }
        // Expected: 0.5 s × (1200 rpm / 60 × 4 cyl / 2 strokes) = 20 firings.
        let expected = 20;
        let diff = (firings as i64 - expected).abs();
        assert!(
            diff <= 1,
            "pulse burst fires at wrong rate: got {firings} expected {expected}"
        );
    }

    /// Project a buffer onto `sin(2π f t)` and `cos(2π f t)` and
    /// return the magnitude — i.e. a single-frequency DFT bin. Much
    /// more selective than a Q=12 bandpass for tests on short buffers
    /// where off-bin leakage would otherwise dominate.
    fn bin_magnitude(samples: &[f32], f: f32, sr: f32) -> f64 {
        let mut re = 0.0_f64;
        let mut im = 0.0_f64;
        let w = TAU * f / sr;
        for (n, &s) in samples.iter().enumerate() {
            let phase = w * n as f32;
            re += s as f64 * phase.cos() as f64;
            im += s as f64 * phase.sin() as f64;
        }
        ((re * re + im * im).sqrt()) / samples.len() as f64
    }

    /// Shared helper: zero every stochastic / effects voice so the
    /// only dynamics left in the synth are the harmonic stack +
    /// firing envelope. Used by the Phase 7a per-cylinder tests
    /// below to isolate the effect of `cyl_bias_depth`.
    fn silence_stochastic(cfg: &mut IceConfig) {
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.freq_jitter_depth = 0.0;
        cfg.amp_jitter_depth = 0.0;
        cfg.waveshaper_asymmetry = 0.0;
        cfg.half_order_amplitudes = vec![];
        // Phase 7e: the body bank's pink-noise "ground" bed is a
        // stochastic source that must also be silenced for the
        // per-cylinder determinism assumed by these tests.
        cfg.body_pink_excite_mix = 0.0;
        // Phase 7f: the injector click voice is another band-
        // passed white-noise source; silence it here too.
        cfg.injector_click_mix = 0.0;
        // Phase 9 macro modulation (idle hunt, slow AM, AR(1) amp
        // jitter) introduces slow LFO-driven drift in both f_fire
        // and the continuous bus. Per-cylinder determinism tests
        // below expect exact cycle periodicity, so disable the
        // whole macro-modulation tier here.
        cfg.idle_hunt_depth = 0.0;
        cfg.slow_am_depth = 0.0;
        cfg.amp_jitter_ar1_coef = 0.0;
    }

    fn diff_rms(a: &[f32], b: &[f32]) -> f64 {
        let sum: f64 = a
            .iter()
            .zip(b.iter())
            .map(|(&x, &y)| ((x - y) as f64).powi(2))
            .sum();
        (sum / a.len() as f64).sqrt()
    }

    fn signal_rms(v: &[f32]) -> f64 {
        (v.iter().map(|&x| (x as f64).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
    }

    #[test]
    fn cyl_bias_creates_firing_to_firing_variation_with_engine_cycle_periodicity() {
        // Phase 7a core claim: persistent cyl_bias_depth breaks
        // strict firing-period periodicity (each cylinder has a
        // different peak) but preserves engine-cycle periodicity
        // (the 4-firing pattern repeats unchanged cycle after
        // cycle). Together these produce audible content at
        // f_engine = f_fire / N_cyl that was impossible under the
        // pre-7a single-state scheme.
        //
        // At 2400 rpm I4: f_fire = 80 Hz, firing period = 600
        // samples @ 48 kHz, engine cycle period = 4 firings =
        // 2400 samples.
        let mut biased_cfg = IceConfig::i4_na();
        silence_stochastic(&mut biased_cfg);
        biased_cfg.cyl_bias_depth = 0.08;

        let mut flat_cfg = IceConfig::i4_na();
        silence_stochastic(&mut flat_cfg);
        flat_cfg.cyl_bias_depth = 0.0;

        let rpm = 2400.0;
        let fp = 600_usize;
        let ec = 2400_usize;

        let mut biased = IceAdditiveSynth::new(biased_cfg, SR);
        let mut flat = IceAdditiveSynth::new(flat_cfg, SR);

        // Warm up past any transient so we are measuring steady state.
        for _ in 0..(SR as usize / 2) {
            biased.tick(rpm, WOT);
            flat.tick(rpm, WOT);
        }

        let biased_cycle_a: Vec<f32> = (0..ec).map(|_| biased.tick(rpm, WOT)).collect();
        let biased_cycle_b: Vec<f32> = (0..ec).map(|_| biased.tick(rpm, WOT)).collect();
        let flat_cycle: Vec<f32> = (0..ec).map(|_| flat.tick(rpm, WOT)).collect();

        // 1) With persistent bias, consecutive engine cycles are
        //    near-identical (the bias is drawn once and then frozen).
        let cycle_to_cycle =
            diff_rms(&biased_cycle_a, &biased_cycle_b) / signal_rms(&biased_cycle_a).max(1e-9);
        assert!(
            cycle_to_cycle < 0.10,
            "biased engine cycles should repeat: diff_ratio={cycle_to_cycle:.4}"
        );

        // 2) Within one biased engine cycle, adjacent firing windows
        //    are *not* identical — different cylinders, different
        //    peak amplitudes.
        let biased_fp1 = &biased_cycle_a[0..fp];
        let biased_fp2 = &biased_cycle_a[fp..2 * fp];
        let biased_firing_diff =
            diff_rms(biased_fp1, biased_fp2) / signal_rms(biased_fp1).max(1e-9);

        // 3) The flat reference (zero bias, zero jitter) preserves
        //    strict firing-period periodicity.
        let flat_fp1 = &flat_cycle[0..fp];
        let flat_fp2 = &flat_cycle[fp..2 * fp];
        let flat_firing_diff = diff_rms(flat_fp1, flat_fp2) / signal_rms(flat_fp1).max(1e-9);

        assert!(
            flat_firing_diff < 0.02,
            "flat reference should be strictly firing-periodic: diff_ratio={flat_firing_diff:.4}"
        );
        assert!(
            biased_firing_diff > flat_firing_diff * 3.0 && biased_firing_diff > 0.05,
            "cyl bias failed to break firing-period periodicity: biased={biased_firing_diff:.4} flat={flat_firing_diff:.4}"
        );
    }

    #[test]
    fn pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle() {
        // Phase 7b core claim: the closed-form pressure-release
        // envelope `E(φ) = (1 − e^(−αφ)) · e^(−βφ)` is impulsive —
        // it starts at exactly zero, rises to a peak very early in
        // the firing cycle, and decays to near zero long before the
        // next firing. Isolate a single integer harmonic so the
        // measurement is dominated by the envelope shape rather
        // than the harmonic sum.
        let mut cfg = IceConfig::i4_na();
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.harmonic_amplitudes[0] = 1.0;
        cfg.half_order_amplitudes = vec![];
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.amp_jitter_depth = 0.0;
        cfg.freq_jitter_depth = 0.0;
        cfg.cyl_bias_depth = 0.0;
        cfg.waveshaper_asymmetry = 0.0;
        cfg.output_gain = 0.2;

        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // I4 at 1200 rpm → firing period 1200 samples @ 48 kHz.
        let rpm = 1200.0;
        let period = 1200_usize;
        let buf: Vec<f32> = (0..period).map(|_| synth.tick(rpm, WOT)).collect();

        let (peak_idx, peak_val) =
            buf.iter()
                .enumerate()
                .fold((0_usize, 0.0_f32), |(mi, mv), (i, &s)| {
                    if s.abs() > mv.abs() {
                        (i, s)
                    } else {
                        (mi, mv)
                    }
                });
        let peak_abs = peak_val.abs();

        // First sample: phase is advanced by `dp` before being
        // sampled, so the output is not literally zero — but it is
        // `O(dp²)` and therefore microscopically small relative to
        // the cycle's peak. Assert the sample-0 value is under 5% of
        // the peak, which comfortably covers the phase-offset
        // startup without requiring an exact zero.
        assert!(
            buf[0].abs() < peak_abs * 0.05,
            "pulse should start near 0, got {} (peak={peak_abs})",
            buf[0]
        );

        // Peak should land in the first 40% of the cycle. At idle
        // params (α=4, β=2) the envelope peaks at φ ≈ 0.275 rad →
        // ~4.4% of `TAU`, which in samples is around index ~52. A
        // threshold of 40% gives huge margin against per-harmonic
        // sine phase wobble.
        assert!(
            peak_idx < period * 2 / 5,
            "pulse peak too late in cycle: index={peak_idx} / {period}"
        );

        // Tail: last 10% of the cycle should be well below the peak.
        let tail_start = period * 9 / 10;
        let tail_peak = buf[tail_start..]
            .iter()
            .fold(0.0_f32, |m, &s| m.max(s.abs()));
        assert!(
            tail_peak < peak_abs * 0.2,
            "pulse tail not decaying: tail_peak={tail_peak:.4} cycle_peak={peak_abs:.4}"
        );
    }

    #[test]
    fn load_increases_pulse_energy_via_shape_alone() {
        // Phase 7b: at load=1 the (α, β) pair shifts toward sharper
        // attack and longer tail, which strictly raises the
        // integral of E² over one cycle — the pulse carries more
        // energy. Verify this in isolation: kill the level-floor
        // interpolation so the *only* load-dependent mechanism left
        // is the pulse shape itself, then compare RMS over one
        // firing period. Peak amplitude is not used because it
        // depends on sine-phase alignment with φ_mod, which is
        // also load-dependent and can go either way.
        let prep = |cfg: &mut IceConfig| {
            for a in cfg.harmonic_amplitudes.iter_mut() {
                *a = 0.0;
            }
            cfg.harmonic_amplitudes[0] = 1.0;
            cfg.half_order_amplitudes = vec![];
            cfg.intake_mix = 0.0;
            cfg.mech_mix = 0.0;
            cfg.combustion_noise_mix = 0.0;
            cfg.pulse_burst_mix = 0.0;
            cfg.exhaust_wet = 0.0;
            cfg.amp_jitter_depth = 0.0;
            cfg.freq_jitter_depth = 0.0;
            cfg.cyl_bias_depth = 0.0;
            cfg.waveshaper_asymmetry = 0.0;
            // Remove level interpolation so pulse shape is the
            // only load-dependent mechanism in the signal path.
            cfg.harmonic_level_floor = 1.0;
            cfg.output_gain = 0.1;
            // Phase 9: the WOT pulse primitive peak is ≈3.2 × idle
            // peak (α = 7, β = 1.2 vs α = 4, β = 2). That puts the
            // raw harmonic peak around 2.87 pre-gain, which would
            // trigger the safety-net limiter and compress WOT much
            // harder than idle — destroying the load-ratio this
            // test is trying to measure. Disable the limiter by
            // pushing its threshold above any achievable signal
            // level. This only affects the test synth.
            cfg.limiter_threshold = 1_000_000.0;
            // Phase 9 macro modulation would also add slow drift on
            // top of the pulse primitive. Kill it so the test
            // isolates the (α, β) shape contribution.
            cfg.idle_hunt_depth = 0.0;
            cfg.slow_am_depth = 0.0;
            cfg.amp_jitter_ar1_coef = 0.0;
        };

        let mut cfg_idle = IceConfig::i4_na();
        prep(&mut cfg_idle);
        let cfg_wot = cfg_idle.clone();

        let rpm = 1200.0;
        let period = 1200_usize;

        let mut synth_idle = IceAdditiveSynth::new(cfg_idle, SR);
        let mut synth_wot = IceAdditiveSynth::new(cfg_wot, SR);

        let rms_of = |s: &mut IceAdditiveSynth, load: f32| -> f64 {
            let buf: Vec<f32> = (0..period).map(|_| s.tick(rpm, load)).collect();
            signal_rms(&buf)
        };
        let idle_rms = rms_of(&mut synth_idle, COAST);
        let wot_rms = rms_of(&mut synth_wot, WOT);

        // Analytically: ∫E² dφ is ~0.083 at idle (α=4, β=2) and
        // ~0.265 at WOT (α=7, β=1.2), so the pulse-only RMS ratio
        // is ≈ sqrt(3.18) ≈ 1.78. Allow a 1.3× threshold to cover
        // the sine harmonic-damping factor and the per-sample
        // discretisation.
        assert!(
            wot_rms > idle_rms * 1.3,
            "WOT pulse RMS should exceed idle by ≥1.3×: idle={idle_rms:.4} wot={wot_rms:.4}"
        );
    }

    #[test]
    fn new_handles_unusual_cylinder_counts_safely() {
        // The per-cylinder arrays are sized by MAX_CYLINDERS; make
        // sure the synth clamps unusual `cylinders` values into
        // `[1, MAX_CYLINDERS]` at construction and still produces
        // audible, finite output for a V12 and for a monocyl.
        for n_cyl in [1_u8, 3, 6, 8, 12] {
            let mut cfg = IceConfig::i4_na();
            cfg.cylinders = n_cyl;
            let mut synth = IceAdditiveSynth::new(cfg, SR);
            assert_eq!(synth.n_cyl, (n_cyl as usize).clamp(1, MAX_CYLINDERS));
            let mut max_abs = 0.0_f32;
            for _ in 0..(SR as usize / 4) {
                let s = synth.tick(3000.0, WOT);
                assert!(s.is_finite(), "non-finite sample for n_cyl={n_cyl}");
                max_abs = max_abs.max(s.abs());
            }
            assert!(
                max_abs > 0.05,
                "synth produced silence for n_cyl={n_cyl}: max_abs={max_abs:.4}"
            );
        }
    }

    #[test]
    fn dfco_suppresses_harmonic_stack_after_throttle_lift_at_high_rpm() {
        // Phase 7c: driving at high rpm with WOT for a while and
        // then lifting to zero load should trip the DFCO detector,
        // which crossfades the harmonic-stack level toward
        // `dfco_harmonic_scale` with a ~40 ms smoother. Isolate
        // everything that is not combustion-driven so the RMS
        // drop is entirely attributable to the DFCO crossfade:
        // kill intake, mech, combustion and crackle voices.
        // Measure RMS on the harmonic-stack + burst signal before
        // and after the lift.
        let mut cfg = IceConfig::i4_na();
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.crackle_level = 0.0;
        let mut synth = IceAdditiveSynth::new(cfg, SR);

        // 5000 rpm / WOT for 1 s — driver is accelerating hard, so
        // the load-smoother converges to 1.0 and DFCO is gated off.
        let rpm = 5000.0;
        let warmup = SR as usize;
        for _ in 0..warmup {
            synth.tick(rpm, WOT);
        }

        // Sample the on-throttle RMS (last 0.25 s of warmup in a
        // fresh buffer so the comb filter is fully settled).
        let on_samples: Vec<f32> = (0..(SR as usize / 4))
            .map(|_| synth.tick(rpm, WOT))
            .collect();
        let on_rms = signal_rms(&on_samples);

        // Now lift the throttle to zero. Give the DFCO gain
        // smoother a full 0.3 s to settle (~7 τ) before measuring.
        for _ in 0..(SR as usize * 3 / 10) {
            synth.tick(rpm, 0.0);
        }
        assert!(
            synth.in_dfco,
            "DFCO should have engaged after sustained throttle lift"
        );
        let dfco_samples: Vec<f32> = (0..(SR as usize / 4))
            .map(|_| synth.tick(rpm, 0.0))
            .collect();
        let dfco_rms = signal_rms(&dfco_samples);

        // With `dfco_harmonic_scale = 0.50` the harmonic stack is
        // at roughly half of WOT during sustained DFCO. WOT adds a
        // much sharper pulse envelope (α=7, β=1.2) and a tanh
        // saturation lift on top, so the measured on/dfco RMS
        // ratio ends up around 2.5–3×. Require ≥1.5× as a loose
        // floor that verifies DFCO is still audibly quieter
        // without pinning us to an over-aggressive cut.
        assert!(
            dfco_rms * 1.5 < on_rms,
            "DFCO should drop harmonic RMS ≥1.5×: on={on_rms:.4} dfco={dfco_rms:.4}"
        );
    }

    #[test]
    fn dfco_does_not_trigger_below_rpm_threshold() {
        // Phase 7c: lifting the throttle at idle must NOT trigger
        // DFCO, even if the load smoother was recently high. With
        // `dfco_rpm_threshold_norm = 0.45` and `redline = 7000`,
        // anything below ~3150 rpm is outside the DFCO window.
        // Run the synth at 1500 rpm (well below threshold) with
        // the same WOT-then-lift pattern and assert `in_dfco`
        // never becomes true.
        let mut cfg = IceConfig::i4_na();
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.crackle_level = 0.0;
        let mut synth = IceAdditiveSynth::new(cfg, SR);

        for _ in 0..SR as usize {
            synth.tick(1500.0, WOT);
        }
        for _ in 0..SR as usize {
            synth.tick(1500.0, 0.0);
            assert!(
                !synth.in_dfco,
                "DFCO should not trigger below the rpm threshold"
            );
        }
    }

    #[test]
    fn crackle_adds_upper_band_energy_during_dfco() {
        // Phase 7c: the crackle voice fires short band-passed noise
        // pops only during DFCO. The pulse primitive at WOT is
        // already broadband (its sharp `E(φ)` envelope carries
        // content well above 2 kHz), so comparing "on-throttle vs
        // overrun" does not isolate the crackle — DFCO attenuates
        // the pulse and the pulse's 2.5 kHz residue dominates
        // whatever the crackle adds. Instead, compare *DFCO with
        // crackle* vs *DFCO with crackle disabled*: identical
        // state, identical attenuation of the pulse, only the
        // crackle voice differs. The 2.5 kHz band-energy difference
        // is then the pure crackle contribution.
        let mut base = IceConfig::i4_na();
        base.intake_mix = 0.0;
        base.mech_mix = 0.0;
        base.combustion_noise_mix = 0.0;
        base.pulse_burst_mix = 0.0;
        base.exhaust_wet = 0.0;
        base.crackle_rate_hz = 20.0;

        // crackle_level bumped to 1.0 (vs the preset's 0.35) so the
        // pop contribution is clearly above the Phase 7c DFCO
        // harmonic-stack residue at 2.5 kHz. With
        // `dfco_harmonic_scale = 0.50` the pulse primitive's
        // high-frequency tail is louder than it was at 0.20, so a
        // quiet crackle would be dwarfed by the pulse.
        let mut with_crackle = base.clone();
        with_crackle.crackle_level = 1.0;
        let mut without_crackle = base.clone();
        without_crackle.crackle_level = 0.0;

        let rpm = 5000.0;

        let measure_dfco_band = |cfg: IceConfig| -> f64 {
            let mut s = IceAdditiveSynth::new(cfg, SR);
            // Warm up on WOT so the load-smoother saturates.
            for _ in 0..(SR as usize / 2) {
                s.tick(rpm, WOT);
            }
            // Lift and let DFCO engage + crackle settle.
            for _ in 0..(SR as usize * 3 / 10) {
                s.tick(rpm, 0.0);
            }
            assert!(s.in_dfco, "DFCO should have engaged");
            let buf: Vec<f32> = (0..SR as usize).map(|_| s.tick(rpm, 0.0)).collect();
            band_energy(&buf, Biquad::bandpass_0db(2500.0, 3.0, SR))
        };

        let energy_with = measure_dfco_band(with_crackle);
        let energy_without = measure_dfco_band(without_crackle);

        // Threshold relaxed across phases as the DFCO "without
        // crackle" residue in the 2.5 kHz band keeps growing:
        //   - 7c: `dfco_harmonic_scale` bumped 0.20 → 0.50, so more
        //     pulse-primitive high-frequency residue survives
        //     during overrun;
        //   - 7e: `waveshaper_asymmetry` bumped 0.15 → 0.25, which
        //     injects more even-harmonic energy at 2·k·f_fire that
        //     at 5000 rpm on an I4 (f_fire = 166.7 Hz) lands
        //     exactly on the 15th harmonic near 2.5 kHz;
        //   - 9:  the post-mix `tanh` is gone, so DFCO harmonic-
        //     stack residue is no longer compressed at peaks. The
        //     "without crackle" baseline rose proportionally more
        //     than the crackle pops themselves (which are fully
        //     linear in both designs), shrinking the relative lift.
        // 1.15× still comfortably confirms the crackle voice is
        // audibly lifting the band above the noise floor, which is
        // all the test actually needs to check.
        assert!(
            energy_with > energy_without * 1.15,
            "crackle should lift 2.5 kHz band during DFCO: with={energy_with:.4} without={energy_without:.4}"
        );
    }

    #[test]
    fn body_bank_has_impulsive_per_firing_transients() {
        // Phase 8b: with Dirac excitation the body bank must show
        // sharp transients on each firing event, significantly
        // taller than the inter-firing floor. Zero every non-body
        // voice, zero the pink "ground" bed, and zero the harmonic
        // stack so the final output is literally
        // `body_bank_out * body_bank_gain` and the measurement is
        // the body bank in isolation.
        //
        // With the old Phase 7d/e smooth-envelope drive, the
        // bandpasses tracked `e_phase` so peak/mean ratio sat near
        // ~3. Dirac excitation into a Q≈8 constant-peak-gain
        // bandpass deposits its peak near sample 1 and then decays,
        // so the captured peak/mean ratio across several firing
        // periods should exceed 6. Threshold is conservative —
        // real post-cascade ratios at Q=8, 3000 rpm, 48 kHz land
        // well above 6.
        let mut cfg = IceConfig::i4_na();
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.injector_click_mix = 0.0;
        cfg.crackle_level = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.body_pink_excite_mix = 0.0;
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.half_order_amplitudes.clear();

        let rpm = 3000.0;
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // Warm up long enough for the high-Q body modes to settle
        // into their free-ringing steady state.
        for _ in 0..(SR as usize / 2) {
            synth.tick(rpm, 0.5);
        }
        // I4 at 3000 rpm → firing period = 960 samples at 48 kHz.
        // Capture ~4 firings to reliably include peak + tail.
        let buf: Vec<f32> = (0..960 * 4).map(|_| synth.tick(rpm, 0.5)).collect();

        let max_abs = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
        let mean_abs = buf.iter().map(|s| s.abs()).sum::<f32>() / buf.len() as f32;
        assert!(
            mean_abs > 0.0,
            "body bank output is silent: max={max_abs:.6} mean={mean_abs:.6}"
        );
        assert!(
            max_abs > mean_abs * 6.0,
            "Phase 8b: Dirac excitation should give sharp per-firing transients \
             (max/mean ≥ 6): max={max_abs:.6} mean={mean_abs:.6}"
        );
    }

    #[test]
    fn mech_voice_band_covers_500_to_5000_hz() {
        // Phase 8c: the rebuilt mechanical voice must deposit
        // energy inside 500–3500 Hz (which was zero under the old
        // HPF-at-3500 Hz design) AND still populate the 3500–5000
        // Hz region (so the rework did not just shift the band
        // without widening it). Silence every non-mech voice so
        // the probe sees only the mechanical noise path.
        let mut cfg = IceConfig::i4_na();
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.half_order_amplitudes.clear();
        cfg.intake_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.injector_click_mix = 0.0;
        cfg.crackle_level = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.body_pink_excite_mix = 0.0;
        // Drop the body bank to a single tiny mode so the existing
        // non-empty validation assertion passes without the body
        // bank contaminating the mech probe bands. Frequencies
        // above 5 kHz would be rejected by the Phase 8a validation,
        // so picking 45 Hz with a near-zero mix is the cleanest
        // "disable" that still satisfies the invariant.
        cfg.body_resonances = vec![(45.0, 3.5, 1e-6)];

        let mut synth = IceAdditiveSynth::new(cfg, SR);
        for _ in 0..(SR as usize / 2) {
            synth.tick(5000.0, WOT);
        }
        let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(5000.0, WOT)).collect();

        // Probe inside the old stopband (1500 Hz) and above the old
        // HPF corner (4000 Hz). Under the Phase 7 HPF-only design
        // the 1500 Hz probe would measure zero; after Phase 8c the
        // Butterworth passband must carry energy in both.
        let low_band = band_energy(&buf, Biquad::bandpass_0db(1500.0, 1.0, SR));
        let high_band = band_energy(&buf, Biquad::bandpass_0db(4000.0, 1.0, SR));

        assert!(
            low_band > 0.0,
            "Phase 8c: 500–3500 Hz mech band must be populated: {low_band:.6}"
        );
        assert!(
            high_band > 0.0,
            "Phase 8c: 3500–5000 Hz mech band must still be populated: {high_band:.6}"
        );
        // Butterworth passband is roughly flat, so the 1500 Hz probe
        // should be comparable in energy to the 4000 Hz probe.
        // Require at least 25% — the lower edge hits the HP skirt,
        // so the 1500 Hz probe starts with some rolloff vs the
        // 4000 Hz centre of the old band.
        assert!(
            low_band > high_band * 0.25,
            "Phase 8c: low band {low_band:.6} vanishingly small vs high band {high_band:.6}"
        );
    }

    #[test]
    fn body_bank_covers_low_mid_and_high_bands_at_wot() {
        // Phase 8a: confirm the widened body resonator bank puts
        // nonzero energy into every band-triplet from the
        // investigation doc's mode table
        // (`engine-sound-metallic-impulse-response.md`). The three
        // probes cover the 200–750 Hz Dupré formant tier, the
        // 800–1200 Hz oil-pan tier, and the 2–4 kHz metallic/chain
        // tier. Every non-body voice is silenced so the measurement
        // is not contaminated by the combustion roar / crackle /
        // intake content that already lives in the mid band.
        let mut cfg = IceConfig::i4_na();
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.injector_click_mix = 0.0;
        cfg.crackle_level = 0.0;
        cfg.exhaust_wet = 0.0;

        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // Warmup so pulse state and RNGs settle.
        for _ in 0..(SR as usize / 2) {
            synth.tick(4000.0, WOT);
        }
        let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(4000.0, WOT)).collect();

        // Four probe bands centred on the investigation-doc mode
        // triplets. Low (80 Hz) is the legacy cabin-boom tier and
        // must dominate. Each new tier is only required to reach
        // ≥1% of the low-band energy — narrow high-Q bandpasses
        // naturally deposit less total energy in a one-octave probe
        // than the broader Q=3.5 low modes, so 1% is the audibility
        // floor, not a target.
        let low = band_energy(&buf, Biquad::bandpass_0db(80.0, 1.0, SR));
        let mid = band_energy(&buf, Biquad::bandpass_0db(400.0, 1.2, SR));
        let upper_mid = band_energy(&buf, Biquad::bandpass_0db(1050.0, 1.5, SR));
        let high = band_energy(&buf, Biquad::bandpass_0db(3200.0, 1.5, SR));

        assert!(low > 0.0, "low band energy must be nonzero: {low:.6}");
        assert!(
            mid > low * 0.01,
            "Phase 8a mid band (Dupré formants) silent: mid={mid:.6} low={low:.6}"
        );
        assert!(
            upper_mid > low * 0.01,
            "Phase 8a upper-mid band (oil pan) silent: upper_mid={upper_mid:.6} low={low:.6}"
        );
        assert!(
            high > low * 0.01,
            "Phase 8a high band (chain cover) silent: high={high:.6} low={low:.6}"
        );
    }

    #[test]
    fn asymmetric_clipper_adds_even_harmonics_to_a_sine() {
        // Run a pure 100 Hz sine through the asymmetric tanh helper
        // and use a single-bin DFT projection to measure the exact
        // magnitude at 200 Hz (2nd = even) and 300 Hz (3rd = odd).
        // Symmetric tanh produces strictly odd harmonics, so the
        // 200 Hz bin should be many orders of magnitude smaller
        // than 300 Hz. Asymmetry of 0.15 must lift the 200 Hz bin
        // to a clearly detectable level.
        let n = SR as usize;
        let drive = 0.9_f32;
        let f = 100.0_f32;

        let mut sym_samples = Vec::with_capacity(n);
        let mut asym_samples = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f32 / SR;
            let x = (TAU * f * t).sin() * drive;
            sym_samples.push(asymmetric_tanh(x, 0.0));
            asym_samples.push(asymmetric_tanh(x, 0.15));
        }

        let sym_2f = bin_magnitude(&sym_samples, 200.0, SR);
        let sym_3f = bin_magnitude(&sym_samples, 300.0, SR);
        let asym_2f = bin_magnitude(&asym_samples, 200.0, SR);
        let asym_3f = bin_magnitude(&asym_samples, 300.0, SR);

        // Symmetric tanh: 2nd harmonic is theoretically zero. The
        // observed residue is only rounding noise, so `sym_2f` must
        // be tiny next to `sym_3f`.
        assert!(
            sym_2f < sym_3f * 0.01,
            "symmetric tanh leaks into 2·f: sym_2f={sym_2f:.6} sym_3f={sym_3f:.6}"
        );
        // Asymmetric clip must lift 2·f by orders of magnitude.
        assert!(
            asym_2f > sym_2f * 100.0,
            "asymmetry failed to inject even harmonics: sym_2f={sym_2f:.6} asym_2f={asym_2f:.6}"
        );
        // Odd harmonics must remain — the asymmetry is additive.
        assert!(
            asym_3f > sym_3f * 0.5,
            "asymmetric path lost its odd-harmonic base: sym_3f={sym_3f:.6} asym_3f={asym_3f:.6}"
        );
    }

    #[test]
    fn phase9_idle_output_clears_impulsive_crest_factor_floor() {
        // Phase 9 Change 1 core success criterion: removing the
        // post-mix `asymmetric_tanh` must lift the instantaneous
        // crest factor of the idle output above the Starck &
        // Pekkarinen 1987 impulsive-percept floor (≥ 15 dB). The
        // investigation memo estimated the pre-Phase-9 figure at
        // ~1.7 dB, so the test is a loud tripwire on regressions
        // that reintroduce a hard post-mix nonlinearity. 13 dB is
        // a conservative threshold that still clearly distinguishes
        // "impulsive engine" (>12 dB) from "sine-wave territory"
        // (<6 dB) and does not depend on lucky sample alignment
        // with a single firing peak.
        let cfg = IceConfig::i4_na();
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // Warm up past filter transients and the idle-mod gate
        // rise (≈ 1 s at 900 rpm / 0 load from a fresh detector).
        for _ in 0..((SR * 1.5) as usize) {
            synth.tick(900.0, 0.0);
        }
        let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(900.0, 0.0)).collect();
        let peak = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
        let rms = (buf.iter().map(|s| (*s as f64).powi(2)).sum::<f64>() / buf.len() as f64).sqrt();
        assert!(rms > 1e-4, "idle output is silent: rms={rms:.6}");
        let crest_db = 20.0 * ((peak as f64) / rms).log10();
        assert!(
            crest_db >= 13.0,
            "Phase 9: idle crest factor {crest_db:.2} dB below the 13 dB impulsive floor \
             (peak={peak:.4} rms={rms:.4})"
        );
    }

    #[test]
    fn phase9_firing_onset_rises_above_interfiring_floor() {
        // Phase 9 Change 4 success criterion: each firing event
        // must lift the amplitude envelope sharply above the
        // inter-firing floor. Rylander 2020 reports impulsiveness
        // annoyance starts at onset rate ≥ 15 dB/s; Caetano 2020
        // classifies attack times ≤ 10 ms as "percussive". At
        // 900 rpm I4 → f_fire = 30 Hz → firing period 33 ms, so
        // firings are well-separated and the 5 ms window
        // immediately after a firing event is almost entirely
        // driven by the Dirac body-bank excitation + pulse burst +
        // injector click. Silence every continuous voice so the
        // inter-firing "floor" is as low as possible; then measure
        // the ratio between the peak sample in the first 5 ms and
        // the RMS of the last 10 ms of the previous firing period
        // (the tail/baseline).
        let mut cfg = IceConfig::i4_na();
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.body_pink_excite_mix = 0.0;
        // Silence the continuous tonal voice by zeroing the
        // harmonic stack; the exhaust comb then has no drive
        // either, so the continuous bus is effectively zero. The
        // transient bus still fires through body-bank + burst +
        // click, which is exactly what the onset-rate measurement
        // wants to see.
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.half_order_amplitudes.clear();
        // Macro modulation would drift firing timing across the
        // 5 ms window; disable it so the peak lands deterministically.
        cfg.idle_hunt_depth = 0.0;
        cfg.slow_am_depth = 0.0;

        let rpm = 900.0;
        // I4 at 900 rpm → firing period = 3200 samples @ 48 kHz.
        let firing_period = 3200_usize;
        let window_5ms = (SR * 0.005) as usize;
        let window_10ms = (SR * 0.010) as usize;

        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // Warm up well past the limiter + body-bank transient response.
        for _ in 0..(SR as usize) {
            synth.tick(rpm, 0.0);
        }
        // Capture four firing periods.
        let buf: Vec<f32> = (0..firing_period * 4)
            .map(|_| synth.tick(rpm, 0.0))
            .collect();

        // Find the sample of maximum absolute amplitude — that is
        // the onset of whichever firing landed best. Walk 5 ms
        // forward from the start of its firing window to find the
        // peak, and 10 ms backward to sample the baseline.
        let (peak_idx, _) = buf
            .iter()
            .enumerate()
            .fold((0_usize, 0.0_f32), |(mi, mv), (i, &s)| {
                if s.abs() > mv {
                    (i, s.abs())
                } else {
                    (mi, mv)
                }
            });
        // Assume the firing window starts at most 5 ms before the peak.
        let onset_start = peak_idx.saturating_sub(window_5ms);
        let baseline_start = onset_start.saturating_sub(window_10ms);
        let baseline = &buf[baseline_start..onset_start];
        let onset = &buf[onset_start..(onset_start + window_5ms).min(buf.len())];
        let baseline_rms = (baseline.iter().map(|&s| (s as f64).powi(2)).sum::<f64>()
            / baseline.len().max(1) as f64)
            .sqrt();
        let onset_peak = onset.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
        let rise_db = 20.0 * ((onset_peak as f64) / baseline_rms.max(1e-9)).log10();
        assert!(
            rise_db >= 12.0,
            "Phase 9: firing onset rise {rise_db:.2} dB < 12 dB percussive floor \
             (onset_peak={onset_peak:.4} baseline_rms={baseline_rms:.4})"
        );
    }

    #[test]
    fn phase9_slow_am_modulates_rms_envelope_in_fluctuation_band() {
        // Phase 9 Change 3: the slow-AM LFO at `slow_am_hz` must
        // inject visible 1–4 Hz amplitude modulation into the
        // output. Compare two synths: one with `slow_am_depth = 0`
        // (no LFO) and one with the preset default (m ≈ 0.22). Run
        // at steady idle so no other slow drift is present; compute
        // short-window RMS envelopes and measure their standard
        // deviation. The deeper envelope (AM on) should have a
        // clearly larger stdev / mean.
        let make = |depth: f32| {
            let mut cfg = IceConfig::i4_na();
            cfg.slow_am_depth = depth;
            cfg.idle_hunt_depth = 0.0;
            cfg.amp_jitter_ar1_coef = 0.0;
            cfg
        };
        let mut off = IceAdditiveSynth::new(make(0.0), SR);
        let mut on = IceAdditiveSynth::new(make(0.30), SR);
        // Phase 9 (revised): the idle-mod gate needs ~0.5 s of
        // stable idle plus ~0.45 s of crossfade to fully open.
        // Warm up 1.5 s to guarantee the gate is at 1.0 before
        // the measurement starts.
        for _ in 0..((SR * 1.5) as usize) {
            off.tick(900.0, 0.0);
            on.tick(900.0, 0.0);
        }
        let n = (SR * 2.0) as usize;
        let off_buf: Vec<f32> = (0..n).map(|_| off.tick(900.0, 0.0)).collect();
        let on_buf: Vec<f32> = (0..n).map(|_| on.tick(900.0, 0.0)).collect();

        // 50 ms RMS envelope — short enough to track a 2.5 Hz LFO
        // but long enough to average out firing-rate ripple (900 rpm
        // I4 firing rate = 30 Hz → 30 ms period).
        let env_of = |buf: &[f32]| -> Vec<f64> {
            let win = (SR * 0.050) as usize;
            let mut env = Vec::with_capacity(buf.len() / win);
            for chunk in buf.chunks(win) {
                let rms = (chunk.iter().map(|&s| (s as f64).powi(2)).sum::<f64>()
                    / chunk.len() as f64)
                    .sqrt();
                env.push(rms);
            }
            env
        };
        let off_env = env_of(&off_buf);
        let on_env = env_of(&on_buf);
        let stats = |v: &[f64]| -> (f64, f64) {
            let mean = v.iter().sum::<f64>() / v.len() as f64;
            let var = v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / v.len() as f64;
            (mean, var.sqrt())
        };
        let (off_mean, off_std) = stats(&off_env);
        let (on_mean, on_std) = stats(&on_env);
        let off_ratio = off_std / off_mean.max(1e-9);
        let on_ratio = on_std / on_mean.max(1e-9);
        // The AM-on signal should have visibly more envelope swing
        // than the AM-off signal. 1.5× is a conservative floor —
        // at m = 0.30 the expected on_ratio is ≈ 0.30/√2 ≈ 0.21
        // (sine RMS / mean) while off_ratio is just the residual
        // firing ripple and random drift, typically < 0.08.
        assert!(
            on_ratio > off_ratio * 1.5,
            "Phase 9: slow-AM failed to deepen envelope — off_ratio={off_ratio:.3} on_ratio={on_ratio:.3}"
        );
    }

    #[test]
    fn phase9_idle_hunt_lfo_wobbles_firing_rate() {
        // Phase 9 Change 3: the idle-hunting LFO must drift f_fire
        // at `idle_hunt_hz` by ±`idle_hunt_depth`. The cleanest
        // observable is the spread of *instantaneous* firing
        // periods — with the LFO off every period is exactly
        // `sample_rate / f_fire`, while with the LFO on
        // consecutive periods fluctuate by ±percent.
        //
        // The measurement must start from a known firing boundary
        // so the first "interval" is a full period — warm-up leaves
        // `firing_phase` at an arbitrary point inside the current
        // cycle, so starting measurement at i=0 gives a spurious
        // short first interval that dominates the variance. We
        // spin until we see the next firing, then count samples
        // between subsequent increments.
        let capture_intervals = |depth: f32| -> Vec<usize> {
            let mut cfg = IceConfig::i4_na();
            cfg.idle_hunt_depth = depth;
            cfg.freq_jitter_depth = 0.0;
            cfg.amp_jitter_depth = 0.0;
            cfg.amp_jitter_ar1_coef = 0.0;
            cfg.slow_am_depth = 0.0;
            let mut synth = IceAdditiveSynth::new(cfg, SR);
            let rpm = 900.0;
            // Phase 9 (revised): wait for the idle-mod gate to open.
            // 1.5 s covers the ~0.5 s stable-timer fill plus the
            // ~0.45 s gate crossfade with margin.
            for _ in 0..((SR * 1.5) as usize) {
                synth.tick(rpm, 0.0);
            }
            // Sync to the next firing boundary.
            let start_firings = synth.total_firings();
            loop {
                synth.tick(rpm, 0.0);
                if synth.total_firings() > start_firings {
                    break;
                }
            }
            // Now count samples between successive firings.
            let want = 120_usize;
            let mut intervals = Vec::with_capacity(want);
            let mut samples_since = 0_usize;
            let mut prev_firings = synth.total_firings();
            while intervals.len() < want {
                synth.tick(rpm, 0.0);
                samples_since += 1;
                let f = synth.total_firings();
                if f != prev_firings {
                    intervals.push(samples_since);
                    samples_since = 0;
                    prev_firings = f;
                }
            }
            intervals
        };
        let flat = capture_intervals(0.0);
        let hunted = capture_intervals(0.025);
        let stdev = |v: &[usize]| -> f64 {
            let mean = v.iter().map(|x| *x as f64).sum::<f64>() / v.len() as f64;
            (v.iter().map(|x| (*x as f64 - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
        };
        let flat_std = stdev(&flat);
        let hunt_std = stdev(&hunted);
        // At 900 rpm I4 → f_fire = 60 Hz → 800-sample period at
        // 48 kHz. With the LFO off, intervals sit within ±1 sample
        // of 800 (integer quantisation from the phase wrap), so
        // `flat_std` should be well under 1. With the LFO on at
        // ±2.5% rpm, intervals swing by ±20 samples, and the 0.7 Hz
        // LFO period (≈ 1.4 s) covers at least one full cycle
        // across the 120-firing capture, so `hunt_std` should be at
        // least ~10.
        assert!(
            flat_std < 2.0,
            "Phase 9: flat firing-interval stdev should be ≈0, got {flat_std:.2}"
        );
        assert!(
            hunt_std > 8.0 && hunt_std > flat_std * 5.0,
            "Phase 9: idle-hunt LFO failed to broaden firing-interval spread \
             (flat={flat_std:.2} hunted={hunt_std:.2})"
        );
    }

    #[test]
    fn phase9_ar1_amp_jitter_produces_engine_cycle_autocorrelation() {
        // Phase 9 Change 3: switching the per-firing amp jitter from
        // iid to AR(1) per-cylinder must produce a positive peak in
        // the cycle-scale autocorrelation of the per-firing peak
        // amplitude sequence. Concretely: strip every voice except
        // the harmonic stack + pulse envelope, then measure the
        // lag-n_cyl autocorrelation of the per-firing peak series
        // with ρ = 0 (iid baseline) vs ρ = 0.8 (strong AR(1)).
        // The AR(1) version should have a clearly higher lag-n_cyl
        // autocorrelation because each cylinder's amp state drifts
        // slowly rather than jumping randomly each firing.
        let per_firing_peaks = |rho: f32| -> Vec<f32> {
            let mut cfg = IceConfig::i4_na();
            cfg.intake_mix = 0.0;
            cfg.mech_mix = 0.0;
            cfg.combustion_noise_mix = 0.0;
            cfg.pulse_burst_mix = 0.0;
            cfg.injector_click_mix = 0.0;
            cfg.exhaust_wet = 0.0;
            cfg.body_pink_excite_mix = 0.0;
            cfg.crackle_level = 0.0;
            cfg.idle_hunt_depth = 0.0;
            cfg.slow_am_depth = 0.0;
            cfg.freq_jitter_depth = 0.0;
            cfg.amp_jitter_depth = 0.10;
            cfg.amp_jitter_ar1_coef = rho;
            cfg.waveshaper_asymmetry = 0.0;
            // The safety-net limiter at threshold 1.62 would clamp
            // every firing peak to a constant, nullifying any
            // cyl_amp_mult variation. Disable it here — the test
            // measures the autocorrelation of per-firing peaks,
            // which requires the jitter to actually modulate the
            // output level.
            cfg.limiter_threshold = 1_000_000.0;
            for a in cfg.half_order_amplitudes.iter_mut() {
                *a = 0.0;
            }
            // Single harmonic so the per-firing peak is a clean
            // function of cyl_amp_mult · cyl_bias.
            for a in cfg.harmonic_amplitudes.iter_mut() {
                *a = 0.0;
            }
            cfg.harmonic_amplitudes[0] = 1.0;
            let mut synth = IceAdditiveSynth::new(cfg, SR);
            // Warm up past the AR(1) ramp-in.
            for _ in 0..(SR as usize / 2) {
                synth.tick(1200.0, WOT);
            }
            // Chunk by firing period (I4 1200 rpm → 1200 samples) and
            // record the peak of each chunk.
            let firings = 128_usize;
            let period = 1200_usize;
            let mut peaks = Vec::with_capacity(firings);
            for _ in 0..firings {
                let buf: Vec<f32> = (0..period).map(|_| synth.tick(1200.0, WOT)).collect();
                let peak = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
                peaks.push(peak);
            }
            peaks
        };
        let autocorr_lag = |v: &[f32], lag: usize| -> f64 {
            let mean = v.iter().map(|x| *x as f64).sum::<f64>() / v.len() as f64;
            let centred: Vec<f64> = v.iter().map(|x| *x as f64 - mean).collect();
            let var = centred.iter().map(|x| x * x).sum::<f64>() / centred.len() as f64;
            let num = (lag..centred.len())
                .map(|i| centred[i] * centred[i - lag])
                .sum::<f64>()
                / (centred.len() - lag) as f64;
            num / var.max(1e-12)
        };
        let iid = per_firing_peaks(0.0);
        let ar1 = per_firing_peaks(0.85);
        // At n_cyl = 4 the per-firing series is `cyl0 cyl1 cyl2 cyl3
        // cyl0 cyl1 …`. Each cylinder's AR(1) state is independent
        // of the others, so the lag-4 autocorrelation is exactly
        // the AR(1) one-step coefficient (≈ 0.85 at ρ = 0.85). The
        // iid baseline has lag-4 autocorrelation ≈ 0 plus a small
        // residue from the fixed `cyl_bias` pattern that repeats
        // every 4 firings — this residue is identical in both
        // series, so it cancels in the comparison below.
        let iid_ac = autocorr_lag(&iid, 4);
        let ar1_ac = autocorr_lag(&ar1, 4);
        assert!(
            ar1_ac > iid_ac + 0.20,
            "Phase 9: AR(1) jitter failed to lift cycle-scale autocorrelation \
             (iid={iid_ac:.3} ar1={ar1_ac:.3})"
        );
    }

    #[test]
    fn phase9_idle_gate_silences_macro_modulation_outside_idle() {
        // Phase 9 (revised) Change: the idle-mod gate must close the
        // slow-AM and idle-hunt LFOs whenever the synth is not in a
        // stable idle state. Compare the normalized envelope
        // variation of the output at (a) stable idle (900 rpm,
        // load 0) vs (b) cruising (3000 rpm, load 0.5) using the
        // *same* config. If the gate works, (a) shows visible 2.5
        // Hz AM envelope drift while (b) is effectively flat.
        let measure_env_ratio = |rpm: f32, load: f32| -> f64 {
            let cfg = IceConfig::i4_na();
            let mut synth = IceAdditiveSynth::new(cfg, SR);
            // Warm up 2 s so the idle detector and limiter both
            // reach steady state.
            for _ in 0..((SR * 2.0) as usize) {
                synth.tick(rpm, load);
            }
            let n = (SR * 2.0) as usize;
            let buf: Vec<f32> = (0..n).map(|_| synth.tick(rpm, load)).collect();
            let win = (SR * 0.050) as usize;
            let env: Vec<f64> = buf
                .chunks(win)
                .map(|chunk| {
                    (chunk.iter().map(|&s| (s as f64).powi(2)).sum::<f64>()
                        / chunk.len() as f64)
                        .sqrt()
                })
                .collect();
            let mean = env.iter().sum::<f64>() / env.len() as f64;
            let var = env.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / env.len() as f64;
            var.sqrt() / mean.max(1e-9)
        };
        let idle = measure_env_ratio(900.0, 0.0);
        let cruise = measure_env_ratio(3000.0, 0.5);
        // At idle with gate open, the slow-AM LFO of m = 0.13
        // gives envelope ratio ≈ 0.13 / √2 ≈ 0.09 on top of
        // whatever baseline the firing ripple contributes. At
        // cruise the gate is fully closed and the ratio should
        // collapse to pure firing-ripple levels (< 0.03 typical).
        // 1.6× margin catches any leakage through the gate without
        // being over-sensitive to noise.
        assert!(
            idle > cruise * 1.6,
            "Phase 9 (revised): idle gate failed to suppress AM at cruise — \
             idle_ratio={idle:.3} cruise_ratio={cruise:.3}"
        );
    }

    // ---- Phase 10: modal harmonic bank --------------------------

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
        fn goertzel(x: &[f32], f: f32, sr: f32) -> f32 {
            let w = std::f32::consts::TAU * f / sr;
            let coeff = 2.0 * w.cos();
            let mut s1 = 0.0_f32;
            let mut s2 = 0.0_f32;
            for &sample in x {
                let s0 = sample + coeff * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            (s1 * s1 + s2 * s2 - coeff * s1 * s2).sqrt()
        }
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

    /// With `use_modal_harmonic_bank = true`, the integer harmonic
    /// content of the tick output must still peak at the expected
    /// `k × f_fire` frequencies. Catches wiring errors (impulse not
    /// routed, control-rate update off, wrong bank indexing, etc.)
    #[test]
    fn modal_harmonic_bank_peaks_at_integer_firing_harmonics() {
        let mut cfg = IceConfig::i4_na();
        cfg.use_modal_harmonic_bank = true;
        // Kill every voice that would contaminate Goertzel bins
        // near f_fire / 2·f_fire: noise voices, body bank, exhaust
        // chain, and — crucially — the half-order sine path, which
        // deliberately places strong peaks at 0.5/1.5/2.5/3.5·f
        // and would drown the integer bands we want to measure.
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.injector_click_mix = 0.0;
        cfg.body_bank_gain = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.half_order_amplitudes = Vec::new();

        let mut synth = IceAdditiveSynth::new(cfg.clone(), SR);
        let rpm = 2400.0_f32;
        let f_fire = cfg.cylinders as f32 * rpm / 120.0; // I4 @ 2400 = 80 Hz

        // Warm up — let the bank reach steady state (several firing
        // periods) and let control-rate retune tick in.
        for _ in 0..8192 {
            let _ = synth.tick(rpm, 0.8);
        }

        // Capture a batch for analysis.
        let n = 16_384_usize;
        let mut buf = Vec::with_capacity(n);
        for _ in 0..n {
            buf.push(synth.tick(rpm, 0.8));
        }

        fn goertzel(x: &[f32], f: f32, sr: f32) -> f32 {
            let w = std::f32::consts::TAU * f / sr;
            let coeff = 2.0 * w.cos();
            let mut s1 = 0.0_f32;
            let mut s2 = 0.0_f32;
            for &sample in x {
                let s0 = sample + coeff * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            (s1 * s1 + s2 * s2 - coeff * s1 * s2).sqrt()
        }

        // Energy at f_fire and 2·f_fire should clearly exceed
        // energy at an off-grid reference (1.7·f_fire is between
        // 1.5 and 2 but not on any half-integer).
        let at_1 = goertzel(&buf, f_fire, SR);
        let at_2 = goertzel(&buf, 2.0 * f_fire, SR);
        let at_off = goertzel(&buf, 1.7 * f_fire, SR);

        assert!(
            at_1 > at_off * 2.0,
            "modal bank: f_fire peak not dominant: at_f={at_1:.3} at_1.7f={at_off:.3}"
        );
        assert!(
            at_2 > at_off * 1.5,
            "modal bank: 2·f_fire peak not dominant: at_2f={at_2:.3} at_1.7f={at_off:.3}"
        );
        // Sanity: overall output must be finite and non-trivial.
        let rms = (buf.iter().map(|x| x * x).sum::<f32>() / buf.len() as f32).sqrt();
        assert!(rms.is_finite() && rms > 1e-4, "modal bank produced silence or NaN: rms={rms}");
    }

    /// Flipping the A/B toggle must not change the struct layout or
    /// crash the synth at RPM sweeps — guards against the double-
    /// envelope bug (`e_phase` multiplied into the modal branch)
    /// and against control-rate retune instability over a 200–7000
    /// RPM sweep.
    #[test]
    fn modal_harmonic_bank_is_finite_and_audible_across_rpm_sweep() {
        let mut cfg = IceConfig::i4_na();
        cfg.use_modal_harmonic_bank = true;
        let mut synth = IceAdditiveSynth::new(cfg, SR);

        let total = (SR as usize) * 2; // 2 seconds
        let mut peak = 0.0_f32;
        let mut rms_acc = 0.0_f64;
        for i in 0..total {
            let t = i as f32 / SR;
            // Linear sweep 800 → 6000 RPM over 2 s.
            let rpm = 800.0 + (6000.0 - 800.0) * (t / 2.0);
            let out = synth.tick(rpm, 0.7);
            assert!(out.is_finite(), "non-finite sample at i={i}, rpm={rpm}");
            peak = peak.max(out.abs());
            rms_acc += (out as f64) * (out as f64);
        }
        let rms = (rms_acc / total as f64).sqrt() as f32;
        assert!(peak < 4.0, "modal bank peak exploded: {peak}");
        // Catches the double-envelope bug (modal_sum × e_phase)
        // which silences the bank to < 1e-3.
        assert!(
            rms > 1e-2,
            "modal bank output too quiet — likely double-envelope bug: rms={rms}"
        );
    }
}
