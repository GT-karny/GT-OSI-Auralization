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
//! # Real-time contract
//!
//! All allocation happens in [`IceAdditiveSynth::new`]. `tick` is a pure
//! RT hot path: no `Vec` growth, no locking, no syscalls, no tracing.

use std::f32::consts::TAU;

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
    fn next_white(&mut self) -> f32 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        (x as f32 / u32::MAX as f32) * 2.0 - 1.0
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

    // ---- Phase 6a: load-dependent spectral tilt ----
    /// Per-harmonic rolloff applied at `load = 0`. Harmonic `k`
    /// (1-indexed) is multiplied by `brightness_floor^(k-1)` in the
    /// fully-off-throttle limit. Higher values → brighter idle/coast.
    /// Typical 0.55–0.75.
    pub brightness_floor: f32,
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

    // ---- Phase 6b: per-firing decay envelope ----
    /// Peak of the per-firing envelope that multiplies the harmonic
    /// stack. Each time the firing phase wraps, the envelope is
    /// re-armed to this value. Together with `firing_env_floor` and
    /// `firing_env_tau_s` this replaces the previous continuous-sine
    /// behaviour with an impulsive pulse-train character: at low RPM
    /// the envelope decays all the way to the floor between firings
    /// ("chuff chuff"); at high RPM it barely decays at all and the
    /// harmonic stack melts into a smooth drone. This is the
    /// single largest "stop sounding like an organ" improvement.
    pub firing_env_peak: f32,
    /// Floor that the envelope decays toward between firings. Keep
    /// above zero so the harmonic stack never drops to silence
    /// mid-cycle. Typical 0.7–0.85.
    pub firing_env_floor: f32,
    /// Exponential decay time constant in seconds. Independent of
    /// RPM (absolute time): ~8 ms gives a pronounced chuff at idle
    /// and smooth blending above ~4000 rpm for a 4-cyl.
    pub firing_env_tau_s: f32,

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
    /// High-pass cutoff of the mechanical/valvetrain voice (Hz).
    pub mech_cutoff_hz: f32,
    pub mech_q: f32,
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

    // ---- Phase 6c: asymmetric final soft clipper ----
    /// Asymmetry of the final soft-clipper, in `[0.0, 0.5]`. At `0.0`
    /// the clipper is pure symmetric `tanh`. Higher values compress
    /// the positive half harder, producing even-harmonic content
    /// (2·f, 4·f, …) on top of the usual odd-harmonic distortion —
    /// the "growl" a real engine adds on top of its "whine".
    /// ~0.15 is subtle and tasteful, ~0.30 is overtly growly.
    pub waveshaper_asymmetry: f32,

    /// Final output gain applied after the soft clipper.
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
            // Amplitudes are deliberately small enough that the
            // internal pre-`tanh` body signal stays in the gently
            // saturating region even when the firing envelope peaks
            // at `firing_env_peak`. If these sum to much more than
            // ~1.2 the tanh flattens the pulse-train character we
            // worked so hard to introduce.
            harmonic_amplitudes: vec![
                0.36, 0.24, 0.18, 0.13, 0.10, 0.07, 0.05, 0.04, 0.03, 0.02,
            ],
            // Sub-integer orders fill the 30–350 Hz body region
            // between the integer firing harmonics. For I4 the
            // loudest entry is the 1.5 order — this is the 3rd
            // crank order and is strongly present in real I4
            // measurements. k = 0.5, 1.5, 2.5, 3.5 of f_fire.
            half_order_amplitudes: vec![0.06, 0.14, 0.10, 0.07],
            // Off-throttle, harmonic k attenuates by ~0.68^(k-1): k=1
            // stays at 1.0, k=5 drops to ~0.22, k=10 to ~0.04. This
            // gives a subdued idle that opens up noticeably on load.
            brightness_floor: 0.68,
            harmonic_level_floor: 0.45,
            // CCV anchor: gasoline engines typically show 1–3% COV of
            // IMEP; a ±1.2% frequency and ±6% amplitude jitter lands
            // firmly in the audible-roughness range without blurring
            // the firing pitch.
            freq_jitter_depth: 0.012,
            amp_jitter_depth: 0.06,
            // Pulse-train envelope: peak 2.0 → floor 0.55 over ~6 ms.
            // At 800 rpm idle (37.5 ms cycle) exp(-37.5/6) ≈ 0.002
            // so the envelope settles fully to the floor between
            // firings (unmistakable chuff). At 6000 rpm (5 ms cycle)
            // exp(-5/6) ≈ 0.435 of the peak-to-floor gap remains, so
            // cycles smear into a smooth high-RPM drone. Peak-to-
            // floor dynamic range is ~3.6× which is well inside the
            // pre-`tanh` headroom left by `harmonic_amplitudes` and
            // the asymmetric soft-clipper below.
            firing_env_peak: 2.0,
            firing_env_floor: 0.55,
            firing_env_tau_s: 0.006,
            // Physical anchor: ~1.5 m exhaust pipe at ~350 m/s gives a
            // fundamental near c/(2L) ≈ 117 Hz. Feedback held modest
            // (0.55 → Q ≈ 2.2) so the comb rings for only ~5 ms after
            // each firing — any longer and the residual ringing beats
            // audibly with the sweeping harmonic stack.
            exhaust_fundamental_hz: 117.0,
            exhaust_feedback: 0.55,
            // Exhaust formants, broadened from an earlier Q=7/5/4
            // set: the narrower band caused each formant to ring
            // for ~40 ms, which beat audibly with the sweeping
            // harmonic stack and produced the "ウネウネ" wawa
            // artifact. Q=2.5/2.0/1.5 keeps the exhaust "cupped"
            // colour while dropping the ringing time under ~5 ms
            // so it dies before the next firing event can excite
            // it from a noticeably different frequency.
            exhaust_formants: vec![
                (180.0, 2.5, 0.35),
                (340.0, 2.0, 0.22),
                (700.0, 1.5, 0.12),
            ],
            exhaust_wet: 0.65,
            // Intake — pink-noise LP that swells with RPM and load.
            intake_cutoff_hz: 900.0,
            intake_q: 1.4,
            intake_mix: 0.22,
            // Mechanical — HP-filtered noise that really comes in near redline.
            mech_cutoff_hz: 3500.0,
            mech_q: 0.707,
            mech_mix: 0.10,
            // Combustion-noise "roar": broadband energy centred in the
            // 1 kHz–2 kHz region that tracks throttle with a fast
            // attack and slower release. This is the band the Acta
            // Acustica 2023 EV auralisation paper identifies as the
            // dominant perceptual marker of on-load vs off-load.
            combustion_noise_center_hz: 1200.0,
            combustion_noise_q: 0.7,
            combustion_noise_mix: 0.22,
            combustion_attack_s: 0.035,
            combustion_release_s: 0.28,
            // Per-firing pulse burst: a ~1.5 ms band-passed noise
            // blip retriggered every firing boundary. Gives each
            // cycle a distinct "pop" the pure-sine stack cannot
            // produce on its own — this is the direct pulse-train
            // excitation path recommended by Farnell, the Acta
            // Acustica 2023 paper, and the DasEtwas/enginesound
            // reference implementation.
            pulse_burst_center_hz: 1500.0,
            pulse_burst_q: 1.6,
            pulse_burst_tau_s: 0.0015,
            pulse_burst_mix: 0.35,
            // Mildly asymmetric final clipper: positive half is
            // compressed 15 % harder, producing even harmonics.
            waveshaper_asymmetry: 0.15,
            // Raised from the old 0.40 to compensate for the lower
            // pre-`tanh` harmonic amplitudes above. At an internal
            // peak of ~1.9 (harmonic stack + envelope 2.0 + noise
            // voices + burst) `tanh(1.9 · 1.15) ≈ 0.978`, so this
            // gives a final peak of ~0.54 — still under the ceiling
            // asserted by `output_is_finite_and_bounded_…`.
            output_gain: 0.55,
        }
    }
}

/// Pulse-train-driven ICE additive synthesizer with exhaust, intake,
/// mechanical, and load-tracked combustion noise voices.
pub struct IceAdditiveSynth {
    cfg: IceConfig,
    inv_sample_rate: f32,

    firing_phase: f32,
    total_firings: u64,

    // Per-firing jitter — resampled on each firing-phase wrap and held
    // constant until the next wrap. `cycle_freq_mult` scales the phase
    // increment so the cycle is stretched/compressed slightly, and
    // `cycle_amp_mult` scales the harmonic-stack amplitude.
    jitter_rng: XorShift32,
    cycle_freq_mult: f32,
    cycle_amp_mult: f32,

    // Per-firing exponential decay envelope that multiplies the
    // harmonic stack. Re-armed to `firing_env_peak` at each firing
    // boundary, decays toward `firing_env_floor` with the precomputed
    // per-sample `firing_env_decay_coef` (= exp(-1 / (tau * sr))).
    firing_env: f32,
    firing_env_decay_coef: f32,

    // Sub-integer-order phase accumulator running at `f_fire / 2`.
    // Driving the half-order bank from its own accumulator (rather
    // than reusing `firing_phase * 0.5`) is necessary because a
    // rectified half-sine would have the wrong spectrum.
    half_phase: f32,

    // Per-firing combustion-pulse burst: a band-passed noise source
    // gated by a very fast exponential envelope that is re-armed to
    // 1.0 at every firing boundary.
    pulse_burst_env: f32,
    pulse_burst_decay_coef: f32,
    pulse_burst_rng: XorShift32,
    pulse_burst_bp: Biquad,

    exhaust_comb: FeedbackComb,
    exhaust_formants: Vec<Biquad>,

    intake_pink: PinkNoise,
    intake_lpf: Biquad,

    mech_rng: XorShift32,
    mech_hpf: Biquad,

    combustion_rng: XorShift32,
    combustion_bp: Biquad,
    combustion_env: AttackReleaseEnv,
}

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

        let intake_lpf = Biquad::lowpass(cfg.intake_cutoff_hz, cfg.intake_q, sample_rate);
        let mech_hpf = Biquad::highpass(cfg.mech_cutoff_hz, cfg.mech_q, sample_rate);
        let combustion_bp = Biquad::bandpass_0db(
            cfg.combustion_noise_center_hz,
            cfg.combustion_noise_q,
            sample_rate,
        );
        let combustion_env =
            AttackReleaseEnv::new(cfg.combustion_attack_s, cfg.combustion_release_s, sample_rate);

        // Per-sample decay coefficient for the firing envelope. Using
        // `exp(-1 / (tau_s * sr))` so the envelope reaches `1/e` of
        // the peak-to-floor gap after `tau_s` seconds, regardless of
        // sample rate. RPM is not part of the coefficient — short
        // (absolute) tau lets the envelope finish decaying between
        // widely-spaced idle firings but barely move between tightly-
        // spaced redline firings.
        let firing_env_tau_samples = (cfg.firing_env_tau_s * sample_rate).max(1.0);
        let firing_env_decay_coef = (-1.0 / firing_env_tau_samples).exp();

        // Same pattern for the much faster per-firing pulse burst.
        let pulse_burst_tau_samples = (cfg.pulse_burst_tau_s * sample_rate).max(1.0);
        let pulse_burst_decay_coef = (-1.0 / pulse_burst_tau_samples).exp();
        let pulse_burst_bp = Biquad::bandpass_0db(
            cfg.pulse_burst_center_hz,
            cfg.pulse_burst_q,
            sample_rate,
        );

        Self {
            cfg,
            inv_sample_rate: 1.0 / sample_rate,
            firing_phase: 0.0,
            total_firings: 0,
            jitter_rng: XorShift32::new(0x7717_11CE),
            cycle_freq_mult: 1.0,
            cycle_amp_mult: 1.0,
            firing_env: 0.0,
            firing_env_decay_coef,
            half_phase: 0.0,
            pulse_burst_env: 0.0,
            pulse_burst_decay_coef,
            pulse_burst_rng: XorShift32::new(0x9A55_9A55),
            pulse_burst_bp,
            exhaust_comb,
            exhaust_formants,
            intake_pink: PinkNoise::new(0xBEEF_CAFE),
            intake_lpf,
            mech_rng: XorShift32::new(0xDEAD_F00D),
            mech_hpf,
            combustion_rng: XorShift32::new(0xC0FF_EE5E),
            combustion_bp,
            combustion_env,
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

        // ---- Harmonic stack over the firing frequency, with per-cycle jitter ----
        let f_fire = self.cfg.cylinders as f32 * rpm / 120.0;
        let dp = TAU * f_fire * self.inv_sample_rate * self.cycle_freq_mult;
        let mut phase = self.firing_phase + dp;
        if phase >= TAU {
            phase -= TAU;
            self.total_firings += 1;
            // Resample cycle jitter at each firing boundary.
            let jf = self.jitter_rng.next_white();
            self.cycle_freq_mult = 1.0 + jf * self.cfg.freq_jitter_depth;
            let ja = self.jitter_rng.next_white();
            self.cycle_amp_mult = 1.0 + ja * self.cfg.amp_jitter_depth;
            // Re-arm the per-firing decay envelope to its peak so the
            // next cycle opens with an impulsive burst.
            self.firing_env = self.cfg.firing_env_peak;
            // Re-arm the per-firing combustion-pulse burst envelope.
            self.pulse_burst_env = 1.0;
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

        // Decay the firing envelope toward its floor. This is a
        // one-pole IIR of the form `y = floor + (y - floor) * coef`
        // with the coefficient precomputed in `new`.
        let env_floor = self.cfg.firing_env_floor;
        self.firing_env = env_floor + (self.firing_env - env_floor) * self.firing_env_decay_coef;

        // Load-dependent per-harmonic tilt: at load=0, harmonic k is
        // multiplied by `brightness_floor^(k-1)`; at load=1 the tilt
        // is identity. Blended linearly in `load`.
        let floor = self.cfg.brightness_floor.clamp(0.0, 1.0);
        let mut tilt = 1.0_f32;
        let mut harmonic_sum = 0.0_f32;
        for (i, &amp) in self.cfg.harmonic_amplitudes.iter().enumerate() {
            let k = (i + 1) as f32;
            let blend = tilt + (1.0 - tilt) * load;
            harmonic_sum += amp * blend * (phase * k).sin();
            tilt *= floor;
        }

        // Sub-integer orders — (2*i + 1)/2 × f_fire. Drives the
        // 30–350 Hz "engine body" region that integer-only stacks
        // leave empty. Brightness tilt is approximated by pairing
        // each half-order with the nearest integer-harmonic index
        // (i.e. half index = i + 1 → same attenuation as harmonic
        // number i + 1 in the integer bank above).
        for (i, &amp) in self.cfg.half_order_amplitudes.iter().enumerate() {
            let k = (2 * i + 1) as f32;
            let tilt_k = floor.powi(i as i32);
            let blend = tilt_k + (1.0 - tilt_k) * load;
            harmonic_sum += amp * blend * (self.half_phase * k).sin();
        }

        let level = self.cfg.harmonic_level_floor + (1.0 - self.cfg.harmonic_level_floor) * load;
        harmonic_sum *= level * self.cycle_amp_mult * self.firing_env;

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
        let mut body = harmonic_sum * (1.0 - wet) + exhaust_out * wet;

        // Per-firing combustion-pulse burst: band-passed white noise
        // gated by a ~1.5 ms exponential envelope, scaled by load so
        // off-throttle cylinders pop quieter. Added to `body` *after*
        // the exhaust chain so the comb filter does not smear the
        // impulsive envelope.
        let burst_white = self.pulse_burst_rng.next_white();
        let burst_bp = self.pulse_burst_bp.process(burst_white);
        let burst = burst_bp
            * self.pulse_burst_env
            * self.cfg.pulse_burst_mix
            * (0.30 + 0.70 * load);
        self.pulse_burst_env *= self.pulse_burst_decay_coef;
        body += burst;

        // ---- Normalized engine-speed scaling for noise voices ----
        let span = (self.cfg.redline_rpm - self.cfg.idle_rpm).max(1.0);
        let rpm_norm = ((rpm - self.cfg.idle_rpm) / span).clamp(0.0, 1.0);

        // Intake: pink-noise LP, swept with RPM and reined in off-throttle.
        let intake_pink = self.intake_pink.next();
        let intake_lp = self.intake_lpf.process(intake_pink);
        let intake_level = self.cfg.intake_mix
            * (0.20 + 0.80 * rpm_norm.sqrt())
            * (0.35 + 0.65 * load);
        let intake = intake_lp * intake_level;

        // Mechanical / valvetrain: HP white noise, strongly weighted
        // toward high RPM where tick/clatter dominates. Mostly
        // load-independent — valvetrain clatter keeps whirring.
        let mech_white = self.mech_rng.next_white();
        let mech_hp = self.mech_hpf.process(mech_white);
        let mech_level = self.cfg.mech_mix * (0.10 + 0.90 * rpm_norm * rpm_norm);
        let mech = mech_hp * mech_level;

        // Combustion roar: band-passed white noise gated by an
        // attack/release follower on (load × rpm_norm^0.5). The fast
        // attack produces the "immediate brightness" of a tip-in that
        // a pure-sine harmonic stack can never deliver on its own.
        let combustion_white = self.combustion_rng.next_white();
        let combustion_bp = self.combustion_bp.process(combustion_white);
        let combustion_target = load * (0.30 + 0.70 * rpm_norm.sqrt());
        let combustion_env = self.combustion_env.process(combustion_target);
        let combustion = combustion_bp * combustion_env * self.cfg.combustion_noise_mix;

        // ---- Mix, asymmetric soft-clip, final gain ----
        let mixed = body + intake + mech + combustion;
        asymmetric_tanh(mixed, self.cfg.waveshaper_asymmetry) * self.cfg.output_gain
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
        assert!(cfg.exhaust_fundamental_hz > 80.0 && cfg.exhaust_fundamental_hz < 200.0);
        assert!(cfg.exhaust_feedback > 0.0 && cfg.exhaust_feedback < 0.95);
        assert!(cfg.exhaust_wet > 0.0 && cfg.exhaust_wet <= 1.0);
        assert!(cfg.intake_mix > 0.0 && cfg.mech_mix > 0.0);
        assert!(cfg.brightness_floor > 0.0 && cfg.brightness_floor < 1.0);
        assert!(cfg.harmonic_level_floor > 0.0 && cfg.harmonic_level_floor < 1.0);
        assert!(cfg.freq_jitter_depth > 0.0 && cfg.freq_jitter_depth < 0.1);
        assert!(cfg.amp_jitter_depth > 0.0 && cfg.amp_jitter_depth < 0.3);
        assert!(cfg.combustion_noise_mix > 0.0);
        assert!(cfg.combustion_attack_s > 0.0 && cfg.combustion_attack_s < cfg.combustion_release_s);
        assert!(cfg.firing_env_peak > cfg.firing_env_floor);
        assert!(cfg.firing_env_floor > 0.0);
        assert!(cfg.firing_env_tau_s > 0.0 && cfg.firing_env_tau_s < 0.05);
        assert!(cfg.half_order_amplitudes.len() >= 3);
        assert!(cfg.pulse_burst_mix > 0.0);
        assert!(cfg.pulse_burst_tau_s > 0.0 && cfg.pulse_burst_tau_s < 0.005);
        assert!(cfg.waveshaper_asymmetry >= 0.0 && cfg.waveshaper_asymmetry <= 0.5);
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
        assert!(diff <= 2, "at 6000 rpm expected ~200 firings/s, got {fired}");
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
        // tanh() guarantees |mixed| ≤ 1 so |output| ≤ output_gain.
        let gain_ceiling = IceConfig::i4_na().output_gain;
        assert!(
            max_abs <= gain_ceiling + 1e-3,
            "peak output {max_abs} exceeds soft-clip ceiling {gain_ceiling}"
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
        let rms_coast = (coast_buf.iter().map(|&s| (s * s) as f64).sum::<f64>() / samples as f64).sqrt();
        let rms_wot = (wot_buf.iter().map(|&s| (s * s) as f64).sum::<f64>() / samples as f64).sqrt();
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
        let mut env =
            AttackReleaseEnv::new(0.035, 0.28, SR);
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

    #[test]
    fn default_preset_has_audible_firing_impulsiveness_at_idle() {
        // The previous test scales harmonic amplitudes down so the
        // final `tanh` is effectively linear — useful for *measuring*
        // the envelope's contribution but it doesn't tell us whether
        // a listener will hear it at default levels. This test runs
        // the full default preset at idle and requires that the peak
        // output is meaningfully above the RMS — i.e. the signal is
        // impulsive rather than an always-saturated drone. Compare
        // against a no-envelope reference built from the same preset.
        let mut on_cfg = IceConfig::i4_na();
        on_cfg.intake_mix = 0.0;
        on_cfg.mech_mix = 0.0;
        on_cfg.combustion_noise_mix = 0.0;
        let mut off_cfg = on_cfg.clone();
        off_cfg.firing_env_peak = 1.0;
        off_cfg.firing_env_floor = 1.0;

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
    fn firing_envelope_creates_impulsive_body_at_idle() {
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
        off_cfg.firing_env_peak = 1.0;
        off_cfg.firing_env_floor = 1.0;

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
        cfg.firing_env_peak = 1.0;
        cfg.firing_env_floor = 1.0;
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
        cfg.firing_env_peak = 1.0;
        cfg.firing_env_floor = 1.0;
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
        let samples: Vec<f32> = (0..(SR * 0.5) as usize).map(|_| synth.tick(rpm, WOT)).collect();

        let peak = samples.iter().fold(0.0_f32, |m, &s| m.max(s.abs()));
        let avg_abs: f64 = samples.iter().map(|s| s.abs() as f64).sum::<f64>() / samples.len() as f64;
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
}
