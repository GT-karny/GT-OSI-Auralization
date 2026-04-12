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

    // ---- Phase 5: noise voices ----
    /// Low-pass cutoff of the intake-noise voice (Hz).
    pub intake_cutoff_hz: f32,
    pub intake_q: f32,
    /// Peak mix level of the intake voice (at redline).
    pub intake_mix: f32,
    /// High-pass cutoff of the mechanical/valvetrain voice (Hz).
    pub mech_cutoff_hz: f32,
    pub mech_q: f32,
    /// Peak mix level of the mechanical voice (at redline).
    pub mech_mix: f32,

    /// Final output gain applied after the `tanh()` soft clipper.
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
            harmonic_amplitudes: vec![
                0.90, 0.60, 0.45, 0.32, 0.24, 0.18, 0.13, 0.10, 0.07, 0.05,
            ],
            // Physical anchor: ~1.5 m exhaust pipe at ~350 m/s gives a
            // fundamental near c/(2L) ≈ 117 Hz.
            exhaust_fundamental_hz: 117.0,
            exhaust_feedback: 0.72,
            // A few cavity-style formants that sit above the comb fundamental.
            exhaust_formants: vec![
                (180.0, 7.0, 0.35),
                (340.0, 5.0, 0.22),
                (700.0, 4.0, 0.12),
            ],
            exhaust_wet: 0.65,
            // Intake — soft LP noise swelling with RPM.
            intake_cutoff_hz: 900.0,
            intake_q: 1.4,
            intake_mix: 0.22,
            // Mechanical — HP-filtered noise that really comes in near redline.
            mech_cutoff_hz: 3500.0,
            mech_q: 0.707,
            mech_mix: 0.10,
            output_gain: 0.40,
        }
    }
}

/// Pulse-train-driven ICE additive synthesizer with exhaust, intake,
/// and mechanical noise voices.
pub struct IceAdditiveSynth {
    cfg: IceConfig,
    inv_sample_rate: f32,

    firing_phase: f32,
    total_firings: u64,

    exhaust_comb: FeedbackComb,
    exhaust_formants: Vec<Biquad>,

    intake_rng: XorShift32,
    intake_lpf: Biquad,

    mech_rng: XorShift32,
    mech_hpf: Biquad,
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

        Self {
            cfg,
            inv_sample_rate: 1.0 / sample_rate,
            firing_phase: 0.0,
            total_firings: 0,
            exhaust_comb,
            exhaust_formants,
            intake_rng: XorShift32::new(0xBEEF_CAFE),
            intake_lpf,
            mech_rng: XorShift32::new(0xDEAD_F00D),
            mech_hpf,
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
    /// treated as "engine off" and produce silence.
    #[inline]
    pub fn tick(&mut self, rpm: f32) -> f32 {
        let rpm = rpm.clamp(0.0, self.cfg.redline_rpm);
        if rpm < 50.0 {
            return 0.0;
        }

        // ---- Harmonic stack over the firing frequency ----
        let f_fire = self.cfg.cylinders as f32 * rpm / 120.0;
        let dp = TAU * f_fire * self.inv_sample_rate;
        let mut phase = self.firing_phase + dp;
        if phase >= TAU {
            phase -= TAU;
            self.total_firings += 1;
        }
        self.firing_phase = phase;

        let mut harmonic_sum = 0.0_f32;
        for (i, &amp) in self.cfg.harmonic_amplitudes.iter().enumerate() {
            let k = (i + 1) as f32;
            harmonic_sum += amp * (phase * k).sin();
        }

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
        let body = harmonic_sum * (1.0 - wet) + exhaust_out * wet;

        // ---- Normalized engine-speed scaling for noise voices ----
        let span = (self.cfg.redline_rpm - self.cfg.idle_rpm).max(1.0);
        let rpm_norm = ((rpm - self.cfg.idle_rpm) / span).clamp(0.0, 1.0);

        // Intake: soft LP noise, roughly sqrt-swept with RPM so it is
        // already audible at idle.
        let intake_white = self.intake_rng.next_white();
        let intake_lp = self.intake_lpf.process(intake_white);
        let intake_level = self.cfg.intake_mix * (0.30 + 0.70 * rpm_norm.sqrt());
        let intake = intake_lp * intake_level;

        // Mechanical / valvetrain: HP noise, strongly weighted toward
        // high RPM where tick/clatter dominates.
        let mech_white = self.mech_rng.next_white();
        let mech_hp = self.mech_hpf.process(mech_white);
        let mech_level = self.cfg.mech_mix * (0.10 + 0.90 * rpm_norm * rpm_norm);
        let mech = mech_hp * mech_level;

        // ---- Mix, soft-clip, final gain ----
        let mixed = body + intake + mech;
        mixed.tanh() * self.cfg.output_gain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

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
    }

    #[test]
    fn i4_fires_four_times_per_engine_cycle_at_3000_rpm() {
        // At 3000 rpm: rev/s = 50, engine cycles/s = 25,
        // one engine cycle = 1920 samples @ 48 kHz.
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        for _ in 0..1920 {
            synth.tick(3000.0); // warm up
        }
        let before = synth.total_firings();
        for _ in 0..1920 {
            synth.tick(3000.0);
        }
        let delta = synth.total_firings() - before;
        assert_eq!(delta, 4, "I4 should fire 4× per engine cycle");
    }

    #[test]
    fn firings_scale_linearly_with_rpm_over_one_second() {
        // cylinders × rpm / 120 firings/s. I4 at 6000 rpm → 200 firings/s.
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        let before = synth.total_firings();
        for _ in 0..SR as usize {
            synth.tick(6000.0);
        }
        let fired = synth.total_firings() - before;
        let diff = (fired as i64 - 200).abs();
        assert!(diff <= 1, "at 6000 rpm expected ~200 firings/s, got {fired}");
    }

    #[test]
    fn engine_off_below_threshold_is_silent_from_fresh_state() {
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        for _ in 0..SR as usize {
            let s = synth.tick(10.0);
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
            let s = synth.tick(rpm);
            assert!(s.is_finite(), "non-finite sample at frame {i}");
            max_abs = max_abs.max(s.abs());
            rms += (s as f64) * (s as f64);
        }
        rms = (rms / samples as f64).sqrt();
        // tanh() guarantees |mixed| ≤ 1 so |output| ≤ output_gain = 0.4.
        assert!(
            max_abs <= 0.4 + 1e-3,
            "peak output {max_abs} exceeds soft-clip ceiling"
        );
        // Sanity floor: sweep should be clearly audible.
        assert!(rms > 0.04, "RMS {rms:.4} is below the audibility floor");
    }

    #[test]
    fn exhaust_chain_meaningfully_changes_output_vs_dry_harmonic_stack() {
        // Build two identical configs but disable the effects chain in
        // one of them by setting exhaust_wet to 0 and zeroing the noise
        // voices. At a fixed RPM the two synths should produce clearly
        // different waveforms while both remaining audible — the
        // effects path does not necessarily raise RMS (the comb /
        // formants introduce phase shifts that can lower peaks, making
        // the final tanh() clip less aggressively), but it must
        // audibly change the signal.
        let wet_cfg = IceConfig::i4_na();
        let mut dry_cfg = IceConfig::i4_na();
        dry_cfg.exhaust_wet = 0.0;
        dry_cfg.intake_mix = 0.0;
        dry_cfg.mech_mix = 0.0;

        let mut wet = IceAdditiveSynth::new(wet_cfg, SR);
        let mut dry = IceAdditiveSynth::new(dry_cfg, SR);

        // Warm up both so the comb buffer fills.
        let warmup = (SR * 0.5) as usize;
        for _ in 0..warmup {
            wet.tick(3000.0);
            dry.tick(3000.0);
        }

        let samples = (SR * 0.5) as usize;
        let (mut wet_sq, mut dry_sq, mut diff_sq) = (0.0_f64, 0.0_f64, 0.0_f64);
        for _ in 0..samples {
            let w = wet.tick(3000.0) as f64;
            let d = dry.tick(3000.0) as f64;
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
        // audibility floor used elsewhere). Phase-heavy effects can
        // leave total RMS close to the dry value, but the waveform
        // itself must differ — this is what actually proves the
        // exhaust/noise chain is running.
        assert!(
            diff_rms > 0.04,
            "effects chain barely alters output: diff_rms={diff_rms:.4} wet_rms={wet_rms:.4} dry_rms={dry_rms:.4}"
        );
    }
}
