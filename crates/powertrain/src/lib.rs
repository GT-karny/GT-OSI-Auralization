//! Powertrain sound source models.
//!
//! Phase 4 scope: pulse-train based ICE additive synthesis. The firing
//! frequency `f_fire = cylinders × rpm / 120` is the fundamental of a
//! periodic combustion waveform; summing sine harmonics on top of that
//! phase yields the characteristic "engine drone" without resorting to
//! sample playback. A small amount of low-passed noise is mixed in for
//! mechanical grit, and the whole thing runs through `tanh()` for safe
//! soft-clipping before the engine's final gain.
//!
//! This is intentionally the minimum that produces something audibly
//! engine-coloured across idle → redline. Phase 5 layers exhaust-pipe
//! resonators, intake noise, and per-bank cross-plane burble on top.
//!
//! # Real-time contract
//!
//! All state is plain `f32`/`u32`/`u64` owned by the synth.
//! [`IceAdditiveSynth::tick`] does not allocate, lock, or make syscalls
//! and is safe to call from the audio callback thread.

use std::f32::consts::TAU;

/// Family of powertrain models. Currently only ICE 4-stroke is
/// implemented; EV will join in a later phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowertrainKind {
    Ice4Stroke,
}

/// Static configuration for a single ICE powertrain preset.
#[derive(Debug, Clone)]
pub struct IceConfig {
    pub kind: PowertrainKind,
    /// Number of cylinders. Combined with `rpm` this yields the
    /// fundamental firing frequency `cylinders × rpm / 120`.
    pub cylinders: u8,
    /// Idle RPM — informational lower bound for sweep generators.
    pub idle_rpm: f32,
    /// Redline RPM used to clamp `tick()`'s input.
    pub redline_rpm: f32,
    /// Amplitude of each harmonic of the firing frequency. Element `i`
    /// controls the amplitude of harmonic `i + 1` (so `[0] = f_fire`,
    /// `[1] = 2·f_fire`, and so on).
    pub harmonic_amplitudes: Vec<f32>,
    /// Amount of one-pole low-passed white noise mixed with the
    /// harmonic stack before soft-clipping. Range `[0.0, 1.0]`.
    pub noise_mix: f32,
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
            // Roughly sawtoothy timbre with extra weight on the low
            // harmonics; sum is ~2.8 so the pre-tanh peak saturates
            // gently rather than clipping hard.
            harmonic_amplitudes: vec![
                0.90, 0.60, 0.45, 0.32, 0.24, 0.18, 0.13, 0.10, 0.07, 0.05,
            ],
            noise_mix: 0.08,
            output_gain: 0.40,
        }
    }
}

/// Tiny xorshift32 PRNG for RT-safe cheap noise generation.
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

/// Pulse-train-driven ICE additive synthesizer.
///
/// Construct with [`IceAdditiveSynth::new`] and call
/// [`IceAdditiveSynth::tick`] once per output sample. The synth is mono;
/// spatialization happens in a later layer.
pub struct IceAdditiveSynth {
    cfg: IceConfig,
    inv_sample_rate: f32,

    /// Phase accumulator for the firing frequency, in `[0, TAU)`. One
    /// full revolution of this phase corresponds to one firing cycle.
    firing_phase: f32,

    noise_rng: XorShift32,
    noise_lp_state: f32,

    total_firings: u64,
}

impl IceAdditiveSynth {
    pub fn new(cfg: IceConfig, sample_rate: f32) -> Self {
        Self {
            cfg,
            inv_sample_rate: 1.0 / sample_rate,
            firing_phase: 0.0,
            noise_rng: XorShift32::new(0x9E37_79B9),
            noise_lp_state: 0.0,
            total_firings: 0,
        }
    }

    pub fn config(&self) -> &IceConfig {
        &self.cfg
    }

    /// Number of firing cycles completed since construction. Useful for
    /// correctness tests such as "I4 fires 4× per engine cycle".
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

        // Firing frequency: each cylinder fires once per two crank
        // revolutions, so for N cylinders at R rpm there are N·R/120
        // combustion events per second.
        let f_fire = self.cfg.cylinders as f32 * rpm / 120.0;

        // Phase accumulator for a single oscillator at `f_fire`. The
        // harmonic stack multiplies this phase by k for the k-th
        // harmonic, which is equivalent to running k oscillators in
        // lock-step without maintaining k separate phases.
        let dp = TAU * f_fire * self.inv_sample_rate;
        let mut phase = self.firing_phase + dp;
        if phase >= TAU {
            phase -= TAU;
            self.total_firings += 1;
        }
        self.firing_phase = phase;

        // Σ a_k · sin(k · phase) — the harmonic stack.
        let mut harmonic_sum = 0.0_f32;
        for (i, &amp) in self.cfg.harmonic_amplitudes.iter().enumerate() {
            let k = (i + 1) as f32;
            harmonic_sum += amp * (phase * k).sin();
        }

        // One-pole low-passed white noise for mechanical grit.
        let white = self.noise_rng.next_white();
        self.noise_lp_state = 0.93 * self.noise_lp_state + 0.07 * white;
        let noise = self.noise_lp_state * self.cfg.noise_mix;

        // Soft-clip the pre-gain mix so transient peaks never exceed
        // ±1.0, then apply the preset's output gain.
        let mixed = harmonic_sum + noise;
        mixed.tanh() * self.cfg.output_gain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    #[test]
    fn i4_preset_has_four_cylinders_and_ten_harmonics() {
        let cfg = IceConfig::i4_na();
        assert_eq!(cfg.cylinders, 4);
        assert_eq!(cfg.harmonic_amplitudes.len(), 10);
        assert!(cfg.harmonic_amplitudes[0] > cfg.harmonic_amplitudes[9]);
    }

    #[test]
    fn i4_fires_four_times_per_engine_cycle_at_3000_rpm() {
        // At 3000 rpm: rev/s = 50, engine cycles/s = 25,
        // one engine cycle = 1920 samples @ 48 kHz.
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        for _ in 0..1920 {
            synth.tick(3000.0); // warm up so we start at a known phase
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
        // cylinders × rpm / 120 = firings per second.
        // I4 at 6000 rpm → 200 firings/s.
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        let before = synth.total_firings();
        for _ in 0..SR as usize {
            synth.tick(6000.0);
        }
        let fired = synth.total_firings() - before;
        let expected = 200;
        let diff = (fired as i64 - expected as i64).abs();
        assert!(
            diff <= 1,
            "at 6000 rpm expected ~{expected} firings/s, got {fired}"
        );
    }

    #[test]
    fn engine_off_below_threshold_is_silent() {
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
        let samples = SR as usize; // 1 second
        let mut max_abs = 0.0_f32;
        let mut rms = 0.0_f64;
        for i in 0..samples {
            let t = i as f32 / SR;
            // Triangle ramp idle → redline → idle over 1 second.
            let tri = 1.0 - (t * 2.0 - 1.0).abs();
            let rpm = 800.0 + (7000.0 - 800.0) * tri;
            let s = synth.tick(rpm);
            assert!(s.is_finite(), "non-finite sample at frame {i}");
            max_abs = max_abs.max(s.abs());
            rms += (s as f64) * (s as f64);
        }
        rms = (rms / samples as f64).sqrt();
        // tanh() guarantees |mixed| ≤ 1 so |output| ≤ output_gain = 0.4.
        assert!(max_abs <= 0.4 + 1e-3, "peak output {max_abs} exceeds soft-clip ceiling");
        // Sanity floor: sweep should not be effectively silent.
        assert!(
            rms > 0.02,
            "RMS {rms:.4} is below the audibility sanity floor"
        );
    }
}
