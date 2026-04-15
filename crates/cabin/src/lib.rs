//! Cabin transfer function and short-tail acoustics.
//!
//! Phase 7: given a mono engine-like input signal, apply:
//!
//! 1. A parametric EQ chain that colours the spectrum the way a car
//!    interior does — gentle bass boom around 100 Hz, a small mid
//!    scoop around 700 Hz, treble rolled off above ~6 kHz.
//! 2. A 4-line feedback delay network (FDN) reverb with short (≈100 ms)
//!    RT60 and per-line damping, mixed in at a few percent for "small
//!    reverberant box" flavour.
//! 3. A structural-transmission dry path: a low-pass copy of the input
//!    that bypasses the EQ and reverb, simulating low-frequency energy
//!    that reaches the driver through the chassis rather than the air.
//!
//! Everything is RT-safe: [`CabinFilter::new`] is the only allocation
//! site; [`CabinFilter::process`] is a branchless hot path suitable for
//! the audio callback.
//!
//! NOTE: the biquad type below is currently a local copy of the one in
//! `powertrain`. Once we add a `dsp-core` crate (the design doc has it
//! pencilled in) both consumers should migrate to the shared version.

use std::f32::consts::TAU;

// =====================================================================
// DSP primitives
// =====================================================================

/// Direct-form biquad (second-order IIR). Provides the filter types
/// used by the cabin transfer function.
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

    /// RBJ cookbook parametric peaking EQ.
    /// `gain_db` is positive to boost, negative to cut.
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

/// Simple circular delay line holding `N` samples. `read_write` returns
/// the oldest sample and stores a new one at the same slot before
/// advancing the write cursor.
#[derive(Debug)]
struct DelayLine {
    buffer: Box<[f32]>,
    idx: usize,
}

impl DelayLine {
    fn new(delay_samples: usize) -> Self {
        Self {
            buffer: vec![0.0; delay_samples.max(2)].into_boxed_slice(),
            idx: 0,
        }
    }

    #[inline]
    fn read(&self) -> f32 {
        self.buffer[self.idx]
    }

    #[inline]
    fn write_and_advance(&mut self, val: f32) {
        self.buffer[self.idx] = val;
        self.idx += 1;
        if self.idx >= self.buffer.len() {
            self.idx = 0;
        }
    }
}

/// First-order one-pole lowpass with a single filter state, used for
/// per-line damping inside the FDN reverb.
#[derive(Debug, Clone, Copy)]
struct OnePoleLpf {
    state: f32,
    /// Coefficient `alpha`: `y += (x - y) * alpha`.
    alpha: f32,
}

impl OnePoleLpf {
    fn new(cutoff_hz: f32, sample_rate: f32) -> Self {
        let cutoff = cutoff_hz.clamp(20.0, sample_rate * 0.45);
        // Standard RC one-pole: alpha = dt / (RC + dt)
        //                             = dt / (1/(2π·fc) + dt)
        let dt = 1.0 / sample_rate;
        let rc = 1.0 / (TAU * cutoff);
        let alpha = dt / (rc + dt);
        Self { state: 0.0, alpha }
    }

    #[inline]
    fn process(&mut self, input: f32) -> f32 {
        self.state += (input - self.state) * self.alpha;
        self.state
    }
}

/// 4-line feedback delay network reverb with a 4×4 Hadamard feedback
/// matrix and per-line damping. Tuned for small (cabin-sized) rooms.
#[derive(Debug)]
struct FdnReverb {
    delays: [DelayLine; 4],
    damping: [OnePoleLpf; 4],
    feedback: f32,
    input_gain: f32,
}

impl FdnReverb {
    fn new(delay_samples: [usize; 4], feedback: f32, damping_hz: f32, sample_rate: f32) -> Self {
        Self {
            delays: [
                DelayLine::new(delay_samples[0]),
                DelayLine::new(delay_samples[1]),
                DelayLine::new(delay_samples[2]),
                DelayLine::new(delay_samples[3]),
            ],
            damping: [
                OnePoleLpf::new(damping_hz, sample_rate),
                OnePoleLpf::new(damping_hz, sample_rate),
                OnePoleLpf::new(damping_hz, sample_rate),
                OnePoleLpf::new(damping_hz, sample_rate),
            ],
            feedback: feedback.clamp(0.0, 0.95),
            // 4-line orthonormal Hadamard injection keeps total input
            // energy roughly constant: input * 0.5 into each of 4 lines
            // gives total |x|² = |input|².
            input_gain: 0.5,
        }
    }

    #[inline]
    fn process(&mut self, input: f32) -> f32 {
        // Read the oldest sample from each delay line.
        let d0 = self.delays[0].read();
        let d1 = self.delays[1].read();
        let d2 = self.delays[2].read();
        let d3 = self.delays[3].read();

        // Apply per-line damping (air + surface absorption).
        let l0 = self.damping[0].process(d0);
        let l1 = self.damping[1].process(d1);
        let l2 = self.damping[2].process(d2);
        let l3 = self.damping[3].process(d3);

        // 4×4 Hadamard feedback matrix, scaled by 1/2 for unit norm.
        let h0 = (l0 + l1 + l2 + l3) * 0.5;
        let h1 = (l0 - l1 + l2 - l3) * 0.5;
        let h2 = (l0 + l1 - l2 - l3) * 0.5;
        let h3 = (l0 - l1 - l2 + l3) * 0.5;

        // Inject the fresh input and write it back through the feedback gain.
        let inj = input * self.input_gain;
        self.delays[0].write_and_advance(h0 * self.feedback + inj);
        self.delays[1].write_and_advance(h1 * self.feedback + inj);
        self.delays[2].write_and_advance(h2 * self.feedback + inj);
        self.delays[3].write_and_advance(h3 * self.feedback + inj);

        // Output: average of the originally-read samples.
        (d0 + d1 + d2 + d3) * 0.25
    }
}

// =====================================================================
// Public API
// =====================================================================

/// Description of a single EQ stage used to populate the cabin chain.
#[derive(Debug, Clone, Copy)]
pub enum EqStage {
    /// Parametric peaking filter.
    Peak {
        freq_hz: f32,
        q: f32,
        gain_db: f32,
    },
    /// Simple lowpass (treble rolloff).
    LowPass { freq_hz: f32, q: f32 },
}

/// Static configuration for a cabin transfer function.
#[derive(Debug, Clone)]
pub struct CabinConfig {
    /// Ordered EQ chain applied to the main signal before the reverb.
    pub eq_chain: Vec<EqStage>,

    /// Delay-line lengths of the FDN reverb in milliseconds. Four
    /// mutually non-commensurate values avoid flutter.
    pub reverb_delays_ms: [f32; 4],
    /// Feedback gain of the reverb. Controls RT60.
    pub reverb_feedback: f32,
    /// Damping cutoff (per-line low-pass) for the reverb.
    pub reverb_damping_hz: f32,
    /// Wet level of the reverb mixed into the EQ output.
    pub reverb_wet: f32,

    /// Cutoff of the structural-transmission low-pass filter.
    pub structural_cutoff_hz: f32,
    /// Mix level of the structural path (summed after EQ + reverb).
    pub structural_mix: f32,

    /// Final output level applied to the sum of EQ/reverb + structural.
    pub output_gain: f32,
}

impl CabinConfig {
    /// Typical small-cabin preset: compact car with carpet, headlining,
    /// and upholstered seats. Tuned to be clearly audible rather than
    /// physically exact — the aim is that A/B'ing `--no-cabin` against
    /// the default cabin chain gives an obvious "outside vs. driver's
    /// seat" character change.
    pub fn compact_car() -> Self {
        Self {
            eq_chain: vec![
                // Cabin boom / first longitudinal mode around 100 Hz.
                EqStage::Peak {
                    freq_hz: 100.0,
                    q: 0.9,
                    gain_db: 6.0,
                },
                // Phase 8d: 700 Hz scoop relaxed −5 dB → −2 dB.
                // The −5 dB cut was notching out Dupré *Acta
                // Acustica* 2023's 750 Hz "naturalness formant" and
                // the Xu *JEGTP* 2016 500–800 Hz valvetrain band.
                EqStage::Peak {
                    freq_hz: 700.0,
                    q: 0.8,
                    gain_db: -2.0,
                },
                // Phase 8d: 1500 Hz cut relaxed −3 dB → −1 dB. 1500
                // Hz sits inside the Chen & Randall piston-slap
                // perception band and the Wang 2015 oil-pan
                // radiator region. A strong cut here erased the
                // entire mid-band loudness peak (NVH Loudness
                // 2016 places it at 1300–2000 Hz).
                EqStage::Peak {
                    freq_hz: 1500.0,
                    q: 1.0,
                    gain_db: -1.0,
                },
                // Phase 8d: LP raised 3 kHz → 5.5 kHz so Phase 8a's
                // 2300/3200/4500 Hz body modes and Phase 8c's mech
                // bandpass upper edge are actually audible through
                // the cabin path. "Sharpness" in the 1–5 kHz band
                // is the single most-correlated psychoacoustic
                // parameter for "refined / powerful" engine
                // perception (Heo *Applied Sciences* 2019; Cha
                // *Applied Acoustics* 2018); it cannot be produced
                // with a 3 kHz brick wall.
                EqStage::LowPass {
                    freq_hz: 5500.0,
                    q: 0.707,
                },
            ],
            // 7 / 11 / 13 / 19 ms — small mutually non-commensurate values.
            reverb_delays_ms: [7.0, 11.0, 13.0, 19.0],
            reverb_feedback: 0.68,
            reverb_damping_hz: 2500.0,
            reverb_wet: 0.30,
            structural_cutoff_hz: 80.0,
            structural_mix: 0.30,
            output_gain: 1.0,
        }
    }
}

/// Cabin transfer function filter. Owns the EQ chain, an FDN reverb,
/// and the structural-path low-pass filter. One instance per audio
/// stream.
pub struct CabinFilter {
    cfg: CabinConfig,
    eq: Vec<Biquad>,
    reverb: FdnReverb,
    structural_lpf: Biquad,
}

impl CabinFilter {
    pub fn new(cfg: CabinConfig, sample_rate: f32) -> Self {
        let eq = cfg
            .eq_chain
            .iter()
            .map(|stage| match *stage {
                EqStage::Peak {
                    freq_hz,
                    q,
                    gain_db,
                } => Biquad::peaking_eq(freq_hz, q, gain_db, sample_rate),
                EqStage::LowPass { freq_hz, q } => Biquad::lowpass(freq_hz, q, sample_rate),
            })
            .collect();

        let delay_samples = cfg
            .reverb_delays_ms
            .map(|ms| ((ms * 0.001 * sample_rate).round() as usize).max(2));
        let reverb = FdnReverb::new(
            delay_samples,
            cfg.reverb_feedback,
            cfg.reverb_damping_hz,
            sample_rate,
        );

        let structural_lpf = Biquad::lowpass(cfg.structural_cutoff_hz, 0.707, sample_rate);

        Self {
            cfg,
            eq,
            reverb,
            structural_lpf,
        }
    }

    pub fn config(&self) -> &CabinConfig {
        &self.cfg
    }

    /// Process one input sample, producing one output sample.
    #[inline]
    pub fn process(&mut self, input: f32) -> f32 {
        // Structural transmission: low-passed dry path that bypasses
        // the EQ and reverb, simulating chassis-borne bass.
        let structural = self.structural_lpf.process(input) * self.cfg.structural_mix;

        // EQ chain (cascaded biquads).
        let mut eq_out = input;
        for b in &mut self.eq {
            eq_out = b.process(eq_out);
        }

        // Short-tail reverb mixed with the dry EQ output.
        let reverb_wet = self.reverb.process(eq_out);
        let wet_dry = eq_out * (1.0 - self.cfg.reverb_wet) + reverb_wet * self.cfg.reverb_wet;

        (wet_dry + structural) * self.cfg.output_gain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    #[test]
    fn fresh_cabin_is_silent_on_zero_input() {
        let mut cabin = CabinFilter::new(CabinConfig::compact_car(), SR);
        for _ in 0..SR as usize {
            let out = cabin.process(0.0);
            assert_eq!(out, 0.0);
        }
    }

    #[test]
    fn output_is_finite_for_sine_sweep() {
        let mut cabin = CabinFilter::new(CabinConfig::compact_car(), SR);
        let mut max_abs = 0.0_f32;
        for i in 0..SR as usize {
            // Logarithmic-ish sweep from 40 Hz to 8 kHz.
            let t = i as f32 / SR;
            let f = 40.0 * (8000.0_f32 / 40.0).powf(t);
            let phase = TAU * f * t;
            let sine = phase.sin() * 0.5;
            let y = cabin.process(sine);
            assert!(y.is_finite(), "non-finite sample at frame {i}");
            max_abs = max_abs.max(y.abs());
        }
        // With a 0.5-amplitude input, the EQ can boost by ~4 dB and the
        // reverb adds a small amount — output should still fit comfortably.
        assert!(max_abs < 2.0, "peak {max_abs} is unexpectedly large");
    }

    #[test]
    fn reverb_has_a_measurable_tail_after_an_impulse() {
        let mut cabin = CabinFilter::new(CabinConfig::compact_car(), SR);
        // Single impulse.
        cabin.process(1.0);
        // Run through silence and look for non-trivial output 30 ms
        // later (longer than the smallest delay line so the reverb has
        // recirculated at least once).
        let tail_start = (SR * 0.03) as usize;
        let tail_end = (SR * 0.06) as usize;
        let mut peak_tail = 0.0_f32;
        for i in 1..tail_end {
            let y = cabin.process(0.0);
            if i >= tail_start {
                peak_tail = peak_tail.max(y.abs());
            }
        }
        assert!(
            peak_tail > 1e-4,
            "reverb tail not observed: peak {peak_tail:.6}"
        );
    }

    #[test]
    fn cabin_meaningfully_alters_a_broadband_input() {
        // Feed identical white-ish noise sequences through a cabin and
        // through a null-config "pass-through" cabin; the difference
        // signal should have meaningful RMS, proving the EQ chain and
        // reverb are doing real work.
        let mut cabin = CabinFilter::new(CabinConfig::compact_car(), SR);
        let mut pass = CabinConfig::compact_car();
        pass.eq_chain = Vec::new();
        pass.reverb_wet = 0.0;
        pass.structural_mix = 0.0;
        let mut pass_cabin = CabinFilter::new(pass, SR);

        // A deterministic pseudo-noise sequence — no external rng dep.
        let mut state = 0xC0FF_EE_u32;
        let mut samples = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            let s = (state as f32 / u32::MAX as f32) * 2.0 - 1.0;
            samples.push(s * 0.3);
        }

        let mut diff_sq = 0.0_f64;
        let mut base_sq = 0.0_f64;
        for &s in &samples {
            let c = cabin.process(s) as f64;
            let p = pass_cabin.process(s) as f64;
            diff_sq += (c - p) * (c - p);
            base_sq += p * p;
        }
        let diff_rms = (diff_sq / samples.len() as f64).sqrt();
        let base_rms = (base_sq / samples.len() as f64).sqrt();

        assert!(base_rms > 0.01, "pass-through path lost its input");
        assert!(
            diff_rms > 0.01,
            "cabin chain barely alters input: diff_rms={diff_rms:.4}"
        );
    }

    #[test]
    fn cabin_eq_gain_at_target_frequencies() {
        // Phase 8d: steady-state sine probe at each target frequency
        // to verify the relaxed EQ notches and the raised low-pass
        // corner. Probe the EQ chain *in isolation* — the reverb
        // and structural-LP dry paths are disabled so the test
        // measures only the cascaded biquad response, which can
        // then be held to tight tolerances. (Adjacent filter skirts
        // still overlap slightly, so the tolerances widen a touch
        // around the peaking notches where the 700 / 1500 Hz
        // filters interact.)
        fn probe(freq_hz: f32) -> f32 {
            let mut cfg = CabinConfig::compact_car();
            cfg.reverb_wet = 0.0;
            cfg.structural_mix = 0.0;
            let mut cabin = CabinFilter::new(cfg, SR);
            let warmup = (SR * 0.05) as usize;
            let samples = (SR * 0.2) as usize;
            for i in 0..warmup {
                let s = (TAU * freq_hz * i as f32 / SR).sin();
                let _ = cabin.process(s);
            }
            let mut in_sq: f64 = 0.0;
            let mut out_sq: f64 = 0.0;
            for i in 0..samples {
                let t = (warmup + i) as f32 / SR;
                let s = (TAU * freq_hz * t).sin();
                let y = cabin.process(s);
                in_sq += (s as f64) * (s as f64);
                out_sq += (y as f64) * (y as f64);
            }
            let in_rms = (in_sq / samples as f64).sqrt();
            let out_rms = (out_sq / samples as f64).sqrt();
            (20.0 * (out_rms / in_rms).log10()) as f32
        }

        let g100 = probe(100.0);
        let g700 = probe(700.0);
        let g1500 = probe(1500.0);
        let g5500 = probe(5500.0);
        let g10k = probe(10_000.0);

        // 100 Hz: peaking boost target +6 dB.
        assert!(
            (g100 - 6.0).abs() < 2.0,
            "100 Hz gain {g100:.2} dB off target +6"
        );
        // 700 Hz: Phase 8d relaxed scoop from −5 → −2 dB. The
        // 1500 Hz notch (Q=1.0) has a skirt that bleeds ~0.5 dB
        // into the 700 Hz probe, so tolerance widens to ±2.5.
        assert!(
            (g700 - -2.0).abs() < 2.5,
            "700 Hz gain {g700:.2} dB off relaxed notch target −2"
        );
        // 1500 Hz: Phase 8d relaxed cut from −3 → −1 dB. Same
        // skirt-interaction caveat.
        assert!(
            (g1500 - -1.0).abs() < 2.0,
            "1500 Hz gain {g1500:.2} dB off relaxed notch target −1"
        );
        // 5500 Hz: new LP corner (was 3 kHz). Butterworth Q=0.707
        // gives −3 dB at the corner; the probe should land in the
        // −1…−6 dB range.
        assert!(
            g5500 > -6.5 && g5500 < -0.5,
            "5500 Hz gain {g5500:.2} dB off LP corner target −3 ± 2.5"
        );
        // 10 kHz: beyond the LP corner; 12 dB/oct skirt puts it at
        // ≥ −12 dB, conservative assertion at < −9 to avoid flaky
        // edge effects.
        assert!(
            g10k < -9.0,
            "10 kHz gain {g10k:.2} dB; Phase 8d LP rolloff not taking effect"
        );
    }
}
