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
//!    gives it a "rolling" quality instead.
//! 2. **Tire cavity resonance**: a bandpass centred on the ~220 Hz
//!    standing wave inside a typical passenger-car tire. Adds the
//!    tonal "drone" that is unmistakably tire-like.
//! 3. **Tread band**: a broader bandpass near ~900 Hz that stands in
//!    for tread-block impacts. This extra mid-band emphasis keeps the
//!    voice from being purely bass and surf.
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
//! # Real-time contract
//!
//! Allocation happens only in [`RoadNoiseSource::new`]. [`tick`] is a
//! pure hot path suitable for the audio callback thread.

use std::f32::consts::TAU;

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
// Public API
// =====================================================================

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

    /// Centre frequency of the tread-band bandpass (Hz). Stands in
    /// for tread-block impact coloration in the low-mid band.
    pub tread_band_hz: f32,
    /// Q of the tread-band bandpass.
    pub tread_band_q: f32,
    /// Mix level of the tread band in the final sum.
    pub tread_band_mix: f32,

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
}

impl RoadNoiseConfig {
    /// "Generic compact car on dry asphalt" preset.
    pub fn compact_car() -> Self {
        Self {
            brown_leak: 0.985,
            brown_input_gain: 0.15,
            brown_output_gain: 2.2,
            brown_mix: 0.55,

            tire_cavity_hz: 220.0,
            tire_cavity_q: 6.0,
            tire_cavity_mix: 0.35,

            tread_band_hz: 900.0,
            tread_band_q: 2.5,
            tread_band_mix: 0.30,

            speed_exponent: 1.4,
            reference_speed_mps: 25.0, // ≈ 90 km/h
            level_at_reference: 0.55,
            onset_speed_mps: 0.8,
        }
    }
}

/// A single wheel's road-noise source. Construct with
/// [`RoadNoiseSource::new`] supplying a per-wheel seed so that the four
/// wheels of a car sound decorrelated rather than phase-locked.
pub struct RoadNoiseSource {
    cfg: RoadNoiseConfig,
    rng: XorShift32,
    brown_state: f32,
    cavity_bpf: Biquad,
    tread_bpf: Biquad,
}

impl RoadNoiseSource {
    pub fn new(cfg: RoadNoiseConfig, sample_rate: f32, seed: u32) -> Self {
        let cavity_bpf = Biquad::bandpass_0db(cfg.tire_cavity_hz, cfg.tire_cavity_q, sample_rate);
        let tread_bpf = Biquad::bandpass_0db(cfg.tread_band_hz, cfg.tread_band_q, sample_rate);
        Self {
            cfg,
            rng: XorShift32::new(seed),
            brown_state: 0.0,
            cavity_bpf,
            tread_bpf,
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

        // Brown-noise backbone via leaky integrator.
        self.brown_state =
            self.brown_state * self.cfg.brown_leak + white * self.cfg.brown_input_gain;
        let brown = self.brown_state * self.cfg.brown_output_gain;

        // Parallel colouring voices fed by the same white source.
        let cavity = self.cavity_bpf.process(white);
        let tread = self.tread_bpf.process(white);

        let mixed = brown * self.cfg.brown_mix
            + cavity * self.cfg.tire_cavity_mix
            + tread * self.cfg.tread_band_mix;

        let ratio = speed / self.cfg.reference_speed_mps.max(1e-3);
        let level = ratio.powf(self.cfg.speed_exponent) * self.cfg.level_at_reference;

        mixed * level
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
}
