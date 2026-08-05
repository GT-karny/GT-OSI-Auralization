//! Simplified exterior road noise for other vehicles.
//!
//! A single-source road noise voice combining brown-noise rumble with a
//! tire-cavity bandpass resonance. No cabin transmission loss (exterior
//! sound), no per-wheel breakdown — just one mixed source per vehicle.

use std::f32::consts::TAU;

use scene::VehicleType;

// =====================================================================
// DSP primitives (duplicated pending dsp-core)
// =====================================================================

#[derive(Debug, Clone, Copy)]
struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    const fn new(seed: u32) -> Self {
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
        let f = freq_hz.clamp(10.0, sample_rate * 0.45);
        let w0 = TAU * f / sample_rate;
        let (cos_w0, sin_w0) = (w0.cos(), w0.sin());
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = alpha;
        let b1 = 0.0;
        let b2 = -alpha;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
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

// =====================================================================
// Configuration
// =====================================================================

/// Static configuration for a simplified road noise voice.
#[derive(Debug, Clone)]
pub struct SimpleRoadConfig {
    /// Leaky-integrator pole for the brown-noise backbone.
    pub brown_leak: f32,
    /// Input gain for the integrator.
    pub brown_input_gain: f32,
    /// Output gain for the brown voice.
    pub brown_gain: f32,
    /// Centre frequency of the tire cavity bandpass (Hz).
    pub cavity_hz: f32,
    /// Q of the cavity bandpass.
    pub cavity_q: f32,
    /// Gain of the cavity voice.
    pub cavity_gain: f32,
    /// Speed exponent (1.0 = linear, 1.4 = "balloons past 60 km/h").
    pub speed_exponent: f32,
    /// Master output gain.
    pub output_gain: f32,
}

impl SimpleRoadConfig {
    /// Generic exterior road noise preset for a passenger car.
    ///
    /// Calibrated for "at 1 m from the tire contact patch." The
    /// spatializer applies 1/distance attenuation at the listener.
    pub fn car() -> Self {
        Self {
            brown_leak: 0.998, // more low-frequency emphasis
            brown_input_gain: 0.06,
            brown_gain: 1.4, // stronger rumble
            cavity_hz: 220.0,
            cavity_q: 5.0,
            cavity_gain: 0.6,
            speed_exponent: 1.4,
            output_gain: 1.5,
        }
    }

    /// Truck preset: heavier tires, more low-frequency energy.
    pub fn truck() -> Self {
        Self {
            brown_leak: 0.999, // very heavy low-end
            brown_input_gain: 0.07,
            brown_gain: 1.8,
            cavity_hz: 180.0,
            cavity_q: 4.0,
            cavity_gain: 0.5,
            speed_exponent: 1.3,
            output_gain: 2.5,
        }
    }

    /// Motorcycle preset: narrower tires, less road noise overall.
    pub fn motorcycle() -> Self {
        Self {
            brown_leak: 0.995,
            brown_input_gain: 0.04,
            brown_gain: 0.8,
            cavity_hz: 260.0,
            cavity_q: 6.0,
            cavity_gain: 0.4,
            speed_exponent: 1.2,
            output_gain: 0.8,
        }
    }

    /// Trailer preset: multi-axle heavy tires, similar to truck.
    pub fn trailer() -> Self {
        Self {
            brown_leak: 0.999,
            brown_input_gain: 0.07,
            brown_gain: 1.6,
            cavity_hz: 170.0,
            cavity_q: 3.5,
            cavity_gain: 0.5,
            speed_exponent: 1.3,
            output_gain: 2.0,
        }
    }

    pub fn for_vehicle_type(vt: VehicleType) -> Self {
        match vt {
            VehicleType::Car | VehicleType::Unknown => Self::car(),
            VehicleType::Truck => Self::truck(),
            VehicleType::Motorcycle => Self::motorcycle(),
            VehicleType::Trailer => Self::trailer(),
        }
    }
}

// =====================================================================
// Noise source
// =====================================================================

/// Simplified exterior road noise for one other vehicle.
pub struct SimpleRoadNoise {
    cfg: SimpleRoadConfig,
    rng: XorShift32,
    /// Leaky-integrator state (brown noise).
    brown_state: f32,
    /// Tire cavity bandpass.
    cavity_bp: Biquad,
    /// Cached `1 / reference_speed` (30 m/s ≈ 108 km/h).
    inv_ref_speed: f32,
}

impl SimpleRoadNoise {
    pub fn new(cfg: SimpleRoadConfig, sample_rate: f32, seed: u32) -> Self {
        let cavity_bp = Biquad::bandpass_0db(cfg.cavity_hz, cfg.cavity_q, sample_rate);
        Self {
            cfg,
            rng: XorShift32::new(seed),
            brown_state: 0.0,
            cavity_bp,
            inv_ref_speed: 1.0 / 30.0,
        }
    }

    /// Reconfigure for a different vehicle type without reallocating.
    pub fn set_config(&mut self, cfg: SimpleRoadConfig, sample_rate: f32) {
        self.cavity_bp = Biquad::bandpass_0db(cfg.cavity_hz, cfg.cavity_q, sample_rate);
        self.cfg = cfg;
    }

    /// Advance one audio sample. `speed_mps` is the vehicle speed.
    #[inline]
    pub fn tick(&mut self, speed_mps: f32) -> f32 {
        let speed = speed_mps.max(0.0);
        if speed < 0.5 {
            return 0.0;
        }

        let white = self.rng.next_white();

        // Brown noise via leaky integrator
        self.brown_state =
            self.cfg.brown_leak * self.brown_state + white * self.cfg.brown_input_gain;
        let brown = self.brown_state * self.cfg.brown_gain;

        // Tire cavity resonance
        let cavity = self.cavity_bp.process(white) * self.cfg.cavity_gain;

        // Speed scaling
        let ratio = (speed * self.inv_ref_speed).min(3.0);
        let level = ratio.powf(self.cfg.speed_exponent) * self.cfg.output_gain;

        (brown + cavity) * level
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    fn rms(samples: &[f32]) -> f64 {
        let sum: f64 = samples.iter().map(|&s| (s as f64) * (s as f64)).sum();
        (sum / samples.len() as f64).sqrt()
    }

    #[test]
    fn silent_at_zero_speed() {
        let mut r = SimpleRoadNoise::new(SimpleRoadConfig::car(), SR, 0x1234);
        for _ in 0..1000 {
            assert_eq!(r.tick(0.0), 0.0);
        }
    }

    #[test]
    fn audible_at_highway_speed() {
        let mut r = SimpleRoadNoise::new(SimpleRoadConfig::car(), SR, 0x1234);
        let mut buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            buf.push(r.tick(30.0));
        }
        let r = rms(&buf);
        assert!(r > 0.005, "RMS too low at 30 m/s: {r:.4}");
    }

    #[test]
    fn level_grows_with_speed() {
        let mut lo = SimpleRoadNoise::new(SimpleRoadConfig::car(), SR, 0x1234);
        let mut hi = SimpleRoadNoise::new(SimpleRoadConfig::car(), SR, 0x1234);
        let n = SR as usize;
        let lo_rms = rms(&(0..n).map(|_| lo.tick(10.0)).collect::<Vec<_>>());
        let hi_rms = rms(&(0..n).map(|_| hi.tick(30.0)).collect::<Vec<_>>());
        assert!(
            hi_rms > lo_rms * 2.0,
            "30 m/s ({hi_rms:.4}) should be much louder than 10 m/s ({lo_rms:.4})"
        );
    }
}
