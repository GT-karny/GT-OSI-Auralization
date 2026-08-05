//! Simplified exterior engine sound for other vehicles.
//!
//! A lightweight additive synth producing the fundamental firing frequency
//! and a few harmonics plus broadband exhaust noise. Roughly 1/20 the cost
//! of the full [`powertrain::IceAdditiveSynth`] used for the ego vehicle.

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

/// Pink-noise generator (Kellet parallel-one-pole Voss filter).
#[derive(Debug)]
struct PinkNoise {
    rng: XorShift32,
    b0: f32,
    b1: f32,
    b2: f32,
    b3: f32,
    b4: f32,
    b5: f32,
}

impl PinkNoise {
    fn new(seed: u32) -> Self {
        Self {
            rng: XorShift32::new(seed),
            b0: 0.0,
            b1: 0.0,
            b2: 0.0,
            b3: 0.0,
            b4: 0.0,
            b5: 0.0,
        }
    }

    #[inline]
    fn next(&mut self) -> f32 {
        let white = self.rng.next_white();
        self.b0 = 0.99886 * self.b0 + white * 0.0555179;
        self.b1 = 0.99332 * self.b1 + white * 0.0750759;
        self.b2 = 0.96900 * self.b2 + white * 0.153_852;
        self.b3 = 0.86650 * self.b3 + white * 0.3104856;
        self.b4 = 0.55000 * self.b4 + white * 0.5329522;
        self.b5 = -0.7616 * self.b5 - white * 0.0168980;
        let pink = self.b0 + self.b1 + self.b2 + self.b3 + self.b4 + self.b5 + white * 0.5362;
        pink * 0.11
    }
}

// =====================================================================
// Configuration
// =====================================================================

/// Number of harmonics of the firing frequency to synthesise.
/// Includes a sub-harmonic at 0.5× firing frequency for low-end weight.
const NUM_HARMONICS: usize = 5;

/// Static configuration for a simplified exterior engine voice.
#[derive(Debug, Clone)]
pub struct SimpleEngineConfig {
    /// Number of cylinders (determines firing frequency).
    pub cylinders: u32,
    /// Amplitude of each harmonic k=1..4. Typically decays with a
    /// spectral tilt `q^k`.
    pub harmonic_amps: [f32; NUM_HARMONICS],
    /// Pulse envelope attack rate (higher = sharper onset).
    pub pulse_alpha: f32,
    /// Pulse envelope decay rate (higher = shorter tail).
    pub pulse_beta: f32,
    /// Broadband exhaust noise mix level relative to tonal content.
    pub noise_mix: f32,
    /// Master output gain.
    pub output_gain: f32,
}

impl SimpleEngineConfig {
    /// Preset for a generic 4-cylinder passenger car.
    ///
    /// Output level is calibrated for "at 1 m from the exhaust pipe."
    /// The spatializer applies 1/distance attenuation, so at 20 m this
    /// is divided by 20 — still clearly audible over the ego engine.
    pub fn car() -> Self {
        Self {
            cylinders: 4,
            //                  1×    2×    3×    4×    0.5× (sub)
            harmonic_amps: [1.0, 0.5, 0.25, 0.12, 0.6],
            pulse_alpha: 8.0,
            pulse_beta: 3.5, // slower decay → more low-frequency energy
            noise_mix: 0.25, // more exhaust broadband
            output_gain: 2.0,
        }
    }

    /// Preset for a heavy truck / bus (6-cylinder diesel character).
    pub fn truck() -> Self {
        Self {
            cylinders: 6,
            harmonic_amps: [1.0, 0.7, 0.4, 0.25, 0.8],
            pulse_alpha: 6.0,
            pulse_beta: 2.5, // very slow decay → rumbling diesel
            noise_mix: 0.35,
            output_gain: 3.5,
        }
    }

    /// Preset for a motorcycle (2-cylinder, brighter, more raw).
    pub fn motorcycle() -> Self {
        Self {
            cylinders: 2,
            harmonic_amps: [1.0, 0.6, 0.45, 0.35, 0.4],
            pulse_alpha: 10.0,
            pulse_beta: 5.0,
            noise_mix: 0.15,
            output_gain: 1.5,
        }
    }

    /// Select a preset from a [`VehicleType`].
    /// Trailer preset — silent engine (towed, no motor).
    pub fn trailer() -> Self {
        Self {
            cylinders: 1,
            harmonic_amps: [0.0; NUM_HARMONICS],
            pulse_alpha: 1.0,
            pulse_beta: 1.0,
            noise_mix: 0.0,
            output_gain: 0.0,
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
// Synth
// =====================================================================

/// Lightweight exterior engine synth for other vehicles.
///
/// Produces additive harmonics of the firing frequency plus pink-noise
/// exhaust, gated by a simple pulse envelope. Total cost: ~30
/// multiplies per sample.
pub struct SimpleEngineSynth {
    cfg: SimpleEngineConfig,
    inv_sr: f32,
    /// Phase accumulator for the firing frequency [0, 1).
    phase: f32,
    /// Pink noise source for exhaust broadband.
    pink: PinkNoise,
}

impl SimpleEngineSynth {
    pub fn new(cfg: SimpleEngineConfig, sample_rate: f32, seed: u32) -> Self {
        Self {
            cfg,
            inv_sr: 1.0 / sample_rate,
            phase: 0.0,
            pink: PinkNoise::new(seed),
        }
    }

    /// Reconfigure for a different vehicle type without reallocating.
    pub fn set_config(&mut self, cfg: SimpleEngineConfig) {
        self.cfg = cfg;
    }

    /// Advance one audio sample. `rpm` is the estimated engine RPM.
    #[inline]
    pub fn tick(&mut self, rpm: f32) -> f32 {
        let rpm = rpm.max(0.0);
        if rpm < 1.0 {
            return 0.0;
        }

        // Firing frequency: cylinders * rpm / 120 (4-stroke)
        let f_fire = self.cfg.cylinders as f32 * rpm / 120.0;
        let phase_inc = f_fire * self.inv_sr;
        self.phase += phase_inc;
        self.phase -= self.phase.floor();

        // Pulse envelope: E(φ) = (1 - exp(-α·φ)) · exp(-β·φ)
        let phi = self.phase;
        let env = (1.0 - (-self.cfg.pulse_alpha * phi).exp()) * (-self.cfg.pulse_beta * phi).exp();

        // Additive harmonics of firing frequency.
        // k=0..3: integer harmonics (1×, 2×, 3×, 4× f_fire)
        // k=4: sub-harmonic at 0.5× f_fire for low-end weight
        let base_angle = TAU * phi;
        let mut tonal = 0.0_f32;
        for (k, &amp) in self.cfg.harmonic_amps[..4].iter().enumerate() {
            tonal += (base_angle * (k + 1) as f32).sin() * amp;
        }
        // Sub-harmonic (half-order)
        tonal += (base_angle * 0.5).sin() * self.cfg.harmonic_amps[4];
        tonal *= env;

        // Exhaust broadband
        let noise = self.pink.next() * self.cfg.noise_mix;

        (tonal + noise) * self.cfg.output_gain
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
    fn zero_rpm_is_silent() {
        let mut s = SimpleEngineSynth::new(SimpleEngineConfig::car(), SR, 0xABCD);
        for _ in 0..1000 {
            assert_eq!(s.tick(0.0), 0.0);
        }
    }

    #[test]
    fn audible_at_cruise_rpm() {
        let mut s = SimpleEngineSynth::new(SimpleEngineConfig::car(), SR, 0xABCD);
        let mut buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            buf.push(s.tick(3000.0));
        }
        let r = rms(&buf);
        assert!(r > 0.01, "RMS too low at 3000 rpm: {r:.4}");
    }

    #[test]
    fn truck_louder_than_car_at_same_rpm() {
        let mut car = SimpleEngineSynth::new(SimpleEngineConfig::car(), SR, 0xABCD);
        let mut truck = SimpleEngineSynth::new(SimpleEngineConfig::truck(), SR, 0xABCD);
        let n = SR as usize;
        let car_rms = rms(&(0..n).map(|_| car.tick(2000.0)).collect::<Vec<_>>());
        let truck_rms = rms(&(0..n).map(|_| truck.tick(2000.0)).collect::<Vec<_>>());
        assert!(
            truck_rms > car_rms,
            "truck ({truck_rms:.4}) should be louder than car ({car_rms:.4})"
        );
    }
}
