//! Multi-cylinder engine simulation coordinator.
//!
//! Manages N `CylinderSim` instances with crank-angle phase offsets,
//! a shared exhaust runner, and a fixed-pressure atmosphere boundary.

use crate::config::EngineConfig;
use crate::cylinder_sim::CylinderSim;
use crate::gas_system::{GasSystem, ATM};
use crate::piston::PistonGeometry;

/// Maximum cylinders the fixed-size output array can hold.
pub const MAX_CYLINDERS: usize = 12;

/// Result of one simulation step.
#[derive(Debug, Clone, Copy)]
pub struct SimStepResult {
    /// Per-cylinder gauge pressure (P − P_atm)  [Pa].
    pub cylinder_pressures: [f64; MAX_CYLINDERS],
    /// Exhaust runner gauge pressure (P − P_atm)  [Pa].
    pub exhaust_pressure: f64,
    /// Number of active cylinders.
    pub n_cylinders: usize,
}

/// Multi-cylinder engine simulation.
pub struct EngineSim {
    /// Per-cylinder simulators.
    cylinders: Vec<CylinderSim>,
    /// Per-cylinder crank-angle offsets  [rad].
    offsets: Vec<f64>,
    /// Shared exhaust runner gas volume.
    exhaust_runner: GasSystem,
    /// Fixed-pressure intake plenum (large volume, constant conditions).
    intake: GasSystem,
    /// Fixed-pressure atmosphere boundary for exhaust runner.
    atmosphere: GasSystem,
    /// Master crank angle  [rad], advances continuously.
    crank_angle: f64,
    /// Number of active cylinders.
    n_cyl: usize,
    /// Running peak pressure tracker for normalisation.
    /// Tracks the maximum gauge pressure seen over the last N firings
    /// so that `normalized_pressure()` can map to [0, 1] stably.
    running_peak: f64,
    /// Time constant for peak decay  [seconds].
    /// The peak decays as `peak *= exp(-dt / tau)` each step, so
    /// it is rate-independent regardless of sim frequency.
    peak_tau_s: f64,
    /// Simple xorshift RNG for per-cylinder stochastic efficiency.
    rng_state: u32,
}

impl EngineSim {
    /// Create a new engine simulation from a configuration.
    ///
    /// All memory is allocated here; `step()` is allocation-free.
    pub fn new(config: &EngineConfig) -> Self {
        let n_cyl = config.n_cylinders as usize;

        let cylinders: Vec<CylinderSim> = (0..n_cyl)
            .map(|_| {
                let piston = PistonGeometry::new(
                    config.bore,
                    config.stroke,
                    config.con_rod_length,
                    config.compression_ratio,
                );
                let mut cyl = CylinderSim::new(
                    piston,
                    config.fuel.clone(),
                    config.valve_timing,
                );
                cyl.ignition_advance = config.ignition_advance;
                cyl.intake_k_flow = config.intake_k_flow;
                cyl.exhaust_k_flow = config.exhaust_k_flow;
                // VTEC: propagate high-RPM cam profile
                cyl.vtec_timing = config.vtec_timing;
                cyl.vtec_engagement_rpm = config.vtec_engagement_rpm;
                cyl.vtec_flow_multiplier = config.vtec_flow_multiplier;
                cyl
            })
            .collect();

        let offsets = config.firing_offsets.clone();

        // Exhaust runner: warm, slightly above atmospheric
        let exhaust_runner = GasSystem::new(
            config.exhaust_runner_volume,
            ATM * 1.05,
            500.0,
        );

        // Intake: large volume at configured pressure/temperature
        let intake = GasSystem::new(1.0, config.intake_pressure, config.intake_temperature);

        // Atmosphere: very large volume at 1 atm
        let atmosphere = GasSystem::new(100.0, ATM, 300.0);

        Self {
            cylinders,
            offsets,
            exhaust_runner,
            intake,
            atmosphere,
            crank_angle: 0.0,
            n_cyl,
            running_peak: 10.0 * ATM, // initial guess
            peak_tau_s: 2.0,         // ~2 second half-life
            rng_state: 0xDEAD_BEEF,
        }
    }

    /// Advance the simulation by `d_theta` crank-angle radians.
    ///
    /// `rpm` is the current engine speed.  `load` is throttle position
    /// [0, 1] — currently used to scale intake pressure for simplified
    /// throttle modelling.
    pub fn step(&mut self, d_theta: f64, rpm: f64, load: f64) -> SimStepResult {
        let mut result = SimStepResult {
            cylinder_pressures: [0.0; MAX_CYLINDERS],
            exhaust_pressure: 0.0,
            n_cylinders: self.n_cyl,
        };

        // Simplified throttle: scale intake pressure by load
        // (NA engine: load=0 → vacuum, load=1 → full atmospheric)
        let throttled_pressure = ATM * (0.3 + 0.7 * load);
        self.intake.reset(throttled_pressure, 300.0);

        // Exhaust runner → atmosphere flow (continuous blowdown)
        let exhaust_atm_flow = crate::flow::compressible_flow(
            &self.exhaust_runner,
            &self.atmosphere,
            3e-4, // tailpipe area coefficient
            d_theta / (2.0 * std::f64::consts::PI * rpm / 60.0).max(1.0),
        );
        if exhaust_atm_flow.molar_flow_rate > 0.0 {
            let dt = d_theta / (2.0 * std::f64::consts::PI * rpm / 60.0).max(1.0);
            let dn = exhaust_atm_flow.molar_flow_rate * dt;
            self.exhaust_runner.remove_gas(dn);
        }

        // Step each cylinder (with its crank-angle offset)
        for i in 0..self.n_cyl {
            // Each cylinder's local crank angle = master + offset
            // We don't actually add the offset to the master — instead
            // we initialised each cylinder at a different starting theta.
            // For the first call, we need to set the cylinder's theta
            // to include its offset.
            let rand01 = self.next_rand01();
            self.cylinders[i].step(
                d_theta,
                &self.intake,
                &mut self.exhaust_runner,
                rpm,
                rand01,
            );

            let gauge = self.cylinders[i].pressure() - ATM;
            result.cylinder_pressures[i] = gauge;

            // Update running peak
            if gauge > self.running_peak {
                self.running_peak = gauge;
            }
        }

        // Decay the running peak with a rate-independent time constant.
        // dt = d_theta / omega, where omega = 2π × rpm/60.
        let dt = d_theta / (2.0 * std::f64::consts::PI * rpm / 60.0).max(1.0);
        let decay = (-dt / self.peak_tau_s).exp();
        self.running_peak *= decay;
        self.running_peak = self.running_peak.max(ATM); // floor

        result.exhaust_pressure = self.exhaust_runner.pressure() - ATM;
        self.crank_angle += d_theta;

        result
    }

    /// Raw exhaust runner gauge pressure  [Pa].
    ///
    /// This is the physically-simulated pressure signal that should
    /// be used as the direct audio waveform (like engine-sim does).
    #[inline]
    pub fn exhaust_pressure_pa(&self) -> f64 {
        (self.exhaust_runner.pressure() - ATM).max(0.0)
    }

    /// Get the normalised cylinder pressure for cylinder `i`.
    ///
    /// Returns a value in approximately [0, ~1] suitable as a drop-in
    /// replacement for the Phase 7b `e_phase` envelope.
    ///
    /// Raw cylinder pressure has a very narrow duty cycle — the
    /// combustion peak is ~40–80 bar but the compression base is only
    /// ~10–20 bar, so a linear normalisation would silence 70%+ of the
    /// cycle.  Two transforms widen the effective duty cycle to match
    /// Phase 7b's broader envelope:
    ///
    ///   1. **Power-law compression** `norm^γ` with `γ = 0.35`:
    ///      lifts the compression base from ~0.15 to ~0.50 while
    ///      keeping the combustion peak at 1.0.  Follows Stevens'
    ///      power law for perceived loudness.
    ///   2. **Minimum floor** of 0.08: guarantees the harmonic stack
    ///      never fully zeros out between firings, so the exhaust comb
    ///      always has a trickle of input to sustain its resonance.
    #[inline]
    pub fn normalized_pressure(&self, cylinder: usize) -> f32 {
        if cylinder >= self.n_cyl {
            return 0.0;
        }
        let gauge = (self.cylinders[cylinder].pressure() - ATM).max(0.0);
        let linear = (gauge / self.running_peak.max(1.0)).min(1.5);

        // Power-law compression: γ = 0.35 lifts the compression-stroke
        // base (~15% of peak linearly) to ~50% perceptually.
        const GAMMA: f64 = 0.35;
        const FLOOR: f64 = 0.08;
        let compressed = linear.powf(GAMMA);
        (compressed.max(FLOOR)) as f32
    }

    /// Normalised exhaust runner pressure for use as the synthesis
    /// envelope.
    ///
    /// The exhaust runner accumulates blowdown pulses from all
    /// cylinders and bleeds to atmosphere through the tailpipe.
    /// Its pressure oscillates above atmospheric with a much wider
    /// duty cycle than individual cylinder pressure — at steady
    /// state the inter-firing dips stay well above zero, which is
    /// exactly why engine-sim uses this signal instead of cylinder
    /// pressure for audio.
    ///
    /// Normalisation tracks a running peak (like cylinder pressure)
    /// with power-law compression so the waveform fills the [0, 1]
    /// range usefully.
    #[inline]
    pub fn normalized_exhaust_pressure(&self) -> f32 {
        let gauge = (self.exhaust_runner.pressure() - ATM).max(0.0);
        let linear = (gauge / self.running_peak.max(1.0)).min(2.0);

        // Lighter compression than cylinder pressure — the exhaust
        // runner already has a wider duty cycle so we don't need to
        // lift as aggressively.
        const GAMMA: f64 = 0.5;
        const FLOOR: f64 = 0.05;
        let compressed = linear.powf(GAMMA);
        (compressed.max(FLOOR)) as f32
    }

    /// Current master crank angle  [rad].
    #[inline]
    pub fn crank_angle(&self) -> f64 {
        self.crank_angle
    }

    /// Number of cylinders.
    #[inline]
    pub fn n_cylinders(&self) -> usize {
        self.n_cyl
    }

    /// Initialise cylinder phase offsets.  Should be called once after
    /// construction to stagger the cylinders' crank positions.
    pub fn init_cylinder_phases(&mut self) {
        for i in 0..self.n_cyl {
            // Advance each cylinder to its firing offset position
            // by running a few dummy steps at very low RPM.
            // This is simpler than trying to set internal state directly.
            let target_theta = self.offsets[i];
            let d_theta = 1.0 * std::f64::consts::PI / 180.0; // 1° steps
            let steps = (target_theta / d_theta) as usize;
            let intake_temp = GasSystem::new(1.0, ATM, 300.0);
            let mut exhaust_temp = GasSystem::new(0.01, ATM, 400.0);
            for _ in 0..steps {
                self.cylinders[i].step(d_theta, &intake_temp, &mut exhaust_temp, 100.0, 0.5);
            }
        }
    }

    // Simple xorshift32 PRNG
    fn next_rand01(&mut self) -> f64 {
        let mut x = self.rng_state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng_state = x;
        (x as f64) / (u32::MAX as f64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::EngineConfig;

    #[test]
    fn engine_sim_produces_pressure() {
        let config = EngineConfig::i4_2l_na();
        let mut engine = EngineSim::new(&config);
        engine.init_cylinder_phases();

        let rpm = 3000.0;
        let load = 0.8;
        let d_theta = 2.0 * std::f64::consts::PI / 180.0; // 2° per step

        // Run several cycles
        let steps = 720 * 4; // ~4 engine cycles at 2° per step
        let mut max_pressure = 0.0_f64;
        for _ in 0..steps {
            let result = engine.step(d_theta, rpm, load);
            for i in 0..result.n_cylinders {
                max_pressure = max_pressure.max(result.cylinder_pressures[i]);
            }
        }

        assert!(
            max_pressure > ATM,
            "max gauge pressure {:.0} should be above atmospheric",
            max_pressure,
        );
    }

    #[test]
    fn normalized_pressure_in_range() {
        let config = EngineConfig::i4_2l_na();
        let mut engine = EngineSim::new(&config);
        engine.init_cylinder_phases();

        let d_theta = 2.0 * std::f64::consts::PI / 180.0;
        for _ in 0..720 * 2 {
            engine.step(d_theta, 3000.0, 0.5);
        }

        for i in 0..4 {
            let p = engine.normalized_pressure(i);
            assert!(p >= 0.0, "normalised pressure should be >= 0");
            // Should be finite
            assert!(p.is_finite(), "normalised pressure should be finite");
        }
    }
}
