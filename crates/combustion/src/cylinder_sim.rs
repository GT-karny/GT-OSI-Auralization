//! Single-cylinder 4-stroke cycle simulator.
//!
//! Orchestrates one cylinder through the full 720° (4π rad) engine
//! cycle: intake → compression → combustion → exhaust.

use std::f64::consts::PI;

use crate::combustion_chamber::CombustionChamber;
use crate::flow::{self, FlowResult};
use crate::fuel::Fuel;
use crate::gas_system::{GasMix, GasSystem, ATM};
use crate::piston::PistonGeometry;

/// Valve timing specification in crank-angle radians from TDC firing.
///
/// Standard convention: 0 = TDC firing, π = BDC, 2π = TDC overlap,
/// 3π = BDC intake, 4π = TDC firing again (= 0 of next cycle).
#[derive(Debug, Clone, Copy)]
pub struct ValveTiming {
    /// Exhaust valve opens  [rad].  Typically ~4.19 (240° ATDC firing,
    /// i.e. 40° before BDC on power stroke).
    pub exhaust_open: f64,
    /// Exhaust valve closes  [rad].  Typically ~2π + 0.17 (370° ATDC,
    /// i.e. 10° past TDC overlap).
    pub exhaust_close: f64,
    /// Intake valve opens  [rad].  Typically ~2π − 0.17 (350° ATDC,
    /// i.e. 10° before TDC overlap).
    pub intake_open: f64,
    /// Intake valve closes  [rad].  Typically ~3π + 0.52 (600° ATDC,
    /// i.e. 60° past BDC intake).
    pub intake_close: f64,
}

impl ValveTiming {
    /// Typical NA 4-stroke valve timing.
    pub fn typical() -> Self {
        let deg = PI / 180.0;
        Self {
            exhaust_open: 240.0 * deg,    // 240° ATDC (480° BTDC)
            exhaust_close: 370.0 * deg,   // 370° ATDC (10° past TDC overlap)
            intake_open: 350.0 * deg,     // 350° ATDC (10° before TDC overlap)
            intake_close: 600.0 * deg,    // 600° ATDC (60° past BDC intake)
        }
    }

    /// Construct from cam lobe parameters (duration at 50 thou and
    /// lobe centre angle).  This is how engine-sim `.mr` files specify
    /// valve events.
    ///
    /// All angles in degrees; converted internally.
    ///
    /// - `intake_duration`: intake cam duration at 0.050" lift  [deg]
    /// - `exhaust_duration`: exhaust cam duration at 0.050" lift  [deg]
    /// - `intake_center`: intake lobe centre angle  [deg ATDC]
    /// - `exhaust_center`: exhaust lobe centre angle  [deg ATDC]
    pub fn from_cam_profile(
        intake_duration: f64,
        exhaust_duration: f64,
        intake_center: f64,
        exhaust_center: f64,
    ) -> Self {
        let deg = PI / 180.0;
        // TDC overlap = 360° ATDC firing in our convention.
        // Intake opens = TDC_overlap - (intake_center - intake_duration/2)
        //              mapped to [0, 4π) cycle coordinates.
        let tdc_overlap = 360.0; // degrees ATDC firing

        // Intake: opens before TDC overlap, closes after BDC intake
        // Simplified: derive from lobe centre ± half duration
        let intake_open_deg = tdc_overlap - intake_center + tdc_overlap - intake_duration / 2.0;
        let intake_close_deg = tdc_overlap - intake_center + tdc_overlap + intake_duration / 2.0;

        // Exhaust: opens before BDC power, closes after TDC overlap
        let exhaust_open_deg = tdc_overlap - exhaust_center - exhaust_duration / 2.0;
        let exhaust_close_deg = tdc_overlap - exhaust_center + exhaust_duration / 2.0;

        Self {
            exhaust_open: exhaust_open_deg.max(100.0) * deg,
            exhaust_close: exhaust_close_deg.max(200.0) * deg,
            intake_open: intake_open_deg.max(300.0) * deg,
            intake_close: intake_close_deg.max(400.0) * deg,
        }
    }
}

/// Single-cylinder simulation state.
#[derive(Debug, Clone)]
pub struct CylinderSim {
    /// Cylinder gas state.
    pub gas: GasSystem,
    /// Combustion event tracker.
    pub combustion: CombustionChamber,
    /// Cylinder geometry.
    pub piston: PistonGeometry,
    /// Fuel properties.
    pub fuel: Fuel,
    /// Low-RPM valve timing (default profile).
    pub valve_timing: ValveTiming,
    /// High-RPM valve timing (VTEC / variable cam profile).
    /// When `Some`, the sim switches to this profile above
    /// `vtec_engagement_rpm`.
    pub vtec_timing: Option<ValveTiming>,
    /// RPM threshold for VTEC engagement.  Above this RPM the
    /// `vtec_timing` profile is used; below it, `valve_timing`.
    /// Typical: 5800 rpm for Honda B-series VTEC.
    pub vtec_engagement_rpm: f64,
    /// Whether VTEC is currently engaged (cached for diagnostics).
    vtec_engaged: bool,
    /// Ignition timing  [rad before TDC firing, i.e. before θ = 4π].
    /// For the next cycle this means ignition fires at θ = 4π − advance.
    /// Stored as a positive angle (typical 10°–40° BTDC = 0.17–0.70 rad).
    pub ignition_advance: f64,
    /// Current crank angle within the 720° cycle  [0, 4π).
    theta: f64,
    /// Whether ignition has already fired this cycle (prevents re-fire).
    ignited_this_cycle: bool,
    /// Flow coefficient for intake valve (low cam)  [m²].
    pub intake_k_flow: f64,
    /// Flow coefficient for exhaust valve (low cam)  [m²].
    pub exhaust_k_flow: f64,
    /// Flow coefficient multiplier for VTEC (higher lift → more flow).
    /// Applied on top of `intake_k_flow` / `exhaust_k_flow` when VTEC
    /// is engaged.  Typical: 1.3–1.7 (lift ratio).
    pub vtec_flow_multiplier: f64,
    /// Peak cylinder pressure this cycle  [Pa].
    peak_pressure: f64,
}

impl CylinderSim {
    pub fn new(piston: PistonGeometry, fuel: Fuel, valve_timing: ValveTiming) -> Self {
        let initial_volume = piston.cylinder_volume(PI); // start at BDC
        let gas = GasSystem::new(initial_volume, ATM, 300.0);

        Self {
            gas,
            combustion: CombustionChamber::new(),
            piston,
            fuel,
            valve_timing,
            vtec_timing: None,
            vtec_engagement_rpm: 5800.0,
            vtec_engaged: false,
            ignition_advance: 20.0 * PI / 180.0, // 20° BTDC default
            theta: PI, // start at BDC
            ignited_this_cycle: false,
            intake_k_flow: 2e-4,  // typical intake valve area coefficient
            exhaust_k_flow: 2e-4, // typical exhaust valve area coefficient
            vtec_flow_multiplier: 1.5,
            peak_pressure: ATM,
        }
    }

    /// Current crank angle within the 720° cycle  [0, 4π).
    #[inline]
    pub fn theta(&self) -> f64 {
        self.theta
    }

    /// Current cylinder pressure  [Pa].
    #[inline]
    pub fn pressure(&self) -> f64 {
        self.gas.pressure()
    }

    /// Peak cylinder pressure this cycle  [Pa].
    #[inline]
    pub fn peak_pressure(&self) -> f64 {
        self.peak_pressure
    }

    /// Whether VTEC is currently engaged.
    #[inline]
    pub fn is_vtec_engaged(&self) -> bool {
        self.vtec_engaged
    }

    /// Advance the cylinder by `d_theta` radians.
    ///
    /// `intake_gas` is the fixed-pressure intake boundary.
    /// `exhaust_gas` is the exhaust runner gas system (shared across
    /// cylinders in an engine).
    /// `rpm` is the current engine speed (for mean piston speed calc).
    /// `rand01` is a random value in [0, 1] for stochastic efficiency.
    ///
    /// Returns the exhaust flow result for this step.
    pub fn step(
        &mut self,
        d_theta: f64,
        intake_gas: &GasSystem,
        exhaust_gas: &mut GasSystem,
        rpm: f64,
        rand01: f64,
    ) -> FlowResult {
        let four_pi = 4.0 * PI;
        let dt = if rpm > 1.0 {
            // d_theta [rad] → dt [s]: dt = d_theta / (2π × rpm/60)
            d_theta / (2.0 * PI * rpm / 60.0)
        } else {
            1e-4 // fallback
        };

        // Map theta within [0, 4π) for the 4-stroke cycle
        let theta_in_cycle = self.theta % four_pi;
        // For piston kinematics, we need θ mod 2π (one revolution)
        let theta_crank = self.theta % (2.0 * PI);

        // ---- Update cylinder volume from piston kinematics ----
        let new_volume = self.piston.cylinder_volume(theta_crank);
        self.gas.set_volume(new_volume);

        // ---- VTEC: select active valve timing and flow coefficients ----
        self.vtec_engaged = self.vtec_timing.is_some() && rpm >= self.vtec_engagement_rpm;
        let active_timing = if self.vtec_engaged {
            self.vtec_timing.unwrap_or(self.valve_timing)
        } else {
            self.valve_timing
        };
        let flow_mult = if self.vtec_engaged {
            self.vtec_flow_multiplier
        } else {
            1.0
        };

        // ---- Valve flow ----
        let mut exhaust_flow = FlowResult {
            molar_flow_rate: 0.0,
            energy_flow_rate: 0.0,
        };

        // Intake valve
        if theta_in_cycle >= active_timing.intake_open
            && theta_in_cycle <= active_timing.intake_close
        {
            let intake_flow = flow::compressible_flow(
                intake_gas,
                &self.gas,
                self.intake_k_flow * flow_mult,
                dt,
            );
            // Apply: intake flows into cylinder
            if intake_flow.molar_flow_rate > 0.0 {
                let dn = intake_flow.molar_flow_rate * dt;
                self.gas.add_gas(dn, intake_gas.temperature(), intake_gas.mix());
            }
        }

        // Exhaust valve
        if theta_in_cycle >= active_timing.exhaust_open
            || theta_in_cycle <= active_timing.exhaust_close % four_pi
        {
            exhaust_flow = flow::compressible_flow(
                &self.gas,
                exhaust_gas,
                self.exhaust_k_flow * flow_mult,
                dt,
            );
            if exhaust_flow.molar_flow_rate > 0.0 {
                let dn = exhaust_flow.molar_flow_rate * dt;
                let temp = self.gas.temperature();
                let mix = *self.gas.mix();
                self.gas.remove_gas(dn);
                exhaust_gas.add_gas(dn, temp, &mix);
            }
        }

        // ---- Inject fuel during intake (simplified) ----
        // In a real engine, fuel injection timing varies.  Here we
        // inject a small amount of fuel each step during the intake
        // stroke to build up a combustible mixture.
        if theta_in_cycle >= active_timing.intake_open
            && theta_in_cycle <= active_timing.intake_close
        {
            // Target ~1.65% fuel mole fraction (stoichiometric for
            // gasoline in air: 1 fuel per 12.5 O2 + 47 N2 ≈ 60.5 total).
            let current_fuel = self.gas.mix().fuel;
            if current_fuel < 0.018 {
                let target_dn = self.gas.n_mol() * 0.0003; // small increment
                let fuel_mix = GasMix {
                    fuel: 1.0,
                    o2: 0.0,
                    n2: 0.0,
                    co2: 0.0,
                    h2o: 0.0,
                };
                self.gas.add_gas(target_dn, 300.0, &fuel_mix);
            }
        }

        // ---- Ignition check ----
        // Fire the spark when we reach the ignition angle (before TDC
        // of the firing stroke).  Ignition angle in cycle coordinates:
        // the firing TDC is at θ = 4π (= 0 of next cycle), so ignition
        // fires at θ = 4π − advance.
        let ignition_theta = four_pi - self.ignition_advance;
        if !self.ignited_this_cycle
            && theta_in_cycle >= ignition_theta
            && theta_in_cycle < ignition_theta + d_theta * 2.0
            && self.gas.mix().fuel > 1e-6
        {
            let mean_piston_speed = self.piston.mean_piston_speed(rpm);
            let efficiency = self.fuel.combustion_efficiency(mean_piston_speed, rand01);
            self.combustion.ignite(self.theta, efficiency, new_volume);
            self.ignited_this_cycle = true;
        }

        // ---- Combustion step ----
        if self.combustion.is_lit() {
            let mean_piston_speed = self.piston.mean_piston_speed(rpm);
            let (energy, fuel_burned) = self.combustion.step(
                self.gas.n_mol(),
                self.gas.temperature(),
                self.gas.pressure(),
                self.gas.mix().fuel,
                &self.piston,
                &self.fuel,
                mean_piston_speed,
                new_volume,
                dt,
            );
            // Inject energy and consume fuel in the gas system
            self.gas.change_energy(energy);
            if fuel_burned > 0.0 {
                self.gas.react(fuel_burned);
            }
        }

        // ---- Track peak pressure ----
        let p = self.gas.pressure();
        if p > self.peak_pressure {
            self.peak_pressure = p;
        }

        // ---- Advance crank angle ----
        self.theta += d_theta;
        if self.theta >= four_pi {
            self.theta -= four_pi;
            self.ignited_this_cycle = false;
            self.peak_pressure = ATM; // reset for new cycle
        }

        exhaust_flow
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_cylinder() -> CylinderSim {
        let piston = PistonGeometry::new(0.086, 0.086, 0.150, 13.0);
        let fuel = Fuel::gasoline();
        CylinderSim::new(piston, fuel, ValveTiming::typical())
    }

    #[test]
    fn full_cycle_produces_pressure_variation() {
        let mut cyl = test_cylinder();
        let intake = GasSystem::new(1.0, ATM, 300.0); // large intake plenum
        let mut exhaust = GasSystem::new(0.01, ATM, 400.0);

        let rpm = 3000.0;
        let d_theta = 1.0 * PI / 180.0; // 1° per step
        let steps = (720.0_f64 * PI / 180.0 / d_theta) as usize;

        let mut pressures = Vec::with_capacity(steps);
        for _i in 0..steps {
            cyl.step(d_theta, &intake, &mut exhaust, rpm, 0.5);
            pressures.push(cyl.pressure());
        }

        let p_max = pressures.iter().cloned().fold(0.0_f64, f64::max);
        let p_min = pressures.iter().cloned().fold(f64::INFINITY, f64::min);

        // Peak pressure during combustion should be well above atmospheric
        assert!(
            p_max > 5.0 * ATM,
            "peak pressure {:.0} Pa should be > 5 atm ({:.0})",
            p_max,
            5.0 * ATM
        );
        // There should be significant pressure variation
        assert!(
            p_max / p_min.max(1.0) > 5.0,
            "pressure ratio {:.1} should show significant variation",
            p_max / p_min.max(1.0)
        );
    }
}
