//! Flame-propagation combustion model.
//!
//! Ported from engine-sim's `CombustionChamber`.  Models the
//! combustion event as an expanding cylindrical flame front
//! that sweeps through the charge, releasing energy proportional
//! to the burned volume fraction.

use crate::fuel::Fuel;
use crate::piston::PistonGeometry;

use std::f64::consts::PI;

/// State of an active combustion event.
#[derive(Debug, Clone)]
pub struct CombustionChamber {
    /// Radial flame-front travel distance  [m].
    travel_x: f64,
    /// Axial flame-front travel distance  [m].
    travel_y: f64,
    /// Volume burned so far in this event  [m³].
    burned_volume: f64,
    /// Combustion efficiency for this event  [0–1].
    efficiency: f64,
    /// Whether combustion is currently active.
    lit: bool,
    /// Crank angle at which ignition occurred  [rad].
    ignition_theta: f64,
    /// Cylinder volume at the previous step  [m³].
    last_volume: f64,
}

impl CombustionChamber {
    pub fn new() -> Self {
        Self {
            travel_x: 0.0,
            travel_y: 0.0,
            burned_volume: 0.0,
            efficiency: 0.0,
            lit: false,
            ignition_theta: 0.0,
            last_volume: 0.0,
        }
    }

    /// Whether a combustion event is in progress.
    #[inline]
    pub fn is_lit(&self) -> bool {
        self.lit
    }

    /// Ignite the charge.
    ///
    /// `efficiency` is the combustion efficiency for this firing event
    /// (incorporating turbulence and stochastic variability).
    /// `current_volume` is the cylinder volume at ignition time.
    pub fn ignite(&mut self, theta: f64, efficiency: f64, current_volume: f64) {
        self.travel_x = 0.0;
        self.travel_y = 0.0;
        self.burned_volume = 0.0;
        self.efficiency = efficiency;
        self.lit = true;
        self.ignition_theta = theta;
        self.last_volume = current_volume;
    }

    /// Advance the flame front by one time step and return the energy
    /// to be released  [J].
    ///
    /// This should be called once per simulation sub-step while `is_lit()`
    /// is true.
    ///
    /// # Arguments
    /// - `gas_n_mol` — current moles of gas in the cylinder
    /// - `gas_temperature` — current gas temperature [K]
    /// - `gas_pressure` — current gas pressure [Pa]
    /// - `gas_fuel_fraction` — mole fraction of unburned fuel
    /// - `piston` — cylinder geometry (for bore radius and height limits)
    /// - `fuel` — fuel properties (for flame speed and energy density)
    /// - `mean_piston_speed` — for turbulent flame speed estimate [m/s]
    /// - `current_volume` — current cylinder volume [m³]
    /// - `dt` — time step [s]
    ///
    /// Returns `(energy_released_j, fuel_moles_burned)`.
    pub fn step(
        &mut self,
        gas_n_mol: f64,
        gas_temperature: f64,
        gas_pressure: f64,
        gas_fuel_fraction: f64,
        piston: &PistonGeometry,
        fuel: &Fuel,
        mean_piston_speed: f64,
        current_volume: f64,
        dt: f64,
    ) -> (f64, f64) {
        if !self.lit {
            return (0.0, 0.0);
        }

        // Equivalence ratio
        let er = if fuel.molecular_afr > 0.0 && gas_fuel_fraction > 1e-12 {
            // er = (fuel/O2_actual) / (fuel/O2_stoich) = (p_fuel / p_o2) * molecular_afr
            // Simplified: use the complement as O2 fraction
            let p_o2 = 0.21 * (1.0 - gas_fuel_fraction); // rough estimate
            if p_o2 > 1e-12 {
                (gas_fuel_fraction / p_o2) * fuel.molecular_afr
            } else {
                1.0
            }
        } else {
            1.0 // default stoichiometric if unknown
        };

        // Turbulent flame speed
        let flame_speed = fuel.turbulent_flame_speed(
            gas_temperature,
            gas_pressure,
            er,
            mean_piston_speed,
        );

        // Volume expansion ratio (piston moving during combustion)
        let expansion = if self.last_volume > 1e-12 {
            current_volume / self.last_volume
        } else {
            1.0
        };
        self.last_volume = current_volume;

        // Advance flame front
        let max_x = piston.bore_radius();
        let max_y = piston.max_cylinder_height();

        self.travel_x = (self.travel_x + flame_speed * dt).min(max_x);
        // Axial expansion includes volume expansion effect
        self.travel_y = (self.travel_y * expansion + flame_speed * dt).min(max_y);

        // Burned volume = π × travel_x² × travel_y  (cylindrical flame)
        let new_burned_volume = PI * self.travel_x * self.travel_x * self.travel_y;
        let delta_volume = (new_burned_volume - self.burned_volume).max(0.0);
        self.burned_volume = new_burned_volume;

        // Fraction of total cylinder volume burned this step
        let volume_fraction = if current_volume > 1e-12 {
            delta_volume / current_volume
        } else {
            0.0
        };

        // Moles of fuel burned this step
        let fuel_moles_burned = volume_fraction * gas_n_mol * gas_fuel_fraction * self.efficiency;

        // Energy released
        let mass_burned = fuel_moles_burned * fuel.molecular_mass;
        let energy = mass_burned * fuel.energy_density;

        // Check if combustion is complete (flame has filled the cylinder)
        if self.travel_x >= max_x * 0.99 && self.travel_y >= max_y * 0.99 {
            self.lit = false;
        }

        (energy, fuel_moles_burned)
    }

    /// Reset the combustion state (for cycle restart or engine stop).
    pub fn reset(&mut self) {
        self.travel_x = 0.0;
        self.travel_y = 0.0;
        self.burned_volume = 0.0;
        self.lit = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_piston() -> PistonGeometry {
        PistonGeometry::new(0.086, 0.086, 0.150, 13.0)
    }

    #[test]
    fn ignition_sets_lit() {
        let mut cc = CombustionChamber::new();
        assert!(!cc.is_lit());
        cc.ignite(0.0, 0.85, 50e-6);
        assert!(cc.is_lit());
    }

    #[test]
    fn step_releases_energy() {
        let mut cc = CombustionChamber::new();
        let piston = test_piston();
        let fuel = Fuel::gasoline();
        let volume = piston.cylinder_volume(0.1); // just past TDC

        cc.ignite(0.0, 0.85, volume);

        let (energy, moles) = cc.step(
            0.04,   // n_mol (typical)
            800.0,  // temperature K
            2e6,    // pressure Pa (20 bar, peak compression)
            0.016,  // fuel fraction (~stoichiometric for gasoline in air)
            &piston,
            &fuel,
            10.0,   // mean piston speed m/s
            volume,
            0.0001, // dt = 0.1 ms
        );
        assert!(energy > 0.0, "should release energy: {energy}");
        assert!(moles > 0.0, "should burn fuel: {moles}");
    }

    #[test]
    fn combustion_completes() {
        let mut cc = CombustionChamber::new();
        let piston = test_piston();
        let fuel = Fuel::gasoline();
        let volume = piston.cylinder_volume(0.1);

        cc.ignite(0.0, 0.85, volume);

        // Run many steps — flame should eventually fill the cylinder.
        // At 1000 K, 3 MPa, turbulent flame speed is ~10-40 m/s.
        // Bore radius = 43 mm → fill time ~1-4 ms.
        // dt=0.0001 × 1000 steps = 0.1 s — plenty of headroom.
        let mut total_energy = 0.0;
        for _ in 0..1_000 {
            if !cc.is_lit() {
                break;
            }
            let (e, _) = cc.step(
                0.04, 1000.0, 3e6, 0.016, &piston, &fuel, 10.0, volume, 0.0001,
            );
            total_energy += e;
        }
        assert!(!cc.is_lit(), "combustion should complete");
        assert!(total_energy > 0.0, "should have released energy");
    }
}
