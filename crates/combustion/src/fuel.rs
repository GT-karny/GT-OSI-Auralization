//! Fuel properties and Metghalchi-Keck laminar burning velocity model.
//!
//! Ported from engine-sim's `Fuel`.

/// Fuel properties and flame-speed model.
#[derive(Debug, Clone)]
pub struct Fuel {
    /// Energy density  [J/kg].
    pub energy_density: f64,
    /// Molecular mass  [kg/mol].
    pub molecular_mass: f64,
    /// Stoichiometric molar O2-to-fuel ratio (12.5 for C8H16).
    pub molecular_afr: f64,
    /// Maximum combustion efficiency  [0–1].
    pub max_efficiency: f64,
    /// Stochastic efficiency spread  [0–1].
    pub efficiency_randomness: f64,
}

impl Fuel {
    /// Standard gasoline (octane C8H16 approximation).
    pub fn gasoline() -> Self {
        Self {
            energy_density: 43.5e6,   // 43.5 MJ/kg
            molecular_mass: 112.0e-3, // 112 g/mol (C8H16)
            molecular_afr: 12.5,
            max_efficiency: 0.85,
            efficiency_randomness: 0.15,
        }
    }

    /// Metghalchi-Keck laminar burning velocity  [m/s].
    ///
    /// Reference: Metghalchi & Keck, "Burning velocities of mixtures
    /// of air with methanol, isooctane, and indolene at high pressure
    /// and temperature", Combustion and Flame, 1982.
    ///
    /// `er` is the equivalence ratio = (actual fuel/air) / (stoich fuel/air).
    /// `temperature` in kelvin, `pressure` in pascals.
    pub fn laminar_burning_velocity(&self, temperature: f64, pressure: f64, er: f64) -> f64 {
        const T_REF: f64 = 298.0; // K
        const P_REF: f64 = 101_325.0; // Pa (1 atm)

        // Metghalchi-Keck constants for isooctane
        const ER_M: f64 = 1.21; // equivalence ratio at max S_L
        const B_M: f64 = 0.305; // m/s — base velocity at ER_M
        const B_ER: f64 = -0.549; // m/s — ER correction coefficient

        // Reference burning velocity at standard conditions
        let s_l_0 = B_M + B_ER * (er - ER_M).powi(2);

        // Temperature exponent
        let alpha = 2.4 - 0.271 * er.powi(3); // simplified from er^3.51

        // Pressure exponent
        let beta = -0.357 + 0.14 * er.powi(2); // simplified from er^2.77

        let t_ratio = (temperature / T_REF).max(0.1);
        let p_ratio = (pressure / P_REF).max(0.01);

        let s_l = s_l_0 * t_ratio.powf(alpha) * p_ratio.powf(beta);
        s_l.max(0.01) // clamp to prevent zero/negative
    }

    /// Turbulent flame speed estimate  [m/s].
    ///
    /// A simple multiplier of the laminar speed based on turbulence
    /// intensity (approximated from mean piston speed).  Real engines
    /// see turbulent/laminar ratios of 5–50×.
    pub fn turbulent_flame_speed(
        &self,
        temperature: f64,
        pressure: f64,
        er: f64,
        mean_piston_speed: f64,
    ) -> f64 {
        let s_l = self.laminar_burning_velocity(temperature, pressure, er);

        // Turbulence intensity ≈ 0.5 × mean piston speed (simplified).
        // Turbulent/laminar ratio follows a square-root-like scaling
        // in the flamelet regime.
        let turbulence_intensity = 0.5 * mean_piston_speed;
        let ratio = if s_l > 0.01 {
            1.0 + 2.0 * (turbulence_intensity / s_l).sqrt()
        } else {
            1.0
        };

        s_l * ratio
    }

    /// Combustion efficiency for a given turbulence level and
    /// stochastic perturbation `rand01` ∈ [0, 1].
    pub fn combustion_efficiency(&self, mean_piston_speed: f64, rand01: f64) -> f64 {
        // Higher turbulence → better mixing → higher efficiency
        let turbulence_factor = (mean_piston_speed / 20.0).min(1.0).max(0.0);
        let base = self.max_efficiency * (0.7 + 0.3 * turbulence_factor);
        let random_spread = self.efficiency_randomness * (2.0 * rand01 - 1.0);
        (base + random_spread).clamp(0.3, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn laminar_velocity_at_standard_conditions() {
        let fuel = Fuel::gasoline();
        // Stoichiometric (ER = 1.0) at standard T and P
        let s_l = fuel.laminar_burning_velocity(298.0, 101_325.0, 1.0);
        // Literature value for isooctane at stoich/standard: ~0.33-0.38 m/s
        assert!(
            s_l > 0.25 && s_l < 0.50,
            "S_L at standard conditions = {s_l} m/s, expected 0.25-0.50"
        );
    }

    #[test]
    fn higher_temperature_increases_flame_speed() {
        let fuel = Fuel::gasoline();
        let s_low = fuel.laminar_burning_velocity(298.0, 101_325.0, 1.0);
        let s_high = fuel.laminar_burning_velocity(600.0, 101_325.0, 1.0);
        assert!(s_high > s_low, "higher T should increase flame speed");
    }

    #[test]
    fn turbulent_faster_than_laminar() {
        let fuel = Fuel::gasoline();
        let s_l = fuel.laminar_burning_velocity(600.0, 500_000.0, 1.0);
        let s_t = fuel.turbulent_flame_speed(600.0, 500_000.0, 1.0, 10.0);
        assert!(s_t > s_l, "turbulent should be faster than laminar");
    }

    #[test]
    fn efficiency_in_valid_range() {
        let fuel = Fuel::gasoline();
        for &r in &[0.0, 0.25, 0.5, 0.75, 1.0] {
            let eff = fuel.combustion_efficiency(10.0, r);
            assert!(eff >= 0.3 && eff <= 1.0, "efficiency {eff} out of range");
        }
    }
}
