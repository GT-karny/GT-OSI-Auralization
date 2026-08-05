//! Ideal-gas thermodynamic state container.
//!
//! Ported from engine-sim's `GasSystem`.  Tracks pressure, volume,
//! temperature, mole count, kinetic energy, and gas composition for
//! one lumped control volume (cylinder, exhaust runner, etc.).

/// Universal gas constant  J / (mol · K).
pub const R: f64 = 8.314_462_618_153_24;

/// Molecular mass of air  kg / mol  (≈ 29 g/mol).
pub const AIR_MOLECULAR_MASS: f64 = 29.0e-3;

/// Standard atmospheric pressure  Pa.
pub const ATM: f64 = 101_325.0;

/// Mole fractions in a gas mixture.
#[derive(Debug, Clone, Copy)]
pub struct GasMix {
    pub fuel: f64,
    pub o2: f64,
    pub n2: f64,
    pub co2: f64,
    pub h2o: f64,
}

impl GasMix {
    /// Standard dry air composition (no fuel).
    pub fn air() -> Self {
        Self {
            fuel: 0.0,
            o2: 0.21,
            n2: 0.79,
            co2: 0.0,
            h2o: 0.0,
        }
    }

    /// Total mole fraction (should be 1.0 for a valid mix).
    pub fn total(&self) -> f64 {
        self.fuel + self.o2 + self.n2 + self.co2 + self.h2o
    }

    /// Inert fraction (everything that is neither fuel nor O2).
    pub fn inert(&self) -> f64 {
        self.n2 + self.co2 + self.h2o
    }
}

/// Lumped-parameter ideal-gas control volume.
///
/// All quantities are in SI units:
/// - energy in joules, volume in m³, moles in mol, pressure in Pa,
///   temperature in kelvin.
#[derive(Debug, Clone)]
pub struct GasSystem {
    /// Internal (thermal) kinetic energy  [J].
    /// Related to temperature via  `E_k = 0.5 × DoF × n × R × T`.
    e_k: f64,
    /// Total moles of gas in the volume  [mol].
    n_mol: f64,
    /// Current volume  [m³].
    v: f64,
    /// Degrees of freedom of the gas mixture (5 for diatomic air at
    /// moderate temperatures).
    dof: f64,
    /// Gas composition as mole fractions.
    mix: GasMix,
}

impl GasSystem {
    /// Create a gas system from initial conditions.
    pub fn new(volume: f64, pressure: f64, temperature: f64) -> Self {
        let dof = 5.0; // diatomic air default
                       // n = P × V / (R × T)
        let n_mol = (pressure * volume) / (R * temperature);
        // E_k = 0.5 × DoF × n × R × T
        let e_k = 0.5 * dof * n_mol * R * temperature;
        Self {
            e_k,
            n_mol,
            v: volume,
            dof,
            mix: GasMix::air(),
        }
    }

    /// Create from explicit state (for exhaust runner, atmosphere, etc.).
    pub fn from_state(e_k: f64, n_mol: f64, volume: f64, dof: f64, mix: GasMix) -> Self {
        Self {
            e_k,
            n_mol,
            v: volume,
            dof,
            mix,
        }
    }

    // ---- State queries ----

    /// Pressure  [Pa].
    #[inline]
    pub fn pressure(&self) -> f64 {
        if self.v <= 0.0 || self.n_mol <= 0.0 {
            return 0.0;
        }
        self.e_k / (0.5 * self.dof * self.v)
    }

    /// Temperature  [K].
    #[inline]
    pub fn temperature(&self) -> f64 {
        if self.n_mol <= 1e-12 {
            return 300.0; // safe default
        }
        self.e_k / (0.5 * self.dof * self.n_mol * R)
    }

    /// Heat-capacity ratio  γ = 1 + 2/DoF.
    #[inline]
    pub fn gamma(&self) -> f64 {
        1.0 + 2.0 / self.dof
    }

    /// Speed of sound  [m/s].
    #[inline]
    pub fn speed_of_sound(&self) -> f64 {
        let p = self.pressure();
        let rho = self.density();
        if rho <= 0.0 {
            return 343.0; // standard air fallback
        }
        (self.gamma() * p / rho).sqrt()
    }

    /// Approximate density  [kg/m³]  using air molecular mass.
    #[inline]
    pub fn density(&self) -> f64 {
        if self.v <= 0.0 {
            return 0.0;
        }
        AIR_MOLECULAR_MASS * self.n_mol / self.v
    }

    /// Volume  [m³].
    #[inline]
    pub fn volume(&self) -> f64 {
        self.v
    }

    /// Moles  [mol].
    #[inline]
    pub fn n_mol(&self) -> f64 {
        self.n_mol
    }

    /// Internal energy  [J].
    #[inline]
    pub fn energy(&self) -> f64 {
        self.e_k
    }

    /// Gas composition.
    #[inline]
    pub fn mix(&self) -> &GasMix {
        &self.mix
    }

    /// Degrees of freedom.
    #[inline]
    pub fn dof(&self) -> f64 {
        self.dof
    }

    // ---- State mutation (the "sim" part) ----

    /// Change the volume (piston work).  Adjusts `E_k` to conserve
    /// the adiabatic invariant: `P × V^γ = const` is approximated by
    /// keeping entropy constant.  For small `dv` this is equivalent to
    /// `dE_k = −P × dV`.
    pub fn change_volume(&mut self, dv: f64) {
        let p = self.pressure();
        // First-order work term: dE = -P dV
        self.e_k -= p * dv;
        self.v += dv;
        // Clamp to prevent numerical blow-up
        if self.v < 1e-12 {
            self.v = 1e-12;
        }
        if self.e_k < 0.0 {
            self.e_k = 1e-6;
        }
    }

    /// Directly inject thermal energy (combustion heat release).
    pub fn change_energy(&mut self, de: f64) {
        self.e_k += de;
        if self.e_k < 0.0 {
            self.e_k = 1e-6;
        }
    }

    /// Set volume directly (used when piston position is known
    /// analytically rather than integrated).
    pub fn set_volume(&mut self, v: f64) {
        let dv = v - self.v;
        self.change_volume(dv);
    }

    /// Add moles from an external source at a given temperature and
    /// composition.  Energy is added consistent with the source
    /// temperature.
    pub fn add_gas(&mut self, dn: f64, source_temp: f64, source_mix: &GasMix) {
        if dn <= 0.0 {
            return;
        }
        let de = 0.5 * self.dof * dn * R * source_temp;
        let total_n = self.n_mol + dn;
        if total_n > 0.0 {
            let w_old = self.n_mol / total_n;
            let w_new = dn / total_n;
            self.mix = GasMix {
                fuel: self.mix.fuel * w_old + source_mix.fuel * w_new,
                o2: self.mix.o2 * w_old + source_mix.o2 * w_new,
                n2: self.mix.n2 * w_old + source_mix.n2 * w_new,
                co2: self.mix.co2 * w_old + source_mix.co2 * w_new,
                h2o: self.mix.h2o * w_old + source_mix.h2o * w_new,
            };
        }
        self.n_mol = total_n;
        self.e_k += de;
    }

    /// Remove moles (exhaust blowdown).  Energy removed is
    /// proportional to the fraction of gas leaving.
    pub fn remove_gas(&mut self, dn: f64) {
        if dn <= 0.0 || self.n_mol <= 0.0 {
            return;
        }
        let fraction = (dn / self.n_mol).min(1.0);
        self.e_k *= 1.0 - fraction;
        self.n_mol -= dn;
        if self.n_mol < 1e-12 {
            self.n_mol = 1e-12;
        }
        if self.e_k < 0.0 {
            self.e_k = 1e-6;
        }
    }

    /// Stoichiometric combustion reaction.
    ///
    /// ```text
    /// 25 O2  +  2 C8H16  →  16 CO2  +  18 H2O
    /// ```
    ///
    /// Burns up to `max_fuel_moles` of fuel, limited by available O2.
    /// Returns the moles of fuel actually burned.
    pub fn react(&mut self, max_fuel_moles: f64) -> f64 {
        // Stoichiometric O2 / fuel molar ratio: 25 / 2 = 12.5
        const O2_PER_FUEL: f64 = 12.5;
        // Product moles per fuel mole consumed:
        //   16 CO2 + 18 H2O = 34 product moles per 2 fuel = 17 per fuel
        // Reactant moles consumed per fuel mole:
        //   1 fuel + 12.5 O2 = 13.5 per fuel
        const PRODUCTS_PER_FUEL: f64 = 17.0;
        const REACTANTS_PER_FUEL: f64 = 13.5;

        let available_fuel = self.n_mol * self.mix.fuel;
        let available_o2 = self.n_mol * self.mix.o2;
        let fuel_limited = max_fuel_moles.min(available_fuel);
        let o2_limited = available_o2 / O2_PER_FUEL;
        let burned = fuel_limited.min(o2_limited).max(0.0);

        if burned < 1e-18 {
            return 0.0;
        }

        // Update mole counts (composition shift).
        let fuel_fraction_burned = burned / self.n_mol.max(1e-18);
        let o2_fraction_burned = (burned * O2_PER_FUEL) / self.n_mol.max(1e-18);
        let product_fraction = (burned * PRODUCTS_PER_FUEL) / self.n_mol.max(1e-18);

        self.mix.fuel -= fuel_fraction_burned;
        self.mix.o2 -= o2_fraction_burned;
        // Distribute products as CO2 and H2O (16:18 ratio).
        self.mix.co2 += product_fraction * (16.0 / 34.0);
        self.mix.h2o += product_fraction * (18.0 / 34.0);

        // Net mole change: products - reactants.
        let dn = burned * (PRODUCTS_PER_FUEL - REACTANTS_PER_FUEL);
        self.n_mol += dn;

        // Clamp fractions (numerical safety).
        self.mix.fuel = self.mix.fuel.max(0.0);
        self.mix.o2 = self.mix.o2.max(0.0);

        burned
    }

    /// Reset to initial atmospheric conditions at a given temperature.
    pub fn reset(&mut self, pressure: f64, temperature: f64) {
        self.n_mol = (pressure * self.v) / (R * temperature);
        self.e_k = 0.5 * self.dof * self.n_mol * R * temperature;
        self.mix = GasMix::air();
    }

    /// Choked flow factor: `(2 / (γ + 1)) ^ (γ / (γ - 1))`.
    /// Below this pressure ratio, flow is choked (sonic at throat).
    pub fn choked_flow_limit(&self) -> f64 {
        let g = self.gamma();
        (2.0 / (g + 1.0)).powf(g / (g - 1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ideal_gas_self_consistency() {
        let gas = GasSystem::new(1e-3, ATM, 300.0);
        let p = gas.pressure();
        let t = gas.temperature();
        let n = gas.n_mol();
        let v = gas.volume();
        // P × V = n × R × T
        let lhs = p * v;
        let rhs = n * R * t;
        assert!((lhs - rhs).abs() / rhs < 1e-10, "PV={lhs}, nRT={rhs}");
    }

    #[test]
    fn gamma_diatomic() {
        let gas = GasSystem::new(1e-3, ATM, 300.0);
        assert!((gas.gamma() - 1.4).abs() < 1e-10);
    }

    #[test]
    fn choked_flow_limit_value() {
        let gas = GasSystem::new(1e-3, ATM, 300.0);
        let limit = gas.choked_flow_limit();
        // For γ = 1.4: (2/2.4)^(1.4/0.4) = 0.8333^3.5 ≈ 0.5283
        assert!((limit - 0.5283).abs() < 0.001, "choked limit = {limit}");
    }

    #[test]
    fn combustion_stoichiometry() {
        // Start with stoichiometric fuel-air mix
        let mut gas = GasSystem::new(1e-3, ATM, 600.0);
        // Inject fuel to get a stoichiometric mix (O2/fuel = 12.5)
        let o2_moles = gas.n_mol() * gas.mix().o2;
        let fuel_moles = o2_moles / 12.5;
        let _fuel_fraction = fuel_moles / (gas.n_mol() + fuel_moles);
        gas.add_gas(
            fuel_moles,
            300.0,
            &GasMix {
                fuel: 1.0,
                o2: 0.0,
                n2: 0.0,
                co2: 0.0,
                h2o: 0.0,
            },
        );
        let burned = gas.react(fuel_moles * 2.0); // offer more than available
                                                  // Should burn approximately the fuel we added
        assert!(burned > 0.0, "no fuel burned");
        assert!(
            (burned - fuel_moles).abs() / fuel_moles < 0.01,
            "burned={burned}, expected≈{fuel_moles}"
        );
    }

    #[test]
    fn energy_injection_raises_pressure() {
        let mut gas = GasSystem::new(1e-3, ATM, 300.0);
        let p0 = gas.pressure();
        gas.change_energy(100.0); // 100 J
        let p1 = gas.pressure();
        assert!(p1 > p0, "pressure should rise after energy injection");
    }

    #[test]
    fn volume_decrease_raises_pressure() {
        let mut gas = GasSystem::new(1e-3, ATM, 300.0);
        let p0 = gas.pressure();
        gas.change_volume(-0.5e-3); // halve the volume
        let p1 = gas.pressure();
        assert!(p1 > p0, "compression should raise pressure");
    }
}
