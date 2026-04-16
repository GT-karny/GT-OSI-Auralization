//! Engine configuration for the combustion simulation.

use std::f64::consts::PI;

use crate::cylinder_sim::ValveTiming;
use crate::fuel::Fuel;

/// Configuration for a complete engine simulation.
#[derive(Debug, Clone)]
pub struct EngineConfig {
    /// Number of cylinders.
    pub n_cylinders: u8,
    /// Cylinder bore  [m].
    pub bore: f64,
    /// Piston stroke  [m].
    pub stroke: f64,
    /// Connecting rod length  [m].
    pub con_rod_length: f64,
    /// Static compression ratio.
    pub compression_ratio: f64,
    /// Firing order offsets in crank angle [rad].
    /// Length must equal `n_cylinders`.  Each entry is the crank angle
    /// offset from cylinder 0's TDC firing.  For a 4-cylinder with
    /// 1-3-4-2 firing order these would be `[0, 2π, 3π, π]`.
    pub firing_offsets: Vec<f64>,
    /// Ignition advance  [rad before TDC firing].
    pub ignition_advance: f64,
    /// Valve timing specification.
    pub valve_timing: ValveTiming,
    /// Fuel properties.
    pub fuel: Fuel,
    /// Intake manifold pressure  [Pa].
    /// Atmospheric for NA, above atmospheric for turbo.
    pub intake_pressure: f64,
    /// Intake temperature  [K].
    pub intake_temperature: f64,
    /// Exhaust runner volume  [m³].
    /// Shared collector volume downstream of all cylinders.
    pub exhaust_runner_volume: f64,
    /// Intake valve flow coefficient  [m²].
    pub intake_k_flow: f64,
    /// Exhaust valve flow coefficient  [m²].
    pub exhaust_k_flow: f64,
}

impl EngineConfig {
    /// 2.0L inline-4 naturally aspirated (Skyactiv-G-like).
    ///
    /// - 86 mm bore × 86 mm stroke = 499 cc × 4 = 1998 cc
    /// - Compression ratio 13:1
    /// - Firing order: 1-3-4-2  (evenly spaced)
    pub fn i4_2l_na() -> Self {
        let bore = 0.086;
        let stroke = 0.086;
        let n_cyl: u8 = 4;
        let deg = PI / 180.0;

        // 4-cylinder even-firing: each cylinder fires 180° apart.
        // Firing order 1-3-4-2 in crank-angle terms:
        //   Cylinder 0 (cyl 1): 0°
        //   Cylinder 1 (cyl 3): 180° = π
        //   Cylinder 2 (cyl 4): 360° = 2π
        //   Cylinder 3 (cyl 2): 540° = 3π
        let firing_offsets = vec![0.0, PI, 2.0 * PI, 3.0 * PI];

        Self {
            n_cylinders: n_cyl,
            bore,
            stroke,
            con_rod_length: stroke * 1.75, // typical rod ratio
            compression_ratio: 13.0,
            firing_offsets,
            ignition_advance: 25.0 * deg, // 25° BTDC
            valve_timing: ValveTiming::typical(),
            fuel: Fuel::gasoline(),
            intake_pressure: 101_325.0, // 1 atm (NA)
            intake_temperature: 300.0,
            exhaust_runner_volume: 0.002, // 2 litres
            intake_k_flow: 2.0e-4,
            exhaust_k_flow: 2.5e-4,
        }
    }

    /// Total engine displacement  [m³].
    pub fn displacement(&self) -> f64 {
        let bore_area = PI / 4.0 * self.bore * self.bore;
        bore_area * self.stroke * self.n_cylinders as f64
    }

    /// Total displacement in cc (for display).
    pub fn displacement_cc(&self) -> f64 {
        self.displacement() * 1e6
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn i4_2l_displacement() {
        let cfg = EngineConfig::i4_2l_na();
        let cc = cfg.displacement_cc();
        assert!(
            (cc - 1998.0).abs() < 5.0,
            "displacement = {cc} cc, expected ~1998"
        );
    }

    #[test]
    fn firing_offsets_count() {
        let cfg = EngineConfig::i4_2l_na();
        assert_eq!(cfg.firing_offsets.len(), cfg.n_cylinders as usize);
    }
}
