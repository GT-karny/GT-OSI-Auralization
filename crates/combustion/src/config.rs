//! Engine configuration for the combustion simulation.

use std::f64::consts::PI;

use crate::cylinder_sim::ValveTiming;
use crate::fuel::Fuel;

/// Configuration for a complete engine simulation.
#[derive(Debug, Clone)]
pub struct EngineConfig {
    /// Human-readable engine name (for logging / display).
    pub name: String,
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
    /// Low-RPM valve timing specification.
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
    /// Redline RPM (informational, for powertrain crate linkage).
    pub redline_rpm: f64,

    // ---- VTEC / variable valve timing ----

    /// High-RPM valve timing (VTEC profile).  `None` = no variable
    /// valve timing (the engine uses `valve_timing` at all RPMs).
    pub vtec_timing: Option<ValveTiming>,
    /// RPM threshold for VTEC engagement.
    pub vtec_engagement_rpm: f64,
    /// Flow coefficient multiplier when VTEC is engaged.
    /// Higher lift → more effective flow area.  Typical 1.3–1.7.
    pub vtec_flow_multiplier: f64,
}

impl EngineConfig {
    /// 2.0L inline-4 naturally aspirated (Skyactiv-G-like).
    ///
    /// - 86 mm bore × 86 mm stroke = 499 cc × 4 = 1998 cc
    /// - Compression ratio 13:1
    /// - Firing order: 1-3-4-2  (evenly spaced)
    pub fn i4_2l_na() -> Self {
        let deg = PI / 180.0;

        // 4-cylinder even-firing: each cylinder fires 180° apart.
        // Firing order 1-3-4-2:
        let firing_offsets = vec![0.0, PI, 2.0 * PI, 3.0 * PI];

        Self {
            name: "Generic 2.0L I4 NA".into(),
            n_cylinders: 4,
            bore: 0.086,
            stroke: 0.086,
            con_rod_length: 0.086 * 1.75,
            compression_ratio: 13.0,
            firing_offsets,
            ignition_advance: 25.0 * deg,
            valve_timing: ValveTiming::typical(),
            fuel: Fuel::gasoline(),
            intake_pressure: 101_325.0,
            intake_temperature: 300.0,
            exhaust_runner_volume: 0.002,
            intake_k_flow: 2.0e-4,
            exhaust_k_flow: 2.5e-4,
            redline_rpm: 7000.0,
            vtec_timing: None,
            vtec_engagement_rpm: 9999.0, // effectively never
            vtec_flow_multiplier: 1.0,
        }
    }

    /// Honda B18C5 — 1.8L VTEC I4 (Integra Type R).
    ///
    /// From engine-sim `05_honda_vtec.mr`:
    /// - 81 mm bore × 87.2 mm stroke = 1797 cc
    /// - Compression ratio ~10.6:1
    /// - Redline 8400 rpm, rev limit 9400 rpm
    /// - Firing order: 1-3-4-2
    /// - VTEC crossover at ~5800 rpm
    ///
    /// Low cam: intake 210°/6.9mm, exhaust 190°/6.5mm, LSA 116°
    /// VTEC cam: intake 240°/11.5mm, exhaust 232°/10.5mm, LSA 100°
    pub fn b18c5_vtec() -> Self {
        let deg = PI / 180.0;
        let bore = 0.081;
        let stroke = 0.0872;
        let rod_length = 5.430 * 0.0254; // 5.430 inches → metres

        // Firing order 1-3-4-2 from .mr:
        //   wire1 at 0/4 cycle, wire3 at 3/4 cycle,
        //   wire4 at 2/4 cycle, wire2 at 1/4 cycle
        // → offsets: cyl0=0, cyl1=π, cyl2=3π, cyl3=2π
        let firing_offsets = vec![0.0, PI, 3.0 * PI, 2.0 * PI];

        // Compression ratio from geometry:
        // deck_height = stroke/2 + rod_length + compression_height
        // compression_height = 1.0 inch = 25.4mm
        let compression_height = 0.0254;
        let _deck_height = stroke / 2.0 + rod_length + compression_height;
        let bore_area = PI / 4.0 * bore * bore;
        let displaced = bore_area * stroke;
        let clearance_from_chamber = 41.6e-6; // 41.6 cc chamber volume
        let cr = (displaced + clearance_from_chamber) / clearance_from_chamber;

        // Low cam valve timing (duration/centre from .mr)
        let low_cam = ValveTiming {
            // Intake: duration 210°, centre 116° ATDC
            // Open = TDC_overlap − (centre − duration/2) etc.
            // Simplified to practical angles:
            intake_open: 345.0 * deg,   // 15° before TDC overlap
            intake_close: 585.0 * deg,  // 45° after BDC intake
            // Exhaust: duration 190°, centre 116° ATDC
            exhaust_open: 255.0 * deg,  // 25° before BDC power
            exhaust_close: 375.0 * deg, // 15° after TDC overlap
        };

        // VTEC cam: longer duration, more overlap
        let vtec_cam = ValveTiming {
            // Intake: duration 240°, centre 100° ATDC
            intake_open: 330.0 * deg,   // 30° before TDC overlap
            intake_close: 610.0 * deg,  // 70° after BDC intake
            // Exhaust: duration 232°, centre 100° ATDC
            exhaust_open: 234.0 * deg,  // 46° before BDC power
            exhaust_close: 386.0 * deg, // 26° after TDC overlap
        };

        Self {
            name: "Honda B18C5 VTEC".into(),
            n_cylinders: 4,
            bore,
            stroke,
            con_rod_length: rod_length,
            compression_ratio: cr.min(12.0), // clamp to reasonable
            firing_offsets,
            ignition_advance: 30.0 * deg, // from timing curve
            valve_timing: low_cam,
            fuel: Fuel {
                max_efficiency: 0.75, // from .mr
                ..Fuel::gasoline()
            },
            intake_pressure: 101_325.0,
            intake_temperature: 300.0,
            exhaust_runner_volume: 0.003, // slightly larger (4-2-1 header)
            intake_k_flow: 2.5e-4,
            exhaust_k_flow: 2.0e-4,
            redline_rpm: 8400.0,
            vtec_timing: Some(vtec_cam),
            vtec_engagement_rpm: 5800.0,
            // Lift ratio: VTEC 11.5mm / low 6.9mm ≈ 1.67
            vtec_flow_multiplier: 1.67,
        }
    }

    /// BMW M52B28 — 2.8L inline-6 (E36 328i).
    ///
    /// From engine-sim `M52B28.mr`:
    /// - 84 mm bore × 84 mm stroke = 2793 cc
    /// - Compression ratio ~10.2:1
    /// - Redline 7000 rpm
    /// - Firing order: 1-5-3-6-2-4 (even-fire I6, 120° spacing)
    pub fn m52b28() -> Self {
        let deg = PI / 180.0;
        let bore = 0.084;
        let stroke = 0.084; // throw 42mm × 2
        let rod_length = 0.135; // 135mm from .mr

        // Rod journal angles from .mr: 0, 120, 240, 240, 120, 0
        // Firing order 1-5-3-6-2-4 → connect_wire offsets:
        //   wire1=0/6, wire5=1/6, wire3=2/6, wire6=3/6, wire2=4/6, wire4=5/6
        // In crank angle (720° cycle / 6 = 120° between firings):
        let firing_offsets = vec![
            0.0,                    // cyl 0 (wire1)
            4.0 * 120.0 * deg,     // cyl 1 (wire2) = 480°
            2.0 * 120.0 * deg,     // cyl 2 (wire3) = 240°
            5.0 * 120.0 * deg,     // cyl 3 (wire4) = 600°
            1.0 * 120.0 * deg,     // cyl 4 (wire5) = 120°
            3.0 * 120.0 * deg,     // cyl 5 (wire6) = 360°
        ];

        // Compression ratio: chamber_volume = 34cc
        let bore_area = PI / 4.0 * bore * bore;
        let displaced = bore_area * stroke;
        let chamber_volume = 34.0e-6; // 34 cc
        let cr = (displaced + chamber_volume) / chamber_volume;

        // Cam: duration 210° at 50thou, lift 9mm, LSA 110°
        let valve_timing = ValveTiming {
            intake_open: 345.0 * deg,
            intake_close: 590.0 * deg,
            exhaust_open: 245.0 * deg,
            exhaust_close: 375.0 * deg,
        };

        Self {
            name: "BMW M52B28".into(),
            n_cylinders: 6,
            bore,
            stroke,
            con_rod_length: rod_length,
            compression_ratio: cr.min(12.0),
            firing_offsets,
            ignition_advance: 30.0 * deg,
            valve_timing,
            fuel: Fuel::gasoline(),
            intake_pressure: 101_325.0,
            intake_temperature: 300.0,
            exhaust_runner_volume: 0.005, // larger for I6 dual exhaust
            intake_k_flow: 2.5e-4,
            exhaust_k_flow: 2.5e-4,
            redline_rpm: 7000.0,
            vtec_timing: None,
            vtec_engagement_rpm: 9999.0,
            vtec_flow_multiplier: 1.0,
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
    fn b18c5_displacement() {
        let cfg = EngineConfig::b18c5_vtec();
        let cc = cfg.displacement_cc();
        assert!(
            (cc - 1797.0).abs() < 10.0,
            "B18C5 displacement = {cc} cc, expected ~1797"
        );
    }

    #[test]
    fn m52b28_displacement() {
        let cfg = EngineConfig::m52b28();
        let cc = cfg.displacement_cc();
        assert!(
            (cc - 2793.0).abs() < 10.0,
            "M52B28 displacement = {cc} cc, expected ~2793"
        );
    }

    #[test]
    fn b18c5_has_vtec() {
        let cfg = EngineConfig::b18c5_vtec();
        assert!(cfg.vtec_timing.is_some(), "B18C5 should have VTEC");
        assert!((cfg.vtec_engagement_rpm - 5800.0).abs() < 1.0);
    }

    #[test]
    fn m52b28_no_vtec() {
        let cfg = EngineConfig::m52b28();
        assert!(cfg.vtec_timing.is_none(), "M52B28 should not have VTEC");
    }

    #[test]
    fn firing_offsets_count() {
        assert_eq!(EngineConfig::i4_2l_na().firing_offsets.len(), 4);
        assert_eq!(EngineConfig::b18c5_vtec().firing_offsets.len(), 4);
        assert_eq!(EngineConfig::m52b28().firing_offsets.len(), 6);
    }
}
