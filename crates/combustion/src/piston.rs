//! Analytical slider-crank kinematics.
//!
//! Replaces engine-sim's rigid-body solver with closed-form equations.
//! Given a crank angle θ, compute piston position, cylinder volume,
//! and rate of volume change — everything needed to drive the gas
//! dynamics without a constraint solver.

use std::f64::consts::PI;

/// Piston and cylinder geometry for one cylinder.
///
/// All lengths in metres, angles in radians.
#[derive(Debug, Clone)]
pub struct PistonGeometry {
    /// Cylinder bore diameter  [m].
    pub bore: f64,
    /// Piston stroke  [m]  (= 2 × crank throw).
    pub stroke: f64,
    /// Connecting-rod centre-to-centre length  [m].
    pub con_rod_length: f64,
    /// Static compression ratio  (V_max / V_min).
    pub compression_ratio: f64,

    // ---- derived (cached at construction) ----
    /// Crank throw = stroke / 2  [m].
    crank_throw: f64,
    /// Bore cross-sectional area  [m²].
    bore_area: f64,
    /// Swept / displaced volume per cylinder  [m³].
    displaced_volume: f64,
    /// Clearance volume at TDC  [m³].
    clearance_volume: f64,
    /// Piston position at BDC (maximum distance from crank centre)  [m].
    x_bdc: f64,
    /// Piston position at TDC (minimum distance from crank centre)  [m].
    #[allow(dead_code)]
    x_tdc: f64,
}

impl PistonGeometry {
    /// Construct from physical dimensions.
    ///
    /// `con_rod_ratio` is the connecting-rod-to-crank-throw ratio
    /// (typically 1.5–2.0 for automotive engines).  If you don't know
    /// the rod length, pass `con_rod_length = stroke * 1.75`.
    pub fn new(bore: f64, stroke: f64, con_rod_length: f64, compression_ratio: f64) -> Self {
        let crank_throw = stroke / 2.0;
        let bore_area = PI / 4.0 * bore * bore;
        let displaced_volume = bore_area * stroke;
        let clearance_volume = displaced_volume / (compression_ratio - 1.0);

        // BDC: θ = 0 (or π depending on convention)
        // Using θ = 0 = BDC convention:
        //   x_bdc = r + l  (piston furthest from crank centre)
        //   x_tdc = l - r  (piston closest)
        let x_bdc = crank_throw + con_rod_length;
        let x_tdc = con_rod_length - crank_throw;

        Self {
            bore,
            stroke,
            con_rod_length,
            compression_ratio,
            crank_throw,
            bore_area,
            displaced_volume,
            clearance_volume,
            x_bdc,
            x_tdc,
        }
    }

    /// Piston distance from crank centre  [m].
    ///
    /// `theta` is the crank angle in radians where **0 = TDC firing**
    /// (standard thermodynamic convention):
    /// - θ = 0   → TDC (minimum volume, start of power stroke)
    /// - θ = π   → BDC (maximum volume)
    /// - θ = 2π  → TDC again (start of intake or exhaust)
    #[inline]
    pub fn piston_position(&self, theta: f64) -> f64 {
        let r = self.crank_throw;
        let l = self.con_rod_length;
        // x = r·cos(θ) + √(l² − r²·sin²(θ))
        r * theta.cos() + (l * l - r * r * theta.sin().powi(2)).max(0.0).sqrt()
    }

    /// Instantaneous cylinder volume  [m³].
    ///
    /// `theta` follows the same convention as `piston_position`.
    #[inline]
    pub fn cylinder_volume(&self, theta: f64) -> f64 {
        let x = self.piston_position(theta);
        // V = V_clearance + A_bore × (x_tdc_max - x)
        // At TDC (θ=0): x = r + l = x_bdc... wait, that's BDC.
        // With θ=0 = TDC: x(0) = r·cos(0) + √(l²-0) = r + l = x_bdc
        // Hmm, that's actually BDC distance. Let me re-derive.
        //
        // Standard slider-crank: x(θ) = r·cos(θ) + √(l² − r²·sin²(θ))
        // At θ=0 (TDC): x = r + l  (maximum, piston far from head)
        // At θ=π (BDC): x = -r + l = l - r  (minimum)
        //
        // Wait — the convention matters. If θ=0 is TDC, then
        // cos(0) = 1, so x = r + l. But TDC should be minimum
        // volume (piston closest to head). This means x is the
        // distance from crank centre, and the piston is closest to
        // the head when x is *maximum* (piston at top).
        //
        // Volume = V_clearance + bore_area × (x_max - x)
        // where x_max = r + l (the TDC position, maximum x value).
        //
        // At TDC (θ=0): V = V_clearance + 0 = V_clearance  ✓
        // At BDC (θ=π): V = V_clearance + bore_area × (r+l - (l-r))
        //              = V_clearance + bore_area × 2r
        //              = V_clearance + bore_area × stroke
        //              = V_clearance + V_displaced  ✓
        self.clearance_volume + self.bore_area * (self.x_bdc - x)
    }

    /// Rate of volume change dV/dθ  [m³/rad].
    ///
    /// Computed analytically from the slider-crank derivative.
    #[inline]
    pub fn volume_derivative(&self, theta: f64) -> f64 {
        let r = self.crank_throw;
        let l = self.con_rod_length;
        let sin_t = theta.sin();
        let cos_t = theta.cos();
        let denom = (l * l - r * r * sin_t * sin_t).max(1e-12).sqrt();
        // dx/dθ = -r·sin(θ) - r²·sin(θ)·cos(θ) / √(l² − r²·sin²(θ))
        let dx_dtheta = -r * sin_t - r * r * sin_t * cos_t / denom;
        // dV/dθ = -bore_area × dx/dθ  (volume increases when x decreases)
        -self.bore_area * dx_dtheta
    }

    /// Mean piston speed  [m/s].
    #[inline]
    pub fn mean_piston_speed(&self, rpm: f64) -> f64 {
        2.0 * self.stroke * rpm / 60.0
    }

    /// Displaced volume per cylinder  [m³].
    #[inline]
    pub fn displaced_volume(&self) -> f64 {
        self.displaced_volume
    }

    /// Clearance volume  [m³].
    #[inline]
    pub fn clearance_volume(&self) -> f64 {
        self.clearance_volume
    }

    /// Bore area  [m²].
    #[inline]
    pub fn bore_area(&self) -> f64 {
        self.bore_area
    }

    /// Bore radius  [m].
    #[inline]
    pub fn bore_radius(&self) -> f64 {
        self.bore / 2.0
    }

    /// Maximum cylinder height at BDC (piston position + clearance).
    /// Used for flame travel limit.
    #[inline]
    pub fn max_cylinder_height(&self) -> f64 {
        self.stroke + self.clearance_volume / self.bore_area
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_piston() -> PistonGeometry {
        // Typical 2.0L I4: 86mm bore × 86mm stroke, CR=13:1 (Skyactiv-G)
        PistonGeometry::new(
            0.086, // bore 86mm
            0.086, // stroke 86mm
            0.150, // con rod 150mm
            13.0,  // compression ratio
        )
    }

    #[test]
    fn volume_at_tdc() {
        let p = test_piston();
        let v_tdc = p.cylinder_volume(0.0);
        let expected = p.clearance_volume();
        assert!(
            (v_tdc - expected).abs() / expected < 1e-6,
            "V(TDC) = {v_tdc}, expected {expected}"
        );
    }

    #[test]
    fn volume_at_bdc() {
        let p = test_piston();
        let v_bdc = p.cylinder_volume(PI);
        let expected = p.clearance_volume() + p.displaced_volume();
        assert!(
            (v_bdc - expected).abs() / expected < 1e-4,
            "V(BDC) = {v_bdc}, expected {expected}"
        );
    }

    #[test]
    fn compression_ratio_check() {
        let p = test_piston();
        let v_max = p.cylinder_volume(PI);
        let v_min = p.cylinder_volume(0.0);
        let cr = v_max / v_min;
        assert!(
            (cr - 13.0).abs() < 0.05,
            "CR = {cr}, expected 13.0"
        );
    }

    #[test]
    fn volume_derivative_sign() {
        let p = test_piston();
        // Just past TDC (θ slightly > 0), volume should be increasing
        let dv = p.volume_derivative(0.1);
        assert!(dv > 0.0, "dV/dθ should be positive just after TDC");
        // Just past BDC (θ slightly > π), volume should be decreasing
        let dv2 = p.volume_derivative(PI + 0.1);
        assert!(dv2 < 0.0, "dV/dθ should be negative just after BDC");
    }

    #[test]
    fn mean_piston_speed() {
        let p = test_piston();
        let mps = p.mean_piston_speed(3000.0);
        // 2 × 0.086 × 3000 / 60 = 8.6 m/s
        assert!((mps - 8.6).abs() < 0.01, "MPS = {mps}, expected 8.6");
    }
}
