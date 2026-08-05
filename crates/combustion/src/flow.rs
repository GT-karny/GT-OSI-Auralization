//! Compressible flow between two gas volumes.
//!
//! Ported from engine-sim's `GasSystem::flow()`.  Implements the
//! standard isentropic nozzle equation with choked-flow limiting.

use crate::gas_system::{GasSystem, R};

/// Result of a flow calculation between two volumes.
#[derive(Debug, Clone, Copy)]
pub struct FlowResult {
    /// Mass flow rate  [mol/s].  Positive = from `upstream` to
    /// `downstream`.
    pub molar_flow_rate: f64,
    /// Energy transferred  [J/s].
    pub energy_flow_rate: f64,
}

/// Compute the instantaneous compressible flow between two gas
/// volumes connected through an effective flow area.
///
/// `k_flow` is the effective orifice area coefficient [m²] that
/// characterises the restriction (valve opening, port, etc.).
///
/// Returns the moles and energy that should be transferred from
/// `upstream` to `downstream` over time step `dt`.
///
/// The caller is responsible for applying the result via
/// `upstream.remove_gas()` and `downstream.add_gas()`.
pub fn compressible_flow(
    upstream: &GasSystem,
    downstream: &GasSystem,
    k_flow: f64,
    dt: f64,
) -> FlowResult {
    if k_flow <= 0.0 || dt <= 0.0 {
        return FlowResult {
            molar_flow_rate: 0.0,
            energy_flow_rate: 0.0,
        };
    }

    let p_up = upstream.pressure();
    let p_down = downstream.pressure();

    // Determine flow direction
    let (source, sink, sign) = if p_up >= p_down {
        (upstream, downstream, 1.0)
    } else {
        (downstream, upstream, -1.0)
    };

    let p_source = source.pressure();
    let p_sink = sink.pressure();

    if p_source <= 0.0 {
        return FlowResult {
            molar_flow_rate: 0.0,
            energy_flow_rate: 0.0,
        };
    }

    let p_ratio = p_sink / p_source;
    let gamma = source.gamma();
    let t_source = source.temperature();

    // Choked flow limit: (2/(γ+1))^(γ/(γ-1))
    let choked_limit = source.choked_flow_limit();

    // Non-dimensional mass flow parameter
    let flow_param = if p_ratio <= choked_limit {
        // Choked (sonic) flow — flow rate independent of downstream P
        let choked_flow =
            (gamma * (2.0 / (gamma + 1.0)).powf((gamma + 1.0) / (gamma - 1.0))).sqrt();
        choked_flow
    } else if p_ratio < 1.0 {
        // Subsonic (unchoked) flow
        let term1 = 2.0 * gamma / (gamma - 1.0);
        let term2 = p_ratio.powf(2.0 / gamma) - p_ratio.powf((gamma + 1.0) / gamma);
        (term1 * term2).max(0.0).sqrt()
    } else {
        // No flow (equal or reversed pressure — already handled by direction logic)
        0.0
    };

    // Volumetric flow → molar flow
    // ṁ = k_flow × P_source / √(R × T_source) × flow_param
    let molar_flow = k_flow * p_source / (R * t_source).max(1.0).sqrt() * flow_param;

    // Clamp to available moles (don't evacuate more than exists)
    let max_moles = source.n_mol() * 0.5; // safety: never drain more than half per step
    let dn = (molar_flow * dt).min(max_moles).max(0.0);
    let de = if source.n_mol() > 1e-12 {
        source.energy() * (dn / source.n_mol())
    } else {
        0.0
    };

    FlowResult {
        molar_flow_rate: dn / dt.max(1e-12) * sign,
        energy_flow_rate: de / dt.max(1e-12) * sign,
    }
}

/// Apply a flow result to a pair of gas systems over time step `dt`.
#[allow(dead_code)]
///
/// Positive `molar_flow_rate` means flow from `a` to `b`.
pub fn apply_flow(a: &mut GasSystem, b: &mut GasSystem, flow: &FlowResult, dt: f64) {
    let dn = flow.molar_flow_rate.abs() * dt;
    if dn < 1e-18 {
        return;
    }

    let (source, dest) = if flow.molar_flow_rate >= 0.0 {
        (a as *mut GasSystem, b as *mut GasSystem)
    } else {
        (b as *mut GasSystem, a as *mut GasSystem)
    };

    // SAFETY: source and dest are guaranteed to be different objects
    // (a and b are separate mutable references from the caller's
    // perspective — we split them through raw pointers here only
    // because Rust's borrow checker can't prove non-aliasing through
    // the conditional above).
    unsafe {
        let source_temp = (*source).temperature();
        let source_mix = *(*source).mix();
        (*source).remove_gas(dn);
        (*dest).add_gas(dn, source_temp, &source_mix);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gas_system::ATM;

    #[test]
    fn flow_from_high_to_low_pressure() {
        let high = GasSystem::new(1e-3, 2.0 * ATM, 300.0);
        let low = GasSystem::new(1e-3, ATM, 300.0);
        let result = compressible_flow(&high, &low, 1e-4, 1e-4);
        assert!(result.molar_flow_rate > 0.0, "should flow from high to low");
    }

    #[test]
    fn no_flow_at_equal_pressure() {
        let a = GasSystem::new(1e-3, ATM, 300.0);
        let b = GasSystem::new(1e-3, ATM, 300.0);
        let result = compressible_flow(&a, &b, 1e-4, 1e-4);
        assert!(
            result.molar_flow_rate.abs() < 1e-10,
            "no flow at equal pressure"
        );
    }

    #[test]
    fn choked_flow_is_bounded() {
        // Very high pressure ratio — should be choked
        let high = GasSystem::new(1e-3, 10.0 * ATM, 300.0);
        let low = GasSystem::new(1e-3, ATM, 300.0);
        let result = compressible_flow(&high, &low, 1e-4, 1e-4);
        // Choked flow shouldn't be astronomically larger than the
        // non-choked case at a moderate ratio
        let moderate_high = GasSystem::new(1e-3, 1.5 * ATM, 300.0);
        let result2 = compressible_flow(&moderate_high, &low, 1e-4, 1e-4);
        // Choked should be larger but bounded (10× pressure → ~3× flow, not 10×)
        let ratio = result.molar_flow_rate / result2.molar_flow_rate.max(1e-18);
        assert!(ratio < 20.0, "choked flow ratio {ratio} seems too large");
    }

    #[test]
    fn apply_flow_conserves_moles() {
        let mut a = GasSystem::new(1e-3, 2.0 * ATM, 300.0);
        let mut b = GasSystem::new(1e-3, ATM, 300.0);
        let n_total_before = a.n_mol() + b.n_mol();
        let result = compressible_flow(&a, &b, 1e-4, 1e-4);
        apply_flow(&mut a, &mut b, &result, 1e-4);
        let n_total_after = a.n_mol() + b.n_mol();
        assert!(
            (n_total_before - n_total_after).abs() / n_total_before < 1e-6,
            "moles not conserved: before={n_total_before}, after={n_total_after}"
        );
    }
}
