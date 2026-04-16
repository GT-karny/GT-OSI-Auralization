//! Thermodynamic combustion simulation for engine sound synthesis.
//!
//! Ported from the core gas-dynamics math of engine-sim
//! (<https://github.com/ange-yaghi/engine-sim>), stripped of the
//! rigid-body solver and rendering layers.  Only the ideal-gas
//! thermodynamics, compressible flow, Metghalchi-Keck flame speed,
//! and slider-crank kinematics are retained — everything needed to
//! produce a physically-grounded cylinder pressure trace P(θ) that
//! the powertrain synthesiser can use as a per-firing envelope.
//!
//! # Architecture
//!
//! ```text
//! EngineConfig
//!   → EngineSim::new()
//!       per cylinder: CylinderSim
//!           PistonGeometry   (analytical slider-crank V(θ))
//!           GasSystem         (P, V, T, n, E_k, mix)
//!           CombustionChamber (flame propagation + energy release)
//!       shared:
//!           exhaust_runner  GasSystem
//!           atmosphere      GasSystem (fixed-pressure boundary)
//!
//! EngineSim::step(d_theta)
//!   → per cylinder: intake flow → compression → combustion → exhaust flow
//!   → returns per-cylinder pressures + exhaust runner pressure
//! ```
//!
//! # Real-time contract
//!
//! All allocation happens in `EngineSim::new()`.  `step()` is a pure
//! arithmetic hot path with no heap allocation, locking, or syscalls.
//! Designed to be called at a ~500 Hz control rate from the audio
//! thread, with the output linearly interpolated to 48 kHz.

mod gas_system;
mod fuel;
mod flow;
mod piston;
mod combustion_chamber;
mod cylinder_sim;
mod engine_sim;
mod config;

pub use gas_system::GasSystem;
pub use fuel::Fuel;
pub use flow::compressible_flow;
pub use piston::PistonGeometry;
pub use combustion_chamber::CombustionChamber;
pub use cylinder_sim::CylinderSim;
pub use engine_sim::{EngineSim, SimStepResult};
pub use config::EngineConfig;
