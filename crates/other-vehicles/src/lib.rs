//! Other-vehicle audio synthesis for the OSI Acoustic Scene Simulator.
//!
//! Provides lightweight per-vehicle sound sources (simplified engine, road
//! noise, wind), Doppler processing, RPM estimation from speed, and a
//! pre-allocated pool of up to [`MAX_SLOTS`] simultaneous vehicle synths
//! with fade-in/fade-out management.

mod doppler;
mod pool;
mod rpm_estimator;
pub mod shared_params;
mod simple_engine;
mod simple_road;

pub use doppler::DopplerLine;
pub use pool::{SlotParams, VehiclePool, MAX_SLOTS};
pub use rpm_estimator::RpmEstimator;
pub use shared_params::SharedVehicleParams;
pub use simple_engine::{SimpleEngineConfig, SimpleEngineSynth};
pub use simple_road::{SimpleRoadConfig, SimpleRoadNoise};
