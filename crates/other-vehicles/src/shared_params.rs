//! Lock-free parameter buffer for passing per-vehicle spatial data from
//! the control thread to the audio callback.
//!
//! Uses the same `Arc<AtomicU32>` + `f32::to_bits` pattern as the ego
//! vehicle's RPM/throttle/speed slots.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;

use scene::{EgoRelativeState, VehicleType};

use crate::pool::SlotParams;
use crate::MAX_SLOTS;

/// Number of atomic fields per vehicle slot.
const FIELDS_PER_SLOT: usize = 8;

/// Lock-free shared buffer for other-vehicle parameters.
///
/// Layout per slot (8 × AtomicU32):
///   0: azimuth_rad (f32)
///   1: elevation_rad (f32)
///   2: distance_m (f32)
///   3: radial_velocity_mps (f32)
///   4: speed_mps (f32)
///   5: active (u32: 0 or 1)
///   6: vehicle_type (u32: VehicleType discriminant)
///   7: id_low (u32: lower 32 bits of vehicle id)
pub struct SharedVehicleParams {
    data: Arc<Vec<AtomicU32>>,
    max_slots: usize,
}

impl SharedVehicleParams {
    pub fn new(max_slots: usize) -> Self {
        let n = max_slots.min(MAX_SLOTS);
        let count = n * FIELDS_PER_SLOT;
        let mut data = Vec::with_capacity(count);
        for _ in 0..count {
            data.push(AtomicU32::new(0));
        }
        Self {
            data: Arc::new(data),
            max_slots: n,
        }
    }

    /// Get a clone of the Arc for the audio thread to read from.
    pub fn reader(&self) -> Arc<Vec<AtomicU32>> {
        Arc::clone(&self.data)
    }

    pub fn max_slots(&self) -> usize {
        self.max_slots
    }

    /// Write parameters for a sorted (by distance) list of
    /// ego-relative vehicle states. Called from the control thread.
    pub fn write_from_scene(&self, nearest: &[EgoRelativeState]) {
        for slot in 0..self.max_slots {
            let base = slot * FIELDS_PER_SLOT;
            if let Some(rel) = nearest.get(slot) {
                self.data[base].store((rel.azimuth_rad as f32).to_bits(), Ordering::Relaxed);
                self.data[base + 1].store((rel.elevation_rad as f32).to_bits(), Ordering::Relaxed);
                self.data[base + 2].store((rel.distance_m as f32).to_bits(), Ordering::Relaxed);
                self.data[base + 3].store(
                    (rel.radial_velocity_mps as f32).to_bits(),
                    Ordering::Relaxed,
                );
                self.data[base + 4].store((rel.speed_mps as f32).to_bits(), Ordering::Relaxed);
                self.data[base + 5].store(1, Ordering::Relaxed);
                self.data[base + 6].store(vtype_to_u32(rel.vehicle_type), Ordering::Relaxed);
                self.data[base + 7].store(rel.id as u32, Ordering::Relaxed);
            } else {
                // Mark slot inactive
                self.data[base + 5].store(0, Ordering::Relaxed);
            }
        }
    }
}

/// Read parameters for one slot from the shared atomic buffer.
/// Called per-sample from the audio callback.
#[inline]
pub fn read_slot_params(data: &[AtomicU32], slot: usize) -> SlotParams {
    let base = slot * FIELDS_PER_SLOT;
    SlotParams {
        azimuth_rad: f32::from_bits(data[base].load(Ordering::Relaxed)),
        elevation_rad: f32::from_bits(data[base + 1].load(Ordering::Relaxed)),
        distance_m: f32::from_bits(data[base + 2].load(Ordering::Relaxed)),
        radial_velocity_mps: f32::from_bits(data[base + 3].load(Ordering::Relaxed)),
        speed_mps: f32::from_bits(data[base + 4].load(Ordering::Relaxed)),
        active: data[base + 5].load(Ordering::Relaxed) != 0,
        vehicle_type: u32_to_vtype(data[base + 6].load(Ordering::Relaxed)),
        id: data[base + 7].load(Ordering::Relaxed) as u64,
    }
}

fn vtype_to_u32(vt: VehicleType) -> u32 {
    match vt {
        VehicleType::Car => 0,
        VehicleType::Truck => 1,
        VehicleType::Motorcycle => 2,
        VehicleType::Trailer => 3,
        VehicleType::Unknown => 4,
    }
}

fn u32_to_vtype(v: u32) -> VehicleType {
    match v {
        0 => VehicleType::Car,
        1 => VehicleType::Truck,
        2 => VehicleType::Motorcycle,
        3 => VehicleType::Trailer,
        _ => VehicleType::Unknown,
    }
}
