//! Pre-allocated pool of vehicle synth slots with fade-in/fade-out.
//!
//! The pool holds up to [`MAX_SLOTS`] simultaneously active other-vehicle
//! sound sources. Each slot contains a simplified engine, road, and wind
//! synth, a Doppler delay line, an RPM estimator, and a binaural
//! spatializer. Slots are assigned to vehicle IDs by the control thread
//! and read per-sample by the audio thread.

use scene::VehicleType;
use spatializer::{SourcePosition, Spatializer, SyntheticBinauralHrtf};
use wind::{WindNoiseConfig, WindNoiseSource};

use crate::doppler::DopplerLine;
use crate::rpm_estimator::RpmEstimator;
use crate::simple_engine::{SimpleEngineConfig, SimpleEngineSynth};
use crate::simple_road::{SimpleRoadConfig, SimpleRoadNoise};

/// Maximum number of simultaneously active other-vehicle slots.
pub const MAX_SLOTS: usize = 8;

/// Fade time constant in seconds (~50 ms for smooth crossfade).
const FADE_TAU_S: f32 = 0.050;

/// Per-slot parameter snapshot read from the lock-free shared buffer.
#[derive(Debug, Clone, Copy, Default)]
pub struct SlotParams {
    pub azimuth_rad: f32,
    pub elevation_rad: f32,
    pub distance_m: f32,
    pub radial_velocity_mps: f32,
    pub speed_mps: f32,
    pub active: bool,
    pub vehicle_type: VehicleType,
    pub id: u64,
}

/// Seeds for decorrelating the noise generators across slots.
const ENGINE_SEEDS: [u32; MAX_SLOTS] = [
    0xA1E1_0001,
    0xA1E1_0002,
    0xA1E1_0003,
    0xA1E1_0004,
    0xA1E1_0005,
    0xA1E1_0006,
    0xA1E1_0007,
    0xA1E1_0008,
];

const ROAD_SEEDS: [u32; MAX_SLOTS] = [
    0xB2D2_0001,
    0xB2D2_0002,
    0xB2D2_0003,
    0xB2D2_0004,
    0xB2D2_0005,
    0xB2D2_0006,
    0xB2D2_0007,
    0xB2D2_0008,
];

const WIND_SEEDS: [u32; MAX_SLOTS] = [
    0xC3F3_0001,
    0xC3F3_0002,
    0xC3F3_0003,
    0xC3F3_0004,
    0xC3F3_0005,
    0xC3F3_0006,
    0xC3F3_0007,
    0xC3F3_0008,
];

/// A single vehicle synth slot.
struct VehicleSlot {
    assigned_id: u64,
    current_type: VehicleType,
    engine: SimpleEngineSynth,
    road: SimpleRoadNoise,
    wind: WindNoiseSource,
    rpm_est: RpmEstimator,
    doppler: DopplerLine,
    spatializer: SyntheticBinauralHrtf,
    /// Current fade gain (0.0 = silent, 1.0 = full).
    fade_gain: f32,
    /// Target fade gain (1.0 when active, 0.0 when deactivating).
    fade_target: f32,
    /// Per-sample IIR coefficient for fade.
    fade_alpha: f32,
}

impl VehicleSlot {
    /// Exterior wind noise preset — louder than the ego cabin preset.
    fn exterior_wind_config() -> WindNoiseConfig {
        WindNoiseConfig {
            level_at_reference: 1.2,
            ..WindNoiseConfig::compact_car()
        }
    }

    fn new(slot_idx: usize, sample_rate: f32) -> Self {
        let vt = VehicleType::Car;
        let fade_tau_samples = FADE_TAU_S * sample_rate;
        let fade_alpha = 1.0 - (-1.0 / fade_tau_samples).exp();

        Self {
            assigned_id: u64::MAX,
            current_type: vt,
            engine: SimpleEngineSynth::new(
                SimpleEngineConfig::for_vehicle_type(vt),
                sample_rate,
                ENGINE_SEEDS[slot_idx],
            ),
            road: SimpleRoadNoise::new(
                SimpleRoadConfig::for_vehicle_type(vt),
                sample_rate,
                ROAD_SEEDS[slot_idx],
            ),
            wind: WindNoiseSource::new(
                Self::exterior_wind_config(),
                sample_rate,
                WIND_SEEDS[slot_idx],
            ),
            rpm_est: RpmEstimator::for_vehicle_type(vt),
            doppler: DopplerLine::new(sample_rate, 343.0),
            spatializer: SyntheticBinauralHrtf::new(sample_rate),
            fade_gain: 0.0,
            fade_target: 0.0,
            fade_alpha,
        }
    }

    /// Assign this slot to a new vehicle.
    fn assign(&mut self, id: u64, vt: VehicleType, sample_rate: f32) {
        self.assigned_id = id;
        if vt != self.current_type {
            self.current_type = vt;
            self.engine
                .set_config(SimpleEngineConfig::for_vehicle_type(vt));
            self.road
                .set_config(SimpleRoadConfig::for_vehicle_type(vt), sample_rate);
            self.rpm_est = RpmEstimator::for_vehicle_type(vt);
        }
        self.doppler.reset();
        self.fade_target = 1.0;
    }

    /// Begin fading out (vehicle left the audible set).
    fn deactivate(&mut self) {
        self.fade_target = 0.0;
    }

    /// Advance fade gain one sample and return the current value.
    #[inline]
    fn advance_fade(&mut self) -> f32 {
        self.fade_gain += (self.fade_target - self.fade_gain) * self.fade_alpha;
        self.fade_gain
    }
}

/// Pre-allocated pool of other-vehicle synth slots.
pub struct VehiclePool {
    slots: Vec<VehicleSlot>,
    sample_rate: f32,
    /// Per-slot gain multipliers for engine / road / wind.
    pub engine_gain: f32,
    pub road_gain: f32,
    pub wind_gain: f32,
}

impl VehiclePool {
    /// Create a pool with `max_slots` pre-allocated vehicle synths.
    /// `max_slots` is clamped to [`MAX_SLOTS`].
    pub fn new(max_slots: usize, sample_rate: f32) -> Self {
        let n = max_slots.min(MAX_SLOTS);
        let slots = (0..n).map(|i| VehicleSlot::new(i, sample_rate)).collect();
        Self {
            slots,
            sample_rate,
            engine_gain: 1.0,
            road_gain: 1.0,
            wind_gain: 1.0,
        }
    }

    /// Render one stereo sample from all active slots.
    /// Called per-sample from the audio callback.
    ///
    /// `slot_params` provides the current per-slot spatial parameters
    /// (read from lock-free shared memory). The `active` flag and
    /// `id` in each `SlotParams` drive automatic slot assignment,
    /// fade-in/fade-out, and vehicle-type preset switching — no
    /// separate `update_assignments` call is needed from the audio
    /// thread.
    #[inline]
    pub fn tick(&mut self, slot_params: &[SlotParams]) -> (f32, f32) {
        let mut l = 0.0_f32;
        let mut r = 0.0_f32;

        for (i, slot) in self.slots.iter_mut().enumerate() {
            let params = &slot_params[i];

            // Manage slot activation: if the control thread marked
            // this slot as active with a new vehicle ID, assign it.
            if params.active {
                if slot.assigned_id != params.id || slot.fade_target == 0.0 {
                    slot.assign(params.id, params.vehicle_type, self.sample_rate);
                }
            } else if slot.fade_target > 0.0 {
                slot.deactivate();
            }

            if slot.fade_gain < 0.001 && slot.fade_target == 0.0 {
                continue;
            }

            // Update spatial position
            slot.spatializer.set_source_position(SourcePosition {
                azimuth_rad: params.azimuth_rad,
                elevation_rad: params.elevation_rad,
                distance_m: params.distance_m,
            });

            // Synthesise
            let rpm = slot.rpm_est.estimate(params.speed_mps);
            let engine = slot.engine.tick(rpm) * self.engine_gain;
            let road = slot.road.tick(params.speed_mps) * self.road_gain;
            let wind = slot.wind.tick(params.speed_mps) * self.wind_gain;
            let mono = engine + road + wind;

            // Doppler (distance-based delay)
            let doppler_out = slot.doppler.process(mono, params.distance_m);

            // Spatialise
            let (sl, sr) = slot.spatializer.process(doppler_out);

            // Fade + NaN guard: if any stage produced NaN, skip
            // this slot rather than poisoning the master bus.
            let fade = slot.advance_fade();
            if sl.is_finite() && sr.is_finite() {
                l += sl * fade;
                r += sr * fade;
            }
        }

        (l, r)
    }

    /// Number of slots in the pool.
    pub fn slot_count(&self) -> usize {
        self.slots.len()
    }

    /// Number of currently active (non-fading-out) slots.
    pub fn active_count(&self) -> usize {
        self.slots.iter().filter(|s| s.fade_target > 0.0).count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    fn make_params(id: u64, distance: f32, speed: f32) -> SlotParams {
        SlotParams {
            id,
            azimuth_rad: 0.0,
            elevation_rad: 0.0,
            distance_m: distance,
            radial_velocity_mps: 0.0,
            speed_mps: speed,
            active: true,
            vehicle_type: VehicleType::Car,
        }
    }

    #[test]
    fn empty_pool_produces_silence() {
        let mut pool = VehiclePool::new(4, SR);
        let params = vec![SlotParams::default(); 4];
        let (l, r) = pool.tick(&params);
        assert_eq!(l, 0.0);
        assert_eq!(r, 0.0);
    }

    #[test]
    fn assignment_and_deactivation_via_tick() {
        let mut pool = VehiclePool::new(4, SR);

        // Activate 2 vehicles via tick params
        let mut params = vec![SlotParams::default(); 4];
        params[0] = make_params(100, 50.0, 20.0);
        params[1] = make_params(200, 80.0, 15.0);
        pool.tick(&params);
        assert_eq!(pool.active_count(), 2);

        // Deactivate vehicle 200
        params[1] = SlotParams::default();
        pool.tick(&params);
        assert_eq!(pool.active_count(), 1);
    }

    #[test]
    fn produces_audio_when_active() {
        let mut pool = VehiclePool::new(4, SR);

        let slot_params: Vec<SlotParams> = (0..4)
            .map(|i| {
                if i == 0 {
                    make_params(100, 10.0, 25.0)
                } else {
                    SlotParams::default()
                }
            })
            .collect();

        // Run enough samples for fade-in and synth warmup
        let mut max_abs = 0.0_f32;
        for _ in 0..48_000 {
            let (l, r) = pool.tick(&slot_params);
            max_abs = max_abs.max(l.abs()).max(r.abs());
        }
        assert!(
            max_abs > 0.001,
            "pool should produce audible output: max_abs={max_abs}"
        );
    }

    #[test]
    fn slot_reuse_after_fadeout() {
        let mut pool = VehiclePool::new(2, SR);

        // Activate 2 vehicles
        let active_params = vec![make_params(100, 10.0, 20.0), make_params(200, 20.0, 15.0)];
        pool.tick(&active_params);
        assert_eq!(pool.active_count(), 2);

        // Deactivate both
        let inactive = vec![SlotParams::default(); 2];
        for _ in 0..48_000 {
            pool.tick(&inactive);
        }

        // New vehicle should reuse a free slot
        let mut new_params = vec![SlotParams::default(); 2];
        new_params[0] = make_params(300, 15.0, 10.0);
        pool.tick(&new_params);
        assert_eq!(pool.active_count(), 1);
    }
}
