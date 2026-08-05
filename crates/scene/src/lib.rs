//! Scene normalization layer.
//!
//! Consumes `osi3::GroundTruth` and `osi3::HostVehicleData` frames from the
//! two gRPC streams and distills them into a compact, audio-oriented view of
//! the ego vehicle and the surrounding world.
//!
//! Two normalized structs are exported:
//!
//! - [`HostState`] — ego kinematics (from `GroundTruth.moving_object[ego]`)
//!   merged with powertrain state (from `HostVehicleData.vehicle_powertrain`).
//! - [`OtherVehicle`] — a lightweight view of a non-ego moving object for
//!   spatialization.
//!
//! Both incoming streams have their own timestamps; [`SceneState`] keeps
//! the most recent kinematic and powertrain snapshots independently and
//! publishes a merged [`HostState`] on demand. A more sophisticated time
//! alignment (forward-prediction / slerp) can be layered on top later.
//!
//! ## Ego identification
//!
//! OSI 3.7.0 places the ego vehicle id in `GroundTruth.host_vehicle_id`, but
//! the upstream esmini server currently leaves that field's inner
//! `Identifier.value` unset (see
//! [`docs/investigations/esmini-host-vehicle-id-missing.md`]). Until that is
//! fixed this crate falls back to the observed convention: the single
//! `moving_object` entry whose `id.value` is `None` is treated as the ego.
//! Once esmini populates the value correctly, [`SceneState`] will prefer the
//! explicit field automatically.
//!
//! [`docs/investigations/esmini-host-vehicle-id-missing.md`]: ../../docs/investigations/esmini-host-vehicle-id-missing.md

use osi_client::osi3;

/// Broad vehicle category for audio preset selection.
///
/// Mapped from `osi3::moving_object::VehicleClassification::Type` when
/// available; defaults to [`VehicleType::Unknown`] (treated as `Car` for
/// audio purposes) when the classification is absent.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum VehicleType {
    Car,
    Truck,
    Motorcycle,
    /// Towed vehicle (semi-trailer, trailer) — road noise only, no engine.
    Trailer,
    #[default]
    Unknown,
}

impl VehicleType {
    /// Map an OSI `VehicleClassification.Type` i32 discriminant to a broad
    /// category. Returns `None` for non-motorised objects (bicycles,
    /// wheelchairs, stand-up scooters) that should not produce engine /
    /// road audio.
    fn from_osi_vehicle_type(raw: i32) -> Option<Self> {
        // Values from osi_object.proto VehicleClassification.Type enum:
        //   2 = SMALL_CAR, 3 = COMPACT_CAR, 4 = CAR/MEDIUM_CAR,
        //   5 = LUXURY_CAR, 6 = DELIVERY_VAN
        //   7 = HEAVY_TRUCK, 16 = SEMITRACTOR, 8 = SEMITRAILER,
        //   9 = TRAILER, 12 = BUS, 13 = TRAM, 14 = TRAIN
        //   10 = MOTORBIKE
        //   11 = BICYCLE, 15 = WHEELCHAIR, 17 = STANDUP_SCOOTER → skip
        match raw {
            2..=6 => Some(VehicleType::Car),
            7 | 12 | 13 | 14 | 16 => Some(VehicleType::Truck),
            8 | 9 => Some(VehicleType::Trailer), // SEMITRAILER, TRAILER
            10 => Some(VehicleType::Motorcycle),
            11 | 15 | 17 => None, // non-motorised — no engine sound
            _ => Some(VehicleType::Unknown),
        }
    }

    /// Returns `true` if this `MovingObject.Type` discriminant represents
    /// something that can produce motorised sound (i.e. a vehicle, not a
    /// pedestrian or animal).
    fn is_motorised_moving_object(raw: i32) -> bool {
        // MovingObject.Type:  0 = UNKNOWN, 1 = OTHER, 2 = VEHICLE,
        //                     3 = PEDESTRIAN, 4 = ANIMAL
        raw == 2 // TYPE_VEHICLE
    }
}

/// 3-component vector in the ego-local or world frame (SI units).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    pub fn length(&self) -> f64 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    fn from_osi(v: &osi3::Vector3d) -> Self {
        Self {
            x: v.x.unwrap_or(0.0),
            y: v.y.unwrap_or(0.0),
            z: v.z.unwrap_or(0.0),
        }
    }
}

impl std::ops::Sub for Vec3 {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

/// Yaw / pitch / roll in radians.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Orientation {
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

impl Orientation {
    fn from_osi(o: &osi3::Orientation3d) -> Self {
        Self {
            yaw: o.yaw.unwrap_or(0.0),
            pitch: o.pitch.unwrap_or(0.0),
            roll: o.roll.unwrap_or(0.0),
        }
    }
}

/// Normalized kinematic snapshot of the ego vehicle derived from a single
/// `GroundTruth` frame. Always fully populated (missing OSI fields default
/// to zero) — callers should check [`Kinematics::valid`] if they need to
/// know whether any kinematic data has been received at all.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Kinematics {
    pub t: f64,
    pub position: Vec3,
    pub orientation: Orientation,
    pub velocity: Vec3,
    pub acceleration: Vec3,
    pub speed: f64,
    pub valid: bool,
}

/// Normalized powertrain snapshot of the ego vehicle derived from a single
/// `HostVehicleData` frame. All fields are `Option<T>` because upstream may
/// not populate every one (proto2 optional semantics).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Powertrain {
    pub t: f64,
    pub rpm: Option<f64>,
    pub gear: Option<i32>,
    pub throttle: Option<f64>,
    pub brake: Option<f64>,
    pub valid: bool,
}

/// Merged ego-vehicle view combining the latest [`Kinematics`] and
/// [`Powertrain`] snapshots.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HostState {
    pub kinematics: Kinematics,
    pub powertrain: Powertrain,
}

impl HostState {
    /// Convenience accessor: ego speed in m/s (0.0 if no GroundTruth has been
    /// ingested yet).
    pub fn speed_mps(&self) -> f64 {
        self.kinematics.speed
    }
}

/// A non-ego moving object observed from the ego-centric frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OtherVehicle {
    pub id: u64,
    pub position: Vec3,
    pub velocity: Vec3,
    pub speed: f64,
    pub vehicle_type: VehicleType,
}

/// Other vehicle state transformed into the ego-local coordinate frame.
/// Used by the audio engine for spatialization and Doppler.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct EgoRelativeState {
    /// Azimuth angle in radians (positive = right of ego forward axis).
    pub azimuth_rad: f64,
    /// Elevation angle in radians (positive = above).
    pub elevation_rad: f64,
    /// Euclidean distance in metres.
    pub distance_m: f64,
    /// Radial velocity in m/s. Positive = receding, negative = approaching.
    pub radial_velocity_mps: f64,
    /// Other vehicle's absolute speed in m/s.
    pub speed_mps: f64,
    /// Vehicle type for preset selection.
    pub vehicle_type: VehicleType,
    /// Vehicle id for slot tracking.
    pub id: u64,
}

/// Current state of the simulated world as consumed by the audio engine.
#[derive(Debug, Clone, Default)]
pub struct SceneState {
    host: HostState,
    others: Vec<OtherVehicle>,
    /// Ego id observed on the last `GroundTruth` frame, if any.
    ///
    /// `Some(None)` means "the ego's Identifier message was present on the
    /// wire but its `value` field was unset" (the current esmini bug).
    /// `Some(Some(id))` means the value was populated.
    /// `None` means no GroundTruth has been observed yet.
    last_observed_ego_id: Option<Option<u64>>,
}

impl SceneState {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn host(&self) -> &HostState {
        &self.host
    }

    pub fn others(&self) -> &[OtherVehicle] {
        &self.others
    }

    /// Last observed ego id, if any. Useful for diagnostics; returns `None`
    /// both when no GroundTruth has been ingested and when the ego
    /// identifier was present but its `value` field was unset.
    pub fn ego_id(&self) -> Option<u64> {
        self.last_observed_ego_id.and_then(|v| v)
    }

    /// Ingest a `GroundTruth` frame, updating the ego kinematic snapshot
    /// and the list of other vehicles.
    pub fn update_from_ground_truth(&mut self, gt: &osi3::GroundTruth) {
        let t = timestamp_seconds(gt.timestamp.as_ref());

        let ego_id_value = gt.host_vehicle_id.as_ref().and_then(|id| id.value);
        self.last_observed_ego_id = Some(ego_id_value);

        let ego_idx = find_ego_index(gt, ego_id_value);

        if let Some(idx) = ego_idx {
            if let Some(mo) = gt.moving_object.get(idx) {
                if let Some(base) = mo.base.as_ref() {
                    let velocity = base
                        .velocity
                        .as_ref()
                        .map(Vec3::from_osi)
                        .unwrap_or_default();
                    self.host.kinematics = Kinematics {
                        t,
                        position: base
                            .position
                            .as_ref()
                            .map(Vec3::from_osi)
                            .unwrap_or_default(),
                        orientation: base
                            .orientation
                            .as_ref()
                            .map(Orientation::from_osi)
                            .unwrap_or_default(),
                        velocity,
                        acceleration: base
                            .acceleration
                            .as_ref()
                            .map(Vec3::from_osi)
                            .unwrap_or_default(),
                        speed: velocity.length(),
                        valid: true,
                    };
                }
            }
        }

        // Rebuild the list of other motorised vehicles (skip ego,
        // pedestrians, animals, bicycles, wheelchairs, scooters).
        self.others.clear();
        for (i, mo) in gt.moving_object.iter().enumerate() {
            if Some(i) == ego_idx {
                continue;
            }

            // Skip non-vehicle MovingObjects (pedestrians, animals).
            let mo_type = mo.r#type.unwrap_or(0);
            if !VehicleType::is_motorised_moving_object(mo_type) {
                continue;
            }

            // Skip non-motorised vehicle sub-types (bicycles, etc.).
            let vehicle_type = match mo.vehicle_classification.as_ref().and_then(|vc| vc.r#type) {
                Some(vt) => match VehicleType::from_osi_vehicle_type(vt) {
                    Some(t) => t,
                    None => continue, // bicycle, wheelchair, scooter
                },
                None => VehicleType::Unknown, // no classification → treat as car
            };

            let id = mo.id.as_ref().and_then(|id| id.value).unwrap_or(u64::MAX);
            let (position, velocity) = mo
                .base
                .as_ref()
                .map(|b| {
                    (
                        b.position.as_ref().map(Vec3::from_osi).unwrap_or_default(),
                        b.velocity.as_ref().map(Vec3::from_osi).unwrap_or_default(),
                    )
                })
                .unwrap_or_default();
            let speed = velocity.length();
            self.others.push(OtherVehicle {
                id,
                position,
                velocity,
                speed,
                vehicle_type,
            });
        }
    }

    /// Ingest a `HostVehicleData` frame, updating the ego powertrain
    /// snapshot.
    pub fn update_from_host_vehicle(&mut self, hv: &osi3::HostVehicleData) {
        let t = timestamp_seconds(hv.timestamp.as_ref());

        let powertrain = hv.vehicle_powertrain.as_ref();
        let brake_system = hv.vehicle_brake_system.as_ref();

        let rpm = powertrain.and_then(|pt| pt.motor.first().and_then(|m| m.rpm));
        let gear = powertrain.and_then(|pt| pt.gear_transmission);
        let throttle = powertrain.and_then(|pt| pt.pedal_position_acceleration);
        let brake = brake_system.and_then(|bs| bs.pedal_position_brake);

        self.host.powertrain = Powertrain {
            t,
            rpm,
            gear,
            throttle,
            brake,
            valid: true,
        };
    }

    /// Transform another vehicle into the ego-local frame for audio
    /// spatialization. Returns `None` if ego kinematics are not yet valid.
    pub fn compute_ego_relative(&self, other: &OtherVehicle) -> Option<EgoRelativeState> {
        if !self.host.kinematics.valid {
            return None;
        }
        let ego_pos = self.host.kinematics.position;
        let ego_vel = self.host.kinematics.velocity;
        let yaw = self.host.kinematics.orientation.yaw;

        // World-frame delta
        let dp = other.position - ego_pos;

        // Rotate into ego-local frame (ego forward = +x after rotation)
        let cos_y = yaw.cos();
        let sin_y = yaw.sin();
        let local_x = dp.x * cos_y + dp.y * sin_y;
        let local_y = -dp.x * sin_y + dp.y * cos_y;
        let local_z = dp.z;

        let horiz_dist = (local_x * local_x + local_y * local_y).sqrt();
        let distance = (horiz_dist * horiz_dist + local_z * local_z).sqrt();

        // Azimuth: negate local_y because OSI y-axis points left,
        // but the spatializer convention is positive = right.
        let azimuth_rad = (-local_y).atan2(local_x);
        let elevation_rad = if distance > 1e-6 {
            (local_z / distance).asin()
        } else {
            0.0
        };

        // Radial velocity: project relative velocity onto unit direction
        let dv = other.velocity - ego_vel;
        let radial_velocity_mps = if distance > 1e-6 {
            dv.dot(dp) / distance
        } else {
            0.0
        };

        Some(EgoRelativeState {
            azimuth_rad,
            elevation_rad,
            distance_m: distance,
            radial_velocity_mps,
            speed_mps: other.speed,
            vehicle_type: other.vehicle_type,
            id: other.id,
        })
    }

    /// Compute ego-relative states for all other vehicles, sorted by
    /// distance (closest first), limited to `max_count`.
    pub fn nearest_others(&self, max_count: usize) -> Vec<EgoRelativeState> {
        let mut relatives: Vec<EgoRelativeState> = self
            .others
            .iter()
            .filter_map(|o| self.compute_ego_relative(o))
            .collect();
        relatives.sort_by(|a, b| {
            a.distance_m
                .partial_cmp(&b.distance_m)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        relatives.truncate(max_count);
        relatives
    }

    /// Seconds elapsed between the two most recent snapshots (ground truth
    /// vs host vehicle). `None` if either side has not been observed yet.
    pub fn stream_skew_seconds(&self) -> Option<f64> {
        if self.host.kinematics.valid && self.host.powertrain.valid {
            Some(self.host.kinematics.t - self.host.powertrain.t)
        } else {
            None
        }
    }
}

fn timestamp_seconds(ts: Option<&osi3::Timestamp>) -> f64 {
    ts.map(|t| {
        let s = t.seconds.unwrap_or(0) as f64;
        let ns = t.nanos.unwrap_or(0) as f64;
        s + ns * 1e-9
    })
    .unwrap_or(0.0)
}

/// Locate the ego's index in `gt.moving_object`.
///
/// 1. If `gt.host_vehicle_id.value` is populated, match on it.
/// 2. Otherwise fall back to the convention observed with esmini: the single
///    moving object whose `id.value` is unset is the ego. If that rule is
///    ambiguous (zero or more than one match), no ego is returned.
fn find_ego_index(gt: &osi3::GroundTruth, ego_id_value: Option<u64>) -> Option<usize> {
    if let Some(host_id) = ego_id_value {
        return gt
            .moving_object
            .iter()
            .position(|mo| mo.id.as_ref().and_then(|id| id.value) == Some(host_id));
    }

    let unset: Vec<usize> = gt
        .moving_object
        .iter()
        .enumerate()
        .filter(|(_, mo)| mo.id.as_ref().and_then(|id| id.value).is_none())
        .map(|(i, _)| i)
        .collect();

    if unset.len() == 1 {
        Some(unset[0])
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use osi_client::osi3::{
        host_vehicle_data::{
            vehicle_powertrain::{motor::Type as MotorType, Motor},
            VehicleBrakeSystem, VehiclePowertrain,
        },
        BaseMoving, GroundTruth, HostVehicleData, Identifier, MovingObject, Timestamp, Vector3d,
    };

    fn ts(secs: f64) -> Option<Timestamp> {
        Some(Timestamp {
            seconds: Some(secs.trunc() as i64),
            nanos: Some((secs.fract() * 1e9) as u32),
        })
    }

    /// Create a test MovingObject with type = TYPE_VEHICLE (2).
    fn mo(id_value: Option<u64>, pos: (f64, f64, f64), vel: (f64, f64, f64)) -> MovingObject {
        MovingObject {
            id: Some(Identifier { value: id_value }),
            r#type: Some(2), // TYPE_VEHICLE
            base: Some(BaseMoving {
                position: Some(Vector3d {
                    x: Some(pos.0),
                    y: Some(pos.1),
                    z: Some(pos.2),
                }),
                velocity: Some(Vector3d {
                    x: Some(vel.0),
                    y: Some(vel.1),
                    z: Some(vel.2),
                }),
                ..Default::default()
            }),
            ..Default::default()
        }
    }

    #[test]
    fn ego_resolved_via_explicit_host_vehicle_id() {
        let gt = GroundTruth {
            timestamp: ts(1.0),
            host_vehicle_id: Some(Identifier { value: Some(42) }),
            moving_object: vec![
                mo(Some(1), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(42), (10.0, 0.0, 0.0), (20.0, 0.0, 0.0)),
                mo(Some(7), (5.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        assert_eq!(scene.ego_id(), Some(42));
        assert!(scene.host().kinematics.valid);
        assert_eq!(scene.host().kinematics.velocity, Vec3::new(20.0, 0.0, 0.0));
        assert!((scene.host().speed_mps() - 20.0).abs() < 1e-9);
        assert_eq!(scene.others().len(), 2);
        assert!(scene.others().iter().any(|o| o.id == 1));
        assert!(scene.others().iter().any(|o| o.id == 7));
    }

    #[test]
    fn ego_resolved_via_unset_id_heuristic_when_value_is_missing() {
        // esmini-style: host_vehicle_id present but value unset, and exactly
        // one moving_object has an unset id.
        let gt = GroundTruth {
            timestamp: ts(2.0),
            host_vehicle_id: Some(Identifier { value: None }),
            moving_object: vec![
                mo(None, (0.0, 0.0, 0.0), (15.0, 0.0, 0.0)),
                mo(Some(1), (100.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(2), (200.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        assert_eq!(scene.ego_id(), None, "value field still unset");
        assert!(scene.host().kinematics.valid);
        assert_eq!(scene.host().kinematics.velocity, Vec3::new(15.0, 0.0, 0.0));
        assert_eq!(scene.others().len(), 2);
    }

    #[test]
    fn ego_ambiguous_when_multiple_ids_are_unset() {
        // No reliable way to pick ego; we should refuse to guess.
        let gt = GroundTruth {
            timestamp: ts(3.0),
            host_vehicle_id: Some(Identifier { value: None }),
            moving_object: vec![
                mo(None, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
                mo(None, (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        assert!(
            !scene.host().kinematics.valid,
            "should not have updated kinematics for an ambiguous ego"
        );
    }

    #[test]
    fn host_vehicle_data_populates_powertrain() {
        let hv = HostVehicleData {
            timestamp: ts(4.5),
            vehicle_powertrain: Some(VehiclePowertrain {
                pedal_position_acceleration: Some(0.75),
                gear_transmission: Some(3),
                motor: vec![Motor {
                    r#type: Some(MotorType::Otto as i32),
                    rpm: Some(4200.0),
                    torque: Some(180.0),
                }],
                ..Default::default()
            }),
            vehicle_brake_system: Some(VehicleBrakeSystem {
                pedal_position_brake: Some(0.0),
            }),
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_host_vehicle(&hv);

        assert!(scene.host().powertrain.valid);
        assert_eq!(scene.host().powertrain.rpm, Some(4200.0));
        assert_eq!(scene.host().powertrain.gear, Some(3));
        assert_eq!(scene.host().powertrain.throttle, Some(0.75));
        assert_eq!(scene.host().powertrain.brake, Some(0.0));
        assert!((scene.host().powertrain.t - 4.5).abs() < 1e-6);
    }

    #[test]
    fn merged_host_state_combines_both_streams() {
        let gt = GroundTruth {
            timestamp: ts(10.0),
            host_vehicle_id: Some(Identifier { value: Some(1) }),
            moving_object: vec![mo(Some(1), (0.0, 0.0, 0.0), (25.0, 0.0, 0.0))],
            ..Default::default()
        };
        let hv = HostVehicleData {
            timestamp: ts(10.02),
            vehicle_powertrain: Some(VehiclePowertrain {
                pedal_position_acceleration: Some(1.0),
                gear_transmission: Some(4),
                motor: vec![Motor {
                    r#type: Some(MotorType::Otto as i32),
                    rpm: Some(5500.0),
                    torque: None,
                }],
                ..Default::default()
            }),
            ..Default::default()
        };

        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);
        scene.update_from_host_vehicle(&hv);

        let host = scene.host();
        assert!((host.speed_mps() - 25.0).abs() < 1e-9);
        assert_eq!(host.powertrain.rpm, Some(5500.0));
        assert_eq!(host.powertrain.gear, Some(4));
        assert!(host.kinematics.valid && host.powertrain.valid);

        let skew = scene.stream_skew_seconds().unwrap();
        assert!((skew - (-0.02)).abs() < 1e-6, "expected GT earlier by 20ms");
    }

    #[test]
    fn other_vehicle_speed_computed() {
        let gt = GroundTruth {
            timestamp: ts(1.0),
            host_vehicle_id: Some(Identifier { value: Some(1) }),
            moving_object: vec![
                mo(Some(1), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(2), (50.0, 0.0, 0.0), (3.0, 4.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);
        assert_eq!(scene.others().len(), 1);
        assert!((scene.others()[0].speed - 5.0).abs() < 1e-9);
    }

    #[test]
    fn ego_relative_straight_ahead() {
        // Ego at origin facing +x, other vehicle 100m ahead, same velocity
        let gt = GroundTruth {
            timestamp: ts(1.0),
            host_vehicle_id: Some(Identifier { value: Some(1) }),
            moving_object: vec![
                mo(Some(1), (0.0, 0.0, 0.0), (20.0, 0.0, 0.0)),
                mo(Some(2), (100.0, 0.0, 0.0), (20.0, 0.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        let rel = scene.compute_ego_relative(&scene.others()[0]).unwrap();
        assert!((rel.distance_m - 100.0).abs() < 1e-6);
        assert!(rel.azimuth_rad.abs() < 1e-6, "should be straight ahead");
        assert!(
            rel.radial_velocity_mps.abs() < 1e-6,
            "same velocity → zero radial"
        );
    }

    #[test]
    fn ego_relative_approaching_from_right() {
        // Ego at origin facing +x (yaw=0), other at (0, -50, 0) = right side
        // Other approaching: velocity toward ego
        let gt = GroundTruth {
            timestamp: ts(1.0),
            host_vehicle_id: Some(Identifier { value: Some(1) }),
            moving_object: vec![
                mo(Some(1), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(2), (0.0, -50.0, 0.0), (0.0, 30.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        let rel = scene.compute_ego_relative(&scene.others()[0]).unwrap();
        assert!((rel.distance_m - 50.0).abs() < 1e-6);
        // Right side → positive azimuth (spatializer convention)
        assert!(
            rel.azimuth_rad > 0.1,
            "should be to the right: {}",
            rel.azimuth_rad
        );
        // Approaching → negative radial velocity
        assert!(
            rel.radial_velocity_mps < -1.0,
            "should be approaching: {}",
            rel.radial_velocity_mps
        );
    }

    #[test]
    fn nearest_others_sorted_and_limited() {
        let gt = GroundTruth {
            timestamp: ts(1.0),
            host_vehicle_id: Some(Identifier { value: Some(1) }),
            moving_object: vec![
                mo(Some(1), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(2), (200.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(3), (50.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                mo(Some(4), (100.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        let nearest = scene.nearest_others(2);
        assert_eq!(nearest.len(), 2);
        assert_eq!(nearest[0].id, 3, "closest first");
        assert_eq!(nearest[1].id, 4);
    }

    #[test]
    fn pedestrians_and_bicycles_are_excluded() {
        let mut pedestrian = mo(Some(10), (10.0, 0.0, 0.0), (1.0, 0.0, 0.0));
        pedestrian.r#type = Some(3); // TYPE_PEDESTRIAN

        let mut bicycle = mo(Some(11), (15.0, 0.0, 0.0), (5.0, 0.0, 0.0));
        bicycle.r#type = Some(2); // TYPE_VEHICLE
        bicycle.vehicle_classification =
            Some(osi_client::osi3::moving_object::VehicleClassification {
                r#type: Some(11), // TYPE_BICYCLE
                ..Default::default()
            });

        let car = mo(Some(12), (20.0, 0.0, 0.0), (10.0, 0.0, 0.0));

        let gt = GroundTruth {
            timestamp: ts(1.0),
            host_vehicle_id: Some(Identifier { value: Some(1) }),
            moving_object: vec![
                mo(Some(1), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                pedestrian,
                bicycle,
                car,
            ],
            ..Default::default()
        };
        let mut scene = SceneState::new();
        scene.update_from_ground_truth(&gt);

        assert_eq!(scene.others().len(), 1, "only the car should remain");
        assert_eq!(scene.others()[0].id, 12);
    }
}
