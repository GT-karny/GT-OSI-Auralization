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

    fn from_osi(v: &osi3::Vector3d) -> Self {
        Self {
            x: v.x.unwrap_or(0.0),
            y: v.y.unwrap_or(0.0),
            z: v.z.unwrap_or(0.0),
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
                    let velocity = base.velocity.as_ref().map(Vec3::from_osi).unwrap_or_default();
                    self.host.kinematics = Kinematics {
                        t,
                        position: base.position.as_ref().map(Vec3::from_osi).unwrap_or_default(),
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

        // Rebuild the list of other vehicles (anything that isn't the ego).
        self.others.clear();
        for (i, mo) in gt.moving_object.iter().enumerate() {
            if Some(i) == ego_idx {
                continue;
            }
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
            self.others.push(OtherVehicle {
                id,
                position,
                velocity,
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

    fn mo(id_value: Option<u64>, pos: (f64, f64, f64), vel: (f64, f64, f64)) -> MovingObject {
        MovingObject {
            id: Some(Identifier { value: id_value }),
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
}
