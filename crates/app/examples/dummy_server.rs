//! Dummy OSI gRPC server for end-to-end receive testing.
//!
//! Serves both `GroundTruthService.StreamGroundTruth` and
//! `HostVehicleDataService.StreamHostVehicleData` on `127.0.0.1:50051`,
//! emitting synthetic frames on a 20-second accelerate/decelerate cycle at
//! 50 Hz so the client binary can be exercised without any real simulator.
//!
//! Run in one terminal:
//! ```text
//! cargo run -p app --example dummy_server
//! ```
//! Then in another:
//! ```text
//! cargo run -p app
//! ```

use anyhow::Result;
use osi_client::osi3;
use osi_client::osi3::host_vehicle_data as hv;
use osi_client::{
    GroundTruthService, GroundTruthServiceServer, HostVehicleDataService,
    HostVehicleDataServiceServer,
};
use tokio::sync::mpsc;
use tokio::time::{sleep, Duration, Instant};
use tokio_stream::wrappers::ReceiverStream;
use tonic::transport::Server;
use tonic::{Request, Response, Status};

const TICK_HZ: f64 = 50.0;
const CYCLE_SECONDS: f64 = 20.0;
const MAX_SPEED_MPS: f64 = 30.0;
const IDLE_RPM: f64 = 800.0;
const REDLINE_RPM: f64 = 7000.0;
const WHEEL_RADIUS_M: f64 = 0.33;

#[derive(Clone, Copy)]
struct SimState {
    t: f64,
    speed_mps: f64,
    accel_mps2: f64,
    throttle: f64,
    brake: f64,
    rpm: f64,
    gear: i32,
}

fn compute_state(t: f64) -> SimState {
    // Two-phase cycle: first half accelerating, second half decelerating.
    let phase = (t % CYCLE_SECONDS) / CYCLE_SECONDS;
    let accel_mag = MAX_SPEED_MPS / (CYCLE_SECONDS / 2.0);
    let (speed_mps, accel_mps2, throttle, brake) = if phase < 0.5 {
        let p = phase * 2.0;
        (p * MAX_SPEED_MPS, accel_mag, 1.0, 0.0)
    } else {
        let p = (phase - 0.5) * 2.0;
        ((1.0 - p) * MAX_SPEED_MPS, -accel_mag, 0.0, 0.3)
    };

    // Heuristic 6-speed gearbox purely from road speed.
    let (gear, gear_low, gear_high) = match speed_mps {
        s if s < 5.0 => (1, 0.0, 5.0),
        s if s < 10.0 => (2, 5.0, 10.0),
        s if s < 16.0 => (3, 10.0, 16.0),
        s if s < 22.0 => (4, 16.0, 22.0),
        s if s < 27.0 => (5, 22.0, 27.0),
        _ => (6, 27.0, MAX_SPEED_MPS),
    };

    // Linear RPM sweep within each gear, clamped to [idle, redline].
    let rpm = if speed_mps < 0.5 {
        IDLE_RPM
    } else {
        let frac = ((speed_mps - gear_low) / (gear_high - gear_low)).clamp(0.0, 1.0);
        (1500.0 + 5000.0 * frac).clamp(IDLE_RPM, REDLINE_RPM)
    };

    SimState {
        t,
        speed_mps,
        accel_mps2,
        throttle,
        brake,
        rpm,
        gear,
    }
}

fn timestamp(t: f64) -> osi3::Timestamp {
    osi3::Timestamp {
        seconds: Some(t.trunc() as i64),
        nanos: Some((t.fract() * 1e9) as u32),
    }
}

fn build_host_vehicle_data(state: &SimState) -> osi3::HostVehicleData {
    let wheel_rot_rate = state.speed_mps / WHEEL_RADIUS_M;
    osi3::HostVehicleData {
        timestamp: Some(timestamp(state.t)),
        host_vehicle_id: Some(osi3::Identifier { value: Some(1) }),
        vehicle_motion: Some(hv::VehicleMotion {
            velocity: Some(osi3::Vector3d {
                x: Some(state.speed_mps),
                y: Some(0.0),
                z: Some(0.0),
            }),
            acceleration: Some(osi3::Vector3d {
                x: Some(state.accel_mps2),
                y: Some(0.0),
                z: Some(0.0),
            }),
            ..Default::default()
        }),
        vehicle_powertrain: Some(hv::VehiclePowertrain {
            pedal_position_acceleration: Some(state.throttle),
            gear_transmission: Some(state.gear),
            motor: vec![hv::vehicle_powertrain::Motor {
                r#type: Some(hv::vehicle_powertrain::motor::Type::Otto as i32),
                rpm: Some(state.rpm),
                torque: Some(state.throttle * 200.0),
            }],
            ..Default::default()
        }),
        vehicle_brake_system: Some(hv::VehicleBrakeSystem {
            pedal_position_brake: Some(state.brake),
        }),
        vehicle_wheels: Some(hv::VehicleWheels {
            wheel_data: (0..4u32)
                .map(|i| hv::vehicle_wheels::WheelData {
                    axle: Some(i / 2),
                    index: Some(i % 2),
                    rotation_rate: Some(wheel_rot_rate),
                    slip: Some(0.0),
                })
                .collect(),
        }),
        ..Default::default()
    }
}

fn build_ground_truth(state: &SimState) -> osi3::GroundTruth {
    osi3::GroundTruth {
        timestamp: Some(timestamp(state.t)),
        host_vehicle_id: Some(osi3::Identifier { value: Some(1) }),
        ..Default::default()
    }
}

async fn stream_loop<T, F>(tx: mpsc::Sender<Result<T, Status>>, start: Instant, build: F)
where
    T: Send + 'static,
    F: Fn(&SimState) -> T + Send + 'static,
{
    let period = Duration::from_secs_f64(1.0 / TICK_HZ);
    loop {
        let t = start.elapsed().as_secs_f64();
        let msg = build(&compute_state(t));
        if tx.send(Ok(msg)).await.is_err() {
            return;
        }
        sleep(period).await;
    }
}

#[derive(Clone)]
struct DummyService {
    start: Instant,
}

#[tonic::async_trait]
impl GroundTruthService for DummyService {
    type StreamGroundTruthStream = ReceiverStream<Result<osi3::GroundTruth, Status>>;

    async fn stream_ground_truth(
        &self,
        _req: Request<()>,
    ) -> Result<Response<Self::StreamGroundTruthStream>, Status> {
        let (tx, rx) = mpsc::channel(32);
        let start = self.start;
        tokio::spawn(stream_loop(tx, start, build_ground_truth));
        Ok(Response::new(ReceiverStream::new(rx)))
    }
}

#[tonic::async_trait]
impl HostVehicleDataService for DummyService {
    type StreamHostVehicleDataStream = ReceiverStream<Result<osi3::HostVehicleData, Status>>;

    async fn stream_host_vehicle_data(
        &self,
        _req: Request<()>,
    ) -> Result<Response<Self::StreamHostVehicleDataStream>, Status> {
        let (tx, rx) = mpsc::channel(32);
        let start = self.start;
        tokio::spawn(stream_loop(tx, start, build_host_vehicle_data));
        Ok(Response::new(ReceiverStream::new(rx)))
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    let addr: std::net::SocketAddr = "127.0.0.1:50051".parse()?;
    println!("dummy OSI server listening on http://{addr}");
    println!("  - GroundTruthService / StreamGroundTruth");
    println!("  - HostVehicleDataService / StreamHostVehicleData");
    println!("scenario: 20s accel/decel cycle, 0..{MAX_SPEED_MPS} m/s, {TICK_HZ} Hz tick");
    println!();
    println!("in another terminal, run the client:");
    println!("  cargo run -p app -- --max-frames 200");
    println!("press Ctrl+C to stop");

    let service = DummyService {
        start: Instant::now(),
    };
    Server::builder()
        .add_service(GroundTruthServiceServer::new(service.clone()))
        .add_service(HostVehicleDataServiceServer::new(service))
        .serve(addr)
        .await?;
    Ok(())
}
