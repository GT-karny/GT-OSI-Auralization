//! Phase 1 client binary for the OSI Acoustic Scene Simulator.
//!
//! Connects to the two server-streaming gRPC endpoints
//! (`GroundTruthService.StreamGroundTruth`,
//! `HostVehicleDataService.StreamHostVehicleData`) in parallel, dumps a
//! summary of each incoming frame through `tracing`, and exits once a
//! configurable number of frames have been consumed on both streams.
//!
//! Usage:
//! ```text
//! cargo run -p app -- --endpoint http://127.0.0.1:50051 --max-frames 100
//! RUST_LOG=info,osi.gt=debug cargo run -p app
//! ```

use anyhow::{Context, Result};
use clap::Parser;
use osi_client::{osi3, GroundTruthServiceClient, HostVehicleDataServiceClient};
use tokio_stream::StreamExt;
use tracing::{info, warn};

#[derive(Parser, Debug)]
#[command(
    name = "osi-acoustic",
    about = "OSI Acoustic Scene Simulator — Phase 1 (gRPC stream dump)"
)]
struct Args {
    /// gRPC endpoint hosting both GroundTruthService and HostVehicleDataService.
    #[arg(long, default_value = "http://127.0.0.1:50051")]
    endpoint: String,

    /// Stop each stream after this many frames have been received.
    #[arg(long, default_value_t = 100)]
    max_frames: usize,
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "info".into()),
        )
        .with_target(true)
        .compact()
        .init();

    let args = Args::parse();
    info!(
        endpoint = %args.endpoint,
        max_frames = args.max_frames,
        "starting osi-acoustic client"
    );

    let gt_handle = {
        let endpoint = args.endpoint.clone();
        let max = args.max_frames;
        tokio::spawn(async move {
            if let Err(e) = run_ground_truth(&endpoint, max).await {
                warn!(target: "osi.gt", error = %e, "stream ended with error");
            }
        })
    };

    let hv_handle = {
        let endpoint = args.endpoint.clone();
        let max = args.max_frames;
        tokio::spawn(async move {
            if let Err(e) = run_host_vehicle(&endpoint, max).await {
                warn!(target: "osi.hv", error = %e, "stream ended with error");
            }
        })
    };

    let _ = tokio::join!(gt_handle, hv_handle);
    info!("shutdown");
    Ok(())
}

async fn run_ground_truth(endpoint: &str, max: usize) -> Result<()> {
    info!(target: "osi.gt", "connecting");
    let mut client = GroundTruthServiceClient::connect(endpoint.to_string())
        .await
        .context("failed to connect to GroundTruthService")?;
    info!(target: "osi.gt", "connected, subscribing to StreamGroundTruth");

    let mut stream = client
        .stream_ground_truth(())
        .await
        .context("StreamGroundTruth RPC failed")?
        .into_inner();

    let mut count = 0usize;
    while let Some(frame) = stream.next().await {
        let gt = frame.context("malformed GroundTruth frame")?;
        count += 1;
        log_ground_truth(count, &gt);
        if count >= max {
            break;
        }
    }
    info!(target: "osi.gt", frames = count, "stream closed");
    Ok(())
}

async fn run_host_vehicle(endpoint: &str, max: usize) -> Result<()> {
    info!(target: "osi.hv", "connecting");
    let mut client = HostVehicleDataServiceClient::connect(endpoint.to_string())
        .await
        .context("failed to connect to HostVehicleDataService")?;
    info!(target: "osi.hv", "connected, subscribing to StreamHostVehicleData");

    let mut stream = client
        .stream_host_vehicle_data(())
        .await
        .context("StreamHostVehicleData RPC failed")?
        .into_inner();

    let mut count = 0usize;
    while let Some(frame) = stream.next().await {
        let hv = frame.context("malformed HostVehicleData frame")?;
        count += 1;
        log_host_vehicle(count, &hv);
        if count >= max {
            break;
        }
    }
    info!(target: "osi.hv", frames = count, "stream closed");
    Ok(())
}

fn log_ground_truth(idx: usize, gt: &osi3::GroundTruth) {
    let (t_s, t_ns) = gt
        .timestamp
        .as_ref()
        .map(|t| (t.seconds.unwrap_or(0), t.nanos.unwrap_or(0)))
        .unwrap_or((0, 0));
    info!(
        target: "osi.gt",
        frame = idx,
        t_s,
        t_ns,
        moving = gt.moving_object.len(),
        stationary = gt.stationary_object.len(),
        signs = gt.traffic_sign.len(),
        lights = gt.traffic_light.len(),
        lanes = gt.lane.len(),
        host_id = ?gt.host_vehicle_id.as_ref().and_then(|id| id.value),
        "gt"
    );
}

fn log_host_vehicle(idx: usize, hv: &osi3::HostVehicleData) {
    let (t_s, t_ns) = hv
        .timestamp
        .as_ref()
        .map(|t| (t.seconds.unwrap_or(0), t.nanos.unwrap_or(0)))
        .unwrap_or((0, 0));

    let pt = hv.vehicle_powertrain.as_ref();
    let gear = pt.and_then(|p| p.gear_transmission);
    let throttle = pt.and_then(|p| p.pedal_position_acceleration);
    let motor_rpm = pt.and_then(|p| p.motor.first().and_then(|m| m.rpm));

    let brake = hv
        .vehicle_brake_system
        .as_ref()
        .and_then(|b| b.pedal_position_brake);

    let speed_mps = hv
        .vehicle_motion
        .as_ref()
        .and_then(|m| m.velocity.as_ref())
        .map(|v| {
            let x = v.x.unwrap_or(0.0);
            let y = v.y.unwrap_or(0.0);
            let z = v.z.unwrap_or(0.0);
            (x * x + y * y + z * z).sqrt()
        });

    let wheels = hv
        .vehicle_wheels
        .as_ref()
        .map(|w| w.wheel_data.len())
        .unwrap_or(0);

    info!(
        target: "osi.hv",
        frame = idx,
        t_s,
        t_ns,
        speed_mps = ?speed_mps,
        rpm = ?motor_rpm,
        gear = ?gear,
        throttle = ?throttle,
        brake = ?brake,
        wheels,
        "hv"
    );
}
