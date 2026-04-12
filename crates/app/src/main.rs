//! Phase 2 client binary for the OSI Acoustic Scene Simulator.
//!
//! Connects to `GroundTruthService.StreamGroundTruth` and
//! `HostVehicleDataService.StreamHostVehicleData` concurrently, drives a
//! single [`scene::SceneState`] from whichever stream yields next, and logs
//! the merged ego [`scene::HostState`] on every update.
//!
//! Usage:
//! ```text
//! cargo run -p app -- --endpoint http://127.0.0.1:50051 --max-frames 100
//! RUST_LOG=info,osi.scene=debug cargo run -p app
//! ```

use anyhow::{Context, Result};
use clap::Parser;
use osi_client::{GroundTruthServiceClient, HostVehicleDataServiceClient};
use scene::SceneState;
use tokio_stream::StreamExt;
use tracing::{info, warn};

#[derive(Parser, Debug)]
#[command(
    name = "osi-acoustic",
    about = "OSI Acoustic Scene Simulator — Phase 2 (scene normalization)"
)]
struct Args {
    /// gRPC endpoint hosting both GroundTruthService and HostVehicleDataService.
    #[arg(long, default_value = "http://127.0.0.1:50051")]
    endpoint: String,

    /// Stop after this many combined frames (GroundTruth + HostVehicleData) have
    /// been ingested. 0 means run forever.
    #[arg(long, default_value_t = 200)]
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

    if let Err(e) = run(&args).await {
        warn!(error = ?e, "client run exited with error");
    }

    info!("shutdown");
    Ok(())
}

async fn run(args: &Args) -> Result<()> {
    info!(target: "osi.gt", "connecting");
    let mut gt_client = GroundTruthServiceClient::connect(args.endpoint.clone())
        .await
        .context("failed to connect to GroundTruthService")?;
    info!(target: "osi.gt", "connected, subscribing to StreamGroundTruth");

    info!(target: "osi.hv", "connecting");
    let mut hv_client = HostVehicleDataServiceClient::connect(args.endpoint.clone())
        .await
        .context("failed to connect to HostVehicleDataService")?;
    info!(target: "osi.hv", "connected, subscribing to StreamHostVehicleData");

    let mut gt_stream = gt_client
        .stream_ground_truth(())
        .await
        .context("StreamGroundTruth RPC failed")?
        .into_inner();
    let mut hv_stream = hv_client
        .stream_host_vehicle_data(())
        .await
        .context("StreamHostVehicleData RPC failed")?
        .into_inner();

    let mut scene = SceneState::new();
    let mut gt_count = 0usize;
    let mut hv_count = 0usize;
    let mut total = 0usize;

    loop {
        tokio::select! {
            gt = gt_stream.next() => {
                match gt {
                    Some(Ok(frame)) => {
                        scene.update_from_ground_truth(&frame);
                        gt_count += 1;
                        total += 1;
                        log_scene(&scene, "gt", gt_count);
                    }
                    Some(Err(status)) => {
                        warn!(target: "osi.gt", error = %status, "stream error");
                        break;
                    }
                    None => {
                        info!(target: "osi.gt", "stream ended");
                        break;
                    }
                }
            }
            hv = hv_stream.next() => {
                match hv {
                    Some(Ok(frame)) => {
                        scene.update_from_host_vehicle(&frame);
                        hv_count += 1;
                        total += 1;
                        log_scene(&scene, "hv", hv_count);
                    }
                    Some(Err(status)) => {
                        warn!(target: "osi.hv", error = %status, "stream error");
                        break;
                    }
                    None => {
                        info!(target: "osi.hv", "stream ended");
                        break;
                    }
                }
            }
        }

        if args.max_frames > 0 && total >= args.max_frames {
            info!(
                target: "osi.scene",
                total,
                gt_count,
                hv_count,
                "max_frames reached"
            );
            break;
        }
    }

    Ok(())
}

fn log_scene(scene: &SceneState, source: &'static str, frame_idx: usize) {
    let host = scene.host();
    let k = &host.kinematics;
    let p = &host.powertrain;

    info!(
        target: "osi.scene",
        source,
        frame = frame_idx,
        ego_id = ?scene.ego_id(),
        speed_mps = k.speed,
        vx = k.velocity.x,
        vy = k.velocity.y,
        px = k.position.x,
        py = k.position.y,
        yaw = k.orientation.yaw,
        rpm = ?p.rpm,
        gear = ?p.gear,
        throttle = ?p.throttle,
        brake = ?p.brake,
        others = scene.others().len(),
        skew_ms = ?scene.stream_skew_seconds().map(|s| s * 1000.0),
        kine_valid = k.valid,
        pt_valid = p.valid,
        "scene"
    );
}
