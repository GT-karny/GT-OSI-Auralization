//! Phase 6 client binary for the OSI Acoustic Scene Simulator.
//!
//! Connects to `GroundTruthService.StreamGroundTruth` and
//! `HostVehicleDataService.StreamHostVehicleData` concurrently, drives a
//! [`scene::SceneState`] from whichever stream yields next, and — in
//! audio mode — feeds the merged `HostState.powertrain.rpm` into an
//! [`audio_engine::AudioEngine`]-hosted [`powertrain::IceAdditiveSynth`]
//! through a lock-free `Arc<AtomicU32>` slot (f32 bitcast).
//!
//! Usage:
//! ```text
//! cargo run -p app -- --endpoint http://127.0.0.1:50051
//! cargo run -p app -- --no-audio --max-frames 100   # headless dump
//! ```

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context, Result};
use audio_engine::AudioEngine;
use cabin::{CabinConfig, CabinFilter};
use clap::Parser;
use osi_client::{osi3, GroundTruthServiceClient, HostVehicleDataServiceClient};
use powertrain::{IceAdditiveSynth, IceConfig, PeakLimiter};
use road::{RoadNoiseConfig, RoadNoiseSource, WheelRole};
use scene::SceneState;
use spatializer::{NullSpatializer, SourcePosition, Spatializer, SyntheticBinauralHrtf};
use tokio_stream::StreamExt;
use tracing::{info, warn};
use wind::{WindNoiseConfig, WindNoiseSource};

/// Per-wheel source position for a typical compact car, driver on the
/// left of the cabin. Angles are radians.
fn wheel_positions() -> [SourcePosition; 4] {
    const FL_DEG: f32 = -20.0;
    const FR_DEG: f32 = 35.0;
    const RL_DEG: f32 = -150.0;
    const RR_DEG: f32 = 145.0;
    [
        SourcePosition {
            azimuth_rad: FL_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.0,
        },
        SourcePosition {
            azimuth_rad: FR_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.6,
        },
        SourcePosition {
            azimuth_rad: RL_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.4,
        },
        SourcePosition {
            azimuth_rad: RR_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 1.8,
        },
    ]
}

const WHEEL_SEEDS: [u32; 4] = [0x01A1_5EED, 0x02B2_5EED, 0x03C3_5EED, 0x04D4_5EED];

/// Corner-of-car role for each wheel slot, in the same order as
/// [`wheel_positions`] and `WHEEL_SEEDS`. Drives per-wheel cabin
/// TL cutoff, wheel-house cavity resonance, and tread pitch phase.
const WHEEL_ROLES: [WheelRole; 4] = [
    WheelRole::FrontLeft,
    WheelRole::FrontRight,
    WheelRole::RearLeft,
    WheelRole::RearRight,
];

/// Left / right A-pillar source positions for the wind-noise voices.
fn wind_positions() -> [SourcePosition; 2] {
    const L_DEG: f32 = -45.0;
    const R_DEG: f32 = 45.0;
    [
        SourcePosition {
            azimuth_rad: L_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 0.6,
        },
        SourcePosition {
            azimuth_rad: R_DEG.to_radians(),
            elevation_rad: 0.0,
            distance_m: 0.6,
        },
    ]
}

const WIND_SEEDS: [u32; 2] = [0x1111_F00D, 0x2222_F00D];

#[derive(Parser, Debug)]
#[command(
    name = "osi-acoustic",
    about = "OSI Acoustic Scene Simulator — Phase 6 (OSI-driven engine audio)"
)]
struct Args {
    /// gRPC endpoint hosting both GroundTruthService and HostVehicleDataService.
    #[arg(long, default_value = "http://127.0.0.1:50051")]
    endpoint: String,

    /// Stop after this many combined frames have been ingested.
    /// `0` means run until Ctrl+C or either stream ends.
    #[arg(long, default_value_t = 0)]
    max_frames: usize,

    /// Disable audio output entirely (headless diagnostic mode).
    #[arg(long)]
    no_audio: bool,

    /// Bypass the cabin transfer function (raw engine synth to output).
    #[arg(long)]
    no_cabin: bool,

    /// Bypass binaural spatialization (mono engine duplicated to L/R).
    #[arg(long)]
    no_spatial: bool,

    /// Engine source azimuth in degrees (0 = front, positive = right,
    /// negative = left). Applied as-is to the synthetic HRTF.
    #[arg(long, default_value_t = 0.0)]
    engine_azimuth_deg: f32,

    /// Disable the four-wheel road noise path.
    #[arg(long)]
    no_road: bool,

    /// Additional linear gain applied to the summed road noise contribution.
    #[arg(long, default_value_t = 1.0)]
    road_gain: f32,

    /// Disable the A-pillar wind-noise path.
    #[arg(long)]
    no_wind: bool,

    /// Additional linear gain applied to the summed wind noise contribution.
    #[arg(long, default_value_t = 1.0)]
    wind_gain: f32,

    /// Fallback RPM used before the first HostVehicleData powertrain
    /// frame arrives, and whenever the scene's powertrain snapshot is
    /// invalid. Also used as the starting value for the audio thread's
    /// RPM smoother.
    #[arg(long, default_value_t = 800.0)]
    idle_rpm: f32,

    /// Time constant (milliseconds) of the one-pole smoother that
    /// interpolates between successive RPM targets inside the audio
    /// callback. Prevents zipper noise at each control-rate update.
    #[arg(long, default_value_t = 20.0)]
    smoothing_tau_ms: f32,

    /// Only log every N scene updates (both streams combined) to avoid
    /// flooding the terminal at 120 Hz OSI rates.
    #[arg(long, default_value_t = 30)]
    log_every: usize,

    /// Phase 10 A/B. When set, the integer harmonic stack in the ICE
    /// synth is replaced by the impulse-excited modal bandpass bank
    /// (see `IceConfig::use_modal_harmonic_bank`). Used for live
    /// comparison of "continuous sine additive" vs "parallel bandpass
    /// modal" synthesis while driven by esmini OSI frames.
    #[arg(long, default_value_t = false)]
    modal: bool,

    /// Phase 11 A/B. When set, the per-firing envelope is computed by
    /// the thermodynamic combustion simulation instead of the Phase 7b
    /// closed-form pulse primitive.
    #[arg(long, default_value_t = false)]
    combustion: bool,

    /// Engine preset for combustion simulation (requires --combustion).
    ///   "i4"    — Generic 2.0L I4 NA (default)
    ///   "b18c5" — Honda B18C5 VTEC 1.8L I4
    ///   "m52"   — BMW M52B28 2.8L I6
    #[arg(long, default_value = "i4")]
    engine: String,
}

/// Bridge between the control-thread scene loop and the RT audio
/// callback. Holds the live `AudioEngine` and the lock-free parameter
/// slots read by the synth closure every sample.
struct AudioBridge {
    engine: AudioEngine,
    rpm: Arc<AtomicU32>,
    throttle: Arc<AtomicU32>,
    speed: Arc<AtomicU32>,
}

impl AudioBridge {
    #[allow(clippy::too_many_arguments)]
    fn start(
        idle_rpm: f32,
        smoothing_tau_ms: f32,
        cabin_enabled: bool,
        spatial_enabled: bool,
        engine_azimuth_rad: f32,
        road_enabled: bool,
        road_gain: f32,
        wind_enabled: bool,
        wind_gain: f32,
        use_modal_harmonic_bank: bool,
        use_combustion_sim: bool,
        combustion_config: Option<combustion::EngineConfig>,
    ) -> Result<Self> {
        let rpm_slot = Arc::new(AtomicU32::new(idle_rpm.to_bits()));
        // Default throttle to a low-idle load so the engine has some
        // combustion noise even before the first HostVehicleData frame
        // arrives — matches how a real idle feels (small non-zero
        // load to keep the engine running).
        let throttle_slot = Arc::new(AtomicU32::new(0.08_f32.to_bits()));
        let speed_slot = Arc::new(AtomicU32::new(0.0_f32.to_bits()));
        let rpm_reader = Arc::clone(&rpm_slot);
        let throttle_reader = Arc::clone(&throttle_slot);
        let speed_reader = Arc::clone(&speed_slot);

        let engine = AudioEngine::start(move |cfg| {
            let sr = cfg.sample_rate as f32;
            let mut ice_cfg = IceConfig::i4_na();
            ice_cfg.use_modal_harmonic_bank = use_modal_harmonic_bank;
            ice_cfg.use_combustion_sim = use_combustion_sim;
            if let Some(ref ecfg) = combustion_config {
                ice_cfg.combustion_config = Some(ecfg.clone());
                ice_cfg.cylinders = ecfg.n_cylinders;
                ice_cfg.redline_rpm = ecfg.redline_rpm as f32;
            }
            let mut synth = IceAdditiveSynth::new(ice_cfg, sr);
            // Bypass cabin filter when combustion sim is active: the
            // Phase 7 cabin EQ (+6 dB @ 100 Hz, −2 dB @ 700 Hz, LP
            // @ 5.5 kHz) and FDN reverb were tuned for the Phase 7b
            // sine stack. The combustion sim's exhaust pressure already
            // carries physical spectral content; applying the cabin EQ
            // on top double-boosts the low end and thins the mids.
            let mut cabin: Option<CabinFilter> = if cabin_enabled && !use_combustion_sim {
                Some(CabinFilter::new(CabinConfig::compact_car(), sr))
            } else {
                None
            };

            // Engine spatializer (one source at --engine-azimuth-deg).
            let mut engine_spatial: Box<dyn Spatializer> = if spatial_enabled {
                let mut h = SyntheticBinauralHrtf::new(sr);
                h.set_source_position(SourcePosition {
                    azimuth_rad: engine_azimuth_rad,
                    elevation_rad: 0.0,
                    distance_m: 1.0,
                });
                Box::new(h)
            } else {
                Box::new(NullSpatializer)
            };

            // Four wheel road-noise sources, each at its own seed and
            // wheel position. If spatialization is disabled they all
            // still run through NullSpatializers so the road path keeps
            // contributing (summed equally to L/R).
            let wheels = wheel_positions();
            let mut road_sources: [RoadNoiseSource; 4] = std::array::from_fn(|i| {
                RoadNoiseSource::new(
                    RoadNoiseConfig::compact_car_for_wheel(WHEEL_ROLES[i]),
                    sr,
                    WHEEL_SEEDS[i],
                )
            });
            let mut road_spatials: [Box<dyn Spatializer>; 4] = if spatial_enabled {
                std::array::from_fn(|i| {
                    let mut h = SyntheticBinauralHrtf::new(sr);
                    h.set_source_position(wheels[i]);
                    Box::new(h) as Box<dyn Spatializer>
                })
            } else {
                std::array::from_fn(|_| Box::new(NullSpatializer) as Box<dyn Spatializer>)
            };

            // Two wind sources at the left and right A-pillars.
            let wind_pos = wind_positions();
            let mut wind_sources: [WindNoiseSource; 2] = std::array::from_fn(|i| {
                WindNoiseSource::new(WindNoiseConfig::compact_car(), sr, WIND_SEEDS[i])
            });
            let mut wind_spatials: [Box<dyn Spatializer>; 2] = if spatial_enabled {
                std::array::from_fn(|i| {
                    let mut h = SyntheticBinauralHrtf::new(sr);
                    h.set_source_position(wind_pos[i]);
                    Box::new(h) as Box<dyn Spatializer>
                })
            } else {
                std::array::from_fn(|_| Box::new(NullSpatializer) as Box<dyn Spatializer>)
            };

            let mut rpm_smooth = idle_rpm;
            let mut throttle_smooth = 0.08_f32;
            let mut speed_smooth = 0.0_f32;

            // 1-pole IIR lowpass coefficient derived from the requested
            // time constant: y += (x - y) * alpha, with alpha chosen so
            // that y reaches (1 - 1/e) of the target in `tau` seconds.
            let tau_samples = (smoothing_tau_ms * 0.001 * sr).max(1.0);
            let alpha = 1.0 - (-1.0 / tau_samples).exp();

            // Master bus limiter: sits after ALL sources (engine +
            // road + wind) are summed.  Prevents clipping while
            // preserving relative dynamics between sources.
            let mut master_limiter_l = PeakLimiter::new(0.95, 0.050, sr);
            let mut master_limiter_r = PeakLimiter::new(0.95, 0.050, sr);

            move || {
                let rpm_target = f32::from_bits(rpm_reader.load(Ordering::Relaxed));
                rpm_smooth += (rpm_target - rpm_smooth) * alpha;
                let throttle_target = f32::from_bits(throttle_reader.load(Ordering::Relaxed));
                throttle_smooth += (throttle_target - throttle_smooth) * alpha;
                let speed_target = f32::from_bits(speed_reader.load(Ordering::Relaxed));
                speed_smooth += (speed_target - speed_smooth) * alpha;

                // Engine path: synth → cabin → engine spatializer
                let engine_mono = synth.tick(rpm_smooth, throttle_smooth);
                let engine_coloured = match cabin.as_mut() {
                    Some(c) => c.process(engine_mono),
                    None => engine_mono,
                };
                let (mut l, mut r) = engine_spatial.process(engine_coloured);

                // Road path: four wheels, each spatialized at its own position
                if road_enabled {
                    for i in 0..4 {
                        let s = road_sources[i].tick(speed_smooth) * road_gain;
                        let (wl, wr) = road_spatials[i].process(s);
                        l += wl;
                        r += wr;
                    }
                }

                // Wind path: two A-pillar sources.
                if wind_enabled {
                    for i in 0..2 {
                        let s = wind_sources[i].tick(speed_smooth) * wind_gain;
                        let (wl, wr) = wind_spatials[i].process(s);
                        l += wl;
                        r += wr;
                    }
                }

                // Master limiter on the final L/R sum
                (master_limiter_l.process(l), master_limiter_r.process(r))
            }
        })
        .context("failed to start audio engine")?;

        Ok(Self {
            engine,
            rpm: rpm_slot,
            throttle: throttle_slot,
            speed: speed_slot,
        })
    }

    #[inline]
    fn set_rpm(&self, rpm: f32) {
        self.rpm.store(rpm.to_bits(), Ordering::Relaxed);
    }

    #[inline]
    fn set_throttle(&self, throttle: f32) {
        self.throttle
            .store(throttle.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    }

    #[inline]
    fn set_speed(&self, speed: f32) {
        self.speed.store(speed.to_bits(), Ordering::Relaxed);
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .with_target(true)
        .compact()
        .init();

    let args = Args::parse();
    info!(
        endpoint = %args.endpoint,
        max_frames = args.max_frames,
        no_audio = args.no_audio,
        idle_rpm = args.idle_rpm,
        smoothing_tau_ms = args.smoothing_tau_ms,
        "starting osi-acoustic client"
    );

    let audio = if args.no_audio {
        None
    } else {
        let engine_az_rad = args.engine_azimuth_deg.to_radians();
        match AudioBridge::start(
            args.idle_rpm,
            args.smoothing_tau_ms,
            !args.no_cabin,
            !args.no_spatial,
            engine_az_rad,
            !args.no_road,
            args.road_gain,
            !args.no_wind,
            args.wind_gain,
            args.modal,
            args.combustion,
            if args.combustion {
                let cfg = match args.engine.as_str() {
                    "b18c5" | "vtec" | "honda" => combustion::EngineConfig::b18c5_vtec(),
                    "m52" | "m52b28" | "bmw" => combustion::EngineConfig::m52b28(),
                    _ => combustion::EngineConfig::i4_2l_na(),
                };
                info!(name = cfg.name, cc = cfg.displacement_cc(), "engine preset");
                Some(cfg)
            } else {
                None
            },
        ) {
            Ok(bridge) => {
                let r = bridge.engine.resolved();
                info!(
                    target: "audio",
                    sample_rate = r.sample_rate,
                    channels = r.channels,
                    buffer_frames_requested = r.buffer_frames,
                    idle_rpm = args.idle_rpm,
                    cabin = !args.no_cabin,
                    spatial = !args.no_spatial,
                    engine_azimuth_deg = args.engine_azimuth_deg,
                    road = !args.no_road,
                    road_gain = args.road_gain,
                    wind = !args.no_wind,
                    wind_gain = args.wind_gain,
                    "audio engine started"
                );
                Some(bridge)
            }
            Err(e) => {
                warn!(target: "audio", error = %e, "audio engine failed to start; continuing headless");
                None
            }
        }
    };

    if let Err(e) = run(&args, audio.as_ref()).await {
        warn!(error = ?e, "client run exited with error");
    }

    if let Some(bridge) = &audio {
        info!(
            target: "audio",
            callbacks = bridge.engine.callbacks(),
            samples_out = bridge.engine.samples_out(),
            errors = bridge.engine.errors(),
            "audio shutdown"
        );
    }

    info!("shutdown");
    Ok(())
}

/// Backoff between reconnect attempts when the gRPC server is
/// unreachable or a stream ends / errors. Fixed 1 s — the audio
/// engine is already running at idle while we wait, so there is no
/// rush. The user is expected to Ctrl+C if they want to abort.
const RECONNECT_BACKOFF: Duration = Duration::from_secs(1);

async fn run(args: &Args, audio: Option<&AudioBridge>) -> Result<()> {
    let mut scene = SceneState::new();
    let mut gt_count = 0usize;
    let mut hv_count = 0usize;
    let mut total = 0usize;
    let log_every = args.log_every.max(1);

    // Announce "waiting for server" exactly once per disconnection
    // episode so the log doesn't fill with one retry line per
    // second during an extended outage. Reset to `false` after a
    // successful connect so the next outage re-announces.
    let mut announced_waiting = false;

    'reconnect: loop {
        // Step 1: dial both gRPC services. Any failure here means
        // the server is down, still booting, or on a different
        // endpoint — in all cases we just wait and retry.
        let gt_connect = GroundTruthServiceClient::connect(args.endpoint.clone()).await;
        let hv_connect = HostVehicleDataServiceClient::connect(args.endpoint.clone()).await;
        let (mut gt_client, mut hv_client) = match (gt_connect, hv_connect) {
            (Ok(g), Ok(h)) => (g, h),
            (gt_res, hv_res) => {
                if !announced_waiting {
                    warn!(
                        target: "osi",
                        endpoint = %args.endpoint,
                        gt_err = ?gt_res.as_ref().err().map(|e| e.to_string()),
                        hv_err = ?hv_res.as_ref().err().map(|e| e.to_string()),
                        "server unreachable; waiting for OSI streams (Ctrl+C to abort)"
                    );
                    announced_waiting = true;
                }
                tokio::time::sleep(RECONNECT_BACKOFF).await;
                continue 'reconnect;
            }
        };

        // Step 2: subscribe to both server-streaming RPCs. If the
        // server is up but the RPC methods aren't implemented, we
        // also retry rather than crashing.
        let gt_sub = gt_client.stream_ground_truth(()).await;
        let hv_sub = hv_client.stream_host_vehicle_data(()).await;
        let (mut gt_stream, mut hv_stream) = match (gt_sub, hv_sub) {
            (Ok(g), Ok(h)) => (g.into_inner(), h.into_inner()),
            (gt_res, hv_res) => {
                warn!(
                    target: "osi",
                    gt_err = ?gt_res.as_ref().err().map(|e| e.to_string()),
                    hv_err = ?hv_res.as_ref().err().map(|e| e.to_string()),
                    "stream subscription failed; retrying"
                );
                tokio::time::sleep(RECONNECT_BACKOFF).await;
                continue 'reconnect;
            }
        };

        info!(
            target: "osi",
            endpoint = %args.endpoint,
            "connected, streaming GroundTruth + HostVehicleData"
        );
        announced_waiting = false;

        // Step 3: consume frames until a stream error/end kicks us
        // back to the reconnect loop, or max_frames is reached and
        // we can return cleanly.
        loop {
            tokio::select! {
                gt = gt_stream.next() => {
                    match gt {
                        Some(Ok(frame)) => {
                            scene.update_from_ground_truth(&frame);
                            gt_count += 1;
                            total += 1;
                            if gt_count % log_every == 1 {
                                log_scene(&scene, "gt", gt_count);
                            }
                        }
                        Some(Err(status)) => {
                            warn!(target: "osi.gt", error = %status, "stream error, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                        None => {
                            info!(target: "osi.gt", "stream ended, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                    }
                }
                hv = hv_stream.next() => {
                    match hv {
                        Some(Ok(frame)) => {
                            scene.update_from_host_vehicle(&frame);
                            hv_count += 1;
                            total += 1;
                            if hv_count % log_every == 1 {
                                log_scene(&scene, "hv", hv_count);
                            }
                        }
                        Some(Err(status)) => {
                            warn!(target: "osi.hv", error = %status, "stream error, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                        None => {
                            info!(target: "osi.hv", "stream ended, reconnecting");
                            tokio::time::sleep(RECONNECT_BACKOFF).await;
                            continue 'reconnect;
                        }
                    }
                }
            }

            // Push the latest powertrain RPM and kinematic speed to the
            // audio thread. If the scene's powertrain snapshot has no RPM
            // (proto2 optional unset) the audio side simply keeps its
            // previous target so the smoother glides rather than snapping
            // back to idle. The speed atomic defaults to 0 until the first
            // valid GroundTruth arrives — road noise stays muted below the
            // onset threshold so that is silent too.
            if let Some(bridge) = audio {
                if let Some(rpm) = scene.host().powertrain.rpm {
                    bridge.set_rpm(rpm as f32);
                }
                if let Some(throttle) = scene.host().powertrain.throttle {
                    bridge.set_throttle(throttle as f32);
                }
                if scene.host().kinematics.valid {
                    bridge.set_speed(scene.host().kinematics.speed as f32);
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
                return Ok(());
            }
        }
    }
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

// Keep the osi3 type reference used by the binary's integration with
// the scene crate alive in the compile graph even if tracing macros
// drop it in release builds.
#[allow(dead_code)]
fn _type_anchor() -> Option<osi3::HostVehicleData> {
    None
}
