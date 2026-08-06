# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

OSI Acoustic Scene Simulator — a Rust client that receives ASAM OSI v3.7.0 GroundTruth and HostVehicleData via gRPC server-streaming RPCs and synthesizes real-time in-cabin audio (binaural HRTF or multichannel VBAP). Design document in Japanese at `docs/design.md`.

## Build Commands

```bash
cargo check                   # Type-check the whole workspace
cargo check -p osi-client     # Type-check a single crate
cargo build --release          # Optimized build (thin LTO, codegen-units=1)
cargo clippy --workspace       # Lint
cargo fmt --all -- --check     # Format check
```

No system `protoc` needed — `protoc-bin-vendored` supplies it automatically via `build.rs`.

## Architecture

**Cargo workspace** with crates under `crates/`: `osi-client`, `scene`, `powertrain`, `combustion`, `cabin`, `road`, `wind`, `other-vehicles`, `spatializer`, `audio-engine`, `lfn`, `psychoacoustics`, `app`. A shared `dsp-core` is still planned — biquads and PRNGs are currently duplicated across `powertrain`, `cabin`, `road` and `wind`.

### Standard configuration

**The reference sound is `--combustion --engine b18c5`** (physical combustion
simulation, Honda B18C5 VTEC 1.8L I4). Tuning and measurement must target this
configuration.

This matters because `--combustion` takes a **different code path** —
`IceAdditiveSynth::tick_combustion_direct` rather than `tick` — which has no
harmonic stack and no per-firing pulse envelope, and which `main.rs` runs with
the cabin filter bypassed. Work aimed at the additive path does not necessarily
affect it; verify empirically rather than by reading code. See
`docs/investigations/combustion-path-audit.md`.

**Data flow** (target architecture):
```
esmini (external gRPC server)
  → osi-client (tonic async, 2 streaming RPCs)
  → scene (normalizes OSI to HostState, interpolates at ~200 Hz)
  → audio-engine RT callback (48 kHz, 256-sample buffer, lock-free via rtrb)
  → spatializer (HRTF binaural or VBAP multichannel)
  → cpal audio output
```

**Threading model**: tokio async tasks for gRPC, a control loop at ~200 Hz for state normalization, and a real-time audio callback that must be RT-safe (no alloc, no locks, no syscalls).

**Key traits** (defined in design doc, not yet in code):
- `SoundSource` — renders audio for a positioned source (powertrain, road noise, wind)
- `Spatializer` — places rendered sources in space (BinauralHrtf, Vbap)
- `PowertrainModel` — ICE additive synthesis or EV motor synthesis

## Proto / Code Generation

- Service protos: `proto/service_groundtruth.proto`, `proto/service_hostvehicledata.proto`
- OSI v3.7.0 vendored protos: `third_party/osi/osi3/` (32 files, MPL-2.0)
- `build.rs` in `osi-client` compiles protos via tonic-build; generated code lands in `target/` build dir
- Re-exported from `osi_client::osi3` and `osi_client::osi::server`

## Requirements

- Rust 1.82+ with MSVC toolchain on Windows
