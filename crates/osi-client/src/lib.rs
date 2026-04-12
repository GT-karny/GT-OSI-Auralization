//! gRPC client bindings for the OSI Acoustic Scene Simulator.
//!
//! - [`osi3`] — OSI v3.7.0 protobuf message types (`GroundTruth`, `HostVehicleData`, ...)
//! - [`osi::server`] — tonic-generated client and server stubs for the two user-defined
//!   server-streaming RPCs in `proto/service_*.proto`
//!
//! The server stubs are generated for use by integration tests that spin up an
//! in-process mock server; production binaries consume the client stubs only.

pub mod osi3 {
    #![allow(clippy::all)]
    #![allow(non_snake_case)]
    tonic::include_proto!("osi3");
}

pub mod osi {
    pub mod server {
        #![allow(clippy::all)]
        tonic::include_proto!("osi.server");
    }
}

// Client re-exports (the primary public surface).
pub use osi::server::ground_truth_service_client::GroundTruthServiceClient;
pub use osi::server::host_vehicle_data_service_client::HostVehicleDataServiceClient;

// Server re-exports (primarily for tests and future server-side experimentation).
pub use osi::server::ground_truth_service_server::{
    GroundTruthService, GroundTruthServiceServer,
};
pub use osi::server::host_vehicle_data_service_server::{
    HostVehicleDataService, HostVehicleDataServiceServer,
};
