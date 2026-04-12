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

pub use osi::server::ground_truth_service_client::GroundTruthServiceClient;
pub use osi::server::host_vehicle_data_service_client::HostVehicleDataServiceClient;
