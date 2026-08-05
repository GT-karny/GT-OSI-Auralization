//! End-to-end smoke test for the two gRPC streaming services.
//!
//! Spins up an in-process tonic server implementing `GroundTruthService` and
//! `HostVehicleDataService` on an OS-assigned port, then connects the
//! corresponding generated clients and verifies that a bounded number of
//! frames can be received from each stream.

use osi_client::osi3::{GroundTruth, HostVehicleData, Timestamp};
use osi_client::{
    GroundTruthService, GroundTruthServiceClient, GroundTruthServiceServer, HostVehicleDataService,
    HostVehicleDataServiceClient, HostVehicleDataServiceServer,
};
use tokio::sync::mpsc;
use tokio_stream::wrappers::{ReceiverStream, TcpListenerStream};
use tokio_stream::StreamExt;
use tonic::transport::Server;
use tonic::{Request, Response, Status};

const PRODUCED_FRAMES: usize = 200;
const CONSUMED_FRAMES: usize = 100;

struct MockGroundTruth {
    total: usize,
}

#[tonic::async_trait]
impl GroundTruthService for MockGroundTruth {
    type StreamGroundTruthStream = ReceiverStream<Result<GroundTruth, Status>>;

    async fn stream_ground_truth(
        &self,
        _req: Request<()>,
    ) -> Result<Response<Self::StreamGroundTruthStream>, Status> {
        let (tx, rx) = mpsc::channel(16);
        let total = self.total;
        tokio::spawn(async move {
            for i in 0..total {
                let msg = GroundTruth {
                    timestamp: Some(Timestamp {
                        seconds: Some(i as i64),
                        nanos: Some(0),
                    }),
                    ..Default::default()
                };
                if tx.send(Ok(msg)).await.is_err() {
                    break;
                }
            }
        });
        Ok(Response::new(ReceiverStream::new(rx)))
    }
}

struct MockHostVehicleData {
    total: usize,
}

#[tonic::async_trait]
impl HostVehicleDataService for MockHostVehicleData {
    type StreamHostVehicleDataStream = ReceiverStream<Result<HostVehicleData, Status>>;

    async fn stream_host_vehicle_data(
        &self,
        _req: Request<()>,
    ) -> Result<Response<Self::StreamHostVehicleDataStream>, Status> {
        let (tx, rx) = mpsc::channel(16);
        let total = self.total;
        tokio::spawn(async move {
            for i in 0..total {
                let msg = HostVehicleData {
                    timestamp: Some(Timestamp {
                        seconds: Some(i as i64),
                        nanos: Some(0),
                    }),
                    ..Default::default()
                };
                if tx.send(Ok(msg)).await.is_err() {
                    break;
                }
            }
        });
        Ok(Response::new(ReceiverStream::new(rx)))
    }
}

async fn spawn_mock_server() -> anyhow::Result<std::net::SocketAddr> {
    let std_listener = std::net::TcpListener::bind("127.0.0.1:0")?;
    std_listener.set_nonblocking(true)?;
    let addr = std_listener.local_addr()?;
    let tokio_listener = tokio::net::TcpListener::from_std(std_listener)?;
    let incoming = TcpListenerStream::new(tokio_listener);

    tokio::spawn(async move {
        let _ = Server::builder()
            .add_service(GroundTruthServiceServer::new(MockGroundTruth {
                total: PRODUCED_FRAMES,
            }))
            .add_service(HostVehicleDataServiceServer::new(MockHostVehicleData {
                total: PRODUCED_FRAMES,
            }))
            .serve_with_incoming(incoming)
            .await;
    });

    // Give the server a moment to start accepting before clients race in.
    tokio::time::sleep(std::time::Duration::from_millis(50)).await;

    Ok(addr)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn roundtrip_ground_truth_and_host_vehicle() -> anyhow::Result<()> {
    let addr = spawn_mock_server().await?;
    let endpoint = format!("http://{}", addr);

    // GroundTruth stream
    let mut gt_client = GroundTruthServiceClient::connect(endpoint.clone()).await?;
    let mut gt_stream = gt_client.stream_ground_truth(()).await?.into_inner();
    let mut gt_count = 0usize;
    while let Some(msg) = gt_stream.next().await {
        let gt = msg?;
        assert_eq!(
            gt.timestamp.as_ref().and_then(|t| t.seconds),
            Some(gt_count as i64),
            "unexpected timestamp on GroundTruth frame {}",
            gt_count
        );
        gt_count += 1;
        if gt_count >= CONSUMED_FRAMES {
            break;
        }
    }
    assert_eq!(
        gt_count, CONSUMED_FRAMES,
        "GroundTruth frame count mismatch"
    );

    // HostVehicleData stream
    let mut hv_client = HostVehicleDataServiceClient::connect(endpoint).await?;
    let mut hv_stream = hv_client.stream_host_vehicle_data(()).await?.into_inner();
    let mut hv_count = 0usize;
    while let Some(msg) = hv_stream.next().await {
        let hv = msg?;
        assert_eq!(
            hv.timestamp.as_ref().and_then(|t| t.seconds),
            Some(hv_count as i64),
            "unexpected timestamp on HostVehicleData frame {}",
            hv_count
        );
        hv_count += 1;
        if hv_count >= CONSUMED_FRAMES {
            break;
        }
    }
    assert_eq!(
        hv_count, CONSUMED_FRAMES,
        "HostVehicleData frame count mismatch"
    );

    Ok(())
}
