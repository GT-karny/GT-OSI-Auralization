use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let protoc = protoc_bin_vendored::protoc_bin_path()?;
    std::env::set_var("PROTOC", protoc);

    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR")?);
    let workspace_root = manifest_dir.join("..").join("..");
    let proto_dir = workspace_root.join("proto");
    let osi_include = workspace_root.join("third_party").join("osi");

    let service_protos = [
        proto_dir.join("service_groundtruth.proto"),
        proto_dir.join("service_hostvehicledata.proto"),
    ];

    for p in &service_protos {
        println!("cargo:rerun-if-changed={}", p.display());
    }
    println!("cargo:rerun-if-changed={}", osi_include.display());

    // Both client and server are generated. The server code is used by
    // integration tests (in-process mock server) and is harmless in release
    // binaries since it is dead-code-eliminated when unused.
    tonic_build::configure()
        .build_client(true)
        .build_server(true)
        .compile_well_known_types(false)
        .compile_protos(
            &service_protos,
            &[proto_dir.as_path(), osi_include.as_path()],
        )?;

    Ok(())
}
