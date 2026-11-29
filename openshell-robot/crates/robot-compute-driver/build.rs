fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Use the vendored protoc unless PROTOC is set (no system protobuf needed).
    if std::env::var_os("PROTOC").is_none() {
        std::env::set_var("PROTOC", protoc_bin_vendored::protoc_bin_path()?);
    }
    let include = protoc_bin_vendored::include_path()?;
    tonic_prost_build::configure()
        .build_server(true)
        .build_client(true)
        .compile_protos(
            &[std::path::PathBuf::from(
                "proto/openshell/compute_driver.proto",
            )],
            &[std::path::PathBuf::from("proto/openshell"), include.clone()],
        )?;
    println!("cargo:rerun-if-changed=proto");
    Ok(())
}
