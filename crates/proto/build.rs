fn main() -> std::io::Result<()> {
    let root = "../../proto";
    let files = [
        "teleop_epoch/v1/control.proto",
        "teleop_epoch/v1/telemetry.proto",
    ];
    let paths: Vec<String> = files.iter().map(|f| format!("{root}/{f}")).collect();
    prost_build::compile_protos(&paths, &[root])
}
