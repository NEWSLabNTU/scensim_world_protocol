use std::io::Result;

fn main() -> Result<()> {
    let proto_dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../proto");
    // The protos live outside this package: without this, cargo reruns the script only when a
    // file of the package changes, and an edited proto keeps its old Rust (scensim #123).
    println!("cargo:rerun-if-changed={proto_dir}");

    let protos = &[
        format!("{proto_dir}/simulation_api_schema.proto"),
        format!("{proto_dir}/geometry_msgs.proto"),
        format!("{proto_dir}/traffic_simulator_msgs.proto"),
        format!("{proto_dir}/builtin_interfaces.proto"),
        format!("{proto_dir}/autoware_control_msgs.proto"),
        format!("{proto_dir}/autoware_vehicle_msgs.proto"),
        format!("{proto_dir}/rosgraph_msgs.proto"),
        format!("{proto_dir}/std_msgs.proto"),
        // The world protocol (roadmaps 037, 046): bridge <-> world servers.
        format!("{proto_dir}/scensim_world.proto"),
    ];

    prost_build::compile_protos(protos, &[proto_dir])?;

    Ok(())
}
