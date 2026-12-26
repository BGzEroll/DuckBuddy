fn main() {
    let io = "../../code/orangepi/io";
    for d in [
        io,
        "../walk/drive.h",
        "../../code/orangepi/driver/allow.h",
        "../../code/protocol",
        "bridge.cpp",
    ] {
        println!("cargo:rerun-if-changed={d}");
    }
    cc::Build::new()
        .cpp(true)
        .std("c++17")
        .file("bridge.cpp")
        .files(["direct","hardware","periodic"].map(|name| format!("{io}/{name}.cpp")))
        .compile("read_only");
}
