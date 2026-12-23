fn main() {
    let io = "../../code/orangepi/io";
    for d in [
        io,
        "../../code/orangepi/e902/shared.h",
        "../../code/protocol",
        "guard.hpp",
        "bridge.cpp",
    ] {
        println!("cargo:rerun-if-changed={d}");
    }
    cc::Build::new()
        .cpp(true)
        .std("c++17")
        .file("bridge.cpp")
        .files(["pdb", "uart", "periodic"].map(|name| format!("{io}/{name}.cpp")))
        .compile("read_only");
}
