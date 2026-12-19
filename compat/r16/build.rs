fn main() {
    println!("cargo:rerun-if-env-changed=GATEWAY_LIB");
    println!(
        "cargo:rustc-link-search=native={}",
        std::env::var("GATEWAY_LIB").unwrap()
    );
}
