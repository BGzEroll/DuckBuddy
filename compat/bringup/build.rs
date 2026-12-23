fn main() {
    println!("cargo:rerun-if-env-changed=RO_LIB");
    let dir = std::env::var("RO_LIB").unwrap();
    println!("cargo:rerun-if-changed={dir}/libreadonly.a");
    println!("cargo:rustc-link-search=native={dir}");
    println!("cargo:rustc-link-lib=static=readonly");
    println!("cargo:rustc-link-lib=dylib=stdc++");
}
