use std::{env, path::{Path, PathBuf}};

fn main() {
    // Cargo package names may contain hyphens ("occt-topology"), while the C++
    // bridge include uses the Rust crate identifier ("occt_topology"). Pin the
    // generated-header prefix explicitly so the generated path matches
    // #include "occt_topology/src/lib.rs.h" in src/topology.cpp on every platform.
    cxx_build::CFG.include_prefix = "occt_topology";

    let target = env::var("TARGET").expect("TARGET");
    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let build = out.ancestors().find(|p| p.file_name().is_some_and(|n| n == "build"))
        .expect("unexpected Cargo OUT_DIR layout");
    let above_profile = build.parent().and_then(Path::parent).expect("unexpected Cargo target layout");
    let target_dir = if above_profile.file_name().is_some_and(|n| n == target.as_str()) {
        above_profile.parent().expect("target directory").to_path_buf()
    } else {
        above_profile.to_path_buf()
    };
    let crt_static = env::var("CARGO_CFG_TARGET_FEATURE").unwrap_or_default().contains("crt-static");
    let target_name = if env::var("CARGO_CFG_TARGET_ENV").as_deref() == Ok("msvc") {
        format!("{target}-{}", if crt_static { "MT" } else { "MD" }).replace('-', "_")
    } else { target.replace('-', "_") };
    let root = env::var_os("OCCT_ROOT").map(|value| {
        let path = PathBuf::from(value);
        if path.is_relative() { env::current_dir().expect("current directory").join(path) } else { path }
    }).unwrap_or_else(|| target_dir.join(format!("occt-8_0_2_rev0-{target_name}")));
    let include = [
        root.join("include/opencascade"), root.join("inc"), root.join("include")
    ].into_iter().find(|p| p.is_dir())
        .unwrap_or_else(|| panic!("OCCT include directory not found under {}; cadrum must build OCCT first", root.display()));
    let _lib = [
        root.join("lib"), root.join("win64/gcc/lib"), root.join("win64/clang/lib"), root.join("win64/vc14/lib")
    ].into_iter().find(|p| p.is_dir())
        .unwrap_or_else(|| panic!("OCCT library directory not found under {}", root.display()));

    let mut bridge = cxx_build::bridge("src/lib.rs");
    bridge.file("src/topology.cpp").include("include").include(&include).std("c++17");
    if env::var("CARGO_CFG_TARGET_ENV").as_deref() == Ok("msvc") {
        bridge.flag("/utf-8").flag("/O2").flag("/DNDEBUG").flag("/Zc:inline")
            .define("_USE_STD_VECTOR_ALGORITHMS", "0");
    }
    // Match Cadrum's OCCT source/wrapper flags so both C++ archives use the
    // same WebAssembly exception encoding.
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("wasm32") {
        bridge.flag("-mllvm").flag("-wasm-use-legacy-eh=true");
    }
    bridge.compile("drafton_occt_topology");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=src/topology.cpp");
    println!("cargo:rerun-if-changed=include/topology.h");
    println!("cargo:rerun-if-env-changed=OCCT_ROOT");
    // The cadrum dependency owns the OCCT native link directives and already
    // links TKHLR in its toolkit list. Reuse that single ordered link set.
}
