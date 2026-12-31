use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use base64::Engine;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR is set"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .expect("crates/server is two levels below workspace root")
        .to_path_buf();
    let ui_dir = workspace_root.join("crates/ui");
    let domain_dir = workspace_root.join("crates/epson-v600");
    let driver_dir = workspace_root.join("crates/esint-v600");
    let imaging_dir = workspace_root.join("crates/imaging");
    let fw_dir = workspace_root.join("crates/v600-fw");
    let s1c33_dir = workspace_root.join("crates/s1c33");
    let blobs_dir = workspace_root.join("blobs");

    watch_path(&workspace_root.join("Cargo.lock"));
    watch_path(&ui_dir.join("Cargo.toml"));
    watch_dir_recursive(&ui_dir.join("src"));
    watch_path(&domain_dir.join("Cargo.toml"));
    watch_path(&domain_dir.join("build.rs"));
    watch_dir_recursive(&domain_dir.join("src"));
    watch_path(&driver_dir.join("Cargo.toml"));
    watch_dir_recursive(&driver_dir.join("src"));
    watch_path(&imaging_dir.join("Cargo.toml"));
    watch_path(&imaging_dir.join("build.rs"));
    watch_dir_recursive(&imaging_dir.join("src"));
    watch_path(&fw_dir.join("Cargo.toml"));
    watch_dir_recursive(&fw_dir.join("src"));
    watch_path(&s1c33_dir.join("Cargo.toml"));
    watch_dir_recursive(&s1c33_dir.join("src"));
    watch_dir_recursive(&blobs_dir.join("icc"));

    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR is set"));
    inline(&compile_ui(&workspace_root), &out_dir);
}

fn compile_ui(workspace_root: &Path) -> PathBuf {
    let wasm_target_dir = workspace_root.join("target").join("web-ui-cargo");
    let mut cmd = Command::new(env::var_os("CARGO").expect("CARGO"));
    cmd.current_dir(workspace_root).args([
        "build",
        "--profile",
        "wasm-release",
        "-p",
        "epson-v600-ui",
        "--bin",
        "epson-v600-ui",
        "--target",
        "wasm32-unknown-unknown",
    ]);
    for var in [
        "RUSTFLAGS",
        "CARGO_ENCODED_RUSTFLAGS",
        "CARGO_BUILD_TARGET",
        "CARGO_BUILD_RUSTFLAGS",
        "CARGO_TARGET_DIR",
        "CARGO_MAKEFLAGS",
        "RUSTC",
        "RUSTC_LINKER",
        "RUSTC_WRAPPER",
        "RUSTC_WORKSPACE_WRAPPER",
        "RUSTDOC",
    ] {
        cmd.env_remove(var);
    }
    for (var, _) in env::vars_os() {
        let leaks_target = var
            .to_str()
            .is_some_and(|var| var.starts_with("CARGO_CFG_") || matches!(var, "TARGET" | "HOST"));
        if leaks_target {
            cmd.env_remove(var);
        }
    }
    cmd.env("CARGO_TARGET_DIR", &wasm_target_dir);

    let status = cmd.status().expect("run cargo for crates/ui");
    assert!(
        status.success(),
        "building crates/ui for wasm32-unknown-unknown failed; \
         if the target is missing, run: rustup target add wasm32-unknown-unknown"
    );
    wasm_target_dir.join("wasm32-unknown-unknown/wasm-release/epson-v600-ui.wasm")
}

fn inline(wasm: &Path, out_dir: &Path) {
    let mut output = wasm_bindgen_cli_support::Bindgen::new()
        .input_path(wasm)
        .web(true)
        .expect("wasm-bindgen: web target")
        .typescript(false)
        .out_name("epson_v600_ui")
        .generate_output()
        .expect("wasm-bindgen: generate");
    let snippets: usize = output.snippets().values().map(Vec::len).sum();
    assert!(
        snippets == 0 && output.local_modules().is_empty(),
        "the UI pulled in a JS snippet; the served bundle is one file"
    );
    let wasm = base64::engine::general_purpose::STANDARD.encode(output.wasm_mut().emit_wasm());
    assert!(
        output.js().contains("async function __wbg_init("),
        "wasm-bindgen renamed its initializer; the inline module cannot boot"
    );
    let module = format!(
        "{}\n// __V600_BOOT__\nexport const WASM = \"{wasm}\";\n\
         const __v600Bytes = Uint8Array.from(atob(WASM), c => c.charCodeAt(0));\n\
         globalThis.__V600_WEBUSB_BOOT = {{\n\
           wasmBytes: __v600Bytes,\n\
           getGlueJs: () => {{\n\
             const el = document.getElementById(\"v600-module\");\n\
             if (!el) return null;\n\
             const src = el.textContent || \"\";\n\
             const idx = src.indexOf(\"// __V600_BOOT__\");\n\
             return idx >= 0 ? src.slice(0, idx) : null;\n\
           }},\n\
         }};\n\
         __wbg_init({{ module_or_path: __v600Bytes }});\n",
        output.js()
    );
    assert!(
        !module.contains("</script"),
        "the module would close its own inline script tag"
    );
    fs::write(out_dir.join("epson_v600_ui.module.js"), module).expect("write epson_v600_ui.module.js");
}

fn watch_path(path: &Path) {
    if path.exists() {
        println!("cargo::rerun-if-changed={}", path.display());
    }
}

fn watch_dir_recursive(dir: &Path) {
    if !dir.exists() {
        return;
    }
    println!("cargo::rerun-if-changed={}", dir.display());
    let mut entries: Vec<_> = fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", dir.display()))
        .map(|entry| entry.expect("dir entry").path())
        .collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            watch_dir_recursive(&path);
        } else {
            println!("cargo::rerun-if-changed={}", path.display());
        }
    }
}
