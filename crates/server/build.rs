use std::env;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR is set"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .expect("crates/server is two levels below workspace root")
        .to_path_buf();
    let ui_dir = workspace_root.join("crates/ui");
    let domain_dir = workspace_root.join("crates/epson-v600");

    println!("cargo:rerun-if-env-changed=EPSON_V600_WEB_UI_DIR");
    watch_path(&workspace_root.join("Cargo.lock"));
    watch_path(&ui_dir.join("index.html"));
    watch_path(&ui_dir.join("Cargo.toml"));
    watch_dir_recursive(&ui_dir.join("src"));
    watch_path(&domain_dir.join("Cargo.toml"));
    watch_path(&domain_dir.join("build.rs"));
    watch_dir_recursive(&domain_dir.join("src"));

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR is set"));
    let dist_dir = match env::var_os("EPSON_V600_WEB_UI_DIR") {
        Some(custom) if !custom.is_empty() => {
            let dir = PathBuf::from(custom);
            watch_dir_recursive(&dir);
            dir
        }
        _ => build_web_ui(&workspace_root, &ui_dir, &out_dir),
    };

    let mut files = Vec::new();
    collect_files(&dist_dir, &dist_dir, &mut files);
    files.sort_by(|a, b| a.0.cmp(&b.0));

    assert!(
        files.iter().any(|(rel, _)| rel == "index.html"),
        "embedded web UI directory {} does not contain index.html",
        dist_dir.display()
    );

    let generated = out_dir.join("web_ui_assets.rs");
    let mut out = fs::File::create(&generated).expect("create web_ui_assets.rs");
    writeln!(out, "pub const WEB_UI_ASSETS: &[(&str, &[u8])] = &[").unwrap();
    for (rel, abs) in &files {
        let canonical = fs::canonicalize(abs).unwrap_or_else(|_| abs.clone());
        writeln!(out, "    ({rel:?}, include_bytes!({:?})),", canonical).unwrap();
    }
    writeln!(out, "];").unwrap();
}

fn build_web_ui(workspace_root: &Path, ui_dir: &Path, out_dir: &Path) -> PathBuf {
    let dist_dir = out_dir.join("web-ui-dist");
    if dist_dir.exists() {
        fs::remove_dir_all(&dist_dir).expect("clean stale web-ui-dist");
    }
    fs::create_dir_all(&dist_dir).expect("create web-ui-dist");

    let wasm_target_dir = workspace_root.join("target").join("web-ui-cargo");

    let status = Command::new("trunk")
        .current_dir(ui_dir)
        .arg("build")
        .arg("--release")
        .arg("--dist")
        .arg(&dist_dir)
        .env("CARGO_TARGET_DIR", &wasm_target_dir)
        // Avoid inheriting clippy/test wrappers or host rustflags into the wasm32 build.
        .env_remove("RUSTC_WORKSPACE_WRAPPER")
        .env_remove("RUSTC_WRAPPER")
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .env_remove("CARGO_BUILD_TARGET")
        .env_remove("CARGO_MAKEFLAGS")
        .status()
        .unwrap_or_else(|err| {
            panic!(
                "failed to run `trunk build --release` to build the embedded web UI ({err}). \
                 Run `just web-setup` to install `trunk` and the `wasm32-unknown-unknown` target, \
                 or set EPSON_V600_WEB_UI_DIR to a prebuilt dist directory."
            )
        });

    assert!(
        status.success(),
        "`trunk build --release` failed with status {status}"
    );
    dist_dir
}

fn watch_path(path: &Path) {
    if path.exists() {
        println!("cargo:rerun-if-changed={}", path.display());
    }
}

fn watch_dir_recursive(dir: &Path) {
    if !dir.exists() {
        return;
    }
    println!("cargo:rerun-if-changed={}", dir.display());
    let mut entries: Vec<_> = fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", dir.display()))
        .map(|entry| entry.expect("dir entry").path())
        .collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            watch_dir_recursive(&path);
        } else {
            println!("cargo:rerun-if-changed={}", path.display());
        }
    }
}

fn collect_files(root: &Path, dir: &Path, out: &mut Vec<(String, PathBuf)>) {
    let entries = fs::read_dir(dir).unwrap_or_else(|e| panic!("failed to read {}: {e}", dir.display()));
    for entry in entries {
        let path = entry.expect("dir entry").path();
        if path.is_dir() {
            collect_files(root, &path, out);
        } else if path.is_file() {
            let rel = path
                .strip_prefix(root)
                .expect("path under dist root")
                .to_string_lossy()
                .replace('\\', "/");
            out.push((rel, path));
        }
    }
}
