//! Exports the standalone GitHub Pages WebUSB bundle (`index.html`, `coi-sw.js`, `.nojekyll`).

use std::path::PathBuf;

fn main() {
    let dir = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("dist"));
    epson_v600_server::api::write_github_pages_bundle(&dir)
        .unwrap_or_else(|e| panic!("failed to write GitHub Pages bundle to {}: {e}", dir.display()));
    eprintln!("Wrote GitHub Pages WebUSB bundle to {}", dir.display());
}
