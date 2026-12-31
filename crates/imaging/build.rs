use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo::rerun-if-changed=build.rs");

    let img = v600_fw::build_firmware().expect("build byte-exact GT-X820 S1C33 firmware from v600-fw");
    assert_eq!(img.edla.len(), 65_793, "unexpected EDLA firmware length");

    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR is set"));
    let out_path = out_dir.join("esfwA1.bin");
    // Avoid rewriting unchanged bytes so downstream rebuilds stay incremental.
    if fs::read(&out_path).ok().as_deref() != Some(img.edla.as_slice()) {
        fs::write(&out_path, &img.edla).expect("write generated esfwA1.bin");
    }
}
