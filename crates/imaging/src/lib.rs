//! Shared pure-Rust firmware/ICC assets, hardware scan geometry, preview store,
//! and streaming image encoders used by both the native appliance server and
//! the browser WebUSB driver.

pub mod hardware;
pub mod image;
pub mod imaging;
pub mod pipeline;

/// Byte-exact GT-X820 (`esfwA1.bin`) S1C33 firmware (65,793 bytes),
/// built directly from `crates/v600-fw` at compile time.
pub const EMBEDDED_FIRMWARE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/esfwA1.bin"));
