//! Reusable library modules of `v600-cli`: Linux `usbdevfs` bulk transport,
//! embedded `esfwA1.bin` firmware, and constant-memory streaming image writers.

pub mod image;
pub mod usbfs;

/// Embedded `esfwA1.bin` S1C33 firmware (65,793 bytes).
pub const EMBEDDED_FIRMWARE: &[u8] = include_bytes!("../../../blobs/esfwA1.bin");
