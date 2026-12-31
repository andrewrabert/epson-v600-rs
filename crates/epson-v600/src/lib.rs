//! The Epson Perfection V600 Photo scanner appliance: what it scans and the scans it keeps.

pub mod hardware;
pub mod scan;
pub mod scanner;

pub const APP_NAME: &str = env!("CARGO_CRATE_NAME");
pub const APP_VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), env!("VERSION_SUFFIX"));
