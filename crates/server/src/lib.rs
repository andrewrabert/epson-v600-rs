//! The appliance's HTTP server, native V600 USB transport, embedded firmware,
//! and pure-Rust imaging pipeline.

use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::sync::Arc;

use serde::Deserialize;
use serde_with::{DisplayFromStr, serde_as};

use crate::api::Appliance;
use crate::archive::Archive;
use crate::scanner::{Scanner, ScannerConfig};

pub mod api;
pub mod archive;
pub mod image;
pub mod imaging;
pub mod scanner;
pub mod usbfs;

/// Embedded `esfwA1.bin` S1C33 firmware (65,793 bytes).
pub const EMBEDDED_FIRMWARE: &[u8] = include_bytes!("../../../blobs/esfwA1.bin");

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Config {
    server: Server,
    archive: Archive,
    scanner: ScannerConfig,
    log: Log,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Server {
    host: IpAddr,
    port: u16,
    /// The directory the built web UI is served from.
    ui_dir: PathBuf,
}

#[serde_as]
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Log {
    #[serde_as(as = "DisplayFromStr")]
    level: tracing::Level,
}

#[derive(Debug, thiserror::Error)]
pub enum ServerError {
    #[error("cannot read config {}: {source}", path.display())]
    ReadConfig { path: PathBuf, source: std::io::Error },
    #[error("invalid config {}: {source}", path.display())]
    ParseConfig { path: PathBuf, source: toml::de::Error },
    #[error("cannot initialize scanner: {0}")]
    InitScanner(std::io::Error),
    #[error("cannot initialize async runtime: {0}")]
    Runtime(std::io::Error),
    #[error("cannot listen on {address}: {source}")]
    Listen {
        address: SocketAddr,
        source: std::io::Error,
    },
    #[error("server stopped: {0}")]
    Serve(std::io::Error),
}

/// Load `config_path`, initialize logging, and run the appliance HTTP server until stopped.
pub fn run(config_path: PathBuf) -> Result<(), ServerError> {
    let config = std::fs::read_to_string(&config_path).map_err(|source| ServerError::ReadConfig {
        path: config_path.clone(),
        source,
    })?;
    let config: Config = toml::from_str(&config).map_err(|source| ServerError::ParseConfig {
        path: config_path,
        source,
    })?;

    tracing_subscriber::fmt().with_max_level(config.log.level).init();

    let scanner = Scanner::new(config.scanner).map_err(ServerError::InitScanner)?;

    let rt = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .map_err(ServerError::Runtime)?;

    rt.block_on(async move {
        let address = SocketAddr::new(config.server.host, config.server.port);
        let listener = tokio::net::TcpListener::bind(address)
            .await
            .map_err(|source| ServerError::Listen { address, source })?;
        tracing::info!("listening on {address}");

        let appliance = Arc::new(Appliance {
            archive: config.archive,
            scanner,
        });
        axum::serve(listener, api::router(appliance, &config.server.ui_dir))
            .await
            .map_err(ServerError::Serve)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn example_config_parses() {
        let raw = include_str!("../../../config.example.toml");
        let parsed: Config = toml::from_str(raw).expect("config.example.toml must parse cleanly");
        assert_eq!(parsed.server.port, 80);
        assert_eq!(parsed.scanner.timeout_secs, 600);
    }
}
