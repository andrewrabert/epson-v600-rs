//! The appliance's server: serves the UI and lets it scan and manage the archive.

use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::sync::Arc;

use clap::Parser;
use serde::Deserialize;
use serde_with::{DisplayFromStr, serde_as};

use crate::api::Appliance;
use crate::archive::Archive;
use crate::scanimage::Scanimage;

mod api;
mod archive;
mod scanimage;

#[derive(Parser)]
#[command(name = epson_v600::APP_NAME, version = epson_v600::APP_VERSION)]
struct Cli {
    /// Path to the config file
    #[arg(short, long, default_value = "/etc/epson-v600/config.toml")]
    config: PathBuf,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Config {
    server: Server,
    archive: Archive,
    scanimage: Scanimage,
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
enum ServerError {
    #[error("cannot read config {}: {source}", path.display())]
    ReadConfig { path: PathBuf, source: std::io::Error },
    #[error("invalid config {}: {source}", path.display())]
    ParseConfig { path: PathBuf, source: toml::de::Error },
    #[error("cannot listen on {address}: {source}")]
    Listen {
        address: SocketAddr,
        source: std::io::Error,
    },
    #[error("server stopped: {0}")]
    Serve(std::io::Error),
}

#[tokio::main]
async fn main() -> Result<(), ServerError> {
    let cli = Cli::parse();
    let config = std::fs::read_to_string(&cli.config).map_err(|source| ServerError::ReadConfig {
        path: cli.config.clone(),
        source,
    })?;
    let config: Config = toml::from_str(&config).map_err(|source| ServerError::ParseConfig {
        path: cli.config.clone(),
        source,
    })?;

    tracing_subscriber::fmt().with_max_level(config.log.level).init();

    let address = SocketAddr::new(config.server.host, config.server.port);
    let listener = tokio::net::TcpListener::bind(address)
        .await
        .map_err(|source| ServerError::Listen { address, source })?;
    tracing::info!("listening on {address}");

    let appliance = Arc::new(Appliance {
        archive: config.archive,
        scanimage: config.scanimage,
    });
    axum::serve(listener, api::router(appliance, &config.server.ui_dir))
        .await
        .map_err(ServerError::Serve)
}
