//! The appliance's HTTP server, native V600 USB transport, embedded firmware,
//! and pure-Rust imaging pipeline.

use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

pub use tracing::Level as LogLevel;

use crate::api::Appliance;
use crate::archive::Archive;
use crate::escl::EsclState;
use crate::escl::mdns::AirScanAdvertiser;
use crate::scanner::{Scanner, ScannerConfig};

pub mod api;
pub mod archive;
pub mod escl;
pub mod scanner;
pub mod usbfs;

pub use crate::escl::AirScanConfig;
pub use epson_v600_imaging::{EMBEDDED_FIRMWARE, image, imaging};

#[derive(Debug, Clone)]
pub struct ServerOptions {
    pub host: IpAddr,
    pub port: u16,
    pub scans: PathBuf,
    pub thumbnails: PathBuf,
    pub device: Option<String>,
    pub usb_timeout: Duration,
    pub scan_timeout: Duration,
    pub log_level: LogLevel,
    pub airscan: AirScanConfig,
}

#[derive(Debug, thiserror::Error)]
pub enum ServerError {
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

/// Initialize logging and run the appliance HTTP server until stopped.
pub fn run(options: ServerOptions) -> Result<(), ServerError> {
    tracing_subscriber::fmt().with_max_level(options.log_level).init();

    let scanner = Scanner::new(ScannerConfig {
        device: options.device,
        usb_timeout: options.usb_timeout,
        scan_timeout: options.scan_timeout,
    });
    let archive = Archive::new(options.scans, options.thumbnails);
    let airscan = options.airscan;

    let rt = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .map_err(ServerError::Runtime)?;

    rt.block_on(async move {
        let address = SocketAddr::new(options.host, options.port);
        let listener = tokio::net::TcpListener::bind(address)
            .await
            .map_err(|source| ServerError::Listen { address, source })?;
        let bound_port = listener.local_addr().map(|a| a.port()).unwrap_or(options.port);
        tracing::info!("listening on {address}");

        let _advertiser = if airscan.enabled {
            match AirScanAdvertiser::start(&airscan, bound_port) {
                Ok(adv) => Some(adv),
                Err(err) => {
                    tracing::warn!(
                        error = %err,
                        "AirScan mDNS advertisement unavailable; HTTP /eSCL endpoints remain active"
                    );
                    None
                }
            }
        } else {
            None
        };

        let appliance = Arc::new(Appliance {
            archive,
            scanner,
            escl: EsclState::new(airscan),
        });
        axum::serve(listener, api::router(appliance))
            .await
            .map_err(ServerError::Serve)
    })
}
