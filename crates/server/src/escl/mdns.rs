//! mDNS / DNS-SD (`_uscan._tcp.local.`) advertisement for Apple AirScan and Mopria eSCL.

use std::collections::HashMap;

use mdns_sd::{ServiceDaemon, ServiceInfo};

use crate::escl::jobs::format_uuid_v4;
use crate::escl::xml::ESCL_VERSION;
use crate::escl::{AirScanConfig, FLATBED_ROOT, TPU_ROOT};

const USCAN_SERVICE_TYPE: &str = "_uscan._tcp.local.";

/// Active mDNS advertisement handle. Unregisters services cleanly when dropped.
pub struct AirScanAdvertiser {
    daemon: ServiceDaemon,
    fullnames: Vec<String>,
}

impl AirScanAdvertiser {
    /// Start advertising the configured eSCL service(s) on `_uscan._tcp.local.`.
    pub fn start(config: &AirScanConfig, port: u16) -> Result<Self, String> {
        let daemon = ServiceDaemon::new().map_err(|e| format!("failed to start mDNS daemon: {e}"))?;
        let host = local_hostname();
        let host_fqdn = format!("{host}.local.");

        let mut fullnames = Vec::new();

        // Always advertise Flatbed platen under `rs=eSCL`.
        let flatbed_info =
            build_service_info(&config.name, &host_fqdn, port, FLATBED_ROOT, &config.uuid, &host)?;
        let flatbed_fullname = flatbed_info.get_fullname().to_string();
        daemon
            .register(flatbed_info)
            .map_err(|e| format!("failed to register AirScan flatbed mDNS service: {e}"))?;
        tracing::info!(
            service = %flatbed_fullname,
            port,
            root = FLATBED_ROOT,
            uuid = %config.uuid,
            "advertising AirScan (eSCL) flatbed service"
        );
        fullnames.push(flatbed_fullname);

        // Optionally advertise a second virtual eSCL scanner for the Transparency Unit.
        if config.advertise_tpu {
            let tpu_info = build_service_info(
                &config.tpu_name,
                &host_fqdn,
                port,
                TPU_ROOT,
                &config.tpu_uuid,
                &host,
            )?;
            let tpu_fullname = tpu_info.get_fullname().to_string();
            daemon
                .register(tpu_info)
                .map_err(|e| format!("failed to register AirScan TPU mDNS service: {e}"))?;
            tracing::info!(
                service = %tpu_fullname,
                port,
                root = TPU_ROOT,
                uuid = %config.tpu_uuid,
                "advertising AirScan (eSCL) Transparency Unit service"
            );
            fullnames.push(tpu_fullname);
        }

        Ok(Self { daemon, fullnames })
    }
}

impl Drop for AirScanAdvertiser {
    fn drop(&mut self) {
        for fullname in &self.fullnames {
            let _ = self.daemon.unregister(fullname);
        }
        let _ = self.daemon.shutdown();
    }
}

fn build_service_info(
    instance_name: &str,
    host_fqdn: &str,
    port: u16,
    root: &str,
    uuid: &str,
    host: &str,
) -> Result<ServiceInfo, String> {
    let authority = if port == 80 {
        format!("{host}.local")
    } else {
        format!("{host}.local:{port}")
    };
    let mut props = HashMap::new();
    props.insert("txtvers".to_string(), "1".to_string());
    props.insert("vers".to_string(), ESCL_VERSION.to_string());
    props.insert("rs".to_string(), root.to_string());
    props.insert("ty".to_string(), instance_name.to_string());
    props.insert(
        "pdl".to_string(),
        "image/jpeg,application/pdf,image/png".to_string(),
    );
    props.insert("cs".to_string(), "color,grayscale,binary".to_string());
    props.insert("is".to_string(), "platen".to_string());
    props.insert("duplex".to_string(), "F".to_string());
    props.insert("uuid".to_string(), uuid.to_string());
    props.insert("adminurl".to_string(), format!("http://{authority}/"));
    props.insert(
        "representation".to_string(),
        format!("http://{authority}/{root}/ScannerIcon.png"),
    );

    ServiceInfo::new(USCAN_SERVICE_TYPE, instance_name, host_fqdn, "", port, props)
        .map(|info| info.enable_addr_auto())
        .map_err(|e| format!("failed to construct mDNS ServiceInfo for '{instance_name}': {e}"))
}

/// Read a clean short hostname suitable for `.local.` mDNS records.
pub fn local_hostname() -> String {
    let raw = std::fs::read_to_string("/etc/hostname")
        .ok()
        .or_else(|| std::env::var("HOSTNAME").ok())
        .unwrap_or_else(|| "epson-v600".to_string());
    let cleaned: String = raw
        .trim()
        .split('.')
        .next()
        .unwrap_or("epson-v600")
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '-')
        .collect();
    if cleaned.is_empty() {
        "epson-v600".to_string()
    } else {
        cleaned
    }
}

/// Derive a stable, deterministic RFC 4122 UUID from a seed string (e.g. hostname + source)
/// so AirScan clients recognize the same scanner across server restarts.
pub fn stable_uuid(seed: &str) -> String {
    let mut h1: u64 = 0xcbf2_9ce4_8422_2325;
    let mut h2: u64 = 0x8422_2325_cbf2_9ce4;
    for &b in seed.as_bytes() {
        h1 ^= u64::from(b);
        h1 = h1.wrapping_mul(0x0000_0100_0000_01B3);
        h2 = h2.wrapping_mul(0x0000_0100_0000_01B3);
        h2 ^= u64::from(b).wrapping_add(0x55);
    }
    format_uuid_v4(h1, h2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stable_uuid_is_deterministic_and_distinct_per_seed() {
        let a1 = stable_uuid("epson-v600:flatbed");
        let a2 = stable_uuid("epson-v600:flatbed");
        let b = stable_uuid("epson-v600:tpu");
        assert_eq!(a1, a2);
        assert_ne!(a1, b);
        assert_eq!(a1.len(), 36);
        assert_eq!(&a1[14..15], "4");
    }
}
