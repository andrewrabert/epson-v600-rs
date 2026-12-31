//! Apple AirScan / Mopria eSCL server endpoints and mDNS discovery.

pub mod jobs;
pub mod mdns;
pub mod xml;

use std::sync::{Arc, OnceLock};

use axum::Router;
use axum::body::Body;
use axum::extract::{Path as Named, State};
use axum::http::{HeaderMap, StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{delete, get, post};
use epson_v600::scanner::{ColorCorrection, ColorSpace, GammaCorrection, Source};
use tokio::io::AsyncWriteExt;
use tokio_util::io::ReaderStream;

use crate::api::Appliance;
use crate::escl::jobs::{JobError, JobStore};
use crate::escl::mdns::{local_hostname, stable_uuid};
use crate::escl::xml::{
    CapabilitiesParams, EsclXmlError, parse_scan_settings, render_capabilities, render_status,
};
use crate::image::{ImageFormat, ImageSpec, StreamingImageWriter};
use crate::scanner::{ScannerError, StreamScanRequest};

/// Standard eSCL resource root for the flatbed platen.
pub const FLATBED_ROOT: &str = "eSCL";

/// Virtual eSCL resource root for the Transparency Unit (film / slides).
pub const TPU_ROOT: &str = "eSCL-tpu";

const XML_CONTENT_TYPE: &str = "text/xml; charset=utf-8";

/// Configuration for the built-in AirScan / eSCL server and mDNS advertisement.
#[derive(Debug, Clone)]
pub struct AirScanConfig {
    /// Enable AirScan / eSCL HTTP endpoints and mDNS discovery.
    pub enabled: bool,
    /// Display name advertised for the flatbed scanner.
    pub name: String,
    /// Also advertise a second virtual AirScan scanner backed by the Transparency Unit.
    pub advertise_tpu: bool,
    /// Display name advertised for the optional Transparency Unit virtual scanner.
    pub tpu_name: String,
    /// When `true`, scans performed over AirScan are also saved into the web UI archive.
    pub archive_scans: bool,
    /// Stable UUID for the flatbed eSCL service.
    pub uuid: String,
    /// Stable UUID for the Transparency Unit eSCL service.
    pub tpu_uuid: String,
}

impl Default for AirScanConfig {
    fn default() -> Self {
        let host = local_hostname();
        Self {
            enabled: true,
            name: "Epson Perfection V600 Photo".to_string(),
            advertise_tpu: false,
            tpu_name: "Epson Perfection V600 Photo (Film)".to_string(),
            archive_scans: false,
            uuid: stable_uuid(&format!("{host}:epson-v600:flatbed")),
            tpu_uuid: stable_uuid(&format!("{host}:epson-v600:tpu")),
        }
    }
}

/// Shared eSCL runtime state attached to [`Appliance`].
pub struct EsclState {
    pub config: AirScanConfig,
    pub jobs: JobStore,
}

impl EsclState {
    pub fn new(config: AirScanConfig) -> Self {
        Self {
            config,
            jobs: JobStore::new(),
        }
    }
}

#[derive(Clone, Copy)]
struct EndpointKind {
    source: Source,
    root: &'static str,
}

impl EndpointKind {
    const FLATBED: Self = Self {
        source: Source::Flatbed,
        root: FLATBED_ROOT,
    };
    const TPU: Self = Self {
        source: Source::TransparencyUnit,
        root: TPU_ROOT,
    };
}

/// Mounts `/eSCL/*` (flatbed) and `/eSCL-tpu/*` (Transparency Unit) routes onto the appliance router.
pub fn router(appliance: Arc<Appliance>) -> Router<Arc<Appliance>> {
    let mut r = Router::new().nest(&format!("/{FLATBED_ROOT}"), source_router(EndpointKind::FLATBED));
    if appliance.escl.config.advertise_tpu {
        r = r.nest(&format!("/{TPU_ROOT}"), source_router(EndpointKind::TPU));
    }
    r
}

fn source_router(kind: EndpointKind) -> Router<Arc<Appliance>> {
    Router::new()
        .route(
            "/ScannerCapabilities",
            get(move |state, headers| scanner_capabilities(state, headers, kind)),
        )
        .route("/ScannerStatus", get(move |state| scanner_status(state, kind)))
        .route(
            "/ScanJobs",
            post(move |state, headers, body| create_scan_job(state, headers, body, kind)),
        )
        .route(
            "/ScanJobs/{id}/NextDocument",
            get(move |state, id| next_document(state, id, kind)),
        )
        .route(
            "/ScanJobs/{id}",
            delete(move |state, id| delete_scan_job(state, id, kind)),
        )
        .route("/ScannerIcon.png", get(scanner_icon))
}

fn xml_response(status: StatusCode, body: String) -> Response {
    (
        status,
        [
            (header::CONTENT_TYPE, XML_CONTENT_TYPE),
            (header::CACHE_CONTROL, "no-store"),
        ],
        body,
    )
        .into_response()
}

fn request_base_url(headers: &HeaderMap) -> Option<String> {
    let host = headers.get(header::HOST)?.to_str().ok()?.trim();
    if host.is_empty() {
        return None;
    }
    Some(format!("http://{host}"))
}

async fn scanner_capabilities(
    State(appliance): State<Arc<Appliance>>,
    headers: HeaderMap,
    kind: EndpointKind,
) -> Response {
    let cfg = &appliance.escl.config;
    let (name, uuid) = match kind.source {
        Source::Flatbed => (cfg.name.as_str(), cfg.uuid.as_str()),
        Source::TransparencyUnit => (cfg.tpu_name.as_str(), cfg.tpu_uuid.as_str()),
    };
    let serial = format!("V600-{}", uuid[..8].to_ascii_uppercase());
    let base = request_base_url(&headers);
    let admin_uri = base.as_ref().map(|b| format!("{b}/"));
    let icon_uri = base
        .as_ref()
        .map(|b| format!("{b}/{}/ScannerIcon.png", kind.root));

    let body = render_capabilities(&CapabilitiesParams {
        source: kind.source,
        make_and_model: name,
        serial_number: &serial,
        uuid,
        admin_uri: admin_uri.as_deref(),
        icon_uri: icon_uri.as_deref(),
    });
    xml_response(StatusCode::OK, body)
}

async fn scanner_status(State(appliance): State<Arc<Appliance>>, kind: EndpointKind) -> Response {
    let busy = appliance.scanner.status().active.is_some();
    let jobs = appliance.escl.jobs.snapshots(kind.root);
    xml_response(StatusCode::OK, render_status(busy, &jobs))
}

async fn create_scan_job(
    State(appliance): State<Arc<Appliance>>,
    headers: HeaderMap,
    body: String,
    kind: EndpointKind,
) -> Response {
    let settings = match parse_scan_settings(&body, kind.source) {
        Ok(s) => s,
        Err(EsclXmlError::Malformed(msg)) => {
            tracing::warn!(root = kind.root, error = %msg, "invalid eSCL ScanSettings XML");
            return (StatusCode::BAD_REQUEST, msg).into_response();
        }
        Err(EsclXmlError::Conflict(msg)) => {
            tracing::warn!(root = kind.root, error = %msg, "unsupported eSCL ScanSettings option");
            return (StatusCode::CONFLICT, msg).into_response();
        }
    };

    let scanner_busy = appliance.scanner.status().active.is_some();
    let job_id = match appliance.escl.jobs.create_job(kind.root, settings, scanner_busy) {
        Ok(id) => id,
        Err(JobError::Busy) => {
            return (StatusCode::SERVICE_UNAVAILABLE, "scanner is busy").into_response();
        }
        Err(err) => return (StatusCode::INTERNAL_SERVER_ERROR, err.to_string()).into_response(),
    };

    let location = match request_base_url(&headers) {
        Some(base) => format!("{base}/{}/ScanJobs/{job_id}", kind.root),
        None => format!("/{}/ScanJobs/{job_id}", kind.root),
    };
    tracing::info!(root = kind.root, job_id = %job_id, "created AirScan job");
    (
        StatusCode::CREATED,
        [
            (header::LOCATION, location),
            (header::CACHE_CONTROL, "no-store".to_string()),
        ],
    )
        .into_response()
}

async fn next_document(
    State(appliance): State<Arc<Appliance>>,
    Named(id): Named<String>,
    kind: EndpointKind,
) -> Response {
    let settings = match appliance.escl.jobs.begin_transfer(kind.root, &id) {
        Ok(s) => s,
        Err(JobError::NotFound | JobError::NoMoreDocuments) => {
            return ([(header::CACHE_CONTROL, "no-store")], StatusCode::NOT_FOUND).into_response();
        }
        Err(JobError::Busy) => {
            return (
                [(header::CACHE_CONTROL, "no-store")],
                StatusCode::SERVICE_UNAVAILABLE,
            )
                .into_response();
        }
    };

    let (mode, depth) = settings.color_mode.mode_and_depth();
    let format = settings.format.to_stream_format(settings.jpeg_quality);
    let mime = format.mime_type();
    let archive = appliance
        .escl
        .config
        .archive_scans
        .then(|| appliance.archive.clone());

    let request = StreamScanRequest {
        area: settings.area,
        x_dpi: settings.x_dpi,
        y_dpi: settings.y_dpi,
        mode,
        depth,
        format,
        gamma_correction: GammaCorrection::Gamma2_2,
        color_correction: ColorCorrection::Yes,
        color_space: ColorSpace::SrgbIec61966,
        archive,
    };

    let mut handle = match appliance.scanner.start_stream_scan(request) {
        Ok(h) => h,
        Err(ScannerError::Busy) => {
            appliance.escl.jobs.revert_to_pending(kind.root, &id);
            return (
                [(header::CACHE_CONTROL, "no-store")],
                StatusCode::SERVICE_UNAVAILABLE,
            )
                .into_response();
        }
        Err(err) => {
            appliance.escl.jobs.finish_transfer(kind.root, &id, Err(false));
            return (StatusCode::INTERNAL_SERVER_ERROR, err.to_string()).into_response();
        }
    };

    appliance.escl.jobs.attach_pass_id(kind.root, &id, handle.pass_id);

    // Wait for the first encoded chunk before sending HTTP 200 headers so warmup/USB
    // errors or early cancellations return an accurate HTTP error status.
    let first_chunk = match handle.chunks.recv().await {
        Some(Ok(chunk)) => chunk,
        Some(Err(err_msg)) => {
            let outcome = match handle.done.await {
                Ok(Err(ScannerError::Cancelled)) => Err(true),
                _ => Err(false),
            };
            appliance.escl.jobs.finish_transfer(kind.root, &id, outcome);
            let status = if outcome == Err(true) {
                StatusCode::NOT_FOUND
            } else {
                StatusCode::INTERNAL_SERVER_ERROR
            };
            return (status, err_msg).into_response();
        }
        None => {
            let outcome = match handle.done.await {
                Ok(Ok(())) => Ok(()),
                Ok(Err(ScannerError::Cancelled)) => Err(true),
                _ => Err(false),
            };
            appliance.escl.jobs.finish_transfer(kind.root, &id, outcome);
            return (
                StatusCode::INTERNAL_SERVER_ERROR,
                "scanner produced an empty document",
            )
                .into_response();
        }
    };

    let (mut writer, reader) = tokio::io::duplex(256 * 1024);
    let appliance_bg = Arc::clone(&appliance);
    let job_id_bg = id.clone();

    tokio::spawn(async move {
        let mut write_failed = writer.write_all(&first_chunk).await.is_err();
        if !write_failed {
            while let Some(item) = handle.chunks.recv().await {
                match item {
                    Ok(chunk) => {
                        if writer.write_all(&chunk).await.is_err() {
                            write_failed = true;
                            break;
                        }
                    }
                    Err(_) => {
                        write_failed = true;
                        break;
                    }
                }
            }
        }
        // Drop the receiver immediately if the HTTP client disconnected so the blocking
        // ChannelWriter triggers cancellation on the scanner thread.
        drop(handle.chunks);
        if !write_failed {
            let _ = writer.shutdown().await;
        }
        drop(writer);

        let outcome = match handle.done.await {
            Ok(Ok(())) if !write_failed => Ok(()),
            Ok(Err(ScannerError::Cancelled)) => Err(true),
            _ if write_failed => Err(true),
            _ => Err(false),
        };
        appliance_bg
            .escl
            .jobs
            .finish_transfer(kind.root, &job_id_bg, outcome);
    });

    (
        StatusCode::OK,
        [(header::CONTENT_TYPE, mime), (header::CACHE_CONTROL, "no-store")],
        Body::from_stream(ReaderStream::new(reader)),
    )
        .into_response()
}

async fn delete_scan_job(
    State(appliance): State<Arc<Appliance>>,
    Named(id): Named<String>,
    kind: EndpointKind,
) -> Response {
    match appliance.escl.jobs.cancel_job(kind.root, &id) {
        Ok(Some(pass_id)) => {
            appliance.scanner.cancel_pass(pass_id);
            tracing::info!(root = kind.root, job_id = %id, pass_id, "cancelled active AirScan job");
            StatusCode::OK.into_response()
        }
        Ok(None) => {
            tracing::info!(root = kind.root, job_id = %id, "cancelled AirScan job");
            StatusCode::OK.into_response()
        }
        Err(JobError::NotFound) => StatusCode::NOT_FOUND.into_response(),
        Err(err) => (StatusCode::INTERNAL_SERVER_ERROR, err.to_string()).into_response(),
    }
}

/// Returns a small 64×64 PNG scanner icon for eSCL `IconURI` / mDNS `representation`.
async fn scanner_icon() -> Response {
    static ICON_PNG: OnceLock<Vec<u8>> = OnceLock::new();
    let png = ICON_PNG.get_or_init(build_scanner_icon_png);
    (
        [
            (header::CONTENT_TYPE, "image/png"),
            (header::CACHE_CONTROL, "public, max-age=86400"),
        ],
        png.clone(),
    )
        .into_response()
}

fn build_scanner_icon_png() -> Vec<u8> {
    struct SharedBuf(Arc<std::sync::Mutex<Vec<u8>>>);
    impl std::io::Write for SharedBuf {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0.lock().expect("icon buf mutex").extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    const W: u32 = 64;
    const H: u32 = 64;
    let out = Arc::new(std::sync::Mutex::new(Vec::new()));
    let spec = ImageSpec {
        width: W,
        height: H,
        channels: 3,
        bit_depth: 8,
        x_dpi: 72,
        y_dpi: 72,
    };
    let mut writer = StreamingImageWriter::new(ImageFormat::Png, SharedBuf(Arc::clone(&out)), spec)
        .expect("PNG icon init");
    let mut row = vec![0u8; (W as usize) * 3];
    for y in 0..H {
        for x in 0..W {
            let color = if (6..58).contains(&x) && (8..56).contains(&y) {
                if (12..52).contains(&x) && (14..44).contains(&y) {
                    if y == 28 || y == 29 {
                        [76, 175, 240] // scanner light bar
                    } else {
                        [228, 234, 242] // glass bed
                    }
                } else if (46..52).contains(&x) && (48..52).contains(&y) {
                    [72, 210, 120] // power LED
                } else {
                    [52, 56, 64] // scanner body
                }
            } else {
                [27, 27, 27] // background
            };
            let off = (x as usize) * 3;
            row[off..off + 3].copy_from_slice(&color);
        }
        writer.write_row(&row).expect("PNG icon row");
    }
    writer.finish().expect("PNG icon finish");
    Arc::try_unwrap(out)
        .expect("icon buf refcount")
        .into_inner()
        .expect("icon buf mutex")
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;
    use std::net::SocketAddr;
    use std::time::Duration;

    use esint_v600::usb::UsbTransport;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};
    use v600_harness::types::{ScanScenario, UsbTransport as HarnessUsb};
    use v600_harness::virtual_v600::VirtualV600;

    use super::*;
    use crate::archive::Archive;
    use crate::scanner::{Scanner, ScannerConfig};

    struct MockTransport(VirtualV600);

    impl UsbTransport for MockTransport {
        fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
            HarnessUsb::write_bulk(&mut self.0, data)
        }
        fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
            HarnessUsb::read_bulk(&mut self.0, buf)
        }
    }

    struct HttpResp {
        status: u16,
        headers: HashMap<String, String>,
        body: Vec<u8>,
    }

    async fn http_request(addr: SocketAddr, method: &str, path: &str, body: Option<&str>) -> HttpResp {
        let mut stream = TcpStream::connect(addr).await.unwrap();
        let payload = body.unwrap_or("");
        let req = format!(
            "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\nContent-Type: text/xml\r\nContent-Length: {}\r\n\r\n{payload}",
            payload.len()
        );
        stream.write_all(req.as_bytes()).await.unwrap();
        let mut raw = Vec::new();
        stream.read_to_end(&mut raw).await.unwrap();

        let split = raw
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .expect("HTTP response header terminator");
        let head = std::str::from_utf8(&raw[..split]).unwrap();
        let mut lines = head.lines();
        let status_line = lines.next().unwrap();
        let status: u16 = status_line.split_whitespace().nth(1).unwrap().parse().unwrap();
        let mut headers = HashMap::new();
        for line in lines {
            if let Some((k, v)) = line.split_once(':') {
                headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
            }
        }

        let body_raw = &raw[split + 4..];
        let decoded = if headers
            .get("transfer-encoding")
            .is_some_and(|v| v.to_ascii_lowercase().contains("chunked"))
        {
            decode_chunked(body_raw)
        } else {
            body_raw.to_vec()
        };

        HttpResp {
            status,
            headers,
            body: decoded,
        }
    }

    fn decode_chunked(mut data: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        loop {
            let crlf = data
                .windows(2)
                .position(|w| w == b"\r\n")
                .expect("chunk size CRLF");
            let size_str = std::str::from_utf8(&data[..crlf])
                .unwrap()
                .split(';')
                .next()
                .unwrap()
                .trim();
            let len = usize::from_str_radix(size_str, 16).unwrap();
            data = &data[crlf + 2..];
            if len == 0 {
                break;
            }
            out.extend_from_slice(&data[..len]);
            data = &data[len + 2..];
        }
        out
    }

    async fn spawn_test_server(config: AirScanConfig) -> (SocketAddr, Arc<Appliance>, tempfile::TempDir) {
        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let dir = tempfile::tempdir().unwrap();
        let scans = dir.path().join("scans");
        let thumbs = dir.path().join("thumbnails");
        std::fs::create_dir_all(&scans).unwrap();
        std::fs::create_dir_all(&thumbs).unwrap();

        let scanner = Scanner::with_transport(
            ScannerConfig {
                device: None,
                usb_timeout: Duration::from_secs(30),
                scan_timeout: Duration::from_secs(30),
            },
            Arc::new(|_timeout, _cancel| {
                let mut sc = ScanScenario::default_fbf("escl_test", 200, 64, 64);
                sc.cold_boot = false;
                sc.tpu_attached = true;
                Ok(Box::new(MockTransport(VirtualV600::from_scenario(&sc))) as Box<dyn UsbTransport>)
            }),
        );
        let appliance = Arc::new(Appliance {
            archive: Archive::new(scans, thumbs),
            scanner,
            escl: EsclState::new(config),
        });
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let app = crate::api::router(Arc::clone(&appliance));
        tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });
        (addr, appliance, dir)
    }

    fn scan_settings_xml(dpi: u32, color_mode: &str, format: &str, w300: u32, h300: u32) -> String {
        format!(
            r#"<?xml version="1.0" encoding="UTF-8"?>
<scan:ScanSettings xmlns:scan="http://schemas.hp.com/imaging/escl/2011/05/03" xmlns:pwg="http://www.pwg.org/schemas/2010/12/sm">
  <pwg:Version>2.63</pwg:Version>
  <scan:Intent>Document</scan:Intent>
  <pwg:ScanRegions>
    <pwg:ScanRegion>
      <pwg:ContentRegionUnits>escl:ThreeHundredthsOfInches</pwg:ContentRegionUnits>
      <pwg:XOffset>0</pwg:XOffset>
      <pwg:YOffset>0</pwg:YOffset>
      <pwg:Width>{w300}</pwg:Width>
      <pwg:Height>{h300}</pwg:Height>
    </pwg:ScanRegion>
  </pwg:ScanRegions>
  <scan:InputSource>Platen</scan:InputSource>
  <scan:ColorMode>{color_mode}</scan:ColorMode>
  <pwg:DocumentFormat>{format}</pwg:DocumentFormat>
  <scan:XResolution>{dpi}</scan:XResolution>
  <scan:YResolution>{dpi}</scan:YResolution>
</scan:ScanSettings>"#
        )
    }

    fn location_path(resp: &HttpResp, addr: SocketAddr) -> String {
        let loc = resp.headers.get("location").expect("Location header");
        let prefix = format!("http://{addr}");
        loc.strip_prefix(&prefix).unwrap_or(loc).to_string()
    }

    #[tokio::test]
    async fn escl_capabilities_status_icon_and_jpeg_png_pdf_end_to_end() {
        let (addr, appliance, _dir) = spawn_test_server(AirScanConfig::default()).await;

        // 1. Capabilities XML + Icon PNG
        let caps = http_request(addr, "GET", "/eSCL/ScannerCapabilities", None).await;
        assert_eq!(caps.status, 200);
        assert!(caps.headers["content-type"].starts_with("text/xml"));
        let caps_xml = std::str::from_utf8(&caps.body).unwrap();
        let doc = roxmltree::Document::parse(caps_xml).unwrap();
        assert_eq!(doc.root_element().tag_name().name(), "ScannerCapabilities");
        assert!(caps_xml.contains("<scan:MaxWidth>2550</scan:MaxWidth>"));
        assert!(caps_xml.contains("<scan:MaxHeight>3510</scan:MaxHeight>"));

        let icon = http_request(addr, "GET", "/eSCL/ScannerIcon.png", None).await;
        assert_eq!(icon.status, 200);
        assert_eq!(icon.headers["content-type"], "image/png");
        assert_eq!(&icon.body[0..8], b"\x89PNG\r\n\x1a\n");

        // 2. Idle ScannerStatus
        let status = http_request(addr, "GET", "/eSCL/ScannerStatus", None).await;
        assert_eq!(status.status, 200);
        assert!(
            std::str::from_utf8(&status.body)
                .unwrap()
                .contains("<pwg:State>Idle</pwg:State>")
        );

        // 3. JPEG scan at 300 DPI (exercises 400x320 -> 300x300 2D resampling)
        let jpeg_req = scan_settings_xml(300, "RGB24", "image/jpeg", 90, 60);
        let created = http_request(addr, "POST", "/eSCL/ScanJobs", Some(&jpeg_req)).await;
        assert_eq!(created.status, 201);
        let job_path = location_path(&created, addr);
        assert!(job_path.starts_with("/eSCL/ScanJobs/"));

        let doc_resp = http_request(addr, "GET", &format!("{job_path}/NextDocument"), None).await;
        assert_eq!(doc_resp.status, 200);
        assert_eq!(doc_resp.headers["content-type"], "image/jpeg");
        assert_eq!(&doc_resp.body[0..2], &[0xFF, 0xD8]);
        assert!(doc_resp.body.windows(12).any(|w| w == b"ICC_PROFILE\0"));

        // Second NextDocument on the same flatbed job must return 404 (no more pages).
        let eof_resp = http_request(addr, "GET", &format!("{job_path}/NextDocument"), None).await;
        assert_eq!(eof_resp.status, 404);

        // 4. Streaming PNG scan at 150 DPI (exercises 200x200 -> 150x150 resampling)
        let png_req = scan_settings_xml(150, "Grayscale8", "image/png", 90, 60);
        let created_png = http_request(addr, "POST", "/eSCL/ScanJobs", Some(&png_req)).await;
        assert_eq!(created_png.status, 201);
        let png_path = location_path(&created_png, addr);
        let png_resp = http_request(addr, "GET", &format!("{png_path}/NextDocument"), None).await;
        assert_eq!(png_resp.status, 200);
        assert_eq!(png_resp.headers["content-type"], "image/png");
        assert_eq!(&png_resp.body[0..8], b"\x89PNG\r\n\x1a\n");
        assert!(png_resp.body.windows(4).any(|w| w == b"IEND"));

        // 5. PDF scan at 200 DPI (verifies pure-Rust JPEG-in-PDF wrapper)
        let pdf_req = scan_settings_xml(200, "RGB24", "application/pdf", 90, 60);
        let created_pdf = http_request(addr, "POST", "/eSCL/ScanJobs", Some(&pdf_req)).await;
        assert_eq!(created_pdf.status, 201);
        let pdf_path = location_path(&created_pdf, addr);
        let pdf_resp = http_request(addr, "GET", &format!("{pdf_path}/NextDocument"), None).await;
        assert_eq!(pdf_resp.status, 200);
        assert_eq!(pdf_resp.headers["content-type"], "application/pdf");
        assert!(pdf_resp.body.starts_with(b"%PDF-1.4\n"));
        assert!(pdf_resp.body.ends_with(b"%%EOF\n"));

        // Default archive_scans = false leaves archive untouched.
        assert!(appliance.archive.scans().await.unwrap().is_empty());

        // ScannerStatus reflects completed jobs.
        let status_after = http_request(addr, "GET", "/eSCL/ScannerStatus", None).await;
        let status_xml = std::str::from_utf8(&status_after.body).unwrap();
        assert!(status_xml.contains("<pwg:JobState>Completed</pwg:JobState>"));
    }

    #[tokio::test]
    async fn escl_delete_cancels_pending_job_and_tpu_and_archive_modes_work() {
        let config = AirScanConfig {
            advertise_tpu: true,
            archive_scans: true,
            ..AirScanConfig::default()
        };
        let (addr, appliance, _dir) = spawn_test_server(config).await;

        // Pending job canceled via DELETE returns 200, then NextDocument returns 404.
        let req = scan_settings_xml(200, "RGB24", "image/jpeg", 90, 60);
        let created = http_request(addr, "POST", "/eSCL/ScanJobs", Some(&req)).await;
        assert_eq!(created.status, 201);
        let job_path = location_path(&created, addr);

        let del = http_request(addr, "DELETE", &job_path, None).await;
        assert_eq!(del.status, 200);
        let after_del = http_request(addr, "GET", &format!("{job_path}/NextDocument"), None).await;
        assert_eq!(after_del.status, 404);

        // TPU virtual endpoint (/eSCL-tpu) reports TPU dimensions and archives scan when enabled.
        let tpu_caps = http_request(addr, "GET", "/eSCL-tpu/ScannerCapabilities", None).await;
        assert_eq!(tpu_caps.status, 200);
        let tpu_xml = std::str::from_utf8(&tpu_caps.body).unwrap();
        assert!(tpu_xml.contains("<scan:MaxWidth>810</scan:MaxWidth>"));

        let tpu_req = scan_settings_xml(200, "RGB24", "application/pdf", 90, 60);
        let tpu_job = http_request(addr, "POST", "/eSCL-tpu/ScanJobs", Some(&tpu_req)).await;
        assert_eq!(tpu_job.status, 201);
        let tpu_path = location_path(&tpu_job, addr);
        let tpu_doc = http_request(addr, "GET", &format!("{tpu_path}/NextDocument"), None).await;
        assert_eq!(tpu_doc.status, 200);
        assert!(tpu_doc.body.starts_with(b"%PDF-1.4\n"));

        // Archive mode saved the PDF scan alongside its JPEG thumbnail.
        let archived = appliance.archive.scans().await.unwrap();
        assert_eq!(archived.len(), 1);
        assert!(archived[0].name.as_str().ends_with(".pdf"));
        let thumb = appliance.archive.thumbnail(&archived[0].name).await.unwrap();
        assert_eq!(&thumb[0..2], &[0xFF, 0xD8]);
    }

    #[tokio::test]
    async fn escl_disabled_returns_404_and_busy_returns_503() {
        // 1. Disabled AirScan mounts no /eSCL routes.
        let disabled_cfg = AirScanConfig {
            enabled: false,
            ..AirScanConfig::default()
        };
        let (disabled_addr, _app, _dir) = spawn_test_server(disabled_cfg).await;
        let resp = http_request(disabled_addr, "GET", "/eSCL/ScannerCapabilities", None).await;
        assert_eq!(resp.status, 404);

        // 2. When a scanner pass is actively running, POST /eSCL/ScanJobs returns 503
        //    and ScannerStatus reports Processing; DELETE cancels the active AirScan pass.
        use std::sync::atomic::{AtomicBool, Ordering};
        struct GatedTransport {
            inner: VirtualV600,
            scan_started: bool,
            paused: Arc<AtomicBool>,
            release: Arc<AtomicBool>,
            cancel: Arc<AtomicBool>,
        }
        impl UsbTransport for GatedTransport {
            fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
                if data == [0x1E, 0x47] {
                    self.scan_started = true;
                }
                HarnessUsb::write_bulk(&mut self.inner, data)
            }
            fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
                if self.scan_started {
                    self.paused.store(true, Ordering::SeqCst);
                    while !self.release.load(Ordering::SeqCst) && !self.cancel.load(Ordering::Relaxed) {
                        std::thread::sleep(Duration::from_millis(5));
                    }
                }
                HarnessUsb::read_bulk(&mut self.inner, buf)
            }
        }

        let paused = Arc::new(AtomicBool::new(false));
        let release = Arc::new(AtomicBool::new(false));
        let paused_t = Arc::clone(&paused);
        let release_t = Arc::clone(&release);

        let dir = tempfile::tempdir().unwrap();
        let scans = dir.path().join("scans");
        let thumbs = dir.path().join("thumbnails");
        std::fs::create_dir_all(&scans).unwrap();
        std::fs::create_dir_all(&thumbs).unwrap();

        let scanner = Scanner::with_transport(
            ScannerConfig {
                device: None,
                usb_timeout: Duration::from_secs(30),
                scan_timeout: Duration::from_secs(30),
            },
            Arc::new(move |_timeout, cancel| {
                let mut sc = ScanScenario::default_fbf("escl_busy_test", 200, 64, 64);
                sc.cold_boot = false;
                Ok(Box::new(GatedTransport {
                    inner: VirtualV600::from_scenario(&sc),
                    scan_started: false,
                    paused: Arc::clone(&paused_t),
                    release: Arc::clone(&release_t),
                    cancel,
                }) as Box<dyn UsbTransport>)
            }),
        );
        let appliance = Arc::new(Appliance {
            archive: Archive::new(scans, thumbs),
            scanner,
            escl: EsclState::new(AirScanConfig::default()),
        });
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let app = crate::api::router(Arc::clone(&appliance));
        tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });

        // Start a JPEG scan and wait until it is mid-pass.
        let req = scan_settings_xml(200, "RGB24", "image/jpeg", 90, 60);
        let created = http_request(addr, "POST", "/eSCL/ScanJobs", Some(&req)).await;
        assert_eq!(created.status, 201);
        let job_path = location_path(&created, addr);

        let next_path = format!("{job_path}/NextDocument");
        let doc_task = tokio::spawn(async move { http_request(addr, "GET", &next_path, None).await });

        let start = std::time::Instant::now();
        while !paused.load(Ordering::SeqCst) {
            assert!(
                start.elapsed() < Duration::from_secs(5),
                "timed out waiting for scan pause"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        // ScannerStatus must report Processing and another POST /ScanJobs must return 503.
        let busy_status = http_request(addr, "GET", "/eSCL/ScannerStatus", None).await;
        assert!(
            std::str::from_utf8(&busy_status.body)
                .unwrap()
                .contains("<pwg:State>Processing</pwg:State>")
        );
        let contested = http_request(addr, "POST", "/eSCL/ScanJobs", Some(&req)).await;
        assert_eq!(contested.status, 503);

        // DELETE cancels the active AirScan job cleanly.
        let del = http_request(addr, "DELETE", &job_path, None).await;
        assert_eq!(del.status, 200);
        release.store(true, Ordering::SeqCst);

        let doc_resp = doc_task.await.unwrap();
        assert_eq!(doc_resp.status, 404);
    }
}
