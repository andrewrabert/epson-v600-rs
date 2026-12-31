//! The appliance's HTTP API, and the web UI served beside it.

use std::sync::Arc;

use axum::body::Body;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::{Path as Named, State};
use axum::http::{StatusCode, header};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use epson_v600::hardware::{HardwareCommand, HardwareResponse};
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::{ActivePass, ResetRequest, ScanSettings};
use tokio_util::io::ReaderStream;
use tower_http::trace::TraceLayer;

use crate::EMBEDDED_FIRMWARE;
use crate::archive::{Archive, ArchiveError};
use crate::escl::EsclState;
use crate::scanner::{Scanner, ScannerError};

const DOCUMENT: &str = concat!(
    r#"<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Epson Perfection V600 Photo</title>
<style>html,body{margin:0;height:100%;overflow:hidden;background:#1b1b1b}canvas{display:block;width:100%;height:100%}</style>
</head>
<body>
<canvas id="canvas"></canvas>
<script type="module" id="v600-module">
"#,
    include_str!(concat!(env!("OUT_DIR"), "/epson_v600_ui.module.js")),
    r#"
</script>
</body>
</html>"#
);

/// The self-contained single-file HTML document for the embedded web UI (including WebUSB support).
pub const WEB_UI_HTML: &str = DOCUMENT;

/// Service worker that injects `COOP: same-origin` and `COEP: require-corp` headers on static
/// hosts such as GitHub Pages so `SharedArrayBuffer` (required by the WebUSB worker) works.
pub const COI_SERVICE_WORKER_JS: &str = r#"self.addEventListener("install", () => self.skipWaiting());
self.addEventListener("activate", (event) => event.waitUntil(self.clients.claim()));

self.addEventListener("fetch", (event) => {
  const req = event.request;
  if (req.cache === "only-if-cached" && req.mode !== "same-origin") {
    return;
  }
  event.respondWith(
    fetch(req).then((res) => {
      if (res.status === 0) return res;
      const headers = new Headers(res.headers);
      headers.set("Cross-Origin-Embedder-Policy", "require-corp");
      headers.set("Cross-Origin-Opener-Policy", "same-origin");
      return new Response(res.body, {
        status: res.status,
        statusText: res.statusText,
        headers,
      });
    })
  );
});
"#;

const PAGES_COI_BOOTSTRAP: &str = r#"<script>
globalThis.__V600_STANDALONE_USB = true;
(() => {
  if (window.crossOriginIsolated) {
    try { sessionStorage.removeItem("v600-coi-reloaded"); } catch {}
    return;
  }
  if (!window.isSecureContext || !("serviceWorker" in navigator)) return;
  try {
    if (sessionStorage.getItem("v600-coi-reloaded")) return;
  } catch {}
  const reloadOnce = () => {
    try { sessionStorage.setItem("v600-coi-reloaded", "1"); } catch {}
    window.location.reload();
  };
  navigator.serviceWorker.register("./coi-sw.js").then((reg) => {
    if (reg.active && !navigator.serviceWorker.controller) {
      reloadOnce();
      return;
    }
    const sw = reg.installing || reg.waiting;
    if (sw) {
      sw.addEventListener("statechange", () => {
        if (sw.state === "activated") reloadOnce();
      });
    }
  }).catch((err) => console.error("COI service worker registration failed:", err));
})();
</script>
"#;

/// Returns the standalone WebUSB HTML document configured for static hosting (such as GitHub Pages)
/// with the `./coi-sw.js` Cross-Origin Isolation bootstrap.
pub fn standalone_pages_html() -> String {
    const MARKER: &str = r#"<script type="module" id="v600-module">"#;
    DOCUMENT.replacen(MARKER, &format!("{PAGES_COI_BOOTSTRAP}{MARKER}"), 1)
}

/// Writes a complete static GitHub Pages bundle (`index.html`, `coi-sw.js`, `.nojekyll`) into `dir`.
pub fn write_github_pages_bundle(dir: &std::path::Path) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    std::fs::write(dir.join("index.html"), standalone_pages_html())?;
    std::fs::write(dir.join("coi-sw.js"), COI_SERVICE_WORKER_JS)?;
    std::fs::write(dir.join(".nojekyll"), "")?;
    Ok(())
}

pub struct Appliance {
    pub archive: Archive,
    pub scanner: Scanner,
    pub escl: EsclState,
}

/// Why a request was not carried out. The response body is the reason, as plain text.
#[derive(Debug, thiserror::Error)]
enum ApiError {
    #[error(transparent)]
    Archive(#[from] ArchiveError),
    #[error(transparent)]
    Scanner(#[from] ScannerError),
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        let status = match &self {
            Self::Archive(ArchiveError::Missing(_)) => StatusCode::NOT_FOUND,
            Self::Archive(ArchiveError::Taken(_)) | Self::Scanner(ScannerError::Busy) => StatusCode::CONFLICT,
            Self::Archive(ArchiveError::Io(_)) | Self::Scanner(_) => StatusCode::INTERNAL_SERVER_ERROR,
        };
        tracing::warn!("{status}: {self}");
        (status, self.to_string()).into_response()
    }
}

pub fn router(appliance: Arc<Appliance>) -> Router {
    let mut router = Router::new()
        .route("/", get(web_ui))
        .route("/api/v1/scans", get(scans).post(scan))
        .route("/api/v1/scans/{name}", get(download).put(rename).delete(remove))
        .route("/api/v1/scans/{name}/thumbnail", get(thumbnail))
        .route(
            "/api/v1/preview",
            get(preview_image).post(preview).delete(clear_preview),
        )
        .route("/api/v1/previews", get(preview_list))
        .route("/api/v1/previews/{id}", get(preview_by_id))
        .route("/api/v1/pass", get(pass_status).delete(cancel_pass))
        .route("/api/v1/pass/ws", get(pass_ws))
        .route("/api/v1/scanner/reset", post(reset_scanner))
        .route("/api/v1/hardware", post(hardware_command))
        .route("/api/v1/firmware", get(download_firmware));
    if appliance.escl.config.enabled {
        router = router.merge(crate::escl::router(Arc::clone(&appliance)));
    }
    router.layer(TraceLayer::new_for_http()).with_state(appliance)
}

async fn web_ui() -> impl IntoResponse {
    (
        [
            (
                header::HeaderName::from_static("cross-origin-opener-policy"),
                "same-origin",
            ),
            (
                header::HeaderName::from_static("cross-origin-embedder-policy"),
                "require-corp",
            ),
        ],
        Html(DOCUMENT),
    )
}

async fn scans(State(appliance): State<Arc<Appliance>>) -> Result<Json<Vec<Scan>>, ApiError> {
    Ok(Json(appliance.archive.scans().await?))
}

async fn scan(
    State(appliance): State<Arc<Appliance>>,
    Json(settings): Json<ScanSettings>,
) -> Result<(StatusCode, Json<ActivePass>), ApiError> {
    let active = appliance
        .scanner
        .start_scan(settings, appliance.archive.clone())?;
    Ok((StatusCode::ACCEPTED, Json(active)))
}

async fn download(
    State(appliance): State<Arc<Appliance>>,
    Named(name): Named<ScanName>,
) -> Result<Response, ApiError> {
    let file = appliance.archive.open(&name).await?;
    let headers = [
        (
            header::CONTENT_TYPE,
            mime_guess::from_path(name.as_str())
                .first_or_octet_stream()
                .to_string(),
        ),
        (
            header::CONTENT_DISPOSITION,
            format!("attachment; filename=\"{name}\""),
        ),
    ];
    Ok((headers, Body::from_stream(ReaderStream::new(file))).into_response())
}

async fn rename(
    State(appliance): State<Arc<Appliance>>,
    Named(name): Named<ScanName>,
    Json(new_name): Json<ScanName>,
) -> Result<Json<Scan>, ApiError> {
    appliance.archive.rename(&name, &new_name).await?;
    Ok(Json(appliance.archive.scan(&new_name).await?))
}

async fn remove(
    State(appliance): State<Arc<Appliance>>,
    Named(name): Named<ScanName>,
) -> Result<StatusCode, ApiError> {
    appliance.archive.remove(&name).await?;
    Ok(StatusCode::NO_CONTENT)
}

async fn thumbnail(
    State(appliance): State<Arc<Appliance>>,
    Named(name): Named<ScanName>,
) -> Result<Response, ApiError> {
    let jpeg = appliance.archive.thumbnail(&name).await?;
    Ok(([(header::CONTENT_TYPE, "image/jpeg")], jpeg).into_response())
}

/// Response header carrying the JSON-encoded [`ScanArea`](epson_v600::scanner::ScanArea)
/// covered by the JPEG returned from preview endpoints.
const PREVIEW_AREA_HEADER: &str = "x-preview-area";

fn preview_jpeg_response(preview: crate::scanner::PreviewImage) -> Response {
    let area = serde_json::to_string(&preview.area).expect("ScanArea always serializes to JSON");
    (
        [
            (header::CONTENT_TYPE, "image/jpeg".to_owned()),
            (header::CACHE_CONTROL, "no-store".to_owned()),
            (header::HeaderName::from_static(PREVIEW_AREA_HEADER), area),
        ],
        preview.jpeg,
    )
        .into_response()
}

/// Answers with the most recent preview image, or with no content when none is kept.
async fn preview_image(State(appliance): State<Arc<Appliance>>) -> Response {
    match appliance.scanner.preview_image().await {
        Some(preview) => preview_jpeg_response(preview),
        None => ([(header::CACHE_CONTROL, "no-store")], StatusCode::NO_CONTENT).into_response(),
    }
}

/// Lists all stored previews currently held in memory, ordered oldest-to-newest.
async fn preview_list(State(appliance): State<Arc<Appliance>>) -> Response {
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(appliance.scanner.preview_infos().await),
    )
        .into_response()
}

/// Fetches a single stored preview JPEG by ID.
async fn preview_by_id(State(appliance): State<Arc<Appliance>>, Named(id): Named<u64>) -> Response {
    match appliance.scanner.preview_by_id(id).await {
        Some(preview) => preview_jpeg_response(preview),
        None => ([(header::CACHE_CONTROL, "no-store")], StatusCode::NOT_FOUND).into_response(),
    }
}

async fn preview(
    State(appliance): State<Arc<Appliance>>,
    Json(settings): Json<ScanSettings>,
) -> Result<(StatusCode, Json<ActivePass>), ApiError> {
    let active = appliance.scanner.start_preview(settings)?;
    Ok((StatusCode::ACCEPTED, Json(active)))
}

async fn clear_preview(State(appliance): State<Arc<Appliance>>) -> StatusCode {
    appliance.scanner.clear_preview().await;
    StatusCode::NO_CONTENT
}

async fn reset_scanner(
    State(appliance): State<Arc<Appliance>>,
    Json(req): Json<ResetRequest>,
) -> Result<StatusCode, ApiError> {
    appliance.scanner.reset(req.usb).await?;
    Ok(StatusCode::NO_CONTENT)
}

async fn hardware_command(
    State(appliance): State<Arc<Appliance>>,
    Json(cmd): Json<HardwareCommand>,
) -> Result<Json<HardwareResponse>, ApiError> {
    Ok(Json(appliance.scanner.execute_hardware(cmd).await?))
}

async fn download_firmware() -> Response {
    (
        [
            (header::CONTENT_TYPE, "application/octet-stream"),
            (
                header::CONTENT_DISPOSITION,
                r#"attachment; filename="esfwA1.bin""#,
            ),
            (header::CACHE_CONTROL, "no-store"),
        ],
        EMBEDDED_FIRMWARE,
    )
        .into_response()
}

async fn pass_status(State(appliance): State<Arc<Appliance>>) -> Response {
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(appliance.scanner.status()),
    )
        .into_response()
}

async fn cancel_pass(State(appliance): State<Arc<Appliance>>) -> Response {
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(appliance.scanner.cancel()),
    )
        .into_response()
}

async fn pass_ws(ws: WebSocketUpgrade, State(appliance): State<Arc<Appliance>>) -> Response {
    ws.on_upgrade(move |socket| handle_pass_ws(socket, appliance))
}

/// Streams live [`ScannerStatus`] updates (JSON text frames) and incremental
/// [`PreviewStrip`](epson_v600::scanner::PreviewStrip) bands (binary frames) over a single WebSocket.
async fn handle_pass_ws(mut socket: WebSocket, appliance: Arc<Appliance>) {
    // Subscribe before snapshotting so no status update or strip can be missed in between.
    let mut status_rx = appliance.scanner.subscribe_status();
    let mut strip_rx = appliance.scanner.subscribe_strips();

    let (initial_status, catchup) = appliance.scanner.snapshot_for_ws();
    let _ = status_rx.borrow_and_update();

    if let Ok(text) = serde_json::to_string(&initial_status)
        && socket.send(Message::Text(text.into())).await.is_err()
    {
        return;
    }

    let mut sent_up_to: Option<(u64, u32)> = None;
    if let Some(strip) = catchup {
        sent_up_to = Some((strip.pass_id, strip.y + strip.height));
        if socket.send(Message::Binary(strip.encode().into())).await.is_err() {
            return;
        }
    }

    loop {
        tokio::select! {
            changed = status_rx.changed() => {
                if changed.is_err() {
                    break;
                }
                let status = status_rx.borrow_and_update().clone();
                if let Ok(text) = serde_json::to_string(&status)
                    && socket.send(Message::Text(text.into())).await.is_err()
                {
                    break;
                }
            }
            strip = strip_rx.recv() => {
                match strip {
                    Ok(strip) => {
                        if let Some((pid, end_y)) = sent_up_to
                            && strip.pass_id == pid
                            && strip.y + strip.height <= end_y
                        {
                            continue;
                        }
                        sent_up_to = Some((strip.pass_id, strip.y + strip.height));
                        if socket.send(Message::Binary(strip.encode().into())).await.is_err() {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                        if let Some(catchup) = appliance.scanner.catchup_strip() {
                            sent_up_to = Some((catchup.pass_id, catchup.y + catchup.height));
                            if socket.send(Message::Binary(catchup.encode().into())).await.is_err() {
                                break;
                            }
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
            incoming = socket.recv() => {
                match incoming {
                    Some(Ok(Message::Close(_))) | None | Some(Err(_)) => break,
                    Some(Ok(Message::Text(text))) if text.as_str() == "cancel" => {
                        appliance.scanner.cancel();
                    }
                    Some(Ok(_)) => {}
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scanner::ScannerConfig;
    use std::time::Duration;

    #[tokio::test]
    async fn embedded_web_ui_is_single_self_contained_document() {
        let response = web_ui().await.into_response();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(
            response.headers()[header::CONTENT_TYPE],
            "text/html; charset=utf-8"
        );
        assert_eq!(response.headers()["cross-origin-opener-policy"], "same-origin");
        assert_eq!(response.headers()["cross-origin-embedder-policy"], "require-corp");
        assert!(DOCUMENT.contains(r#"<canvas id="canvas"></canvas>"#));
        assert!(DOCUMENT.contains(r#"<script type="module" id="v600-module">"#));
        assert!(DOCUMENT.contains("// __V600_BOOT__"));
        assert!(DOCUMENT.contains("globalThis.__V600_WEBUSB_BOOT"));
        assert!(DOCUMENT.contains("export function v600_webusb_worker_exec("));
        assert!(DOCUMENT.contains(r#"export const WASM = ""#));
        assert!(DOCUMENT.contains("__wbg_init("));

        let dir = tempfile::tempdir().unwrap();
        write_github_pages_bundle(dir.path()).unwrap();
        let index = std::fs::read_to_string(dir.path().join("index.html")).unwrap();
        assert!(index.contains("globalThis.__V600_STANDALONE_USB = true;"));
        assert!(index.contains(r#"register("./coi-sw.js")"#));
        assert!(index.contains(r#"<script type="module" id="v600-module">"#));
        let sw = std::fs::read_to_string(dir.path().join("coi-sw.js")).unwrap();
        assert!(sw.contains("Cross-Origin-Opener-Policy"));
        assert!(sw.contains("Cross-Origin-Embedder-Policy"));
        assert!(dir.path().join(".nojekyll").exists());
    }

    #[tokio::test]
    async fn pass_endpoints_report_idle_status_and_no_live_preview() {
        let dir = tempfile::tempdir().unwrap();
        let appliance = Arc::new(Appliance {
            archive: Archive::new(dir.path().join("scans"), dir.path().join("thumbnails")),
            scanner: Scanner::new(ScannerConfig {
                device: None,
                usb_timeout: Duration::from_secs(5),
                scan_timeout: Duration::from_secs(5),
            }),
            escl: EsclState::new(crate::escl::AirScanConfig::default()),
        });

        let status_resp = pass_status(State(Arc::clone(&appliance))).await;
        assert_eq!(status_resp.status(), StatusCode::OK);
        assert_eq!(status_resp.headers()[header::CACHE_CONTROL], "no-store");
        let body = axum::body::to_bytes(status_resp.into_body(), 1024 * 64)
            .await
            .unwrap();
        assert_eq!(body.as_ref(), br#"{"active":null,"last":null}"#);

        let cancel_resp = cancel_pass(State(Arc::clone(&appliance))).await;
        assert_eq!(cancel_resp.status(), StatusCode::OK);
        let cancel_body = axum::body::to_bytes(cancel_resp.into_body(), 1024 * 64)
            .await
            .unwrap();
        assert_eq!(cancel_body.as_ref(), br#"{"active":null,"last":null}"#);

        let preview_resp = preview_image(State(Arc::clone(&appliance))).await;
        assert_eq!(preview_resp.status(), StatusCode::NO_CONTENT);
    }

    #[tokio::test]
    async fn preview_endpoint_includes_scanned_area_header() {
        use epson_v600::scanner::{Crop, Crops, PreviewInfo, Rotation, ScanArea, Source};
        use esint_v600::usb::UsbTransport;
        use v600_harness::types::{ScanScenario, UsbTransport as HarnessUsb};
        use v600_harness::virtual_v600::VirtualV600;

        struct MockTransport(VirtualV600);
        impl UsbTransport for MockTransport {
            fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
                HarnessUsb::write_bulk(&mut self.0, data)
            }
            fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
                HarnessUsb::read_bulk(&mut self.0, buf)
            }
        }

        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let dir = tempfile::tempdir().unwrap();
        let scanner = Scanner::with_transport(
            ScannerConfig {
                device: None,
                usb_timeout: Duration::from_secs(30),
                scan_timeout: Duration::from_secs(30),
            },
            Arc::new(|_timeout, _cancel| {
                let mut sc = ScanScenario::default_fbf("api_preview_test", 200, 64, 64);
                sc.cold_boot = false;
                Ok(Box::new(MockTransport(VirtualV600::from_scenario(&sc))) as Box<dyn UsbTransport>)
            }),
        );
        let area = ScanArea::clamped(Source::Flatbed, 25.0, 40.0, 50.0, 30.0);
        let full_bed = ScanArea::whole(Source::Flatbed);
        let settings = ScanSettings {
            crops: Crops::single(Crop::new(area, Rotation::Deg0)),
            ..ScanSettings::default()
        };
        scanner.preview(&settings).await.unwrap();

        let appliance = Arc::new(Appliance {
            archive: Archive::new(dir.path().join("scans"), dir.path().join("thumbnails")),
            scanner,
            escl: EsclState::new(crate::escl::AirScanConfig::default()),
        });
        let resp = preview_image(State(Arc::clone(&appliance))).await;
        assert_eq!(resp.status(), StatusCode::OK);
        assert_eq!(resp.headers()[header::CONTENT_TYPE], "image/jpeg");
        let area_header = resp.headers()[PREVIEW_AREA_HEADER].to_str().unwrap();
        assert_eq!(serde_json::from_str::<ScanArea>(area_header).unwrap(), full_bed);
        let jpeg = axum::body::to_bytes(resp.into_body(), 1024 * 1024).await.unwrap();
        assert_eq!(&jpeg[0..2], &[0xFF, 0xD8]);

        let list_resp = preview_list(State(Arc::clone(&appliance))).await;
        assert_eq!(list_resp.status(), StatusCode::OK);
        let list_bytes = axum::body::to_bytes(list_resp.into_body(), 64 * 1024)
            .await
            .unwrap();
        let infos: Vec<PreviewInfo> = serde_json::from_slice(&list_bytes).unwrap();
        assert_eq!(infos.len(), 1);
        assert_eq!(infos[0].area, full_bed);

        let by_id = preview_by_id(State(Arc::clone(&appliance)), Named(infos[0].id)).await;
        assert_eq!(by_id.status(), StatusCode::OK);
        assert_eq!(by_id.headers()[header::CONTENT_TYPE], "image/jpeg");
        let missing = preview_by_id(State(Arc::clone(&appliance)), Named(9999)).await;
        assert_eq!(missing.status(), StatusCode::NOT_FOUND);

        let reset_resp = reset_scanner(State(Arc::clone(&appliance)), Json(ResetRequest { usb: true }))
            .await
            .unwrap();
        assert_eq!(reset_resp, StatusCode::NO_CONTENT);

        let caps = hardware_command(State(Arc::clone(&appliance)), Json(HardwareCommand::Capabilities))
            .await
            .unwrap()
            .0;
        assert!(matches!(caps, HardwareResponse::Capabilities(_)));

        let info = hardware_command(State(Arc::clone(&appliance)), Json(HardwareCommand::Info))
            .await
            .unwrap()
            .0;
        assert!(matches!(info, HardwareResponse::Info(_)));

        let rejected = hardware_command(
            State(Arc::clone(&appliance)),
            Json(HardwareCommand::DiagServiceCe { confirm: false }),
        )
        .await;
        assert!(rejected.is_err());

        let fw_resp = download_firmware().await;
        assert_eq!(fw_resp.status(), StatusCode::OK);
        let fw_bytes = axum::body::to_bytes(fw_resp.into_body(), 1024 * 1024)
            .await
            .unwrap();
        assert_eq!(fw_bytes.as_ref(), EMBEDDED_FIRMWARE);
    }
}
