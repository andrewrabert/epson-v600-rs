//! The appliance's HTTP API, and the web UI served beside it.

use std::sync::Arc;

use axum::body::Body;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::{Path as Named, State};
use axum::http::{StatusCode, header};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::{ActivePass, ScanSettings};
use tokio_util::io::ReaderStream;
use tower_http::trace::TraceLayer;

use crate::archive::{Archive, ArchiveError};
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
<script type="module">
"#,
    include_str!(concat!(env!("OUT_DIR"), "/epson_v600_ui.module.js")),
    r#"
</script>
</body>
</html>"#
);

pub struct Appliance {
    pub archive: Archive,
    pub scanner: Scanner,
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
    Router::new()
        .route("/", get(web_ui))
        .route("/api/v1/scans", get(scans).post(scan))
        .route("/api/v1/scans/{name}", get(download).put(rename).delete(remove))
        .route("/api/v1/scans/{name}/thumbnail", get(thumbnail))
        .route(
            "/api/v1/preview",
            get(preview_image).post(preview).delete(clear_preview),
        )
        .route("/api/v1/pass", get(pass_status).delete(cancel_pass))
        .route("/api/v1/pass/ws", get(pass_ws))
        .layer(TraceLayer::new_for_http())
        .with_state(appliance)
}

async fn web_ui() -> Html<&'static str> {
    Html(DOCUMENT)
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

/// Answers with the preview of the bed, or with no content when none is kept.
async fn preview_image(State(appliance): State<Arc<Appliance>>) -> Response {
    match appliance.scanner.preview_image().await {
        Some(jpeg) => (
            [
                (header::CONTENT_TYPE, "image/jpeg"),
                (header::CACHE_CONTROL, "no-store"),
            ],
            jpeg,
        )
            .into_response(),
        None => ([(header::CACHE_CONTROL, "no-store")], StatusCode::NO_CONTENT).into_response(),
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
        assert!(DOCUMENT.contains(r#"<canvas id="canvas"></canvas>"#));
        assert!(DOCUMENT.contains(r#"export const WASM = ""#));
        assert!(DOCUMENT.contains("__wbg_init("));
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
    }
}
