//! The appliance's HTTP API, and the web UI served beside it.

use std::sync::Arc;

use axum::body::Body;
use axum::extract::{Path as Named, State};
use axum::http::{StatusCode, header};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::ScanSettings;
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
) -> Result<Json<Scan>, ApiError> {
    let name = appliance.scanner.scan(&settings, &appliance.archive).await?;
    Ok(Json(appliance.archive.scan(&name).await?))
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
        Some(jpeg) => ([(header::CONTENT_TYPE, "image/jpeg")], jpeg).into_response(),
        None => StatusCode::NO_CONTENT.into_response(),
    }
}

async fn preview(
    State(appliance): State<Arc<Appliance>>,
    Json(settings): Json<ScanSettings>,
) -> Result<StatusCode, ApiError> {
    appliance.scanner.preview(&settings).await?;
    Ok(StatusCode::NO_CONTENT)
}

async fn clear_preview(State(appliance): State<Arc<Appliance>>) -> StatusCode {
    appliance.scanner.clear_preview().await;
    StatusCode::NO_CONTENT
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
