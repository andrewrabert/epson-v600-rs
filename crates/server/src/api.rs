//! The appliance's HTTP API, and the web UI served beside it.

use std::sync::Arc;

use axum::body::Body;
use axum::extract::{Path as Named, State};
use axum::http::{StatusCode, Uri, header};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::ScanSettings;
use tokio_util::io::ReaderStream;
use tower_http::trace::TraceLayer;

use crate::archive::{Archive, ArchiveError};
use crate::scanner::{Scanner, ScannerError};

include!(concat!(env!("OUT_DIR"), "/web_ui_assets.rs"));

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
        .route("/api/v1/scans", get(scans).post(scan))
        .route("/api/v1/scans/{name}", get(download).put(rename).delete(remove))
        .route("/api/v1/scans/{name}/thumbnail", get(thumbnail))
        .route(
            "/api/v1/preview",
            get(preview_image).post(preview).delete(clear_preview),
        )
        .fallback(get(web_ui))
        .layer(TraceLayer::new_for_http())
        .with_state(appliance)
}

async fn web_ui(uri: Uri) -> Response {
    let raw = uri.path().trim_start_matches('/');
    let asset = if raw.is_empty() { "index.html" } else { raw };
    match WEB_UI_ASSETS.binary_search_by_key(&asset, |(path, _)| *path) {
        Ok(idx) => {
            let (_, bytes) = WEB_UI_ASSETS[idx];
            let content_type = mime_guess::from_path(asset).first_or_octet_stream().to_string();
            let cache_control = if asset == "index.html" {
                "no-cache"
            } else {
                "public, max-age=31536000, immutable"
            };
            (
                [
                    (header::CONTENT_TYPE, content_type),
                    (header::CACHE_CONTROL, cache_control.to_owned()),
                ],
                bytes,
            )
                .into_response()
        }
        Err(_) => StatusCode::NOT_FOUND.into_response(),
    }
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
async fn preview_image(State(appliance): State<Arc<Appliance>>) -> Result<Response, ApiError> {
    Ok(match appliance.scanner.preview_image().await? {
        Some(jpeg) => ([(header::CONTENT_TYPE, "image/jpeg")], jpeg).into_response(),
        None => StatusCode::NO_CONTENT.into_response(),
    })
}

async fn preview(
    State(appliance): State<Arc<Appliance>>,
    Json(settings): Json<ScanSettings>,
) -> Result<StatusCode, ApiError> {
    appliance.scanner.preview(&settings).await?;
    Ok(StatusCode::NO_CONTENT)
}

async fn clear_preview(State(appliance): State<Arc<Appliance>>) -> Result<StatusCode, ApiError> {
    appliance.scanner.clear_preview().await?;
    Ok(StatusCode::NO_CONTENT)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn embedded_web_ui_serves_index_wasm_and_404() {
        assert!(WEB_UI_ASSETS.windows(2).all(|w| w[0].0 < w[1].0));

        let index = web_ui(Uri::from_static("/")).await;
        assert_eq!(index.status(), StatusCode::OK);
        assert_eq!(index.headers()[header::CONTENT_TYPE], "text/html");
        assert_eq!(index.headers()[header::CACHE_CONTROL], "no-cache");

        let (wasm_path, wasm_bytes) = WEB_UI_ASSETS
            .iter()
            .find(|(path, _)| path.ends_with(".wasm"))
            .expect("embedded web UI must contain a .wasm asset");
        assert!(!wasm_bytes.is_empty());

        let wasm_uri: Uri = format!("/{wasm_path}").parse().unwrap();
        let wasm = web_ui(wasm_uri).await;
        assert_eq!(wasm.status(), StatusCode::OK);
        assert_eq!(wasm.headers()[header::CONTENT_TYPE], "application/wasm");
        assert_eq!(
            wasm.headers()[header::CACHE_CONTROL],
            "public, max-age=31536000, immutable"
        );

        let missing = web_ui(Uri::from_static("/does-not-exist")).await;
        assert_eq!(missing.status(), StatusCode::NOT_FOUND);
    }
}
