//! Native Rust scanner driver for the Epson Perfection V600 Photo.
//!
//! Drives the hardware directly over Linux `usbdevfs` via `v600-cli` and `esint-v600`
//! (with embedded `esfwA1.bin` firmware), runs pure-Rust gamma & ICC color management,
//! and writes scans, thumbnails, and bed previews without spawning any subprocesses.

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use chrono::{DateTime, Utc};
use epson_v600::hardware::{HardwareCommand, HardwareResponse, UsbDeviceInfo};
use epson_v600::scan::{ScanName, ScanNameError};
use epson_v600::scanner::{
    ActivePass, ColorCorrection, ColorSpace, Crop, Crops, Depth, ExposureSnapshot, FinishedPass,
    GammaCorrection, Mode, PassKind, PassOutcome, PassStage, PreviewInfo, PreviewStrip, Rotation, ScanArea,
    ScanSettings, ScannerStatus,
};
use epson_v600_imaging::hardware::{
    execute_hardware_command, execute_raw_hardware_command, exposure_snapshot, hardware_capabilities,
    requires_raw_open,
};
pub use epson_v600_imaging::pipeline::PreviewImage;
use epson_v600_imaging::pipeline::{
    CropPixelRect, PREVIEW_RESOLUTION, PreviewStore, build_hw_scan_config_from_settings,
    build_hw_scan_config_xy, crop_pixel_rect_xy, encode_strip_jpeg, resolution_dpi,
};
use esint_v600::driver::{ScanSetupStage, V600Driver};
use esint_v600::usb::UsbTransport;

use crate::EMBEDDED_FIRMWARE;
use crate::archive::Archive;
use crate::image::{ImageFormat, ImageMetadata, ImageSpec, StreamingImageWriter};
use crate::imaging::{
    ColorProcessor, HorizontalResampler, JpegOptions, PREVIEW_MAX_SIDE, ROTATE_IN_MEMORY_LIMIT,
    RotatingScanEncoder, ScanFileEncoder, StreamingRgbResizer, THUMBNAIL_MAX_SIDE, VerticalResampler,
    encode_jpeg_pdf_to_writer, encode_jpeg_to_writer, encode_mode_and_depth, encode_mode_depth_advanced,
    encoded_bytes_per_pixel_advanced, fit_within_dimensions, format_extension_for_settings, rotate_pixels,
    rotated_dimensions, unpack_hw_line_to_u16, unpack_u16_le,
};
use crate::usbfs::{UsbfsTransport, discover_v600_devices, select_device};

/// Minimum interval between incremental preview JPEG strip broadcasts while scanning.
const PROGRESSIVE_STRIP_INTERVAL: Duration = Duration::from_millis(200);

/// Minimum interval between line-count progress updates.
const PROGRESS_UPDATE_INTERVAL: Duration = Duration::from_millis(100);

/// Capacity of the incremental preview strip broadcast channel.
const STRIP_BROADCAST_CAPACITY: usize = 64;

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

type TransportOpener =
    Arc<dyn Fn(Duration, Arc<AtomicBool>) -> Result<Box<dyn UsbTransport>, String> + Send + Sync>;

type UsbPortResetter = Arc<dyn Fn(Duration) -> Result<(), String> + Send + Sync>;

type PassCompletion = tokio::sync::oneshot::Receiver<Result<Vec<ScanName>, ScannerError>>;

/// Output format for a direct streaming scan (used by AirScan / eSCL).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamFormat {
    Jpeg { quality: u8 },
    Png,
    Pdf { quality: u8 },
}

impl StreamFormat {
    pub fn mime_type(self) -> &'static str {
        match self {
            Self::Jpeg { .. } => "image/jpeg",
            Self::Png => "image/png",
            Self::Pdf { .. } => "application/pdf",
        }
    }

    pub fn extension(self) -> &'static str {
        match self {
            Self::Jpeg { .. } => ".jpg",
            Self::Png => ".png",
            Self::Pdf { .. } => ".pdf",
        }
    }
}

/// Parameters for a single-region streaming scan pass (supports arbitrary target DPIs and PDF).
#[derive(Debug, Clone)]
pub struct StreamScanRequest {
    pub area: ScanArea,
    pub x_dpi: u32,
    pub y_dpi: u32,
    pub mode: Mode,
    pub depth: Depth,
    pub format: StreamFormat,
    pub gamma_correction: GammaCorrection,
    pub color_correction: ColorCorrection,
    pub color_space: ColorSpace,
    /// When set, the streamed output is also teed into the archive with a thumbnail.
    pub archive: Option<Archive>,
}

/// Handle to a running streaming scan pass.
pub struct StreamScanHandle {
    pub pass_id: u64,
    pub chunks: tokio::sync::mpsc::Receiver<Result<Vec<u8>, String>>,
    pub done: tokio::sync::oneshot::Receiver<Result<(), ScannerError>>,
}

#[derive(Debug, Clone)]
pub struct ScannerConfig {
    /// Optional USB device selector (`BUS:ADDR` or `/dev/bus/usb/BBB/DDD`).
    /// When omitted, the first connected Epson V600 (`04b8:013a`) is used.
    pub device: Option<String>,
    /// Per-transfer USB bulk timeout.
    pub usb_timeout: Duration,
    /// The longest a pass of the scanner may take.
    pub scan_timeout: Duration,
}

#[derive(Debug, thiserror::Error)]
pub enum ScannerError {
    #[error("the scanner is busy with another pass")]
    Busy,
    #[error("the pass was cancelled")]
    Cancelled,
    #[error("the scanner took longer than {0:?}")]
    TimedOut(Duration),
    #[error("scanner failed: {0}")]
    Driver(String),
    #[error("cannot write scan output: {0}")]
    Io(#[from] io::Error),
    #[error("scanner produced an unusable scan name: {0}")]
    Named(#[from] ScanNameError),
}

struct RunningPass {
    active: ActivePass,
    cancel: Arc<AtomicBool>,
    /// Accumulated 8-bit RGB preview rows `0..preview_rows_ready` for late-joining clients.
    preview_rgb: Vec<u8>,
    preview_rows_ready: u32,
}

struct PassState {
    next_id: u64,
    running: Option<RunningPass>,
    last: Option<FinishedPass>,
}

impl PassState {
    fn snapshot(&self) -> ScannerStatus {
        ScannerStatus {
            active: self.running.as_ref().map(|r| r.active.clone()),
            last: self.last.clone(),
        }
    }
}

impl Default for PassState {
    fn default() -> Self {
        Self {
            next_id: 1,
            running: None,
            last: None,
        }
    }
}

#[derive(Clone)]
struct PassProgressUpdater {
    id: u64,
    state: Arc<Mutex<PassState>>,
    cancel: Arc<AtomicBool>,
    status_tx: tokio::sync::watch::Sender<ScannerStatus>,
    strip_tx: tokio::sync::broadcast::Sender<Arc<PreviewStrip>>,
}

impl PassProgressUpdater {
    fn is_cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }

    fn set_stage(&self, stage: PassStage) {
        let snapshot = {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if let Some(running) = &mut state.running
                && running.active.id == self.id
                && running.active.stage != PassStage::Cancelling
            {
                if running.active.stage == stage {
                    return;
                }
                running.active.stage = stage;
                Some(state.snapshot())
            } else {
                None
            }
        };
        if let Some(status) = snapshot {
            let _ = self.status_tx.send(status);
        }
    }

    fn set_lines_done(&self, lines_done: u32) {
        let snapshot = {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if let Some(running) = &mut state.running
                && running.active.id == self.id
            {
                let clamped = lines_done.min(running.active.total_lines);
                if running.active.lines_done == clamped {
                    return;
                }
                running.active.lines_done = clamped;
                Some(state.snapshot())
            } else {
                None
            }
        };
        if let Some(status) = snapshot {
            let _ = self.status_tx.send(status);
        }
    }

    fn publish_strip(
        &self,
        y: u32,
        height: u32,
        total_width: u32,
        total_height: u32,
        rgb: &[u8],
        jpeg: Vec<u8>,
    ) {
        {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if let Some(running) = &mut state.running
                && running.active.id == self.id
            {
                running.preview_rgb.extend_from_slice(rgb);
                running.preview_rows_ready = y + height;
            } else {
                return;
            }
        }
        let _ = self.strip_tx.send(Arc::new(PreviewStrip {
            pass_id: self.id,
            total_width,
            total_height,
            y,
            height,
            jpeg,
        }));
    }
}

pub struct Scanner {
    config: ScannerConfig,
    lock: Arc<tokio::sync::Mutex<()>>,
    previews: Arc<tokio::sync::RwLock<PreviewStore>>,
    state: Arc<Mutex<PassState>>,
    status_tx: tokio::sync::watch::Sender<ScannerStatus>,
    strip_tx: tokio::sync::broadcast::Sender<Arc<PreviewStrip>>,
    open_transport: TransportOpener,
    usb_port_reset: UsbPortResetter,
}

/// Removes a staged temporary file on drop unless committed.
struct TempFileGuard {
    path: PathBuf,
    committed: bool,
}

impl TempFileGuard {
    fn new(path: PathBuf) -> Self {
        Self {
            path,
            committed: false,
        }
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn commit(mut self, target: &Path) -> io::Result<()> {
        fs::rename(&self.path, target)?;
        self.committed = true;
        Ok(())
    }
}

impl Drop for TempFileGuard {
    fn drop(&mut self) {
        if !self.committed {
            let _ = fs::remove_file(&self.path);
        }
    }
}

enum PassTargets {
    Scan {
        scans_dir: PathBuf,
        thumbnails_dir: PathBuf,
    },
    Preview,
}

fn staging_file(dir: &Path, prefix: &str) -> io::Result<TempFileGuard> {
    fs::create_dir_all(dir)?;
    let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    Ok(TempFileGuard::new(dir.join(format!(".{prefix}-{pid}-{seq}.tmp"))))
}

fn pick_unique_scan_names(
    scans_dir: &Path,
    now: DateTime<Utc>,
    ext: &str,
    count: usize,
) -> Result<Vec<ScanName>, ScannerError> {
    let base = now.format("scan_%Y%m%d_%H%M%S");
    let mut names = Vec::with_capacity(count);
    let mut suffix: u32 = if count > 1 { 1 } else { 0 };
    while names.len() < count {
        if suffix >= 10_000 {
            return Err(ScannerError::Io(io::Error::new(
                io::ErrorKind::AlreadyExists,
                "could not allocate unique scan filenames",
            )));
        }
        let candidate = if suffix == 0 {
            format!("{base}{ext}")
        } else {
            format!("{base}_{suffix}{ext}")
        };
        suffix += 1;
        if !scans_dir.join(&candidate).exists() {
            names.push(candidate.parse()?);
        }
    }
    Ok(names)
}

impl Scanner {
    /// Builds a scanner backed by Linux `usbdevfs` and the embedded firmware.
    pub fn new(config: ScannerConfig) -> Self {
        let device = config.device.clone();
        let open_transport: TransportOpener = Arc::new(move |usb_timeout, cancel| {
            let dev = select_device(device.as_deref())?;
            let transport = UsbfsTransport::open_device(&dev, usb_timeout, Some(cancel))?;
            Ok(Box::new(transport) as Box<dyn UsbTransport>)
        });
        let reset_device = config.device.clone();
        let usb_port_reset: UsbPortResetter = Arc::new(move |usb_timeout| {
            let dev = select_device(reset_device.as_deref())?;
            let transport = UsbfsTransport::open_device(&dev, usb_timeout, None)?;
            transport.usb_port_reset()?;
            drop(transport);
            std::thread::sleep(Duration::from_secs(1));
            Ok(())
        });
        let (status_tx, _) = tokio::sync::watch::channel(ScannerStatus::default());
        let (strip_tx, _) = tokio::sync::broadcast::channel(STRIP_BROADCAST_CAPACITY);
        Self {
            config,
            lock: Arc::new(tokio::sync::Mutex::new(())),
            previews: Arc::new(tokio::sync::RwLock::new(PreviewStore::default())),
            state: Arc::new(Mutex::new(PassState::default())),
            status_tx,
            strip_tx,
            open_transport,
            usb_port_reset,
        }
    }

    #[cfg(test)]
    pub(crate) fn with_transport(config: ScannerConfig, open_transport: TransportOpener) -> Self {
        let (status_tx, _) = tokio::sync::watch::channel(ScannerStatus::default());
        let (strip_tx, _) = tokio::sync::broadcast::channel(STRIP_BROADCAST_CAPACITY);
        Self {
            config,
            lock: Arc::new(tokio::sync::Mutex::new(())),
            previews: Arc::new(tokio::sync::RwLock::new(PreviewStore::default())),
            state: Arc::new(Mutex::new(PassState::default())),
            status_tx,
            strip_tx,
            open_transport,
            usb_port_reset: Arc::new(|_| Ok(())),
        }
    }

    /// Snapshot of any active pass and the most recently finished pass.
    pub fn status(&self) -> ScannerStatus {
        self.state.lock().expect("pass state mutex poisoned").snapshot()
    }

    /// Subscribe to live [`ScannerStatus`] updates (stage, lines, completion).
    pub fn subscribe_status(&self) -> tokio::sync::watch::Receiver<ScannerStatus> {
        self.status_tx.subscribe()
    }

    /// Subscribe to incremental progressive [`PreviewStrip`] broadcasts.
    pub fn subscribe_strips(&self) -> tokio::sync::broadcast::Receiver<Arc<PreviewStrip>> {
        self.strip_tx.subscribe()
    }

    /// Atomically snapshot status and, if a pass has already produced preview rows,
    /// encode a single catch-up [`PreviewStrip`] covering `0..rows_ready`.
    pub fn snapshot_for_ws(&self) -> (ScannerStatus, Option<PreviewStrip>) {
        let (status, raw) = {
            let state = self.state.lock().expect("pass state mutex poisoned");
            let status = state.snapshot();
            let raw = state.running.as_ref().and_then(|r| {
                if r.preview_rows_ready == 0 {
                    None
                } else {
                    Some((
                        r.active.id,
                        r.active.preview_width,
                        r.active.preview_height,
                        r.preview_rows_ready,
                        r.preview_rgb.clone(),
                    ))
                }
            });
            (status, raw)
        };
        let strip = raw.and_then(|(pass_id, total_width, total_height, rows_ready, rgb)| {
            encode_strip_jpeg(pass_id, total_width, total_height, 0, rows_ready, &rgb)
        });
        (status, strip)
    }

    /// Encode a single catch-up [`PreviewStrip`] covering all preview rows captured so far
    /// for the active pass (used when a WebSocket client joins mid-scan or lags behind).
    pub fn catchup_strip(&self) -> Option<PreviewStrip> {
        self.snapshot_for_ws().1
    }

    /// Request cancellation of the active pass, if one is running. Idempotent.
    pub fn cancel(&self) -> ScannerStatus {
        let status = {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if let Some(running) = &mut state.running {
                running.cancel.store(true, Ordering::Relaxed);
                running.active.stage = PassStage::Cancelling;
                tracing::info!(pass_id = running.active.id, "cancellation requested");
            }
            state.snapshot()
        };
        let _ = self.status_tx.send(status.clone());
        status
    }

    /// Request cancellation only if the currently active pass matches `pass_id`.
    pub fn cancel_pass(&self, pass_id: u64) -> bool {
        let status = {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if let Some(running) = &mut state.running
                && running.active.id == pass_id
            {
                running.cancel.store(true, Ordering::Relaxed);
                running.active.stage = PassStage::Cancelling;
                tracing::info!(pass_id, "cancellation requested for pass");
                Some(state.snapshot())
            } else {
                None
            }
        };
        if let Some(status) = status {
            let _ = self.status_tx.send(status);
            true
        } else {
            false
        }
    }

    /// Starts a single-region streaming scan pass (supporting arbitrary DPIs and JPEG/PNG/PDF),
    /// sharing the hardware lock and live progress broadcasts with the web UI.
    pub fn start_stream_scan(&self, request: StreamScanRequest) -> Result<StreamScanHandle, ScannerError> {
        let guard = self
            .lock
            .clone()
            .try_lock_owned()
            .map_err(|_| ScannerError::Busy)?;

        let (_hw_cfg, out_width, out_height) =
            build_hw_scan_config_xy(request.area, request.x_dpi, request.y_dpi);
        let (pv_w, pv_h) = fit_within_dimensions(out_width, out_height, PREVIEW_MAX_SIDE);
        let cancel = Arc::new(AtomicBool::new(false));
        let crops = Crops::single(Crop::new(request.area, Rotation::Deg0));

        let (active, initial_status) = {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if state.running.is_some() {
                return Err(ScannerError::Busy);
            }
            let id = state.next_id;
            state.next_id += 1;
            let active = ActivePass {
                id,
                kind: PassKind::Scan,
                area: request.area,
                crops,
                stage: PassStage::Preparing,
                lines_done: 0,
                total_lines: out_height,
                preview_width: pv_w,
                preview_height: pv_h,
            };
            state.running = Some(RunningPass {
                active: active.clone(),
                cancel: Arc::clone(&cancel),
                preview_rgb: Vec::with_capacity((pv_w as usize) * (pv_h as usize) * 3),
                preview_rows_ready: 0,
            });
            (active, state.snapshot())
        };
        let _ = self.status_tx.send(initial_status);

        let id = active.id;
        let usb_timeout = self.config.usb_timeout;
        let scan_timeout = self.config.scan_timeout;
        let open_transport = Arc::clone(&self.open_transport);
        let previews = Arc::clone(&self.previews);
        let state = Arc::clone(&self.state);
        let status_tx = self.status_tx.clone();
        let updater = PassProgressUpdater {
            id,
            state: Arc::clone(&state),
            cancel: Arc::clone(&cancel),
            status_tx: status_tx.clone(),
            strip_tx: self.strip_tx.clone(),
        };

        let (chunks_tx, chunks_rx) = tokio::sync::mpsc::channel(32);
        let (done_tx, done_rx) = tokio::sync::oneshot::channel();
        let archive = request.archive.clone();

        tokio::spawn(async move {
            let tx_for_err = chunks_tx.clone();
            let handle = tokio::task::spawn_blocking(move || {
                let _guard = guard;
                execute_stream_pass_blocking(&request, usb_timeout, &open_transport, updater, chunks_tx)
            });

            let result = match tokio::time::timeout(scan_timeout, handle).await {
                Ok(Ok(res)) => res,
                Ok(Err(join_err)) => Err(ScannerError::Driver(format!(
                    "scanner worker panicked: {join_err}"
                ))),
                Err(_) => {
                    cancel.store(true, Ordering::Relaxed);
                    Err(ScannerError::TimedOut(scan_timeout))
                }
            };

            let (reply, outcome, exposure) = match result {
                Ok(PassOutput {
                    names,
                    previews: new_previews,
                    exposure,
                }) => {
                    previews.write().await.push_batch(new_previews);
                    match (names.is_empty(), archive) {
                        (false, Some(archive)) => {
                            let mut scans = Vec::with_capacity(names.len());
                            let mut archive_err = None;
                            for name in &names {
                                match archive.scan(name).await {
                                    Ok(scan) => scans.push(scan),
                                    Err(err) => {
                                        archive_err = Some(err.to_string());
                                        break;
                                    }
                                }
                            }
                            match archive_err {
                                None => (Ok(()), PassOutcome::Scanned { scans }, exposure),
                                Some(message) => (
                                    Err(ScannerError::Driver(message.clone())),
                                    PassOutcome::Failed { message },
                                    exposure,
                                ),
                            }
                        }
                        _ => (Ok(()), PassOutcome::Scanned { scans: Vec::new() }, exposure),
                    }
                }
                Err(ScannerError::Cancelled) => {
                    tracing::info!(pass_id = id, "streaming pass cancelled");
                    let _ = tx_for_err.try_send(Err(ScannerError::Cancelled.to_string()));
                    (Err(ScannerError::Cancelled), PassOutcome::Cancelled, None)
                }
                Err(err) => {
                    let message = err.to_string();
                    tracing::warn!(pass_id = id, error = %message, "streaming pass failed");
                    let _ = tx_for_err.try_send(Err(message.clone()));
                    (Err(err), PassOutcome::Failed { message }, None)
                }
            };

            let final_status = {
                let mut state = state.lock().expect("pass state mutex poisoned");
                if state.running.as_ref().is_some_and(|r| r.active.id == id) {
                    state.running = None;
                }
                state.last = Some(FinishedPass {
                    id,
                    kind: PassKind::Scan,
                    outcome,
                    exposure,
                });
                state.snapshot()
            };
            let _ = status_tx.send(final_status);
            let _ = done_tx.send(reply);
        });

        Ok(StreamScanHandle {
            pass_id: id,
            chunks: chunks_rx,
            done: done_rx,
        })
    }

    /// Starts a scan pass in the background and returns immediately with its [`ActivePass`].
    pub fn start_scan(&self, settings: ScanSettings, archive: Archive) -> Result<ActivePass, ScannerError> {
        let (active, _done) = self.spawn_pass(settings, PassKind::Scan, Some(archive))?;
        Ok(active)
    }

    /// Starts a full-bed 200 DPI preview pass in the background and returns immediately with its [`ActivePass`].
    pub fn start_preview(&self, settings: ScanSettings) -> Result<ActivePass, ScannerError> {
        let (active, _done) = self.spawn_pass(settings, PassKind::Preview, None)?;
        Ok(active)
    }

    /// Scans one or more crops into the archive in a single bounding-box pass, writes
    /// thumbnails, updates in-memory previews, and returns the names of the scans created.
    pub async fn scan(
        &self,
        settings: &ScanSettings,
        archive: &Archive,
    ) -> Result<Vec<ScanName>, ScannerError> {
        let (_active, done) = self.spawn_pass(settings.clone(), PassKind::Scan, Some(archive.clone()))?;
        done.await
            .map_err(|_| ScannerError::Driver("scanner task stopped unexpectedly".to_string()))?
    }

    /// Scans a full-bed preview at 200 DPI without keeping a scan in the archive.
    pub async fn preview(&self, settings: &ScanSettings) -> Result<(), ScannerError> {
        let (_active, done) = self.spawn_pass(settings.clone(), PassKind::Preview, None)?;
        done.await
            .map_err(|_| ScannerError::Driver("scanner task stopped unexpectedly".to_string()))?
            .map(drop)
    }

    /// Metadata of all stored in-memory previews, ordered oldest-to-newest.
    pub async fn preview_infos(&self) -> Vec<PreviewInfo> {
        self.previews.read().await.infos()
    }

    /// Fetches a specific stored preview by its ID.
    pub async fn preview_by_id(&self, id: u64) -> Option<PreviewImage> {
        self.previews.read().await.get(id).cloned()
    }

    /// The most recently stored preview kept in memory, if one exists.
    pub async fn preview_image(&self) -> Option<PreviewImage> {
        self.previews.read().await.latest().cloned()
    }

    pub async fn clear_preview(&self) {
        self.previews.write().await.clear();
    }

    /// Resets the scanner: optionally issues a kernel USB port reset (`USBDEVFS_RESET`)
    /// followed by a soft firmware reset (`1B 40`). Fails with [`ScannerError::Busy`]
    /// if a scan or preview pass is currently running.
    pub async fn reset(&self, usb: bool) -> Result<(), ScannerError> {
        let guard = self
            .lock
            .clone()
            .try_lock_owned()
            .map_err(|_| ScannerError::Busy)?;
        let usb_timeout = self.config.usb_timeout.min(Duration::from_secs(15));
        let open_transport = Arc::clone(&self.open_transport);
        let usb_port_reset = Arc::clone(&self.usb_port_reset);

        let timeout = Duration::from_secs(30);
        let handle = tokio::task::spawn_blocking(move || -> Result<(), ScannerError> {
            let _guard = guard;
            if usb {
                tracing::info!("issuing USB port reset before soft firmware reset");
                usb_port_reset(usb_timeout).map_err(ScannerError::Driver)?;
            }
            let transport = open_transport(usb_timeout, Arc::new(AtomicBool::new(false)))
                .map_err(ScannerError::Driver)?;
            let mut driver = V600Driver::open(transport, EMBEDDED_FIRMWARE).map_err(ScannerError::Driver)?;
            driver.reset().map_err(ScannerError::Driver)?;
            tracing::info!(usb, "scanner reset complete");
            Ok(())
        });

        match tokio::time::timeout(timeout, handle).await {
            Ok(Ok(res)) => res,
            Ok(Err(join_err)) => Err(ScannerError::Driver(format!(
                "scanner reset worker panicked: {join_err}"
            ))),
            Err(_) => Err(ScannerError::TimedOut(timeout)),
        }
    }

    /// Executes a hardware control, inspection, or diagnostic command against the scanner.
    ///
    /// Offline commands (`Capabilities`, `UsbDevices`) run without locking the scanner.
    /// Hardware commands acquire the exclusive device lock and return [`ScannerError::Busy`]
    /// if a scan or preview pass is currently running.
    pub async fn execute_hardware(&self, cmd: HardwareCommand) -> Result<HardwareResponse, ScannerError> {
        match cmd {
            HardwareCommand::Capabilities => {
                return Ok(HardwareResponse::Capabilities(Box::new(hardware_capabilities())));
            }
            HardwareCommand::UsbDevices => {
                let found = discover_v600_devices().map_err(ScannerError::Driver)?;
                let devices = found
                    .into_iter()
                    .map(|d| UsbDeviceInfo {
                        bus_addr: d.bus_addr(),
                        dev_path: d.dev_path,
                        vid: d.vid,
                        pid: d.pid,
                        product: d.product,
                        speed_mbps: d.speed_mbps,
                        accessible: d.accessible,
                    })
                    .collect();
                return Ok(HardwareResponse::UsbDevices { devices });
            }
            _ => {}
        }

        let guard = self
            .lock
            .clone()
            .try_lock_owned()
            .map_err(|_| ScannerError::Busy)?;
        let usb_timeout = self.config.usb_timeout;
        let open_transport = Arc::clone(&self.open_transport);
        let timeout = match &cmd {
            HardwareCommand::LampWarmup {
                wait: true,
                timeout_secs,
            } => Duration::from_secs((*timeout_secs).clamp(1, 300) + 30),
            _ => Duration::from_secs(60),
        };

        let handle = tokio::task::spawn_blocking(move || -> Result<HardwareResponse, ScannerError> {
            let _guard = guard;
            let transport = open_transport(usb_timeout, Arc::new(AtomicBool::new(false)))
                .map_err(ScannerError::Driver)?;
            if requires_raw_open(&cmd) {
                execute_raw_hardware_command(transport, &cmd).map_err(ScannerError::Driver)
            } else {
                let mut driver =
                    V600Driver::open(transport, EMBEDDED_FIRMWARE).map_err(ScannerError::Driver)?;
                execute_hardware_command(&mut driver, &cmd).map_err(ScannerError::Driver)
            }
        });

        match tokio::time::timeout(timeout, handle).await {
            Ok(Ok(res)) => res,
            Ok(Err(join_err)) => Err(ScannerError::Driver(format!(
                "hardware command worker panicked: {join_err}"
            ))),
            Err(_) => Err(ScannerError::TimedOut(timeout)),
        }
    }

    fn spawn_pass(
        &self,
        settings: ScanSettings,
        kind: PassKind,
        archive: Option<Archive>,
    ) -> Result<(ActivePass, PassCompletion), ScannerError> {
        let guard = self
            .lock
            .clone()
            .try_lock_owned()
            .map_err(|_| ScannerError::Busy)?;

        let settings = match kind {
            PassKind::Preview => ScanSettings {
                crops: Crops::whole(settings.source()),
                ..settings
            },
            PassKind::Scan => settings,
        };
        let target_dpi_override = match kind {
            PassKind::Scan => None,
            PassKind::Preview => Some(resolution_dpi(PREVIEW_RESOLUTION)),
        };
        let bounding = settings.crops.bounding_area();
        let (_hw_cfg, out_width, total_lines, _tx_dpi, _ty_dpi) =
            build_hw_scan_config_from_settings(bounding, &settings, target_dpi_override);
        let (pv_w, pv_h) = fit_within_dimensions(out_width, total_lines, PREVIEW_MAX_SIDE);
        let cancel = Arc::new(AtomicBool::new(false));

        let (active, initial_status) = {
            let mut state = self.state.lock().expect("pass state mutex poisoned");
            if state.running.is_some() {
                return Err(ScannerError::Busy);
            }
            let id = state.next_id;
            state.next_id += 1;
            let active = ActivePass {
                id,
                kind,
                area: bounding,
                crops: settings.crops.clone(),
                stage: PassStage::Preparing,
                lines_done: 0,
                total_lines,
                preview_width: pv_w,
                preview_height: pv_h,
            };
            state.running = Some(RunningPass {
                active: active.clone(),
                cancel: Arc::clone(&cancel),
                preview_rgb: Vec::with_capacity((pv_w as usize) * (pv_h as usize) * 3),
                preview_rows_ready: 0,
            });
            (active, state.snapshot())
        };
        let _ = self.status_tx.send(initial_status);

        let targets = match (&kind, &archive) {
            (PassKind::Scan, Some(archive)) => PassTargets::Scan {
                scans_dir: archive.scans_dir().to_path_buf(),
                thumbnails_dir: archive.thumbnails_dir().to_path_buf(),
            },
            _ => PassTargets::Preview,
        };

        let id = active.id;
        let usb_timeout = self.config.usb_timeout;
        let scan_timeout = self.config.scan_timeout;
        let open_transport = Arc::clone(&self.open_transport);
        let previews = Arc::clone(&self.previews);
        let state = Arc::clone(&self.state);
        let status_tx = self.status_tx.clone();
        let updater = PassProgressUpdater {
            id,
            state: Arc::clone(&state),
            cancel: Arc::clone(&cancel),
            status_tx: status_tx.clone(),
            strip_tx: self.strip_tx.clone(),
        };

        let (done_tx, done_rx) = tokio::sync::oneshot::channel();
        tokio::spawn(async move {
            let handle = tokio::task::spawn_blocking(move || {
                let _guard = guard;
                execute_pass_blocking(
                    &settings,
                    target_dpi_override,
                    targets,
                    usb_timeout,
                    &open_transport,
                    updater,
                )
            });

            let result = match tokio::time::timeout(scan_timeout, handle).await {
                Ok(Ok(res)) => res,
                Ok(Err(join_err)) => Err(ScannerError::Driver(format!(
                    "scanner worker panicked: {join_err}"
                ))),
                Err(_) => {
                    cancel.store(true, Ordering::Relaxed);
                    Err(ScannerError::TimedOut(scan_timeout))
                }
            };

            let (reply, outcome, exposure) = match result {
                Ok(PassOutput {
                    names,
                    previews: new_previews,
                    exposure,
                }) => {
                    previews.write().await.push_batch(new_previews);
                    match (names.is_empty(), archive) {
                        (false, Some(archive)) => {
                            let mut scans = Vec::with_capacity(names.len());
                            let mut archive_err = None;
                            for name in &names {
                                match archive.scan(name).await {
                                    Ok(scan) => scans.push(scan),
                                    Err(err) => {
                                        archive_err = Some(err.to_string());
                                        break;
                                    }
                                }
                            }
                            match archive_err {
                                None => (Ok(names), PassOutcome::Scanned { scans }, exposure),
                                Some(message) => (
                                    Err(ScannerError::Driver(message.clone())),
                                    PassOutcome::Failed { message },
                                    exposure,
                                ),
                            }
                        }
                        _ => (Ok(Vec::new()), PassOutcome::Previewed, exposure),
                    }
                }
                Err(ScannerError::Cancelled) => {
                    tracing::info!(pass_id = id, "pass cancelled");
                    (Err(ScannerError::Cancelled), PassOutcome::Cancelled, None)
                }
                Err(err) => {
                    let message = err.to_string();
                    tracing::warn!(pass_id = id, error = %message, "pass failed");
                    (Err(err), PassOutcome::Failed { message }, None)
                }
            };

            let final_status = {
                let mut state = state.lock().expect("pass state mutex poisoned");
                if state.running.as_ref().is_some_and(|r| r.active.id == id) {
                    state.running = None;
                }
                state.last = Some(FinishedPass {
                    id,
                    kind,
                    outcome,
                    exposure,
                });
                state.snapshot()
            };
            let _ = status_tx.send(final_status);

            let _ = done_tx.send(reply);
        });

        Ok((active, done_rx))
    }
}

struct CropScanOutput {
    img_guard: TempFileGuard,
    thumb_guard: TempFileGuard,
    encoder: RotatingScanEncoder,
    thumb_resizer: StreamingRgbResizer,
}

struct CropStage {
    crop: Crop,
    rect: CropPixelRect,
    preview_resizer: Option<StreamingRgbResizer>,
    scan_out: Option<CropScanOutput>,
}

struct PassOutput {
    names: Vec<ScanName>,
    previews: Vec<(ScanArea, Vec<u8>)>,
    exposure: Option<ExposureSnapshot>,
}

fn execute_pass_blocking(
    settings: &ScanSettings,
    target_dpi_override: Option<u32>,
    targets: PassTargets,
    usb_timeout: Duration,
    open_transport: &TransportOpener,
    updater: PassProgressUpdater,
) -> Result<PassOutput, ScannerError> {
    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }

    let now = Utc::now();
    let bounding = settings.crops.bounding_area();
    let (hw_cfg, out_width, out_height, target_x_dpi, target_y_dpi) =
        build_hw_scan_config_from_settings(bounding, settings, target_dpi_override);
    let is_single = settings.crops.len() == 1;
    let bpp =
        encoded_bytes_per_pixel_advanced(settings.mode, settings.depth, settings.advanced.dropout_channel);

    let color = ColorProcessor::new(
        bounding.source(),
        settings.gamma_correction,
        settings.color_correction,
        settings.color_space,
    )
    .map_err(ScannerError::Driver)?;

    tracing::info!(
        source = %bounding.source(),
        hw_source = ?hw_cfg.source,
        crops = settings.crops.len(),
        dpi = %format!("{target_x_dpi}x{target_y_dpi}"),
        hw_dpi = %format!("{}x{}", hw_cfg.x_dpi, hw_cfg.y_dpi),
        size = %format!("{out_width}x{out_height}"),
        mode = %settings.mode,
        depth = %settings.depth,
        format = %settings.format,
        gamma = %settings.gamma_correction,
        color_correction = %settings.color_correction,
        color_space = %settings.color_space,
        "starting native V600 scan"
    );

    let transport = open_transport(usb_timeout, Arc::clone(&updater.cancel)).map_err(|err| {
        if updater.is_cancelled() {
            ScannerError::Cancelled
        } else {
            ScannerError::Driver(err)
        }
    })?;
    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }
    let mut driver = V600Driver::open(transport, EMBEDDED_FIRMWARE).map_err(|err| {
        if updater.is_cancelled() {
            ScannerError::Cancelled
        } else {
            ScannerError::Driver(err)
        }
    })?;
    let mut session = driver
        .start_scan_with_hooks(
            &hw_cfg,
            |stage| {
                updater.set_stage(match stage {
                    ScanSetupStage::Preparing => PassStage::Preparing,
                    ScanSetupStage::WarmingUp => PassStage::WarmingUp,
                    ScanSetupStage::Calibrating => PassStage::Calibrating,
                });
            },
            || updater.is_cancelled(),
        )
        .map_err(|err| {
            if updater.is_cancelled() {
                ScannerError::Cancelled
            } else {
                ScannerError::Driver(err)
            }
        })?;

    if updater.is_cancelled() {
        let _ = session.cancel();
        return Err(ScannerError::Cancelled);
    }

    let exposure = Some(exposure_snapshot(session.exposure_summary()));
    updater.set_stage(PassStage::Scanning);

    let rotated_crop_count = settings
        .crops
        .iter()
        .filter(|c| c.rotation != epson_v600::scanner::Rotation::Deg0)
        .count()
        .max(1);
    let per_crop_rotate_mem = ROTATE_IN_MEMORY_LIMIT / rotated_crop_count;

    if let PassTargets::Scan {
        scans_dir,
        thumbnails_dir,
    } = &targets
    {
        fs::create_dir_all(scans_dir)?;
        fs::create_dir_all(thumbnails_dir)?;
    }

    // Prepare per-crop pixel slices, staged encoders, thumbnails, and per-crop preview resizers.
    let mut crop_stages = Vec::with_capacity(settings.crops.len());
    for &crop in settings.crops.iter() {
        let rect = crop_pixel_rect_xy(
            bounding,
            crop.area,
            target_x_dpi,
            target_y_dpi,
            out_width,
            out_height,
            is_single,
        );
        let preview_resizer = if is_single {
            None
        } else {
            Some(StreamingRgbResizer::fit_within(
                rect.width,
                rect.height,
                PREVIEW_MAX_SIDE,
            ))
        };
        let scan_out = match &targets {
            PassTargets::Scan {
                scans_dir,
                thumbnails_dir,
            } => {
                let img_guard = staging_file(&scans_dir.join(".staging"), "scan")?;
                let thumb_guard = staging_file(&thumbnails_dir.join(".staging"), "thumb")?;
                let img_file = File::create(img_guard.path())?;
                let (out_rot_w, out_rot_h) = rotated_dimensions(rect.width, rect.height, crop.rotation);
                let (rot_x_dpi, rot_y_dpi) = if crop.rotation.swaps_axes() {
                    (target_y_dpi, target_x_dpi)
                } else {
                    (target_x_dpi, target_y_dpi)
                };
                let encoder = ScanFileEncoder::new_xy(
                    img_file,
                    settings,
                    out_rot_w,
                    out_rot_h,
                    rot_x_dpi,
                    rot_y_dpi,
                    now,
                    color.output_icc(),
                )
                .map_err(ScannerError::Driver)?;
                let raw_temp_path = scans_dir.join(".staging").join(format!(
                    ".rot-{}-{}.tmp",
                    std::process::id(),
                    TEMP_SEQ.fetch_add(1, Ordering::Relaxed)
                ));
                let encoder = RotatingScanEncoder::with_memory_limit(
                    encoder,
                    rect.width,
                    rect.height,
                    bpp,
                    crop.rotation,
                    Some(raw_temp_path),
                    per_crop_rotate_mem,
                )
                .map_err(ScannerError::Driver)?;
                let thumb_resizer =
                    StreamingRgbResizer::fit_within(rect.width, rect.height, THUMBNAIL_MAX_SIDE);
                Some(CropScanOutput {
                    img_guard,
                    thumb_guard,
                    encoder,
                    thumb_resizer,
                })
            }
            PassTargets::Preview => None,
        };
        crop_stages.push(CropStage {
            crop,
            rect,
            preview_resizer,
            scan_out,
        });
    }

    let (pv_w, pv_h) = fit_within_dimensions(out_width, out_height, PREVIEW_MAX_SIDE);
    let mut preview_resizer = StreamingRgbResizer::new(out_width, out_height, pv_w, pv_h);
    let horizontal = HorizontalResampler::new(hw_cfg.width, out_width);
    let mut vertical = VerticalResampler::new(hw_cfg.height, out_height);

    let mut raw_u16 = Vec::with_capacity(hw_cfg.width as usize * 3);
    let mut icc_scratch = Vec::with_capacity(hw_cfg.width as usize * 3);
    let mut horiz_u16 = Vec::with_capacity(out_width as usize * 3);
    let mut row_bytes = Vec::new();
    let mut row_rgb8 = Vec::with_capacity(out_width as usize * 3);

    let mut hw_y: u32 = 0;
    let mut last_progress_at: Option<Instant> = None;
    let mut last_strip_at: Option<Instant> = None;
    let mut last_strip_y: u32 = 0;

    loop {
        if updater.is_cancelled() {
            let _ = session.cancel();
            return Err(ScannerError::Cancelled);
        }
        let Some(raw_line) = session.next_line().map_err(|err| {
            if updater.is_cancelled() {
                ScannerError::Cancelled
            } else {
                ScannerError::Driver(err)
            }
        })?
        else {
            break;
        };
        if updater.is_cancelled() {
            let _ = session.cancel();
            return Err(ScannerError::Cancelled);
        }

        unpack_hw_line_to_u16(&raw_line, hw_cfg.bit_depth, &mut raw_u16);
        color
            .process_rgb16(&mut raw_u16, &mut icc_scratch)
            .map_err(ScannerError::Driver)?;

        let row_for_vert: &[u16] = if horizontal.is_identity() {
            &raw_u16
        } else {
            horizontal.resample_rgb16(&raw_u16, &mut horiz_u16);
            &horiz_u16
        };

        vertical.push_row(hw_y, row_for_vert, |out_y, rgb16| -> Result<(), ScannerError> {
            encode_mode_depth_advanced(
                rgb16,
                settings.mode,
                settings.depth,
                settings.advanced.dropout_channel,
                settings.advanced.binary_threshold,
                &mut row_bytes,
                &mut row_rgb8,
            );
            preview_resizer.push_rgb8_row(out_y, &row_rgb8);

            for stage in &mut crop_stages {
                let r = stage.rect;
                if out_y < r.y || out_y >= r.y + r.height {
                    continue;
                }
                let local_y = out_y - r.y;
                let rgb_start = r.x as usize * 3;
                let rgb_end = (r.x + r.width) as usize * 3;
                let rgb_slice = &row_rgb8[rgb_start..rgb_end];

                if let Some(crop_pv) = &mut stage.preview_resizer {
                    crop_pv.push_rgb8_row(local_y, rgb_slice);
                }
                if let Some(scan_out) = &mut stage.scan_out {
                    scan_out.thumb_resizer.push_rgb8_row(local_y, rgb_slice);
                    let enc_start = r.x as usize * bpp;
                    let enc_end = (r.x + r.width) as usize * bpp;
                    scan_out
                        .encoder
                        .write_row(&row_bytes[enc_start..enc_end])
                        .map_err(ScannerError::Driver)?;
                }
            }

            let lines_done = out_y + 1;
            let finished_lines = lines_done >= out_height;
            if finished_lines || last_progress_at.is_none_or(|t| t.elapsed() >= PROGRESS_UPDATE_INTERVAL) {
                updater.set_lines_done(lines_done);
                last_progress_at = Some(Instant::now());
            }

            let ready_rows = preview_resizer.ready_rows(lines_done);
            if ready_rows > last_strip_y
                && (finished_lines || last_strip_at.is_none_or(|t| t.elapsed() >= PROGRESSIVE_STRIP_INTERVAL))
            {
                let strip_h = ready_rows - last_strip_y;
                let strip_rgb = preview_resizer.snapshot_row_range_rgb8(last_strip_y, ready_rows);
                let mut jpeg = Vec::new();
                if encode_jpeg_to_writer(
                    &mut jpeg,
                    &strip_rgb,
                    JpegOptions {
                        width: pv_w,
                        height: strip_h,
                        channels: 3,
                        quality: 75,
                        dpi: None,
                        icc_profile: None,
                    },
                )
                .is_ok()
                {
                    updater.publish_strip(last_strip_y, strip_h, pv_w, pv_h, &strip_rgb, jpeg);
                    last_strip_y = ready_rows;
                    last_strip_at = Some(Instant::now());
                }
            }
            Ok(())
        })?;
        hw_y += 1;
    }

    // Release the USB device as soon as pixel streaming ends.
    drop(session);
    drop(driver);

    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }

    updater.set_lines_done(out_height);
    updater.set_stage(PassStage::Saving);

    // Encode stored preview JPEGs (one per crop; for a single crop reuse the bounding-box resizer).
    let mut stored_previews = Vec::with_capacity(crop_stages.len());
    if is_single {
        let preview_rgb = preview_resizer.finish_rgb8();
        let mut preview_jpeg = Vec::new();
        encode_jpeg_to_writer(
            &mut preview_jpeg,
            &preview_rgb,
            JpegOptions {
                width: pv_w,
                height: pv_h,
                channels: 3,
                quality: 85,
                dpi: None,
                icc_profile: color.output_icc(),
            },
        )
        .map_err(ScannerError::Driver)?;
        stored_previews.push((crop_stages[0].crop.area, preview_jpeg));
    } else {
        drop(preview_resizer);
        for stage in &mut crop_stages {
            if updater.is_cancelled() {
                return Err(ScannerError::Cancelled);
            }
            let crop_pv = stage
                .preview_resizer
                .take()
                .expect("multi-crop stage always has a preview resizer");
            let cw = crop_pv.dst_width();
            let ch = crop_pv.dst_height();
            let crop_rgb = crop_pv.finish_rgb8();
            let mut jpeg = Vec::new();
            encode_jpeg_to_writer(
                &mut jpeg,
                &crop_rgb,
                JpegOptions {
                    width: cw,
                    height: ch,
                    channels: 3,
                    quality: 85,
                    dpi: None,
                    icc_profile: color.output_icc(),
                },
            )
            .map_err(ScannerError::Driver)?;
            stored_previews.push((stage.crop.area, jpeg));
        }
    }

    // Finish and commit all archive scans + thumbnails if this was a scan pass.
    if let PassTargets::Scan {
        scans_dir,
        thumbnails_dir,
    } = targets
    {
        let mut ready_to_commit = Vec::with_capacity(crop_stages.len());
        for stage in crop_stages {
            if updater.is_cancelled() {
                return Err(ScannerError::Cancelled);
            }
            let scan_out = stage
                .scan_out
                .expect("scan pass always prepares scan output per crop");
            let completed = scan_out
                .encoder
                .finish(|| updater.is_cancelled())
                .map_err(ScannerError::Driver)?;
            if !completed {
                return Err(ScannerError::Cancelled);
            }

            let tw = scan_out.thumb_resizer.dst_width();
            let th = scan_out.thumb_resizer.dst_height();
            let thumb_rgb = scan_out.thumb_resizer.finish_rgb8();
            let (rot_tw, rot_th, rot_thumb_rgb) = rotate_pixels(&thumb_rgb, tw, th, 3, stage.crop.rotation);
            {
                let thumb_file = File::create(scan_out.thumb_guard.path())?;
                encode_jpeg_to_writer(
                    thumb_file,
                    &rot_thumb_rgb,
                    JpegOptions {
                        width: rot_tw,
                        height: rot_th,
                        channels: 3,
                        quality: 85,
                        dpi: None,
                        icc_profile: color.output_icc(),
                    },
                )
                .map_err(ScannerError::Driver)?;
            }
            ready_to_commit.push((scan_out.img_guard, scan_out.thumb_guard));
        }

        if updater.is_cancelled() {
            return Err(ScannerError::Cancelled);
        }

        let names = pick_unique_scan_names(
            &scans_dir,
            now,
            format_extension_for_settings(settings),
            ready_to_commit.len(),
        )?;
        for (name, (img_guard, thumb_guard)) in names.iter().zip(ready_to_commit) {
            thumb_guard.commit(&thumbnails_dir.join(name.as_str()))?;
            img_guard.commit(&scans_dir.join(name.as_str()))?;
            tracing::info!(scan = %name, "saved native scan and thumbnail");
        }
        return Ok(PassOutput {
            names,
            previews: stored_previews,
            exposure,
        });
    }

    tracing::info!(previews = stored_previews.len(), "updated in-memory previews");
    Ok(PassOutput {
        names: Vec::new(),
        previews: stored_previews,
        exposure,
    })
}

/// Chunked `std::io::Write` adapter forwarding bytes over a bounded tokio `mpsc` channel.
/// Sets `cancel` if the downstream HTTP receiver disconnects.
struct ChannelWriter {
    tx: tokio::sync::mpsc::Sender<Result<Vec<u8>, String>>,
    cancel: Arc<AtomicBool>,
    buf: Vec<u8>,
}

const STREAM_CHUNK_SIZE: usize = 64 * 1024;

impl ChannelWriter {
    fn new(tx: tokio::sync::mpsc::Sender<Result<Vec<u8>, String>>, cancel: Arc<AtomicBool>) -> Self {
        Self {
            tx,
            cancel,
            buf: Vec::with_capacity(STREAM_CHUNK_SIZE),
        }
    }

    fn flush_buf(&mut self) -> io::Result<()> {
        if self.buf.is_empty() {
            return Ok(());
        }
        let chunk = std::mem::replace(&mut self.buf, Vec::with_capacity(STREAM_CHUNK_SIZE));
        self.tx.blocking_send(Ok(chunk)).map_err(|_| {
            self.cancel.store(true, Ordering::Relaxed);
            io::Error::new(io::ErrorKind::BrokenPipe, "stream receiver disconnected")
        })
    }
}

impl Write for ChannelWriter {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let mut remaining = data;
        while !remaining.is_empty() {
            let space = STREAM_CHUNK_SIZE - self.buf.len();
            let take = remaining.len().min(space);
            self.buf.extend_from_slice(&remaining[..take]);
            remaining = &remaining[take..];
            if self.buf.len() >= STREAM_CHUNK_SIZE {
                self.flush_buf()?;
            }
        }
        Ok(data.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.flush_buf()
    }
}

impl Drop for ChannelWriter {
    fn drop(&mut self) {
        if !self.cancel.load(Ordering::Relaxed) {
            let _ = self.flush_buf();
        }
    }
}

/// Tees writes to the live HTTP stream and an optional staging archive file.
struct TeeWriter {
    stream: ChannelWriter,
    file: Option<io::BufWriter<File>>,
}

impl Write for TeeWriter {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.stream.write_all(buf)?;
        if let Some(file) = &mut self.file {
            file.write_all(buf)?;
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.stream.flush()?;
        if let Some(file) = &mut self.file {
            file.flush()?;
        }
        Ok(())
    }
}

enum StreamImageEncoder {
    Png(StreamingImageWriter<TeeWriter>),
    Jpeg {
        writer: TeeWriter,
        width: u32,
        height: u32,
        channels: u8,
        input_depth: Depth,
        dpi: u32,
        quality: u8,
        icc_profile: Option<&'static [u8]>,
        pixels8: Vec<u8>,
    },
    Pdf {
        writer: TeeWriter,
        width: u32,
        height: u32,
        channels: u8,
        input_depth: Depth,
        x_dpi: u32,
        y_dpi: u32,
        quality: u8,
        icc_profile: Option<&'static [u8]>,
        pixels8: Vec<u8>,
    },
}

impl StreamImageEncoder {
    #[allow(clippy::too_many_arguments)]
    fn new(
        writer: TeeWriter,
        format: StreamFormat,
        mode: Mode,
        depth: Depth,
        width: u32,
        height: u32,
        x_dpi: u32,
        y_dpi: u32,
        now: DateTime<Utc>,
        icc_profile: Option<&'static [u8]>,
    ) -> Result<Self, String> {
        let channels = match mode {
            Mode::Color => 3,
            Mode::Gray | Mode::Binary => 1,
        };
        match format {
            StreamFormat::Png => {
                let bit_depth = match depth {
                    Depth::Bits8 => 8,
                    Depth::Bits16 => 16,
                };
                let spec = ImageSpec {
                    width,
                    height,
                    channels,
                    bit_depth,
                    x_dpi,
                    y_dpi,
                };
                let date_time = now.format("%Y:%m:%d %H:%M:%S").to_string();
                let meta = ImageMetadata {
                    make: Some("Epson"),
                    model: Some("Perfection V600 Photo"),
                    software: Some("Epson V600 Scanner Appliance"),
                    date_time: Some(&date_time),
                    icc_profile,
                };
                Ok(Self::Png(StreamingImageWriter::new_with_metadata(
                    ImageFormat::Png,
                    writer,
                    spec,
                    meta,
                )?))
            }
            StreamFormat::Jpeg { quality } => {
                let _ =
                    u16::try_from(width).map_err(|_| format!("JPEG width {width} exceeds maximum 65535"))?;
                let _ = u16::try_from(height)
                    .map_err(|_| format!("JPEG height {height} exceeds maximum 65535"))?;
                let cap = (width as usize)
                    .saturating_mul(height as usize)
                    .saturating_mul(channels as usize);
                Ok(Self::Jpeg {
                    writer,
                    width,
                    height,
                    channels,
                    input_depth: depth,
                    dpi: x_dpi.min(y_dpi),
                    quality,
                    icc_profile,
                    pixels8: Vec::with_capacity(cap),
                })
            }
            StreamFormat::Pdf { quality } => {
                let _ = u16::try_from(width)
                    .map_err(|_| format!("PDF JPEG width {width} exceeds maximum 65535"))?;
                let _ = u16::try_from(height)
                    .map_err(|_| format!("PDF JPEG height {height} exceeds maximum 65535"))?;
                let cap = (width as usize)
                    .saturating_mul(height as usize)
                    .saturating_mul(channels as usize);
                Ok(Self::Pdf {
                    writer,
                    width,
                    height,
                    channels,
                    input_depth: depth,
                    x_dpi,
                    y_dpi,
                    quality,
                    icc_profile,
                    pixels8: Vec::with_capacity(cap),
                })
            }
        }
    }

    fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        match self {
            Self::Png(w) => w.write_row(row),
            Self::Jpeg {
                input_depth, pixels8, ..
            }
            | Self::Pdf {
                input_depth, pixels8, ..
            } => {
                match input_depth {
                    Depth::Bits8 => pixels8.extend_from_slice(row),
                    Depth::Bits16 => {
                        for pair in row.as_chunks::<2>().0 {
                            pixels8.push(pair[1]);
                        }
                    }
                }
                Ok(())
            }
        }
    }

    fn finish(self) -> Result<(), String> {
        match self {
            Self::Png(w) => w.finish(),
            Self::Jpeg {
                mut writer,
                width,
                height,
                channels,
                dpi,
                quality,
                icc_profile,
                pixels8,
                ..
            } => {
                encode_jpeg_to_writer(
                    &mut writer,
                    &pixels8,
                    JpegOptions {
                        width,
                        height,
                        channels,
                        quality,
                        dpi: u16::try_from(dpi).ok(),
                        icc_profile,
                    },
                )?;
                writer
                    .flush()
                    .map_err(|e| format!("failed to flush JPEG stream: {e}"))
            }
            Self::Pdf {
                mut writer,
                width,
                height,
                channels,
                x_dpi,
                y_dpi,
                quality,
                icc_profile,
                pixels8,
                ..
            } => {
                let mut jpeg = Vec::new();
                encode_jpeg_to_writer(
                    &mut jpeg,
                    &pixels8,
                    JpegOptions {
                        width,
                        height,
                        channels,
                        quality,
                        dpi: u16::try_from(x_dpi.min(y_dpi)).ok(),
                        icc_profile,
                    },
                )?;
                encode_jpeg_pdf_to_writer(&mut writer, &jpeg, width, height, channels, x_dpi, y_dpi)?;
                writer
                    .flush()
                    .map_err(|e| format!("failed to flush PDF stream: {e}"))
            }
        }
    }
}

fn execute_stream_pass_blocking(
    req: &StreamScanRequest,
    usb_timeout: Duration,
    open_transport: &TransportOpener,
    updater: PassProgressUpdater,
    chunks_tx: tokio::sync::mpsc::Sender<Result<Vec<u8>, String>>,
) -> Result<PassOutput, ScannerError> {
    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }

    let now = Utc::now();
    let (hw_cfg, out_width, out_height) = build_hw_scan_config_xy(req.area, req.x_dpi, req.y_dpi);
    let color = ColorProcessor::new(
        req.area.source(),
        req.gamma_correction,
        req.color_correction,
        req.color_space,
    )
    .map_err(ScannerError::Driver)?;

    tracing::info!(
        source = %req.area.source(),
        target_dpi = %format!("{}x{}", req.x_dpi, req.y_dpi),
        hw_dpi = %format!("{}x{}", hw_cfg.x_dpi, hw_cfg.y_dpi),
        size = %format!("{out_width}x{out_height}"),
        mode = %req.mode,
        depth = %req.depth,
        mime = req.format.mime_type(),
        "starting native V600 streaming scan"
    );

    let transport = open_transport(usb_timeout, Arc::clone(&updater.cancel)).map_err(|err| {
        if updater.is_cancelled() {
            ScannerError::Cancelled
        } else {
            ScannerError::Driver(err)
        }
    })?;
    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }
    let mut driver = V600Driver::open(transport, EMBEDDED_FIRMWARE).map_err(|err| {
        if updater.is_cancelled() {
            ScannerError::Cancelled
        } else {
            ScannerError::Driver(err)
        }
    })?;
    let mut session = driver
        .start_scan_with_hooks(
            &hw_cfg,
            |stage| {
                updater.set_stage(match stage {
                    ScanSetupStage::Preparing => PassStage::Preparing,
                    ScanSetupStage::WarmingUp => PassStage::WarmingUp,
                    ScanSetupStage::Calibrating => PassStage::Calibrating,
                });
            },
            || updater.is_cancelled(),
        )
        .map_err(|err| {
            if updater.is_cancelled() {
                ScannerError::Cancelled
            } else {
                ScannerError::Driver(err)
            }
        })?;

    if updater.is_cancelled() {
        let _ = session.cancel();
        return Err(ScannerError::Cancelled);
    }

    updater.set_stage(PassStage::Scanning);

    let archive_staging = if let Some(archive) = &req.archive {
        fs::create_dir_all(archive.scans_dir())?;
        fs::create_dir_all(archive.thumbnails_dir())?;
        let img_guard = staging_file(&archive.scans_dir().join(".staging"), "airscan")?;
        let thumb_guard = staging_file(&archive.thumbnails_dir().join(".staging"), "thumb")?;
        let img_file = File::create(img_guard.path())?;
        Some((
            archive.clone(),
            img_guard,
            thumb_guard,
            io::BufWriter::with_capacity(256 * 1024, img_file),
            StreamingRgbResizer::fit_within(out_width, out_height, THUMBNAIL_MAX_SIDE),
        ))
    } else {
        None
    };

    let (archive_info, tee_file, mut thumb_resizer) = match archive_staging {
        Some((archive, img_guard, thumb_guard, file, thumb)) => {
            (Some((archive, img_guard, thumb_guard)), Some(file), Some(thumb))
        }
        None => (None, None, None),
    };

    let tee = TeeWriter {
        stream: ChannelWriter::new(chunks_tx, Arc::clone(&updater.cancel)),
        file: tee_file,
    };

    let mut encoder = StreamImageEncoder::new(
        tee,
        req.format,
        req.mode,
        req.depth,
        out_width,
        out_height,
        req.x_dpi,
        req.y_dpi,
        now,
        color.output_icc(),
    )
    .map_err(ScannerError::Driver)?;

    let (pv_w, pv_h) = fit_within_dimensions(out_width, out_height, PREVIEW_MAX_SIDE);
    let mut preview_resizer = StreamingRgbResizer::new(out_width, out_height, pv_w, pv_h);
    let horizontal = HorizontalResampler::new(hw_cfg.width, out_width);
    let mut vertical = VerticalResampler::new(hw_cfg.height, out_height);

    let mut raw_u16 = Vec::with_capacity(hw_cfg.width as usize * 3);
    let mut icc_scratch = Vec::with_capacity(hw_cfg.width as usize * 3);
    let mut horiz_u16 = Vec::with_capacity(out_width as usize * 3);
    let mut row_bytes = Vec::new();
    let mut row_rgb8 = Vec::with_capacity(out_width as usize * 3);

    let mut hw_y: u32 = 0;
    let mut last_progress_at: Option<Instant> = None;
    let mut last_strip_at: Option<Instant> = None;
    let mut last_strip_y: u32 = 0;

    loop {
        if updater.is_cancelled() {
            let _ = session.cancel();
            return Err(ScannerError::Cancelled);
        }
        let Some(raw_line) = session.next_line().map_err(|err| {
            if updater.is_cancelled() {
                ScannerError::Cancelled
            } else {
                ScannerError::Driver(err)
            }
        })?
        else {
            break;
        };
        if updater.is_cancelled() {
            let _ = session.cancel();
            return Err(ScannerError::Cancelled);
        }

        unpack_u16_le(&raw_line, &mut raw_u16);
        color
            .process_rgb16(&mut raw_u16, &mut icc_scratch)
            .map_err(ScannerError::Driver)?;

        let row_for_vertical: &[u16] = if horizontal.is_identity() {
            &raw_u16
        } else {
            horizontal.resample_rgb16(&raw_u16, &mut horiz_u16);
            &horiz_u16
        };

        vertical.push_row(
            hw_y,
            row_for_vertical,
            |out_y, rgb16| -> Result<(), ScannerError> {
                encode_mode_and_depth(rgb16, req.mode, req.depth, &mut row_bytes, &mut row_rgb8);
                preview_resizer.push_rgb8_row(out_y, &row_rgb8);
                if let Some(thumb) = &mut thumb_resizer {
                    thumb.push_rgb8_row(out_y, &row_rgb8);
                }
                encoder.write_row(&row_bytes).map_err(|err| {
                    if updater.is_cancelled() {
                        ScannerError::Cancelled
                    } else {
                        ScannerError::Driver(err)
                    }
                })?;

                let lines_done = out_y + 1;
                let finished_lines = lines_done >= out_height;
                if finished_lines || last_progress_at.is_none_or(|t| t.elapsed() >= PROGRESS_UPDATE_INTERVAL)
                {
                    updater.set_lines_done(lines_done);
                    last_progress_at = Some(Instant::now());
                }

                let ready_rows = preview_resizer.ready_rows(lines_done);
                if ready_rows > last_strip_y
                    && (finished_lines
                        || last_strip_at.is_none_or(|t| t.elapsed() >= PROGRESSIVE_STRIP_INTERVAL))
                {
                    let strip_h = ready_rows - last_strip_y;
                    let strip_rgb = preview_resizer.snapshot_row_range_rgb8(last_strip_y, ready_rows);
                    let mut jpeg = Vec::new();
                    if encode_jpeg_to_writer(
                        &mut jpeg,
                        &strip_rgb,
                        JpegOptions {
                            width: pv_w,
                            height: strip_h,
                            channels: 3,
                            quality: 75,
                            dpi: None,
                            icc_profile: None,
                        },
                    )
                    .is_ok()
                    {
                        updater.publish_strip(last_strip_y, strip_h, pv_w, pv_h, &strip_rgb, jpeg);
                        last_strip_y = ready_rows;
                        last_strip_at = Some(Instant::now());
                    }
                }
                Ok(())
            },
        )?;
        hw_y += 1;
    }

    drop(session);
    drop(driver);

    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }

    updater.set_lines_done(out_height);
    updater.set_stage(PassStage::Saving);

    encoder.finish().map_err(|err| {
        if updater.is_cancelled() {
            ScannerError::Cancelled
        } else {
            ScannerError::Driver(err)
        }
    })?;

    let preview_rgb = preview_resizer.finish_rgb8();
    let mut preview_jpeg = Vec::new();
    encode_jpeg_to_writer(
        &mut preview_jpeg,
        &preview_rgb,
        JpegOptions {
            width: pv_w,
            height: pv_h,
            channels: 3,
            quality: 85,
            dpi: None,
            icc_profile: color.output_icc(),
        },
    )
    .map_err(ScannerError::Driver)?;
    let stored_previews = vec![(req.area, preview_jpeg)];

    let mut names = Vec::new();
    if let (Some((archive, img_guard, thumb_guard)), Some(thumb)) = (archive_info, thumb_resizer) {
        let tw = thumb.dst_width();
        let th = thumb.dst_height();
        let thumb_rgb = thumb.finish_rgb8();
        {
            let thumb_file = File::create(thumb_guard.path())?;
            encode_jpeg_to_writer(
                thumb_file,
                &thumb_rgb,
                JpegOptions {
                    width: tw,
                    height: th,
                    channels: 3,
                    quality: 85,
                    dpi: None,
                    icc_profile: color.output_icc(),
                },
            )
            .map_err(ScannerError::Driver)?;
        }
        names = pick_unique_scan_names(archive.scans_dir(), now, req.format.extension(), 1)?;
        thumb_guard.commit(&archive.thumbnails_dir().join(names[0].as_str()))?;
        img_guard.commit(&archive.scans_dir().join(names[0].as_str()))?;
        tracing::info!(scan = %names[0], "archived AirScan scan and thumbnail");
    }

    Ok(PassOutput {
        names,
        previews: stored_previews,
        exposure: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use epson_v600::scanner::{
        ColorCorrection, ColorSpace, Crops, Depth, Format, GammaCorrection, Mode, Resolution, Rotation,
        ScanArea, Source,
    };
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

    fn mock_scanner(cold_boot: bool, tpu: bool) -> Scanner {
        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let config = ScannerConfig {
            device: None,
            usb_timeout: Duration::from_secs(30),
            scan_timeout: Duration::from_secs(30),
        };
        let opener: TransportOpener = Arc::new(move |_timeout, _cancel| {
            let mut sc = ScanScenario::default_fbf("server_test", 200, 64, 64);
            sc.cold_boot = cold_boot;
            sc.tpu_attached = tpu;
            let vdev = VirtualV600::from_scenario(&sc);
            Ok(Box::new(MockTransport(vdev)) as Box<dyn UsbTransport>)
        });
        Scanner::with_transport(config, opener)
    }

    fn test_archive(dir: &tempfile::TempDir) -> Archive {
        let scans = dir.path().join("scans");
        let thumbnails = dir.path().join("thumbnails");
        fs::create_dir_all(&scans).unwrap();
        fs::create_dir_all(&thumbnails).unwrap();
        Archive::new(scans, thumbnails)
    }

    #[tokio::test]
    async fn native_flatbed_scan_with_icc_writes_archive_thumbnail_and_preview() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(true, true);
        let area = ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 10.0, 8.0);
        let settings = ScanSettings {
            crops: Crops::single(Crop::new(area, Rotation::Deg0)),
            mode: Mode::Color,
            depth: Depth::Bits16,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            ..ScanSettings::default()
        };

        let names = scanner.scan(&settings, &archive).await.unwrap();
        assert_eq!(names.len(), 1);
        let name = &names[0];
        assert!(name.as_str().ends_with(".tif"));

        let scan_bytes = fs::read(archive.scans_dir().join(name.as_str())).unwrap();
        assert_eq!(&scan_bytes[0..4], b"II\x2a\x00");
        assert!(scan_bytes.windows(2).any(|w| w == 34675u16.to_le_bytes()));

        let thumb_bytes = archive.thumbnail(name).await.unwrap();
        assert_eq!(&thumb_bytes[0..2], &[0xFF, 0xD8]);
        assert!(thumb_bytes.windows(12).any(|w| w == b"ICC_PROFILE\0"));

        let preview = scanner.preview_image().await.unwrap();
        assert_eq!(preview.area, area);
        assert_eq!(&preview.jpeg[0..2], &[0xFF, 0xD8]);

        // Staging directories must not appear as scans in the archive.
        let listed = archive.scans().await.unwrap();
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].name, *name);
    }

    #[tokio::test]
    async fn native_scan_supports_png_jpeg_jxl_ppm_and_binary() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(false, true);

        let cases = [
            (
                Format::Png,
                Mode::Color,
                Depth::Bits8,
                ColorSpace::SrgbIec61966,
                ".png",
            ),
            (
                Format::Jpeg,
                Mode::Color,
                Depth::Bits8,
                ColorSpace::AdobeRgb1998,
                ".jpg",
            ),
            (
                Format::JpegXl,
                Mode::Color,
                Depth::Bits16,
                ColorSpace::EpsonSrgb,
                ".jxl",
            ),
            (Format::Ppm, Mode::Gray, Depth::Bits16, ColorSpace::None, ".ppm"),
            (Format::Tiff, Mode::Binary, Depth::Bits8, ColorSpace::None, ".tif"),
        ];

        for (format, mode, depth, color_space, ext) in cases {
            let settings = ScanSettings {
                crops: Crops::single(Crop::new(
                    ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 6.0, 4.0),
                    Rotation::Deg0,
                )),
                mode,
                depth,
                resolution: Resolution::Dpi200,
                format,
                gamma_correction: GammaCorrection::Gamma2_2,
                color_correction: ColorCorrection::Yes,
                color_space,
                ..ScanSettings::default()
            };
            let names = scanner.scan(&settings, &archive).await.unwrap();
            assert_eq!(names.len(), 1);
            let name = &names[0];
            assert!(name.as_str().ends_with(ext), "expected {ext}, got {name}");
            let data = fs::read(archive.scans_dir().join(name.as_str())).unwrap();
            assert!(!data.is_empty());
        }
        assert_eq!(archive.scans().await.unwrap().len(), cases.len());
    }

    #[tokio::test]
    async fn tpu_preview_at_200dpi_resamples_from_240dpi_and_keeps_no_scan() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(false, true);
        let area = ScanArea::clamped(Source::TransparencyUnit, 2.0, 4.0, 12.0, 10.0);
        let settings = ScanSettings {
            crops: Crops::single(Crop::new(area, Rotation::Deg0)),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi400,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::AdobeRgb1998,
            ..ScanSettings::default()
        };

        scanner.preview(&settings).await.unwrap();

        assert!(archive.scans().await.unwrap().is_empty());
        let preview = scanner.preview_image().await.unwrap();
        assert_eq!(preview.area, ScanArea::whole(Source::TransparencyUnit));
        assert_eq!(&preview.jpeg[0..2], &[0xFF, 0xD8]);
        assert!(preview.jpeg.windows(12).any(|w| w == b"ICC_PROFILE\0"));
    }

    #[tokio::test]
    async fn preview_is_kept_in_memory_until_cleared() {
        let scanner = mock_scanner(false, true);
        assert_eq!(scanner.preview_image().await, None);

        let settings = ScanSettings {
            crops: Crops::single(Crop::new(
                ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 10.0, 8.0),
                Rotation::Deg0,
            )),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            ..ScanSettings::default()
        };
        scanner.preview(&settings).await.unwrap();
        assert!(scanner.preview_image().await.is_some());

        scanner.clear_preview().await;
        scanner.clear_preview().await;
        assert_eq!(scanner.preview_image().await, None);
    }

    /// Releases a boolean gate on drop so test panics never leave a worker thread blocked.
    struct ReleaseOnDrop(Arc<AtomicBool>);
    impl Drop for ReleaseOnDrop {
        fn drop(&mut self) {
            self.0.store(true, Ordering::SeqCst);
        }
    }

    /// Transport wrapper that gently paces post-`1E 47` bulk reads and pauses when `pause_now`
    /// is raised, allowing deterministic mid-scan assertions and cancellation testing.
    struct GatedTransport {
        inner: VirtualV600,
        scan_started: bool,
        paused: bool,
        pause_now: Arc<AtomicBool>,
        notify_paused: Arc<AtomicBool>,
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
            if self.scan_started && !self.release.load(Ordering::SeqCst) {
                if self.pause_now.load(Ordering::SeqCst) && !self.paused {
                    self.paused = true;
                    self.notify_paused.store(true, Ordering::SeqCst);
                    while !self.release.load(Ordering::SeqCst) && !self.cancel.load(Ordering::Relaxed) {
                        std::thread::sleep(Duration::from_millis(5));
                    }
                } else if !self.cancel.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(2));
                }
            }
            HarnessUsb::read_bulk(&mut self.inner, buf)
        }
    }

    fn gated_scanner(
        pause_now: Arc<AtomicBool>,
        notify_paused: Arc<AtomicBool>,
        release: Arc<AtomicBool>,
    ) -> Scanner {
        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let config = ScannerConfig {
            device: None,
            usb_timeout: Duration::from_secs(30),
            scan_timeout: Duration::from_secs(30),
        };
        let opener: TransportOpener = Arc::new(move |_timeout, cancel| {
            let mut sc = ScanScenario::default_fbf("gated_test", 200, 128, 128);
            sc.cold_boot = false;
            sc.tpu_attached = true;
            let vdev = VirtualV600::from_scenario(&sc);
            Ok(Box::new(GatedTransport {
                inner: vdev,
                scan_started: false,
                paused: false,
                pause_now: Arc::clone(&pause_now),
                notify_paused: Arc::clone(&notify_paused),
                release: Arc::clone(&release),
                cancel,
            }) as Box<dyn UsbTransport>)
        });
        Scanner::with_transport(config, opener)
    }

    async fn wait_for(timeout: Duration, mut pred: impl FnMut() -> bool) {
        let start = Instant::now();
        while !pred() {
            assert!(start.elapsed() < timeout, "timed out waiting for condition");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    #[tokio::test]
    async fn active_scan_streams_incremental_strips_catchup_and_rejects_concurrent_pass() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let pause_now = Arc::new(AtomicBool::new(false));
        let paused = Arc::new(AtomicBool::new(false));
        let release = Arc::new(AtomicBool::new(false));
        let _guard = ReleaseOnDrop(Arc::clone(&release));
        let scanner = gated_scanner(Arc::clone(&pause_now), Arc::clone(&paused), Arc::clone(&release));
        let mut strip_rx = scanner.subscribe_strips();

        let area = ScanArea::clamped(Source::Flatbed, 5.0, 10.0, 80.0, 120.0);
        let settings = ScanSettings {
            crops: Crops::single(Crop::new(area, Rotation::Deg0)),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Png,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            ..ScanSettings::default()
        };

        let active = scanner.start_scan(settings.clone(), archive.clone()).unwrap();
        assert_eq!(active.kind, PassKind::Scan);
        assert_eq!(active.area, area);
        assert!(active.total_lines > 0);
        assert!(active.preview_width > 0 && active.preview_height > 0);

        // Concurrent pass must be rejected while busy.
        assert!(matches!(scanner.start_preview(settings), Err(ScannerError::Busy)));

        // Wait for the first incremental strip, then pause the transport mid-scan.
        let first_strip = tokio::time::timeout(Duration::from_secs(5), strip_rx.recv())
            .await
            .expect("timed out waiting for first strip")
            .expect("strip channel closed");
        assert_eq!(first_strip.pass_id, active.id);
        assert_eq!(first_strip.y, 0);
        assert!(first_strip.height > 0);
        assert_eq!(&first_strip.jpeg[0..2], &[0xFF, 0xD8]);

        pause_now.store(true, Ordering::SeqCst);
        wait_for(Duration::from_secs(5), || paused.load(Ordering::SeqCst)).await;

        // Simulate a newly opened / reloaded client joining mid-scan via snapshot_for_ws().
        let (mid, catchup) = scanner.snapshot_for_ws();
        let mid_active = mid.active.as_ref().expect("pass should still be active");
        assert_eq!(mid_active.id, active.id);
        assert_eq!(mid_active.stage, PassStage::Scanning);
        assert!(mid_active.lines_done > 0);

        let catchup = catchup.expect("catch-up strip should exist mid-scan");
        assert_eq!(catchup.pass_id, active.id);
        assert_eq!(catchup.y, 0);
        assert!(catchup.height >= first_strip.height);
        assert!(catchup.height < catchup.total_height);
        assert_eq!(&catchup.jpeg[0..2], &[0xFF, 0xD8]);

        // Unblock the scan and verify all strips tile contiguously to total_height.
        release.store(true, Ordering::SeqCst);
        wait_for(Duration::from_secs(5), || scanner.status().active.is_none()).await;

        let mut strips = vec![first_strip];
        while let Ok(strip) = strip_rx.try_recv() {
            strips.push(strip);
        }
        assert!(strips.len() >= 2, "expected multiple incremental strips");
        let mut expected_y = 0;
        for strip in &strips {
            assert_eq!(strip.pass_id, active.id);
            assert_eq!(strip.y, expected_y);
            assert_eq!(&strip.jpeg[0..2], &[0xFF, 0xD8]);
            expected_y += strip.height;
        }
        assert_eq!(expected_y, active.preview_height);

        let done = scanner.status();
        assert!(done.active.is_none());
        let last = done.last.expect("completed pass should be recorded");
        assert_eq!(last.id, active.id);
        assert_eq!(last.kind, PassKind::Scan);
        match last.outcome {
            PassOutcome::Scanned { scans } => {
                assert_eq!(scans.len(), 1);
                assert!(scans[0].name.as_str().ends_with(".png"));
                assert_eq!(archive.scans().await.unwrap().len(), 1);
            }
            other => panic!("expected Scanned outcome, got {other:?}"),
        }
        assert!(scanner.preview_image().await.is_some());
    }

    #[tokio::test]
    async fn cancelling_a_scan_aborts_cleanly_preserves_preview_and_leaves_no_file() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let pause_now = Arc::new(AtomicBool::new(false));
        let paused = Arc::new(AtomicBool::new(false));
        let release = Arc::new(AtomicBool::new(true));
        let _guard = ReleaseOnDrop(Arc::clone(&release));
        let scanner = gated_scanner(Arc::clone(&pause_now), Arc::clone(&paused), Arc::clone(&release));

        let settings = ScanSettings {
            crops: Crops::single(Crop::new(
                ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 80.0, 120.0),
                Rotation::Deg0,
            )),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            ..ScanSettings::default()
        };

        // First run a preview to populate the stored bed preview.
        scanner.preview(&settings).await.unwrap();
        let original_preview = scanner.preview_image().await.unwrap();

        // Arm the gate and start a scan, then cancel once mid-scan.
        paused.store(false, Ordering::SeqCst);
        pause_now.store(true, Ordering::SeqCst);
        release.store(false, Ordering::SeqCst);
        let active = scanner.start_scan(settings.clone(), archive.clone()).unwrap();

        wait_for(Duration::from_secs(5), || paused.load(Ordering::SeqCst)).await;

        let cancelling = scanner.cancel();
        assert_eq!(
            cancelling.active.as_ref().map(|p| p.stage),
            Some(PassStage::Cancelling)
        );

        wait_for(Duration::from_secs(5), || scanner.status().active.is_none()).await;

        let after = scanner.status();
        assert!(after.active.is_none());
        let last = after.last.expect("cancelled pass should be recorded");
        assert_eq!(last.id, active.id);
        assert_eq!(last.outcome, PassOutcome::Cancelled);

        // No scan file saved, and previous preview is preserved.
        assert!(archive.scans().await.unwrap().is_empty());
        assert_eq!(scanner.preview_image().await.as_ref(), Some(&original_preview));

        // A subsequent scan works normally after cancellation.
        pause_now.store(false, Ordering::SeqCst);
        release.store(true, Ordering::SeqCst);
        let names = scanner.scan(&settings, &archive).await.unwrap();
        assert_eq!(names.len(), 1);
        assert_eq!(archive.scans().await.unwrap().len(), 1);
        assert_eq!(archive.scans().await.unwrap()[0].name, names[0]);
    }

    #[tokio::test]
    async fn rotated_scan_swaps_output_and_thumbnail_dimensions() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(false, true);
        // 12 mm wide × 6 mm tall -> at 200 dpi: 94×47 raw, rotated 90° CW -> 47×94 output.
        let settings = ScanSettings {
            crops: Crops::single(Crop::new(
                ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 12.0, 6.0),
                Rotation::Deg90,
            )),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Ppm,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            ..ScanSettings::default()
        };

        let names = scanner.scan(&settings, &archive).await.unwrap();
        assert_eq!(names.len(), 1);
        let name = &names[0];
        let ppm = fs::read(archive.scans_dir().join(name.as_str())).unwrap();
        let dims = ppm_dimensions(&ppm);
        assert!(
            dims.1 > dims.0,
            "90° rotated 12×6mm scan should be taller than wide, got {dims:?}"
        );

        // Verify the archive thumbnail JPEG was also rotated (height > width).
        let thumb_bytes = archive.thumbnail(name).await.unwrap();
        let (tw, th) = jpeg_dimensions(&thumb_bytes).expect("valid thumbnail JPEG");
        assert!(
            th > tw,
            "90° rotated thumbnail should be taller than wide, got {tw}×{th}"
        );
    }

    #[tokio::test]
    async fn multi_crop_single_pass_writes_separate_rotated_files_and_layers_previews() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(false, true);

        // 1. First take a full-bed preview (even if cropped settings are passed, preview captures full bed).
        let base_area = ScanArea::whole(Source::Flatbed);
        let base_settings = ScanSettings {
            crops: Crops::single(Crop::new(
                ScanArea::clamped(Source::Flatbed, 5.0, 5.0, 20.0, 20.0),
                Rotation::Deg0,
            )),
            resolution: Resolution::Dpi200,
            format: Format::Ppm,
            ..ScanSettings::default()
        };
        scanner.preview(&base_settings).await.unwrap();
        let infos_after_base = scanner.preview_infos().await;
        assert_eq!(infos_after_base.len(), 1);
        assert_eq!(infos_after_base[0].area, base_area);
        let base_id = infos_after_base[0].id;

        // 2. Scan two separate crops with different orientations in ONE hardware pass.
        // Crop 1: 12×6mm rotated 0° (wider than tall).
        // Crop 2: 12×6mm rotated 90° (taller than wide).
        let crop1 = Crop::new(
            ScanArea::clamped(Source::Flatbed, 2.0, 2.0, 12.0, 6.0),
            Rotation::Deg0,
        );
        let crop2 = Crop::new(
            ScanArea::clamped(Source::Flatbed, 18.0, 10.0, 12.0, 6.0),
            Rotation::Deg90,
        );
        let multi = ScanSettings {
            crops: Crops::from_vec(vec![crop1, crop2]).unwrap(),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Ppm,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            ..ScanSettings::default()
        };

        let names = scanner.scan(&multi, &archive).await.unwrap();
        assert_eq!(names.len(), 2);
        assert_ne!(names[0], names[1]);
        assert!(names[0].as_str().ends_with("_1.ppm"));
        assert!(names[1].as_str().ends_with("_2.ppm"));

        let (w1, h1) = ppm_dimensions(&fs::read(archive.scans_dir().join(names[0].as_str())).unwrap());
        let (w2, h2) = ppm_dimensions(&fs::read(archive.scans_dir().join(names[1].as_str())).unwrap());
        assert!(w1 > h1, "crop 1 (0°) should be wider than tall, got {w1}×{h1}");
        assert!(h2 > w2, "crop 2 (90°) should be taller than wide, got {w2}×{h2}");
        assert_eq!((w1, h1), (h2, w2));

        let (tw1, th1) = jpeg_dimensions(&archive.thumbnail(&names[0]).await.unwrap()).unwrap();
        let (tw2, th2) = jpeg_dimensions(&archive.thumbnail(&names[1]).await.unwrap()).unwrap();
        assert!(tw1 > th1);
        assert!(th2 > tw2);

        // Base preview should still be preserved underneath the two new per-crop previews.
        let infos = scanner.preview_infos().await;
        assert_eq!(infos.len(), 3);
        assert_eq!(infos[0].id, base_id);
        assert_eq!(infos[0].area, base_area);
        assert_eq!(infos[1].area, crop1.area);
        assert_eq!(infos[2].area, crop2.area);

        // A new preview covering base_area should replace all 3 older previews.
        scanner.preview(&base_settings).await.unwrap();
        let infos_replaced = scanner.preview_infos().await;
        assert_eq!(infos_replaced.len(), 1);
        assert_eq!(infos_replaced[0].area, base_area);
        assert_ne!(infos_replaced[0].id, base_id);
    }

    #[tokio::test]
    async fn advanced_scan_options_and_hardware_commands_work_end_to_end() {
        use epson_v600::hardware::{CarriageMotor, CarriageMoveTarget, LampOffTarget, LampOnTarget};
        use epson_v600::scanner::{AdvancedScanOptions, DropoutChannel, ManualExposureOptions};

        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(false, true);

        // Scan with custom X/Y DPI (300x200), red dropout, manual exposure lock, and raw output.
        let settings = ScanSettings {
            crops: Crops::single(Crop::new(
                ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 10.0, 8.0),
                Rotation::Deg0,
            )),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            advanced: AdvancedScanOptions {
                dropout_channel: DropoutChannel::Red,
                custom_x_dpi: Some(300),
                custom_y_dpi: Some(200),
                raw_output: true,
                exposure: ManualExposureOptions {
                    skip_calibration: true,
                    afe_offsets: Some([140, 142, 144]),
                    afe_gains: Some([30, 25, 27]),
                    lamp_pwm_us: Some(900),
                    shutters_us: None,
                },
                ..AdvancedScanOptions::default()
            },
            ..ScanSettings::default()
        };
        let names = scanner.scan(&settings, &archive).await.unwrap();
        assert_eq!(names.len(), 1);
        assert!(names[0].as_str().ends_with(".raw"));
        let status = scanner.status();
        let ex = status
            .last
            .expect("finished pass recorded")
            .exposure
            .expect("exposure snapshot recorded");
        assert_eq!(ex.afe_offsets, [140, 142, 144]);
        assert_eq!(ex.afe_gains, [30, 25, 27]);

        // Exercise hardware commands over the mock transport.
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::Capabilities)
                .await
                .unwrap(),
            HardwareResponse::Capabilities(_)
        ));
        assert!(matches!(
            scanner.execute_hardware(HardwareCommand::Info).await.unwrap(),
            HardwareResponse::Info(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::LampStatus)
                .await
                .unwrap(),
            HardwareResponse::LampStatus(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::LampOn {
                    target: LampOnTarget::FbfDual
                })
                .await
                .unwrap(),
            HardwareResponse::Message { .. }
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::LampOff {
                    target: LampOffTarget::All
                })
                .await
                .unwrap(),
            HardwareResponse::Message { .. }
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::CarriagePos)
                .await
                .unwrap(),
            HardwareResponse::CarriagePos(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::CarriageMove {
                    motor: CarriageMotor::Fbf,
                    target: CarriageMoveTarget::Relative { delta: 0 },
                })
                .await
                .unwrap(),
            HardwareResponse::CarriagePos(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::ButtonRead)
                .await
                .unwrap(),
            HardwareResponse::Button(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::FirmwareStatus)
                .await
                .unwrap(),
            HardwareResponse::FirmwareStatus(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::DiagPresets)
                .await
                .unwrap(),
            HardwareResponse::DiagPresets { .. }
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::DiagEeprom)
                .await
                .unwrap(),
            HardwareResponse::DiagEeprom(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::DiagTelemetry)
                .await
                .unwrap(),
            HardwareResponse::DiagTelemetry(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::DiagParamBlock)
                .await
                .unwrap(),
            HardwareResponse::DiagParamBlock(_)
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::DiagServiceD4 { d5: false })
                .await
                .unwrap(),
            HardwareResponse::DiagServiceD4 { .. }
        ));
        assert!(matches!(
            scanner
                .execute_hardware(HardwareCommand::DiagServiceD6)
                .await
                .unwrap(),
            HardwareResponse::DiagServiceD6 { .. }
        ));
        assert!(
            scanner
                .execute_hardware(HardwareCommand::DiagSramWrite {
                    mem_type: 0x03,
                    addr: 0x021F_FC00,
                    data: vec![1, 2, 3],
                    confirm: false,
                })
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn reset_issues_soft_and_usb_reset_and_rejects_when_busy() {
        let scanner = mock_scanner(false, true);
        scanner.reset(false).await.unwrap();
        scanner.reset(true).await.unwrap();

        let pause_now = Arc::new(AtomicBool::new(true));
        let paused = Arc::new(AtomicBool::new(false));
        let release = Arc::new(AtomicBool::new(false));
        let _guard = ReleaseOnDrop(Arc::clone(&release));
        let busy_scanner = gated_scanner(Arc::clone(&pause_now), Arc::clone(&paused), Arc::clone(&release));
        let settings = ScanSettings::default();
        let _active = busy_scanner.start_preview(settings).unwrap();
        wait_for(Duration::from_secs(5), || paused.load(Ordering::SeqCst)).await;

        assert!(matches!(busy_scanner.reset(false).await, Err(ScannerError::Busy)));
        busy_scanner.cancel();
        release.store(true, Ordering::SeqCst);
        wait_for(Duration::from_secs(5), || busy_scanner.status().active.is_none()).await;
    }

    fn ppm_dimensions(ppm: &[u8]) -> (u32, u32) {
        let header_end = ppm
            .iter()
            .enumerate()
            .filter(|&(_, &b)| b == b'\n')
            .nth(2)
            .unwrap()
            .0;
        let header = std::str::from_utf8(&ppm[..header_end]).unwrap();
        let dims: Vec<u32> = header
            .lines()
            .nth(1)
            .unwrap()
            .split_whitespace()
            .map(|s| s.parse().unwrap())
            .collect();
        (dims[0], dims[1])
    }

    fn jpeg_dimensions(bytes: &[u8]) -> Option<(u16, u16)> {
        let mut i = 2;
        while i + 9 < bytes.len() {
            if bytes[i] != 0xFF {
                return None;
            }
            let marker = bytes[i + 1];
            let len = u16::from_be_bytes([bytes[i + 2], bytes[i + 3]]) as usize;
            if matches!(marker, 0xC0..=0xC2) {
                let h = u16::from_be_bytes([bytes[i + 5], bytes[i + 6]]);
                let w = u16::from_be_bytes([bytes[i + 7], bytes[i + 8]]);
                return Some((w, h));
            }
            i += 2 + len;
        }
        None
    }
}
