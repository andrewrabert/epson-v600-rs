//! Native Rust scanner driver for the Epson Perfection V600 Photo.
//!
//! Drives the hardware directly over Linux `usbdevfs` via `v600-cli` and `esint-v600`
//! (with embedded `esfwA1.bin` firmware), runs pure-Rust gamma & ICC color management,
//! and writes scans, thumbnails, and bed previews without spawning any subprocesses.

use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use chrono::{DateTime, Utc};
use epson_v600::scan::{ScanName, ScanNameError};
use epson_v600::scanner::{
    ActivePass, FinishedPass, PassKind, PassOutcome, PassStage, PreviewStrip, Resolution, ScanArea,
    ScanSettings, ScannerStatus, Source,
};
use esint_v600::driver::{ColorMode, GammaConfig, ScanConfig, ScanSetupStage, ScanSource, V600Driver};
use esint_v600::usb::UsbTransport;

use crate::EMBEDDED_FIRMWARE;
use crate::archive::Archive;
use crate::imaging::{
    ColorProcessor, JpegOptions, PREVIEW_MAX_SIDE, RotatingScanEncoder, ScanFileEncoder, StreamingRgbResizer,
    THUMBNAIL_MAX_SIDE, VerticalResampler, encode_jpeg_to_writer, encode_mode_and_depth,
    encoded_bytes_per_pixel, fit_within_dimensions, format_extension, rotate_pixels, rotated_dimensions,
    unpack_u16_le,
};
use crate::usbfs::{UsbfsTransport, select_device};

/// Fixed resolution used for bed preview passes.
const PREVIEW_RESOLUTION: Resolution = Resolution::Dpi200;

/// Minimum interval between incremental preview JPEG strip broadcasts while scanning.
const PROGRESSIVE_STRIP_INTERVAL: Duration = Duration::from_millis(200);

/// Minimum interval between line-count progress updates.
const PROGRESS_UPDATE_INTERVAL: Duration = Duration::from_millis(100);

/// Capacity of the incremental preview strip broadcast channel.
const STRIP_BROADCAST_CAPACITY: usize = 64;

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

type TransportOpener =
    Arc<dyn Fn(Duration, Arc<AtomicBool>) -> Result<Box<dyn UsbTransport>, String> + Send + Sync>;

type PassCompletion = tokio::sync::oneshot::Receiver<Result<Option<ScanName>, ScannerError>>;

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

/// The stored preview of the last pass: the scanned area and its JPEG image.
#[derive(Debug, Clone, PartialEq)]
pub struct PreviewImage {
    pub area: ScanArea,
    pub jpeg: Vec<u8>,
}

pub struct Scanner {
    config: ScannerConfig,
    lock: Arc<tokio::sync::Mutex<()>>,
    preview: Arc<tokio::sync::RwLock<Option<PreviewImage>>>,
    state: Arc<Mutex<PassState>>,
    status_tx: tokio::sync::watch::Sender<ScannerStatus>,
    strip_tx: tokio::sync::broadcast::Sender<Arc<PreviewStrip>>,
    open_transport: TransportOpener,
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

fn resolution_dpi(resolution: Resolution) -> u32 {
    match resolution {
        Resolution::Dpi200 => 200,
        Resolution::Dpi400 => 400,
        Resolution::Dpi800 => 800,
        Resolution::Dpi1600 => 1600,
        Resolution::Dpi3200 => 3200,
        Resolution::Dpi6400 => 6400,
    }
}

/// Map a domain [`ScanSettings`] + target DPI to a hardware [`ScanConfig`] and desired output height.
///
/// The hardware always captures 16-bit linear RGB so gamma, ICC color management,
/// and Gray/Binary conversion happen in full 16-bit precision.
fn build_hw_scan_config(settings: &ScanSettings, target_dpi: u32) -> (ScanConfig, u32) {
    let area = settings.area;
    let hw_source = match area.source() {
        Source::Flatbed => ScanSource::Flatbed,
        Source::TransparencyUnit => ScanSource::TpuPositive,
    };
    // The V600 TPU hardware supports 200 dpi X, but its closest Y DPI is 240.
    // Scan at 200×240 and resample vertically to 200 dpi in software.
    let hw_x_dpi = target_dpi;
    let hw_y_dpi = if hw_source.is_tpu() && target_dpi == 200 {
        240
    } else {
        target_dpi
    };

    let (max_w_in, max_h_in) = hw_source.max_area_inches();
    let max_w_px = (max_w_in * hw_x_dpi as f64).floor() as u32;
    let max_h_px = (max_h_in * hw_y_dpi as f64).floor() as u32;

    let x_offset = (((area.left() / 25.4) * hw_x_dpi as f64).round() as u32).min(max_w_px - 1);
    let y_offset = (((area.top() / 25.4) * hw_y_dpi as f64).round() as u32).min(max_h_px - 1);
    let width = (((area.width() / 25.4) * hw_x_dpi as f64).round() as u32)
        .max(1)
        .min(max_w_px - x_offset);
    let hw_height = (((area.height() / 25.4) * hw_y_dpi as f64).round() as u32)
        .max(1)
        .min(max_h_px - y_offset);

    let out_height = if hw_y_dpi == target_dpi {
        hw_height
    } else {
        (((area.height() / 25.4) * target_dpi as f64).round() as u32).max(1)
    };

    let cfg = ScanConfig {
        source: hw_source,
        x_dpi: hw_x_dpi,
        y_dpi: hw_y_dpi,
        x_offset,
        y_offset,
        width,
        height: hw_height,
        color_mode: ColorMode::Color,
        bit_depth: 16,
        gamma: GammaConfig {
            hw_mode: 3, // linear 1.0
            user_luts: None,
        },
        ..ScanConfig::default()
    };
    (cfg, out_height)
}

fn staging_file(dir: &Path, prefix: &str) -> io::Result<TempFileGuard> {
    fs::create_dir_all(dir)?;
    let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    Ok(TempFileGuard::new(dir.join(format!(".{prefix}-{pid}-{seq}.tmp"))))
}

fn pick_unique_scan_name(scans_dir: &Path, now: DateTime<Utc>, ext: &str) -> Result<ScanName, ScannerError> {
    let base = now.format("scan_%Y%m%d_%H%M%S");
    for suffix in 0u32..1000 {
        let candidate = if suffix == 0 {
            format!("{base}{ext}")
        } else {
            format!("{base}_{suffix}{ext}")
        };
        if !scans_dir.join(&candidate).exists() {
            return Ok(candidate.parse()?);
        }
    }
    Err(ScannerError::Io(io::Error::new(
        io::ErrorKind::AlreadyExists,
        "could not allocate a unique scan filename",
    )))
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
        let (status_tx, _) = tokio::sync::watch::channel(ScannerStatus::default());
        let (strip_tx, _) = tokio::sync::broadcast::channel(STRIP_BROADCAST_CAPACITY);
        Self {
            config,
            lock: Arc::new(tokio::sync::Mutex::new(())),
            preview: Arc::new(tokio::sync::RwLock::new(None)),
            state: Arc::new(Mutex::new(PassState::default())),
            status_tx,
            strip_tx,
            open_transport,
        }
    }

    #[cfg(test)]
    pub(crate) fn with_transport(config: ScannerConfig, open_transport: TransportOpener) -> Self {
        let (status_tx, _) = tokio::sync::watch::channel(ScannerStatus::default());
        let (strip_tx, _) = tokio::sync::broadcast::channel(STRIP_BROADCAST_CAPACITY);
        Self {
            config,
            lock: Arc::new(tokio::sync::Mutex::new(())),
            preview: Arc::new(tokio::sync::RwLock::new(None)),
            state: Arc::new(Mutex::new(PassState::default())),
            status_tx,
            strip_tx,
            open_transport,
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

    /// Starts a scan pass in the background and returns immediately with its [`ActivePass`].
    pub fn start_scan(&self, settings: ScanSettings, archive: Archive) -> Result<ActivePass, ScannerError> {
        let (active, _done) = self.spawn_pass(settings, PassKind::Scan, Some(archive))?;
        Ok(active)
    }

    /// Starts a bed preview pass in the background and returns immediately with its [`ActivePass`].
    pub fn start_preview(&self, settings: ScanSettings) -> Result<ActivePass, ScannerError> {
        let (active, _done) = self.spawn_pass(settings, PassKind::Preview, None)?;
        Ok(active)
    }

    /// Scans into the archive, writes its thumbnail and updates the in-memory bed preview,
    /// and returns the name of the scan created.
    pub async fn scan(&self, settings: &ScanSettings, archive: &Archive) -> Result<ScanName, ScannerError> {
        let (_active, done) = self.spawn_pass(*settings, PassKind::Scan, Some(archive.clone()))?;
        let name = done
            .await
            .map_err(|_| ScannerError::Driver("scanner task stopped unexpectedly".to_string()))??;
        Ok(name.expect("a scan pass always produces a ScanName"))
    }

    /// Scans a new bed preview at 200 DPI without keeping a scan in the archive.
    pub async fn preview(&self, settings: &ScanSettings) -> Result<(), ScannerError> {
        let (_active, done) = self.spawn_pass(*settings, PassKind::Preview, None)?;
        done.await
            .map_err(|_| ScannerError::Driver("scanner task stopped unexpectedly".to_string()))?
            .map(drop)
    }

    /// The preview the last pass left, kept in memory along with the area it depicts, if one exists.
    pub async fn preview_image(&self) -> Option<PreviewImage> {
        self.preview.read().await.clone()
    }

    pub async fn clear_preview(&self) {
        *self.preview.write().await = None;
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

        let target_dpi = match kind {
            PassKind::Scan => resolution_dpi(settings.resolution),
            PassKind::Preview => resolution_dpi(PREVIEW_RESOLUTION),
        };
        let (hw_cfg, total_lines) = build_hw_scan_config(&settings, target_dpi);
        let (pv_w, pv_h) = fit_within_dimensions(hw_cfg.width, total_lines, PREVIEW_MAX_SIDE);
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
                area: settings.area,
                rotation: settings.rotation,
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
        let preview = Arc::clone(&self.preview);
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
                    target_dpi,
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

            let (reply, outcome) = match result {
                Ok((maybe_name, preview_jpeg)) => {
                    *preview.write().await = Some(PreviewImage {
                        area: settings.area,
                        jpeg: preview_jpeg,
                    });
                    match (maybe_name, archive) {
                        (Some(name), Some(archive)) => match archive.scan(&name).await {
                            Ok(scan) => (Ok(Some(name)), PassOutcome::Scanned { scan }),
                            Err(err) => {
                                let message = err.to_string();
                                (
                                    Err(ScannerError::Driver(message.clone())),
                                    PassOutcome::Failed { message },
                                )
                            }
                        },
                        _ => (Ok(None), PassOutcome::Previewed),
                    }
                }
                Err(ScannerError::Cancelled) => {
                    tracing::info!(pass_id = id, "pass cancelled");
                    (Err(ScannerError::Cancelled), PassOutcome::Cancelled)
                }
                Err(err) => {
                    let message = err.to_string();
                    tracing::warn!(pass_id = id, error = %message, "pass failed");
                    (Err(err), PassOutcome::Failed { message })
                }
            };

            let final_status = {
                let mut state = state.lock().expect("pass state mutex poisoned");
                if state.running.as_ref().is_some_and(|r| r.active.id == id) {
                    state.running = None;
                }
                state.last = Some(FinishedPass { id, kind, outcome });
                state.snapshot()
            };
            let _ = status_tx.send(final_status);

            let _ = done_tx.send(reply);
        });

        Ok((active, done_rx))
    }
}

fn encode_strip_jpeg(
    pass_id: u64,
    total_width: u32,
    total_height: u32,
    y: u32,
    height: u32,
    rgb: &[u8],
) -> Option<PreviewStrip> {
    if total_width == 0 || height == 0 {
        return None;
    }
    let mut jpeg = Vec::new();
    encode_jpeg_to_writer(
        &mut jpeg,
        rgb,
        JpegOptions {
            width: total_width,
            height,
            channels: 3,
            quality: 75,
            dpi: None,
            icc_profile: None,
        },
    )
    .ok()?;
    Some(PreviewStrip {
        pass_id,
        total_width,
        total_height,
        y,
        height,
        jpeg,
    })
}

fn execute_pass_blocking(
    settings: &ScanSettings,
    target_dpi: u32,
    targets: PassTargets,
    usb_timeout: Duration,
    open_transport: &TransportOpener,
    updater: PassProgressUpdater,
) -> Result<(Option<ScanName>, Vec<u8>), ScannerError> {
    if updater.is_cancelled() {
        return Err(ScannerError::Cancelled);
    }

    let now = Utc::now();
    let (hw_cfg, out_height) = build_hw_scan_config(settings, target_dpi);
    let out_width = hw_cfg.width;

    let color = ColorProcessor::new(
        settings.area.source(),
        settings.gamma_correction,
        settings.color_correction,
        settings.color_space,
    )
    .map_err(ScannerError::Driver)?;

    tracing::info!(
        source = %settings.area.source(),
        dpi = target_dpi,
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

    updater.set_stage(PassStage::Scanning);

    // Prepare staged output files on the same filesystems as their final targets.
    let mut scan_stage = match &targets {
        PassTargets::Scan {
            scans_dir,
            thumbnails_dir,
        } => {
            fs::create_dir_all(scans_dir)?;
            fs::create_dir_all(thumbnails_dir)?;
            let img_guard = staging_file(&scans_dir.join(".staging"), "scan")?;
            let thumb_guard = staging_file(&thumbnails_dir.join(".staging"), "thumb")?;
            let img_file = File::create(img_guard.path())?;
            let (out_rot_w, out_rot_h) = rotated_dimensions(out_width, out_height, settings.rotation);
            let encoder = ScanFileEncoder::new(
                img_file,
                settings,
                out_rot_w,
                out_rot_h,
                target_dpi,
                now,
                color.output_icc(),
            )
            .map_err(ScannerError::Driver)?;
            let raw_temp_path = scans_dir.join(".staging").join(format!(
                ".rot-{}-{}.tmp",
                std::process::id(),
                TEMP_SEQ.fetch_add(1, Ordering::Relaxed)
            ));
            let bpp = encoded_bytes_per_pixel(settings.mode, settings.depth);
            let encoder = RotatingScanEncoder::new(
                encoder,
                out_width,
                out_height,
                bpp,
                settings.rotation,
                Some(raw_temp_path),
            )
            .map_err(ScannerError::Driver)?;
            let thumb_resizer = StreamingRgbResizer::fit_within(out_width, out_height, THUMBNAIL_MAX_SIDE);
            Some((
                scans_dir.clone(),
                thumbnails_dir.clone(),
                img_guard,
                thumb_guard,
                encoder,
                thumb_resizer,
            ))
        }
        PassTargets::Preview => None,
    };

    let (pv_w, pv_h) = fit_within_dimensions(out_width, out_height, PREVIEW_MAX_SIDE);
    let mut preview_resizer = StreamingRgbResizer::new(out_width, out_height, pv_w, pv_h);
    let mut vertical = VerticalResampler::new(hw_cfg.height, out_height);

    let mut raw_u16 = Vec::with_capacity(out_width as usize * 3);
    let mut icc_scratch = Vec::with_capacity(out_width as usize * 3);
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

        vertical.push_row(hw_y, &raw_u16, |out_y, rgb16| -> Result<(), ScannerError> {
            encode_mode_and_depth(
                rgb16,
                settings.mode,
                settings.depth,
                &mut row_bytes,
                &mut row_rgb8,
            );
            preview_resizer.push_rgb8_row(out_y, &row_rgb8);
            if let Some((_, _, _, _, encoder, thumb_resizer)) = &mut scan_stage {
                thumb_resizer.push_rgb8_row(out_y, &row_rgb8);
                encoder.write_row(&row_bytes).map_err(ScannerError::Driver)?;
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

    // Encode the cropped preview JPEG in memory (without out-of-scope padding).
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

    // Finish and commit the archive scan + thumbnail if this was a scan pass.
    if let Some((scans_dir, thumbnails_dir, img_guard, thumb_guard, encoder, thumb_resizer)) = scan_stage {
        if updater.is_cancelled() {
            return Err(ScannerError::Cancelled);
        }
        let completed = encoder
            .finish(|| updater.is_cancelled())
            .map_err(ScannerError::Driver)?;
        if !completed {
            return Err(ScannerError::Cancelled);
        }

        let tw = thumb_resizer.dst_width();
        let th = thumb_resizer.dst_height();
        let thumb_rgb = thumb_resizer.finish_rgb8();
        let (rot_tw, rot_th, rot_thumb_rgb) = rotate_pixels(&thumb_rgb, tw, th, 3, settings.rotation);
        {
            let thumb_file = File::create(thumb_guard.path())?;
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

        if updater.is_cancelled() {
            return Err(ScannerError::Cancelled);
        }

        let name = pick_unique_scan_name(&scans_dir, now, format_extension(settings.format))?;
        thumb_guard.commit(&thumbnails_dir.join(name.as_str()))?;
        img_guard.commit(&scans_dir.join(name.as_str()))?;
        tracing::info!(scan = %name, "saved native scan and thumbnail");
        return Ok((Some(name), preview_jpeg));
    }

    tracing::info!("updated in-memory bed preview");
    Ok((None, preview_jpeg))
}

#[cfg(test)]
mod tests {
    use super::*;
    use epson_v600::scanner::{
        ColorCorrection, ColorSpace, Depth, Format, GammaCorrection, Mode, Rotation, ScanArea,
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
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 10.0, 8.0),
            mode: Mode::Color,
            depth: Depth::Bits16,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            rotation: Rotation::Deg0,
        };

        let name = scanner.scan(&settings, &archive).await.unwrap();
        assert!(name.as_str().ends_with(".tif"));

        let scan_bytes = fs::read(archive.scans_dir().join(name.as_str())).unwrap();
        assert_eq!(&scan_bytes[0..4], b"II\x2a\x00");
        assert!(scan_bytes.windows(2).any(|w| w == 34675u16.to_le_bytes()));

        let thumb_bytes = archive.thumbnail(&name).await.unwrap();
        assert_eq!(&thumb_bytes[0..2], &[0xFF, 0xD8]);
        assert!(thumb_bytes.windows(12).any(|w| w == b"ICC_PROFILE\0"));

        let preview = scanner.preview_image().await.unwrap();
        assert_eq!(preview.area, settings.area);
        assert_eq!(&preview.jpeg[0..2], &[0xFF, 0xD8]);

        // Staging directories must not appear as scans in the archive.
        let listed = archive.scans().await.unwrap();
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].name, name);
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
                area: ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 6.0, 4.0),
                mode,
                depth,
                resolution: Resolution::Dpi200,
                format,
                gamma_correction: GammaCorrection::Gamma2_2,
                color_correction: ColorCorrection::Yes,
                color_space,
                rotation: Rotation::Deg0,
            };
            let name = scanner.scan(&settings, &archive).await.unwrap();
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
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::TransparencyUnit, 2.0, 4.0, 12.0, 10.0),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi400,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::AdobeRgb1998,
            rotation: Rotation::Deg0,
        };

        scanner.preview(&settings).await.unwrap();

        assert!(archive.scans().await.unwrap().is_empty());
        let preview = scanner.preview_image().await.unwrap();
        assert_eq!(preview.area, settings.area);
        assert_eq!(&preview.jpeg[0..2], &[0xFF, 0xD8]);
        assert!(preview.jpeg.windows(12).any(|w| w == b"ICC_PROFILE\0"));
    }

    #[tokio::test]
    async fn preview_is_kept_in_memory_until_cleared() {
        let scanner = mock_scanner(false, true);
        assert_eq!(scanner.preview_image().await, None);

        let settings = ScanSettings {
            area: ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 10.0, 8.0),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            rotation: Rotation::Deg0,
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

        let settings = ScanSettings {
            area: ScanArea::clamped(Source::Flatbed, 5.0, 10.0, 80.0, 120.0),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Png,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            rotation: Rotation::Deg0,
        };

        let active = scanner.start_scan(settings, archive.clone()).unwrap();
        assert_eq!(active.kind, PassKind::Scan);
        assert_eq!(active.area, settings.area);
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
            PassOutcome::Scanned { scan } => {
                assert!(scan.name.as_str().ends_with(".png"));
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
            area: ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 80.0, 120.0),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            rotation: Rotation::Deg0,
        };

        // First run a preview to populate the stored bed preview.
        scanner.preview(&settings).await.unwrap();
        let original_preview = scanner.preview_image().await.unwrap();

        // Arm the gate and start a scan, then cancel once mid-scan.
        paused.store(false, Ordering::SeqCst);
        pause_now.store(true, Ordering::SeqCst);
        release.store(false, Ordering::SeqCst);
        let active = scanner.start_scan(settings, archive.clone()).unwrap();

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
        let name = scanner.scan(&settings, &archive).await.unwrap();
        assert_eq!(archive.scans().await.unwrap().len(), 1);
        assert_eq!(archive.scans().await.unwrap()[0].name, name);
    }

    #[tokio::test]
    async fn rotated_scan_swaps_output_and_thumbnail_dimensions() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(false, true);
        // 12 mm wide × 6 mm tall -> at 200 dpi: 94×47 raw, rotated 90° CW -> 47×94 output.
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 12.0, 6.0),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi200,
            format: Format::Ppm,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
            rotation: Rotation::Deg90,
        };

        let name = scanner.scan(&settings, &archive).await.unwrap();
        let ppm = fs::read(archive.scans_dir().join(name.as_str())).unwrap();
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
        assert!(
            dims[1] > dims[0],
            "90° rotated 12×6mm scan should be taller than wide, got {dims:?}"
        );

        // Verify the archive thumbnail JPEG was also rotated (height > width).
        let thumb_bytes = archive.thumbnail(&name).await.unwrap();
        let (tw, th) = jpeg_dimensions(&thumb_bytes).expect("valid thumbnail JPEG");
        assert!(
            th > tw,
            "90° rotated thumbnail should be taller than wide, got {tw}×{th}"
        );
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
