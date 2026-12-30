//! Native Rust scanner driver for the Epson Perfection V600 Photo.
//!
//! Drives the hardware directly over Linux `usbdevfs` via `v600-cli` and `esint-v600`
//! (with embedded `esfwA1.bin` firmware), runs pure-Rust gamma & ICC color management,
//! and writes scans, thumbnails, and bed previews without spawning any subprocesses.

use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::Duration;

use chrono::{DateTime, Utc};
use epson_v600::scan::{ScanName, ScanNameError};
use epson_v600::scanner::{Resolution, ScanSettings, Source};
use esint_v600::driver::{ColorMode, GammaConfig, ScanConfig, ScanSource, V600Driver};
use esint_v600::usb::UsbTransport;
use serde::Deserialize;
use v600_cli::EMBEDDED_FIRMWARE;
use v600_cli::usbfs::{UsbfsTransport, select_device};

use crate::archive::Archive;
use crate::imaging::{
    ColorProcessor, JpegOptions, PREVIEW_HEIGHT, PREVIEW_WIDTH, ScanFileEncoder, StreamingRgbResizer,
    THUMBNAIL_MAX_SIDE, VerticalResampler, embed_on_preview_canvas, encode_jpeg_to_writer,
    encode_mode_and_depth, format_extension, preview_rect, unpack_u16_le,
};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

type TransportOpener =
    Arc<dyn Fn(Duration, Arc<AtomicBool>) -> Result<Box<dyn UsbTransport>, String> + Send + Sync>;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScannerConfig {
    /// Optional USB device selector (`BUS:ADDR` or `/dev/bus/usb/BBB/DDD`).
    /// When omitted, the first connected Epson V600 (`04b8:013a`) is used.
    pub device: Option<String>,
    /// Optional path to an external `esfwA1.bin` firmware file.
    /// When omitted, the embedded firmware is used.
    pub firmware: Option<PathBuf>,
    /// The longest a pass of the scanner may take.
    pub timeout_secs: u64,
    /// The resolution a preview is scanned at, whatever the settings ask for.
    pub preview_resolution: Resolution,
    /// Where the last preview of the bed is kept.
    pub preview: PathBuf,
}

#[derive(Debug, thiserror::Error)]
pub enum ScannerError {
    #[error("the scanner is busy with another pass")]
    Busy,
    #[error("the scanner took longer than {0:?}")]
    TimedOut(Duration),
    #[error("scanner failed: {0}")]
    Driver(String),
    #[error("cannot write scan output: {0}")]
    Io(#[from] io::Error),
    #[error("scanner produced an unusable scan name: {0}")]
    Named(#[from] ScanNameError),
    #[error("preview: {0}")]
    Preview(io::Error),
}

pub struct Scanner {
    config: ScannerConfig,
    firmware: Arc<[u8]>,
    lock: Arc<tokio::sync::Mutex<()>>,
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
    /// Builds a scanner backed by Linux `usbdevfs` and the embedded (or configured) firmware.
    pub fn new(config: ScannerConfig) -> Result<Self, io::Error> {
        let firmware: Arc<[u8]> = match &config.firmware {
            Some(path) => Arc::from(fs::read(path)?),
            None => Arc::from(EMBEDDED_FIRMWARE),
        };
        let device = config.device.clone();
        let open_transport: TransportOpener = Arc::new(move |usb_timeout, cancel| {
            let dev = select_device(device.as_deref())?;
            let transport = UsbfsTransport::open_device(&dev, usb_timeout, Some(cancel))?;
            Ok(Box::new(transport) as Box<dyn UsbTransport>)
        });
        Ok(Self {
            config,
            firmware,
            lock: Arc::new(tokio::sync::Mutex::new(())),
            open_transport,
        })
    }

    #[cfg(test)]
    pub(crate) fn with_transport(config: ScannerConfig, open_transport: TransportOpener) -> Self {
        Self {
            config,
            firmware: Arc::from(EMBEDDED_FIRMWARE),
            lock: Arc::new(tokio::sync::Mutex::new(())),
            open_transport,
        }
    }

    /// Scans into the archive, writes its thumbnail and updates the bed preview,
    /// and returns the name of the scan created.
    pub async fn scan(&self, settings: &ScanSettings, archive: &Archive) -> Result<ScanName, ScannerError> {
        let targets = PassTargets::Scan {
            scans_dir: archive.scans_dir().to_path_buf(),
            thumbnails_dir: archive.thumbnails_dir().to_path_buf(),
        };
        let name = self.run_pass(*settings, targets).await?;
        Ok(name.expect("a scan pass always produces a ScanName"))
    }

    /// Scans a new preview of the bed at `preview_resolution` without keeping a scan in the archive.
    pub async fn preview(&self, settings: &ScanSettings) -> Result<(), ScannerError> {
        self.run_pass(*settings, PassTargets::Preview).await.map(drop)
    }

    /// The preview the last pass left, a JPEG, if one is kept.
    pub async fn preview_image(&self) -> Result<Option<Vec<u8>>, ScannerError> {
        match tokio::fs::read(&self.config.preview).await {
            Ok(image) => Ok(Some(image)),
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(error) => Err(ScannerError::Preview(error)),
        }
    }

    pub async fn clear_preview(&self) -> Result<(), ScannerError> {
        match tokio::fs::remove_file(&self.config.preview).await {
            Err(error) if error.kind() != io::ErrorKind::NotFound => Err(ScannerError::Preview(error)),
            _ => Ok(()),
        }
    }

    async fn run_pass(
        &self,
        settings: ScanSettings,
        targets: PassTargets,
    ) -> Result<Option<ScanName>, ScannerError> {
        let guard = self
            .lock
            .clone()
            .try_lock_owned()
            .map_err(|_| ScannerError::Busy)?;

        let target_dpi = match targets {
            PassTargets::Scan { .. } => resolution_dpi(settings.resolution),
            PassTargets::Preview => resolution_dpi(self.config.preview_resolution),
        };
        let timeout = Duration::from_secs(self.config.timeout_secs);
        let preview_path = self.config.preview.clone();
        let firmware = Arc::clone(&self.firmware);
        let open_transport = Arc::clone(&self.open_transport);
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_worker = Arc::clone(&cancel);

        let handle = tokio::task::spawn_blocking(move || {
            let _guard = guard;
            execute_pass_blocking(
                &settings,
                target_dpi,
                targets,
                &preview_path,
                &firmware,
                &open_transport,
                cancel_worker,
            )
        });

        match tokio::time::timeout(timeout, handle).await {
            Ok(Ok(result)) => result,
            Ok(Err(join_err)) => Err(ScannerError::Driver(format!(
                "scanner worker panicked: {join_err}"
            ))),
            Err(_) => {
                cancel.store(true, Ordering::Relaxed);
                Err(ScannerError::TimedOut(timeout))
            }
        }
    }
}

fn execute_pass_blocking(
    settings: &ScanSettings,
    target_dpi: u32,
    targets: PassTargets,
    preview_path: &Path,
    firmware: &[u8],
    open_transport: &TransportOpener,
    cancel: Arc<AtomicBool>,
) -> Result<Option<ScanName>, ScannerError> {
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

    // Individual USB bulk transfers may block up to ~30s during homing/calibration.
    let transport =
        open_transport(Duration::from_secs(60), Arc::clone(&cancel)).map_err(ScannerError::Driver)?;
    let mut driver = V600Driver::open(transport, firmware).map_err(ScannerError::Driver)?;
    let mut session = driver.start_scan(&hw_cfg).map_err(ScannerError::Driver)?;

    // Prepare staged output files on the same filesystems as their final targets.
    let preview_dir = preview_path.parent().unwrap_or_else(|| Path::new("."));
    let preview_stage = staging_file(preview_dir, "preview")?;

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
            let encoder = ScanFileEncoder::new(
                img_file,
                settings,
                out_width,
                out_height,
                target_dpi,
                now,
                color.output_icc(),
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

    let (pv_x, pv_y, pv_w, pv_h) = preview_rect(settings.area);
    let mut preview_resizer = StreamingRgbResizer::new(out_width, out_height, pv_w, pv_h);
    let mut vertical = VerticalResampler::new(hw_cfg.height, out_height);

    let mut raw_u16 = Vec::with_capacity(out_width as usize * 3);
    let mut icc_scratch = Vec::with_capacity(out_width as usize * 3);
    let mut row_bytes = Vec::new();
    let mut row_rgb8 = Vec::with_capacity(out_width as usize * 3);

    let mut hw_y: u32 = 0;
    while let Some(raw_line) = session.next_line().map_err(ScannerError::Driver)? {
        if cancel.load(Ordering::Relaxed) {
            let _ = session.cancel();
            return Err(ScannerError::Driver("scan cancelled".to_string()));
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
            Ok(())
        })?;
        hw_y += 1;
    }

    // Release the USB device as soon as pixel streaming ends.
    drop(session);
    drop(driver);

    // Encode and commit the preview JPEG.
    let preview_rgb = preview_resizer.finish_rgb8();
    let preview_canvas = embed_on_preview_canvas(pv_x, pv_y, pv_w, pv_h, &preview_rgb);
    {
        let preview_file = File::create(preview_stage.path())?;
        encode_jpeg_to_writer(
            preview_file,
            &preview_canvas,
            JpegOptions {
                width: PREVIEW_WIDTH,
                height: PREVIEW_HEIGHT,
                channels: 3,
                quality: 85,
                dpi: None,
                icc_profile: color.output_icc(),
            },
        )
        .map_err(ScannerError::Driver)?;
    }
    preview_stage
        .commit(preview_path)
        .map_err(ScannerError::Preview)?;

    // Finish and commit the archive scan + thumbnail if this was a scan pass.
    if let Some((scans_dir, thumbnails_dir, img_guard, thumb_guard, encoder, thumb_resizer)) = scan_stage {
        encoder.finish().map_err(ScannerError::Driver)?;

        let tw = thumb_resizer.dst_width();
        let th = thumb_resizer.dst_height();
        let thumb_rgb = thumb_resizer.finish_rgb8();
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

        let name = pick_unique_scan_name(&scans_dir, now, format_extension(settings.format))?;
        thumb_guard.commit(&thumbnails_dir.join(name.as_str()))?;
        img_guard.commit(&scans_dir.join(name.as_str()))?;
        tracing::info!(scan = %name, "saved native scan and thumbnail");
        return Ok(Some(name));
    }

    tracing::info!("updated bed preview");
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use epson_v600::scanner::{ColorCorrection, ColorSpace, Depth, Format, GammaCorrection, Mode, ScanArea};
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

    fn mock_scanner(dir: &tempfile::TempDir, cold_boot: bool, tpu: bool) -> Scanner {
        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let config = ScannerConfig {
            device: None,
            firmware: None,
            timeout_secs: 30,
            preview_resolution: Resolution::Dpi200,
            preview: dir.path().join("preview/preview.jpg"),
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
        toml::from_str(&format!(
            "scans = {:?}\nthumbnails = {:?}",
            scans.display().to_string(),
            thumbnails.display().to_string()
        ))
        .unwrap()
    }

    #[tokio::test]
    async fn native_flatbed_scan_with_icc_writes_archive_thumbnail_and_preview() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(&dir, true, true);
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 10.0, 8.0),
            mode: Mode::Color,
            depth: Depth::Bits16,
            resolution: Resolution::Dpi200,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::SrgbIec61966,
        };

        let name = scanner.scan(&settings, &archive).await.unwrap();
        assert!(name.as_str().ends_with(".tif"));

        let scan_bytes = fs::read(archive.scans_dir().join(name.as_str())).unwrap();
        assert_eq!(&scan_bytes[0..4], b"II\x2a\x00");
        assert!(scan_bytes.windows(2).any(|w| w == 34675u16.to_le_bytes()));

        let thumb_bytes = archive.thumbnail(&name).await.unwrap();
        assert_eq!(&thumb_bytes[0..2], &[0xFF, 0xD8]);
        assert!(thumb_bytes.windows(12).any(|w| w == b"ICC_PROFILE\0"));

        let preview_bytes = scanner.preview_image().await.unwrap().unwrap();
        assert_eq!(&preview_bytes[0..2], &[0xFF, 0xD8]);

        // Staging directories must not appear as scans in the archive.
        let listed = archive.scans().await.unwrap();
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].name, name);
    }

    #[tokio::test]
    async fn native_scan_supports_png_jpeg_jxl_ppm_and_binary() {
        let dir = tempfile::tempdir().unwrap();
        let archive = test_archive(&dir);
        let scanner = mock_scanner(&dir, false, true);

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
        let scanner = mock_scanner(&dir, false, true);
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::TransparencyUnit, 2.0, 4.0, 12.0, 10.0),
            mode: Mode::Color,
            depth: Depth::Bits8,
            resolution: Resolution::Dpi400,
            format: Format::Tiff,
            gamma_correction: GammaCorrection::Gamma2_2,
            color_correction: ColorCorrection::Yes,
            color_space: ColorSpace::AdobeRgb1998,
        };

        scanner.preview(&settings).await.unwrap();

        assert!(archive.scans().await.unwrap().is_empty());
        let preview = scanner.preview_image().await.unwrap().unwrap();
        assert_eq!(&preview[0..2], &[0xFF, 0xD8]);
        assert!(preview.windows(12).any(|w| w == b"ICC_PROFILE\0"));
    }

    #[tokio::test]
    async fn preview_is_kept_until_cleared() {
        let dir = tempfile::tempdir().unwrap();
        let scanner = mock_scanner(&dir, false, true);
        assert_eq!(scanner.preview_image().await.unwrap(), None);

        fs::create_dir_all(scanner.config.preview.parent().unwrap()).unwrap();
        fs::write(&scanner.config.preview, b"jpeg").unwrap();
        assert_eq!(
            scanner.preview_image().await.unwrap().as_deref(),
            Some(&b"jpeg"[..])
        );

        scanner.clear_preview().await.unwrap();
        scanner.clear_preview().await.unwrap();
        assert_eq!(scanner.preview_image().await.unwrap(), None);
    }
}
