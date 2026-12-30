//! Hardware scan geometry, crop pixel rects, progressive preview strip encoding,
//! and bounded in-memory preview storage shared across native and WebUSB backends.

use epson_v600::scanner::{PreviewInfo, PreviewStrip, Resolution, ScanArea, Source};
use esint_v600::driver::{ColorMode, GammaConfig, ScanConfig, ScanSource};

use crate::imaging::{JpegOptions, encode_jpeg_to_writer};

/// Fixed resolution used for bed preview passes.
pub const PREVIEW_RESOLUTION: Resolution = Resolution::Dpi200;

/// Maximum number of stored in-memory previews kept across passes.
pub const MAX_STORED_PREVIEWS: usize = 32;

/// A stored in-memory preview: its unique ID, the scanned bed area, and its JPEG image.
#[derive(Debug, Clone, PartialEq)]
pub struct PreviewImage {
    pub id: u64,
    pub area: ScanArea,
    pub jpeg: Vec<u8>,
}

impl PreviewImage {
    pub fn info(&self) -> PreviewInfo {
        PreviewInfo {
            id: self.id,
            area: self.area,
        }
    }
}

/// Bounded store of in-memory bed/crop previews, replacing older previews covered by newer ones.
pub struct PreviewStore {
    next_id: u64,
    entries: Vec<PreviewImage>,
}

impl Default for PreviewStore {
    fn default() -> Self {
        Self {
            next_id: 1,
            entries: Vec::new(),
        }
    }
}

impl PreviewStore {
    pub fn push_batch(&mut self, batch: Vec<(ScanArea, Vec<u8>)>) {
        for (area, jpeg) in batch {
            // Any older preview on the same source completely covered by the new one is obsolete.
            self.entries.retain(|old| !area.contains(old.area));
            let id = self.next_id;
            self.next_id += 1;
            self.entries.push(PreviewImage { id, area, jpeg });
        }
        while self.entries.len() > MAX_STORED_PREVIEWS {
            // Prefer keeping whole-bed base previews over older partial crop previews.
            let drop_idx = self.entries.iter().position(|p| !p.area.is_whole()).unwrap_or(0);
            self.entries.remove(drop_idx);
        }
    }

    pub fn infos(&self) -> Vec<PreviewInfo> {
        self.entries.iter().map(PreviewImage::info).collect()
    }

    pub fn get(&self, id: u64) -> Option<&PreviewImage> {
        self.entries.iter().find(|p| p.id == id)
    }

    pub fn latest(&self) -> Option<&PreviewImage> {
        self.entries.last()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

pub fn resolution_dpi(resolution: Resolution) -> u32 {
    match resolution {
        Resolution::Dpi200 => 200,
        Resolution::Dpi400 => 400,
        Resolution::Dpi800 => 800,
        Resolution::Dpi1600 => 1600,
        Resolution::Dpi3200 => 3200,
        Resolution::Dpi6400 => 6400,
    }
}

/// Map a physical [`ScanArea`] + target DPI to a hardware [`ScanConfig`] and desired output height.
///
/// The hardware always captures 16-bit linear RGB so gamma, ICC color management,
/// and Gray/Binary conversion happen in full 16-bit precision.
pub fn build_hw_scan_config(area: ScanArea, target_dpi: u32) -> (ScanConfig, u32) {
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CropPixelRect {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
}

pub fn crop_pixel_rect(
    bounding: ScanArea,
    crop_area: ScanArea,
    target_dpi: u32,
    out_width: u32,
    out_height: u32,
    is_single: bool,
) -> CropPixelRect {
    if is_single {
        return CropPixelRect {
            x: 0,
            y: 0,
            width: out_width,
            height: out_height,
        };
    }
    let rel_left_mm = (crop_area.left() - bounding.left()).max(0.0);
    let rel_top_mm = (crop_area.top() - bounding.top()).max(0.0);
    let x = (((rel_left_mm / 25.4) * target_dpi as f64).round() as u32).min(out_width - 1);
    let y = (((rel_top_mm / 25.4) * target_dpi as f64).round() as u32).min(out_height - 1);
    let width = (((crop_area.width() / 25.4) * target_dpi as f64).round() as u32)
        .max(1)
        .min(out_width - x);
    let height = (((crop_area.height() / 25.4) * target_dpi as f64).round() as u32)
        .max(1)
        .min(out_height - y);
    CropPixelRect { x, y, width, height }
}

pub fn encode_strip_jpeg(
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
