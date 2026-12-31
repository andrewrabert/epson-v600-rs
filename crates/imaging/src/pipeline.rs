//! Hardware scan geometry, crop pixel rects, progressive preview strip encoding,
//! and bounded in-memory preview storage shared across native and WebUSB backends.

use epson_v600::scanner::{
    FbfLampMode, HwGammaMode, LampPowerPct, PreviewInfo, PreviewStrip, Resolution, ScanArea, ScanSettings,
    Source, TpuMode,
};
use esint_v600::driver::{
    ColorMode, FbfLamp, GammaConfig, LampPower, ManualExposure, ScanConfig, ScanSource,
};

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

/// Map domain [`Source`] and optional [`TpuMode`] to the hardware [`ScanSource`].
pub fn hw_scan_source(source: Source, tpu_mode: TpuMode) -> ScanSource {
    match source {
        Source::Flatbed => ScanSource::Flatbed,
        Source::TransparencyUnit => match tpu_mode {
            TpuMode::Positive => ScanSource::TpuPositive,
            TpuMode::Negative => ScanSource::TpuNegative,
            TpuMode::Area2Positive => ScanSource::TpuArea2Positive,
            TpuMode::Area2Negative => ScanSource::TpuArea2Negative,
            TpuMode::Ir => ScanSource::TpuIr,
            TpuMode::IrMode6 => ScanSource::TpuIrMode6,
        },
    }
}

/// Pick the smallest native hardware `(x_dpi, y_dpi)` greater than or equal to
/// `(target_x_dpi, target_y_dpi)` for `hw_source`, falling back to the maximum supported DPI.
pub fn select_hw_dpis(hw_source: ScanSource, target_x_dpi: u32, target_y_dpi: u32) -> (u32, u32) {
    let (x, y, _) = select_hw_dpis_for_mode(hw_source, target_x_dpi, target_y_dpi, false);
    (x, y)
}

/// Pick native hardware `(x_dpi, y_dpi, effective_high_speed)` for `hw_source`,
/// supporting both normal and high-speed timing tables (and auto-enabling high-speed when an exact
/// requested DPI only exists in the high-speed table group).
pub fn select_hw_dpis_for_mode(
    hw_source: ScanSource,
    target_x_dpi: u32,
    target_y_dpi: u32,
    high_speed: bool,
) -> (u32, u32, bool) {
    let normal_x = hw_source.supported_x_dpis(false);
    let normal_y = hw_source.supported_y_dpis(false);
    let hs_x = hw_source.supported_x_dpis(true);
    let hs_y = hw_source.supported_y_dpis(true);

    let needs_hs = !hw_source.is_ir()
        && (high_speed
            || (!normal_x.contains(&target_x_dpi) && hs_x.contains(&target_x_dpi))
            || (!normal_y.contains(&target_y_dpi) && hs_y.contains(&target_y_dpi)));

    let (x_dpis, y_dpis) = if needs_hs {
        (&hs_x, &hs_y)
    } else {
        (&normal_x, &normal_y)
    };
    let hw_x = x_dpis
        .iter()
        .copied()
        .find(|&d| d >= target_x_dpi)
        .or_else(|| x_dpis.last().copied())
        .unwrap_or(200);
    let mut hw_y = y_dpis
        .iter()
        .copied()
        .find(|&d| d >= target_y_dpi)
        .or_else(|| y_dpis.last().copied())
        .unwrap_or(200);
    // Flatbed X DPI >= 3200 requires hardware Y DPI >= 400 and divisible by 400.
    if !hw_source.is_tpu() && hw_x >= 3200 && (hw_y < 400 || hw_y % 400 != 0) {
        hw_y = y_dpis
            .iter()
            .copied()
            .find(|&d| d >= hw_y.max(400) && d % 400 == 0)
            .unwrap_or(400);
    }
    (hw_x, hw_y, needs_hs)
}

/// Map a physical [`ScanArea`] + [`ScanSettings`] (including all advanced hardware options)
/// to `(ScanConfig, out_width, out_height, target_x_dpi, target_y_dpi)`.
///
/// When `target_dpi_override` is `Some` (e.g. `200` for preview passes), it overrides both
/// resolution and custom X/Y DPIs.
pub fn build_hw_scan_config_from_settings(
    area: ScanArea,
    settings: &ScanSettings,
    target_dpi_override: Option<u32>,
) -> (ScanConfig, u32, u32, u32, u32) {
    let adv = &settings.advanced;
    let hw_source = hw_scan_source(area.source(), adv.tpu_mode);
    let (target_x_dpi, target_y_dpi) = match target_dpi_override {
        Some(dpi) => (dpi, dpi),
        None => {
            let base = resolution_dpi(settings.resolution);
            (adv.custom_x_dpi.unwrap_or(base), adv.custom_y_dpi.unwrap_or(base))
        }
    };

    let (hw_x_dpi, hw_y_dpi, eff_high_speed) =
        select_hw_dpis_for_mode(hw_source, target_x_dpi, target_y_dpi, adv.high_speed);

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

    let out_width = if hw_x_dpi == target_x_dpi {
        width
    } else {
        (((area.width() / 25.4) * target_x_dpi as f64).round() as u32).max(1)
    };
    let out_height = if hw_y_dpi == target_y_dpi {
        hw_height
    } else {
        (((area.height() / 25.4) * target_y_dpi as f64).round() as u32).max(1)
    };

    let fbf_lamp = match adv.fbf_lamp {
        FbfLampMode::Dual => FbfLamp::Dual,
        FbfLampMode::Main => FbfLamp::Main,
        FbfLampMode::Sub => FbfLamp::Sub,
    };
    let lamp_power = match adv.lamp_power {
        LampPowerPct::Full100 => LampPower::Full100,
        LampPowerPct::Pct85 => LampPower::Pct85,
        LampPowerPct::Pct58 => LampPower::Pct58,
        LampPowerPct::Pct3 => LampPower::Pct3,
    };
    let gamma = match adv.hw_gamma {
        HwGammaMode::Linear => GammaConfig {
            hw_mode: 3,
            user_luts: None,
        },
        HwGammaMode::Power1_8 => GammaConfig {
            hw_mode: 4,
            user_luts: None,
        },
        HwGammaMode::Custom => {
            let lut = GammaConfig::power_lut(adv.hw_gamma_value);
            GammaConfig {
                hw_mode: 3,
                user_luts: Some([lut, lut, lut]),
            }
        }
    };

    // Fast 1E 68 / 1E 48 preset mode requires 8-bit depth from hardware.
    let bit_depth = if adv.fast_mode { 8 } else { 16 };

    let cfg = ScanConfig {
        source: hw_source,
        x_dpi: hw_x_dpi,
        y_dpi: hw_y_dpi,
        x_offset,
        y_offset,
        width,
        height: hw_height,
        color_mode: ColorMode::Color,
        bit_depth,
        threshold: adv.binary_threshold,
        gamma,
        fbf_lamp,
        lamp_power,
        disable_shading: adv.disable_shading,
        high_speed: eff_high_speed,
        fast_mode: adv.fast_mode,
        exposure: ManualExposure {
            afe_offsets: adv.exposure.afe_offsets,
            afe_gains: adv.exposure.afe_gains,
            lamp_pwm_us: adv.exposure.lamp_pwm_us,
            shutters_us: adv.exposure.shutters_us,
            skip_calibration: adv.exposure.skip_calibration,
        },
        warmup_timeout_secs: adv.warmup_timeout_secs.clamp(1, 600),
    };
    (cfg, out_width, out_height, target_x_dpi, target_y_dpi)
}

/// Map a physical [`ScanArea`] + arbitrary target `(target_x_dpi, target_y_dpi)` to a native
/// hardware [`ScanConfig`] and desired output `(out_width, out_height)` in pixels.
///
/// The hardware always captures 16-bit linear RGB so gamma, ICC color management,
/// horizontal/vertical resampling, and Gray/Binary conversion happen in full 16-bit precision.
pub fn build_hw_scan_config_xy(
    area: ScanArea,
    target_x_dpi: u32,
    target_y_dpi: u32,
) -> (ScanConfig, u32, u32) {
    let hw_source = match area.source() {
        Source::Flatbed => ScanSource::Flatbed,
        Source::TransparencyUnit => ScanSource::TpuPositive,
    };
    let (hw_x_dpi, hw_y_dpi) = select_hw_dpis(hw_source, target_x_dpi, target_y_dpi);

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

    let out_width = if hw_x_dpi == target_x_dpi {
        width
    } else {
        (((area.width() / 25.4) * target_x_dpi as f64).round() as u32).max(1)
    };
    let out_height = if hw_y_dpi == target_y_dpi {
        hw_height
    } else {
        (((area.height() / 25.4) * target_y_dpi as f64).round() as u32).max(1)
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
    (cfg, out_width, out_height)
}

/// Map a physical [`ScanArea`] + symmetric target DPI to a hardware [`ScanConfig`] and desired
/// output height.
///
/// The hardware always captures 16-bit linear RGB so gamma, ICC color management,
/// and Gray/Binary conversion happen in full 16-bit precision.
pub fn build_hw_scan_config(area: ScanArea, target_dpi: u32) -> (ScanConfig, u32) {
    let (cfg, _out_width, out_height) = build_hw_scan_config_xy(area, target_dpi, target_dpi);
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
    crop_pixel_rect_xy(
        bounding, crop_area, target_dpi, target_dpi, out_width, out_height, is_single,
    )
}

pub fn crop_pixel_rect_xy(
    bounding: ScanArea,
    crop_area: ScanArea,
    target_x_dpi: u32,
    target_y_dpi: u32,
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
    let x = (((rel_left_mm / 25.4) * target_x_dpi as f64).round() as u32).min(out_width - 1);
    let y = (((rel_top_mm / 25.4) * target_y_dpi as f64).round() as u32).min(out_height - 1);
    let width = (((crop_area.width() / 25.4) * target_x_dpi as f64).round() as u32)
        .max(1)
        .min(out_width - x);
    let height = (((crop_area.height() / 25.4) * target_y_dpi as f64).round() as u32)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn select_hw_dpis_maps_airscan_resolutions_for_flatbed_and_tpu() {
        assert_eq!(select_hw_dpis(ScanSource::Flatbed, 75, 75), (200, 200));
        assert_eq!(select_hw_dpis(ScanSource::Flatbed, 150, 150), (200, 200));
        assert_eq!(select_hw_dpis(ScanSource::Flatbed, 200, 200), (200, 200));
        assert_eq!(select_hw_dpis(ScanSource::Flatbed, 300, 300), (400, 320));
        assert_eq!(select_hw_dpis(ScanSource::Flatbed, 600, 600), (600, 600));
        assert_eq!(select_hw_dpis(ScanSource::Flatbed, 1200, 1200), (1200, 1200));

        assert_eq!(select_hw_dpis(ScanSource::TpuPositive, 100, 100), (100, 120));
        assert_eq!(select_hw_dpis(ScanSource::TpuPositive, 200, 200), (200, 240));
        assert_eq!(select_hw_dpis(ScanSource::TpuPositive, 300, 300), (300, 320));
        assert_eq!(select_hw_dpis(ScanSource::TpuPositive, 600, 600), (600, 800));
        assert_eq!(select_hw_dpis(ScanSource::TpuPositive, 1200, 1200), (1200, 1200));
    }

    #[test]
    fn build_hw_scan_config_xy_computes_resampled_output_dimensions() {
        let area = ScanArea::clamped(Source::Flatbed, 0.0, 0.0, 25.4, 25.4); // 1×1 inch
        let (cfg, out_w, out_h) = build_hw_scan_config_xy(area, 300, 300);
        assert_eq!((cfg.x_dpi, cfg.y_dpi), (400, 320));
        assert_eq!((cfg.width, cfg.height), (400, 320));
        assert_eq!((out_w, out_h), (300, 300));
    }
}
