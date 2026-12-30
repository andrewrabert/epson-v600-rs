//! Pure-Rust post-processing, embedded ICC color management, streaming downsampling
//! (thumbnails and bed previews), and image format encoders (TIFF/BigTIFF, PNG, PPM,
//! JPEG, and lossless JPEG XL).

use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::Arc;

use chrono::{DateTime, Utc};
use epson_v600::scanner::{
    ColorCorrection, ColorSpace, Depth, Format, GammaCorrection, Mode, ScanArea, ScanSettings, Source,
};
use moxcms::{ColorProfile, Layout, RenderingIntent, Transform16BitExecutor, TransformOptions};
use zune_core::bit_depth::BitDepth as ZuneBitDepth;
use zune_core::colorspace::{
    ColorCharacteristics, ColorPrimaries, ColorSpace as ZuneColorSpace, SingleColorPrimary,
};
use zune_core::options::EncoderOptions;
use zune_jpegxl::JxlSimpleEncoder;

use crate::image::{ImageFormat, ImageMetadata, ImageSpec, StreamingImageWriter};

const ICC_REFLECTIVE: &[u8] = include_bytes!("../../../blobs/icc/color_correction/Reflective.icc");
const ICC_TRANSPARENT: &[u8] = include_bytes!("../../../blobs/icc/color_correction/Transparent.icc");

const ICC_ADOBE_RGB_1998: &[u8] = include_bytes!("../../../blobs/icc/color_space/Adobe RGB (1998).icc");
const ICC_EPSON_SRGB: &[u8] = include_bytes!("../../../blobs/icc/color_space/EPSON sRGB.icc");
const ICC_SRGB_IEC61966: &[u8] = include_bytes!("../../../blobs/icc/color_space/sRGB IEC61966-2.1.icc");

/// Dimensions of the preview JPEG covering the full flatbed glass (`215.9 × 297.18 mm`).
pub const PREVIEW_WIDTH: u32 = 868;
pub const PREVIEW_HEIGHT: u32 = 1195;

/// Maximum width or height of a scan's archive thumbnail JPEG.
pub const THUMBNAIL_MAX_SIDE: u32 = 128;

const PREVIEW_MM_TO_PX: f64 = PREVIEW_WIDTH as f64 / 215.9;

/// File extension (including leading dot) for a scan format.
pub fn format_extension(format: Format) -> &'static str {
    match format {
        Format::Jpeg => ".jpg",
        Format::JpegXl => ".jxl",
        Format::Png => ".png",
        Format::Ppm => ".ppm",
        Format::Tiff => ".tif",
    }
}

pub fn gamma_exponent(gamma: GammaCorrection) -> f64 {
    match gamma {
        GammaCorrection::Gamma1_0 => 1.0,
        GammaCorrection::Gamma1_8 => 1.8,
        GammaCorrection::Gamma2_0 => 2.0,
        GammaCorrection::Gamma2_2 => 2.2,
        GammaCorrection::Gamma2_4 => 2.4,
        GammaCorrection::Gamma2_8 => 2.8,
    }
}

pub fn input_icc_bytes(source: Source) -> &'static [u8] {
    match source {
        Source::Flatbed => ICC_REFLECTIVE,
        Source::TransparencyUnit => ICC_TRANSPARENT,
    }
}

pub fn output_icc_bytes(color_space: ColorSpace) -> Option<&'static [u8]> {
    match color_space {
        ColorSpace::None => None,
        ColorSpace::AdobeRgb1998 => Some(ICC_ADOBE_RGB_1998),
        ColorSpace::EpsonSrgb => Some(ICC_EPSON_SRGB),
        ColorSpace::SrgbIec61966 => Some(ICC_SRGB_IEC61966),
    }
}

/// Row-by-row 16-bit gamma + ICC color transform processor.
pub struct ColorProcessor {
    gamma_lut: Option<Box<[u16; 65536]>>,
    icc_transform: Option<Arc<Transform16BitExecutor>>,
    output_icc: Option<&'static [u8]>,
}

impl ColorProcessor {
    pub fn new(
        source: Source,
        gamma: GammaCorrection,
        color_correction: ColorCorrection,
        color_space: ColorSpace,
    ) -> Result<Self, String> {
        let exp = gamma_exponent(gamma);
        let gamma_lut = if (exp - 1.0).abs() > f64::EPSILON {
            let inv = 1.0 / exp;
            let mut lut = vec![0u16; 65536].into_boxed_slice();
            for (i, entry) in lut.iter_mut().enumerate() {
                let v = ((i as f64 / 65535.0).powf(inv) * 65535.0).round();
                *entry = v.clamp(0.0, 65535.0) as u16;
            }
            let arr: Box<[u16; 65536]> = lut
                .try_into()
                .map_err(|_| "gamma LUT size mismatch".to_string())?;
            Some(arr)
        } else {
            None
        };

        let output_icc = output_icc_bytes(color_space);
        let icc_transform = if let Some(dst_bytes) = output_icc {
            let src_profile = match color_correction {
                ColorCorrection::Yes => ColorProfile::new_from_slice(input_icc_bytes(source))
                    .map_err(|e| format!("failed to parse input ICC profile for {source}: {e:?}"))?,
                ColorCorrection::No => ColorProfile::new_srgb(),
            };
            let dst_profile = ColorProfile::new_from_slice(dst_bytes)
                .map_err(|e| format!("failed to parse output ICC profile for {color_space}: {e:?}"))?;
            let opts = TransformOptions {
                rendering_intent: RenderingIntent::RelativeColorimetric,
                ..TransformOptions::default()
            };
            let exec = src_profile
                .create_transform_16bit(Layout::Rgb, &dst_profile, Layout::Rgb, opts)
                .map_err(|e| format!("failed to create ICC transform ({source} -> {color_space}): {e:?}"))?;
            Some(exec)
        } else {
            None
        };

        Ok(Self {
            gamma_lut,
            icc_transform,
            output_icc,
        })
    }

    pub fn output_icc(&self) -> Option<&'static [u8]> {
        self.output_icc
    }

    /// Apply gamma and ICC color transform to a 16-bit RGB row in place (via `scratch`).
    pub fn process_rgb16(&self, row: &mut [u16], scratch: &mut Vec<u16>) -> Result<(), String> {
        if let Some(lut) = &self.gamma_lut {
            for sample in row.iter_mut() {
                *sample = lut[*sample as usize];
            }
        }
        if let Some(transform) = &self.icc_transform {
            scratch.resize(row.len(), 0);
            transform
                .transform(row, scratch)
                .map_err(|e| format!("ICC transform failed: {e:?}"))?;
            row.copy_from_slice(scratch);
        }
        Ok(())
    }
}

/// Convert a 16-bit RGB row into the requested [`Mode`] and [`Depth`] wire bytes (little-endian for 16-bit),
/// and simultaneously fill an 8-bit RGB preview row (`rgb8_preview`) reflecting the post-processed mode.
pub fn encode_mode_and_depth(
    rgb16: &[u16],
    mode: Mode,
    depth: Depth,
    out_bytes: &mut Vec<u8>,
    rgb8_preview: &mut Vec<u8>,
) {
    let pixels = rgb16.len() / 3;
    rgb8_preview.clear();
    rgb8_preview.reserve(pixels * 3);
    out_bytes.clear();

    match mode {
        Mode::Color => match depth {
            Depth::Bits8 => {
                out_bytes.reserve(pixels * 3);
                for &s in rgb16 {
                    let b = (s >> 8) as u8;
                    out_bytes.push(b);
                    rgb8_preview.push(b);
                }
            }
            Depth::Bits16 => {
                out_bytes.reserve(pixels * 6);
                for &s in rgb16 {
                    out_bytes.extend_from_slice(&s.to_le_bytes());
                    rgb8_preview.push((s >> 8) as u8);
                }
            }
        },
        Mode::Gray | Mode::Binary => {
            let is_binary = matches!(mode, Mode::Binary);
            match depth {
                Depth::Bits8 => out_bytes.reserve(pixels),
                Depth::Bits16 => out_bytes.reserve(pixels * 2),
            }
            for px in rgb16.as_chunks::<3>().0 {
                let luma16 =
                    ((2126u32 * u32::from(px[0]) + 7152u32 * u32::from(px[1]) + 722u32 * u32::from(px[2]))
                        / 10_000) as u16;
                let val16 = if is_binary {
                    if luma16 >= 32_768 { u16::MAX } else { 0 }
                } else {
                    luma16
                };
                let val8 = (val16 >> 8) as u8;
                rgb8_preview.extend_from_slice(&[val8, val8, val8]);
                match depth {
                    Depth::Bits8 => out_bytes.push(val8),
                    Depth::Bits16 => out_bytes.extend_from_slice(&val16.to_le_bytes()),
                }
            }
        }
    }
}

/// Unpack a raw little-endian 16-bit RGB scanline into `u16` samples.
pub fn unpack_u16_le(bytes: &[u8], out: &mut Vec<u16>) {
    out.clear();
    out.reserve(bytes.len() / 2);
    for pair in bytes.as_chunks::<2>().0 {
        out.push(u16::from_le_bytes([pair[0], pair[1]]));
    }
}

/// Constant-memory streaming vertical linear resampler for 16-bit RGB scanlines.
///
/// Used when the hardware Y DPI differs from the requested Y DPI (e.g. TPU at 200 dpi
/// scans hardware at 200×240 dpi and resamples vertically to 200×200 dpi).
pub struct VerticalResampler {
    src_h: u32,
    dst_h: u32,
    prev_y: Option<u32>,
    prev_row: Vec<u16>,
    next_dst_y: u32,
}

impl VerticalResampler {
    pub fn new(src_h: u32, dst_h: u32) -> Self {
        Self {
            src_h: src_h.max(1),
            dst_h: dst_h.max(1),
            prev_y: None,
            prev_row: Vec::new(),
            next_dst_y: 0,
        }
    }

    /// Feed one source scanline (`sy` in `0..src_h`) and invoke `emit` for every output
    /// scanline that can now be interpolated.
    pub fn push_row<E>(
        &mut self,
        sy: u32,
        row: &[u16],
        mut emit: impl FnMut(u32, &[u16]) -> Result<(), E>,
    ) -> Result<(), E> {
        if self.src_h == self.dst_h {
            self.next_dst_y = sy + 1;
            return emit(sy, row);
        }

        let mut interp = Vec::new();
        while self.next_dst_y < self.dst_h {
            let src_pos = if self.dst_h <= 1 {
                0.0
            } else {
                (self.next_dst_y as f64) * ((self.src_h - 1) as f64) / ((self.dst_h - 1) as f64)
            };
            let y0 = (src_pos.floor() as u32).min(self.src_h - 1);
            let y1 = (y0 + 1).min(self.src_h - 1);

            if y1 > sy {
                break;
            }

            let dst_y = self.next_dst_y;
            self.next_dst_y += 1;

            if y0 == sy || self.prev_y != Some(y0) {
                emit(dst_y, row)?;
            } else {
                let frac = (src_pos - y0 as f64).clamp(0.0, 1.0);
                let w1 = (frac * 65536.0).round() as u32;
                let w0 = 65536 - w1;
                interp.clear();
                interp.reserve(row.len());
                for (&a, &b) in self.prev_row.iter().zip(row.iter()) {
                    let v = (u32::from(a) * w0 + u32::from(b) * w1 + 32768) >> 16;
                    interp.push(v.min(65535) as u16);
                }
                emit(dst_y, &interp)?;
            }
        }

        self.prev_row.clear();
        self.prev_row.extend_from_slice(row);
        self.prev_y = Some(sy);
        Ok(())
    }
}

/// Streaming box-filter / nearest resizer producing an 8-bit RGB image with constant RAM.
pub struct StreamingRgbResizer {
    src_w: u32,
    src_h: u32,
    dst_w: u32,
    dst_h: u32,
    sums: Vec<[u32; 3]>,
    counts: Vec<u32>,
}

impl StreamingRgbResizer {
    pub fn new(src_w: u32, src_h: u32, dst_w: u32, dst_h: u32) -> Self {
        let dst_w = dst_w.max(1);
        let dst_h = dst_h.max(1);
        let n = (dst_w as usize) * (dst_h as usize);
        Self {
            src_w: src_w.max(1),
            src_h: src_h.max(1),
            dst_w,
            dst_h,
            sums: vec![[0; 3]; n],
            counts: vec![0; n],
        }
    }

    /// Fit `(src_w, src_h)` inside `max_side × max_side` while keeping aspect ratio.
    pub fn fit_within(src_w: u32, src_h: u32, max_side: u32) -> Self {
        let (dst_w, dst_h) = if src_w >= src_h {
            let w = max_side.min(src_w).max(1);
            let h = ((src_h as f64 * w as f64 / src_w.max(1) as f64).round() as u32).max(1);
            (w, h)
        } else {
            let h = max_side.min(src_h).max(1);
            let w = ((src_w as f64 * h as f64 / src_h.max(1) as f64).round() as u32).max(1);
            (w, h)
        };
        Self::new(src_w, src_h, dst_w, dst_h)
    }

    pub fn dst_width(&self) -> u32 {
        self.dst_w
    }

    pub fn dst_height(&self) -> u32 {
        self.dst_h
    }

    /// How many destination rows from `0..dst_h` have been completely filled after
    /// pushing `lines_done` source rows (`0..=src_h`).
    pub fn ready_rows(&self, lines_done: u32) -> u32 {
        if lines_done == 0 {
            0
        } else if lines_done >= self.src_h {
            self.dst_h
        } else {
            ((u64::from(lines_done) * u64::from(self.dst_h)) / u64::from(self.src_h))
                .min(u64::from(self.dst_h)) as u32
        }
    }

    /// Snapshot destination rows `start_row..end_row` as packed 8-bit RGB without consuming the resizer.
    pub fn snapshot_row_range_rgb8(&self, start_row: u32, end_row: u32) -> Vec<u8> {
        let start = start_row.min(self.dst_h) as usize;
        let end = end_row.min(self.dst_h).max(start_row.min(self.dst_h)) as usize;
        let row_px = self.dst_w as usize;
        let start_px = start * row_px;
        let end_px = end * row_px;
        let mut out = Vec::with_capacity((end_px - start_px) * 3);
        for (sum, &c) in self.sums[start_px..end_px]
            .iter()
            .zip(&self.counts[start_px..end_px])
        {
            let c = c.max(1);
            let half = c / 2;
            out.push(((sum[0] + half) / c).min(255) as u8);
            out.push(((sum[1] + half) / c).min(255) as u8);
            out.push(((sum[2] + half) / c).min(255) as u8);
        }
        out
    }

    /// Accumulate one 8-bit RGB scanline (`sy` in `0..src_h`).
    pub fn push_rgb8_row(&mut self, sy: u32, rgb8: &[u8]) {
        if sy >= self.src_h {
            return;
        }
        let (dy0, dy1) = map_range(sy, self.src_h, self.dst_h);
        let dst_w = self.dst_w as usize;

        if self.src_w >= self.dst_w {
            // Downsampling horizontally (common path).
            for dy in dy0..dy1 {
                let row_off = dy * dst_w;
                for (sx, px) in rgb8.as_chunks::<3>().0.iter().enumerate() {
                    let dx = (sx as u64 * self.dst_w as u64 / self.src_w as u64) as usize;
                    let idx = row_off + dx.min(dst_w - 1);
                    self.sums[idx][0] += u32::from(px[0]);
                    self.sums[idx][1] += u32::from(px[1]);
                    self.sums[idx][2] += u32::from(px[2]);
                    self.counts[idx] += 1;
                }
            }
        } else {
            // Upsampling horizontally (tiny crops).
            for dy in dy0..dy1 {
                let row_off = dy * dst_w;
                for dx in 0..dst_w {
                    let sx = ((dx as u64 * self.src_w as u64 / self.dst_w as u64) as usize)
                        .min(self.src_w as usize - 1);
                    let p = sx * 3;
                    let idx = row_off + dx;
                    self.sums[idx][0] += u32::from(rgb8[p]);
                    self.sums[idx][1] += u32::from(rgb8[p + 1]);
                    self.sums[idx][2] += u32::from(rgb8[p + 2]);
                    self.counts[idx] += 1;
                }
            }
        }
    }

    /// Finalize into a packed 8-bit RGB buffer (`dst_w * dst_h * 3` bytes).
    pub fn finish_rgb8(self) -> Vec<u8> {
        let mut out = Vec::with_capacity(self.sums.len() * 3);
        for (sum, count) in self.sums.into_iter().zip(self.counts) {
            let c = count.max(1);
            let half = c / 2;
            out.push(((sum[0] + half) / c).min(255) as u8);
            out.push(((sum[1] + half) / c).min(255) as u8);
            out.push(((sum[2] + half) / c).min(255) as u8);
        }
        out
    }
}

fn map_range(src: u32, src_len: u32, dst_len: u32) -> (usize, usize) {
    if src_len >= dst_len {
        let d = ((src as u64 * dst_len as u64) / src_len as u64).min(dst_len as u64 - 1) as usize;
        (d, d + 1)
    } else {
        let d0 = ((src as u64 * dst_len as u64) / src_len as u64) as usize;
        let d1 = (((src as u64 + 1) * dst_len as u64) / src_len as u64)
            .max(d0 as u64 + 1)
            .min(dst_len as u64) as usize;
        (d0, d1)
    }
}

/// Computes `(dst_x, dst_y, dst_w, dst_h)` on the `868 × 1195` flatbed preview canvas.
pub fn preview_rect(area: ScanArea) -> (u32, u32, u32, u32) {
    let fbf = Source::Flatbed.bed();
    let is_full_flatbed = area.source() == Source::Flatbed
        && area.left().abs() < 1e-3
        && area.top().abs() < 1e-3
        && (area.width() - fbf.width).abs() < 0.1
        && (area.height() - fbf.height).abs() < 0.1;
    if is_full_flatbed {
        return (0, 0, PREVIEW_WIDTH, PREVIEW_HEIGHT);
    }

    let w = (area.width() * PREVIEW_MM_TO_PX)
        .round()
        .clamp(1.0, PREVIEW_WIDTH as f64) as u32;
    let h = (area.height() * PREVIEW_MM_TO_PX)
        .round()
        .clamp(1.0, PREVIEW_HEIGHT as f64) as u32;
    let x = (area.left() * PREVIEW_MM_TO_PX)
        .round()
        .clamp(0.0, (PREVIEW_WIDTH - w) as f64) as u32;
    let y = (area.top() * PREVIEW_MM_TO_PX)
        .round()
        .clamp(0.0, (PREVIEW_HEIGHT - h) as f64) as u32;
    (x, y, w, h)
}

/// Place a resized `w × h` RGB8 scan onto an `868 × 1195` flatbed canvas at `(x, y)`.
pub fn embed_on_preview_canvas(x: u32, y: u32, w: u32, h: u32, rgb8: &[u8]) -> Vec<u8> {
    if x == 0 && y == 0 && w == PREVIEW_WIDTH && h == PREVIEW_HEIGHT {
        return rgb8.to_vec();
    }
    let mut canvas = vec![0u8; (PREVIEW_WIDTH as usize) * (PREVIEW_HEIGHT as usize) * 3];
    let dst_stride = (PREVIEW_WIDTH as usize) * 3;
    let src_stride = (w as usize) * 3;
    for row in 0..(h as usize) {
        let dy = y as usize + row;
        if dy >= PREVIEW_HEIGHT as usize {
            break;
        }
        let dst_off = dy * dst_stride + (x as usize) * 3;
        let src_off = row * src_stride;
        let copy_len = src_stride.min(dst_stride.saturating_sub((x as usize) * 3));
        canvas[dst_off..dst_off + copy_len].copy_from_slice(&rgb8[src_off..src_off + copy_len]);
    }
    canvas
}

/// Parameters for encoding an 8-bit JPEG image.
#[derive(Debug, Clone, Copy)]
pub struct JpegOptions<'a> {
    pub width: u32,
    pub height: u32,
    pub channels: u8,
    pub quality: u8,
    pub dpi: Option<u16>,
    pub icc_profile: Option<&'a [u8]>,
}

/// Encode an 8-bit RGB or grayscale buffer to JPEG, optionally embedding an ICC profile and DPI.
pub fn encode_jpeg_to_writer<W: Write>(
    writer: W,
    rgb_or_gray: &[u8],
    opts: JpegOptions<'_>,
) -> Result<(), String> {
    let w =
        u16::try_from(opts.width).map_err(|_| format!("JPEG width {} exceeds maximum 65535", opts.width))?;
    let h = u16::try_from(opts.height)
        .map_err(|_| format!("JPEG height {} exceeds maximum 65535", opts.height))?;
    let color = match opts.channels {
        3 => jpeg_encoder::ColorType::Rgb,
        1 => jpeg_encoder::ColorType::Luma,
        other => return Err(format!("unsupported JPEG channel count {other}")),
    };
    let mut encoder = jpeg_encoder::Encoder::new(BufWriter::with_capacity(256 * 1024, writer), opts.quality);
    if let Some(dpi) = opts.dpi {
        encoder.set_density(jpeg_encoder::PixelDensity::dpi(dpi));
    }
    if let Some(icc) = opts.icc_profile {
        encoder
            .add_icc_profile(icc)
            .map_err(|e| format!("failed to embed ICC profile in JPEG: {e}"))?;
    }
    encoder
        .encode(rgb_or_gray, w, h, color)
        .map_err(|e| format!("failed to encode JPEG: {e}"))
}

/// Unified scan output file encoder supporting all 5 formats in pure Rust.
pub enum ScanFileEncoder {
    Streaming(StreamingImageWriter<File>),
    Jpeg {
        file: File,
        width: u32,
        height: u32,
        channels: u8,
        input_depth: Depth,
        dpi: u32,
        icc_profile: Option<&'static [u8]>,
        pixels8: Vec<u8>,
    },
    JpegXl {
        file: File,
        width: u32,
        height: u32,
        channels: u8,
        depth: Depth,
        color_space: ColorSpace,
        pixels: Vec<u8>,
    },
}

impl ScanFileEncoder {
    pub fn new(
        file: File,
        settings: &ScanSettings,
        width: u32,
        height: u32,
        dpi: u32,
        now: DateTime<Utc>,
        icc_profile: Option<&'static [u8]>,
    ) -> Result<Self, String> {
        let channels = match settings.mode {
            Mode::Color => 3,
            Mode::Gray | Mode::Binary => 1,
        };
        let bit_depth = match settings.depth {
            Depth::Bits8 => 8,
            Depth::Bits16 => 16,
        };
        let spec = ImageSpec {
            width,
            height,
            channels,
            bit_depth,
            x_dpi: dpi,
            y_dpi: dpi,
        };
        let date_time = now.format("%Y:%m:%d %H:%M:%S").to_string();
        let meta = ImageMetadata {
            make: Some("Epson"),
            model: Some("Perfection V600 Photo"),
            software: Some("Epson V600 Scanner Appliance"),
            date_time: Some(&date_time),
            icc_profile,
        };

        match settings.format {
            Format::Tiff => Ok(Self::Streaming(StreamingImageWriter::new_with_metadata(
                ImageFormat::Tiff,
                file,
                spec,
                meta,
            )?)),
            Format::Png => Ok(Self::Streaming(StreamingImageWriter::new_with_metadata(
                ImageFormat::Png,
                file,
                spec,
                meta,
            )?)),
            Format::Ppm => Ok(Self::Streaming(StreamingImageWriter::new(
                ImageFormat::Pnm,
                file,
                spec,
            )?)),
            Format::Jpeg => {
                let _ =
                    u16::try_from(width).map_err(|_| format!("JPEG width {width} exceeds maximum 65535"))?;
                let _ = u16::try_from(height)
                    .map_err(|_| format!("JPEG height {height} exceeds maximum 65535"))?;
                let cap = (width as usize)
                    .saturating_mul(height as usize)
                    .saturating_mul(channels as usize);
                Ok(Self::Jpeg {
                    file,
                    width,
                    height,
                    channels,
                    input_depth: settings.depth,
                    dpi,
                    icc_profile,
                    pixels8: Vec::with_capacity(cap),
                })
            }
            Format::JpegXl => {
                let bytes_per_sample = match settings.depth {
                    Depth::Bits8 => 1,
                    Depth::Bits16 => 2,
                };
                let cap = (width as usize)
                    .saturating_mul(height as usize)
                    .saturating_mul(channels as usize)
                    .saturating_mul(bytes_per_sample);
                Ok(Self::JpegXl {
                    file,
                    width,
                    height,
                    channels,
                    depth: settings.depth,
                    color_space: settings.color_space,
                    pixels: Vec::with_capacity(cap),
                })
            }
        }
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        match self {
            Self::Streaming(w) => w.write_row(row),
            Self::Jpeg {
                input_depth, pixels8, ..
            } => {
                match input_depth {
                    Depth::Bits8 => pixels8.extend_from_slice(row),
                    Depth::Bits16 => {
                        for pair in row.as_chunks::<2>().0 {
                            pixels8.push(pair[1]); // high byte of LE u16 == (v >> 8)
                        }
                    }
                }
                Ok(())
            }
            Self::JpegXl { depth, pixels, .. } => {
                match depth {
                    Depth::Bits8 => pixels.extend_from_slice(row),
                    Depth::Bits16 => {
                        // `zune-jpegxl` expects native-endian 16-bit samples.
                        if cfg!(target_endian = "little") {
                            pixels.extend_from_slice(row);
                        } else {
                            for pair in row.as_chunks::<2>().0 {
                                let v = u16::from_le_bytes([pair[0], pair[1]]);
                                pixels.extend_from_slice(&v.to_ne_bytes());
                            }
                        }
                    }
                }
                Ok(())
            }
        }
    }

    pub fn finish(self) -> Result<(), String> {
        match self {
            Self::Streaming(w) => w.finish(),
            Self::Jpeg {
                file,
                width,
                height,
                channels,
                dpi,
                icc_profile,
                pixels8,
                ..
            } => encode_jpeg_to_writer(
                file,
                &pixels8,
                JpegOptions {
                    width,
                    height,
                    channels,
                    quality: 92,
                    dpi: u16::try_from(dpi).ok(),
                    icc_profile,
                },
            ),
            Self::JpegXl {
                mut file,
                width,
                height,
                channels,
                depth,
                color_space,
                pixels,
            } => {
                let zune_cs = if channels == 3 {
                    ZuneColorSpace::RGB
                } else {
                    ZuneColorSpace::Luma
                };
                let zune_depth = match depth {
                    Depth::Bits8 => ZuneBitDepth::Eight,
                    Depth::Bits16 => ZuneBitDepth::Sixteen,
                };
                let opts = EncoderOptions::new(width as usize, height as usize, zune_cs, zune_depth);
                let mut enc = JxlSimpleEncoder::new(&pixels, opts);
                match color_space {
                    ColorSpace::SrgbIec61966 | ColorSpace::EpsonSrgb => {
                        enc.set_color_characteristics(ColorCharacteristics::sRGB);
                    }
                    ColorSpace::AdobeRgb1998 => {
                        enc.set_color_characteristics(ColorCharacteristics::Gamma2p2);
                        enc.set_color_primaries(ColorPrimaries {
                            red: SingleColorPrimary {
                                x: 0.64,
                                y: 0.33,
                                z: 0.03,
                            },
                            green: SingleColorPrimary {
                                x: 0.21,
                                y: 0.71,
                                z: 0.08,
                            },
                            blue: SingleColorPrimary {
                                x: 0.15,
                                y: 0.06,
                                z: 0.79,
                            },
                            white_point: SingleColorPrimary {
                                x: 0.3127,
                                y: 0.3290,
                                z: 0.3583,
                            },
                        });
                    }
                    ColorSpace::None => {}
                }
                let mut encoded = Vec::new();
                enc.encode(&mut encoded)
                    .map_err(|e| format!("failed to encode JPEG XL: {e:?}"))?;
                file.write_all(&encoded)
                    .and_then(|()| file.flush())
                    .map_err(|e| format!("failed to write JPEG XL file: {e}"))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epson_v600::scanner::Resolution;

    #[test]
    fn all_embedded_icc_profile_combinations_transform_cleanly() {
        let mid_rgb = [32768u16, 24000, 18000];
        for source in [Source::Flatbed, Source::TransparencyUnit] {
            for cc in [ColorCorrection::Yes, ColorCorrection::No] {
                for cs in [
                    ColorSpace::None,
                    ColorSpace::SrgbIec61966,
                    ColorSpace::EpsonSrgb,
                    ColorSpace::AdobeRgb1998,
                ] {
                    let proc = ColorProcessor::new(source, GammaCorrection::Gamma2_2, cc, cs)
                        .expect("ICC processor should construct cleanly");
                    let mut row = vec![
                        0u16, 0, 0, mid_rgb[0], mid_rgb[1], mid_rgb[2], 65535, 65535, 65535,
                    ];
                    let mut scratch = Vec::new();
                    proc.process_rgb16(&mut row, &mut scratch)
                        .expect("ICC row transform should succeed");
                    // White stays bright and black stays dark.
                    assert!(row[0] < 4000 && row[1] < 4000 && row[2] < 4000);
                    assert!(row[6] > 60000 && row[7] > 60000 && row[8] > 60000);
                    assert_eq!(proc.output_icc().is_some(), cs != ColorSpace::None);
                }
            }
        }

        // Verify scanner input profile (ColorCorrection::Yes) actually changes colors vs No.
        let with_cc = ColorProcessor::new(
            Source::Flatbed,
            GammaCorrection::Gamma2_2,
            ColorCorrection::Yes,
            ColorSpace::SrgbIec61966,
        )
        .unwrap();
        let without_cc = ColorProcessor::new(
            Source::Flatbed,
            GammaCorrection::Gamma2_2,
            ColorCorrection::No,
            ColorSpace::SrgbIec61966,
        )
        .unwrap();
        let mut a = mid_rgb.to_vec();
        let mut b = mid_rgb.to_vec();
        let mut scratch = Vec::new();
        with_cc.process_rgb16(&mut a, &mut scratch).unwrap();
        without_cc.process_rgb16(&mut b, &mut scratch).unwrap();
        assert_ne!(
            a, b,
            "Reflective.icc should alter colors relative to sRGB fallback"
        );
    }

    #[test]
    fn gamma_lut_brightens_linear_midtones() {
        let proc = ColorProcessor::new(
            Source::Flatbed,
            GammaCorrection::Gamma2_2,
            ColorCorrection::No,
            ColorSpace::None,
        )
        .unwrap();
        let mut row = vec![0u16, 32768, 65535];
        let mut scratch = Vec::new();
        proc.process_rgb16(&mut row, &mut scratch).unwrap();
        assert_eq!(row[0], 0);
        assert!((row[1] as i32 - 47824).abs() <= 2);
        assert_eq!(row[2], 65535);
    }

    #[test]
    fn vertical_resampler_maps_240_to_200_smoothly() {
        let mut resampler = VerticalResampler::new(24, 20);
        let mut emitted = Vec::new();
        for sy in 0..24u32 {
            let val = ((sy * 65535) / 23) as u16;
            let row = [val, val, val];
            resampler
                .push_row(sy, &row, |dy, out| -> Result<(), ()> {
                    emitted.push((dy, out[0]));
                    Ok(())
                })
                .unwrap();
        }
        assert_eq!(emitted.len(), 20);
        assert_eq!(emitted[0], (0, 0));
        assert_eq!(emitted[19], (19, 65535));
        for pair in emitted.windows(2) {
            assert!(pair[1].1 >= pair[0].1);
        }
    }

    #[test]
    fn all_five_formats_encode_with_icc_metadata() {
        let dir = tempfile::tempdir().unwrap();
        let icc = output_icc_bytes(ColorSpace::SrgbIec61966);
        let now = Utc::now();

        for (format, mode, depth) in [
            (Format::Tiff, Mode::Color, Depth::Bits16),
            (Format::Png, Mode::Color, Depth::Bits8),
            (Format::Ppm, Mode::Color, Depth::Bits16),
            (Format::Jpeg, Mode::Color, Depth::Bits8),
            (Format::JpegXl, Mode::Color, Depth::Bits16),
            (Format::JpegXl, Mode::Gray, Depth::Bits8),
            (Format::Tiff, Mode::Binary, Depth::Bits8),
        ] {
            let settings = ScanSettings {
                mode,
                depth,
                format,
                resolution: Resolution::Dpi200,
                color_space: ColorSpace::SrgbIec61966,
                ..ScanSettings::default()
            };
            let path = dir.path().join(format!(
                "test_{format}_{mode}_{depth}{}",
                format_extension(format)
            ));
            let file = File::create(&path).unwrap();
            let mut enc = ScanFileEncoder::new(file, &settings, 8, 4, 200, now, icc).unwrap();
            let mut row_bytes = Vec::new();
            let mut preview_rgb8 = Vec::new();
            let rgb16 = [10000u16, 30000, 50000].repeat(8);
            encode_mode_and_depth(&rgb16, mode, depth, &mut row_bytes, &mut preview_rgb8);
            for _ in 0..4 {
                enc.write_row(&row_bytes).unwrap();
            }
            enc.finish().unwrap();

            let data = std::fs::read(&path).unwrap();
            match format {
                Format::Tiff => {
                    assert_eq!(&data[0..4], b"II\x2a\x00");
                    // ICCProfile tag 34675 (0x8773) appears in the IFD.
                    assert!(data.windows(2).any(|w| w == 34675u16.to_le_bytes()));
                }
                Format::Png => {
                    assert_eq!(&data[0..8], b"\x89PNG\r\n\x1a\n");
                    assert!(data.windows(4).any(|w| w == b"iCCP"));
                }
                Format::Ppm => assert!(data.starts_with(b"P6\n8 4\n65535\n")),
                Format::Jpeg => {
                    assert_eq!(&data[0..2], &[0xFF, 0xD8]);
                    assert!(data.windows(12).any(|w| w == b"ICC_PROFILE\0"));
                }
                Format::JpegXl => {
                    assert_eq!(&data[0..2], &[0xFF, 0x0A]);
                }
            }
        }
    }

    #[test]
    fn resizer_progressive_snapshots_match_final_rows() {
        // Downsampling: 20 rows -> 5 rows (4 source rows per destination row).
        let mut down = StreamingRgbResizer::new(4, 20, 2, 5);
        assert_eq!(down.ready_rows(0), 0);
        for y in 0..8u32 {
            let v = (y * 10) as u8;
            down.push_rgb8_row(y, &[v, v + 1, v + 2].repeat(4));
        }
        let ready = down.ready_rows(8);
        assert_eq!(ready, 2);
        let band0 = down.snapshot_row_range_rgb8(0, ready);
        for y in 8..20u32 {
            let v = (y * 10) as u8;
            down.push_rgb8_row(y, &[v, v + 1, v + 2].repeat(4));
        }
        let band1 = down.snapshot_row_range_rgb8(ready, 5);
        let full = down.finish_rgb8();
        assert_eq!(band0, full[..band0.len()]);
        assert_eq!(band1, full[band0.len()..]);

        // Upsampling: 4 rows -> 10 rows.
        let mut up = StreamingRgbResizer::new(2, 4, 4, 10);
        up.push_rgb8_row(0, &[10, 20, 30, 40, 50, 60]);
        up.push_rgb8_row(1, &[70, 80, 90, 100, 110, 120]);
        let up_ready = up.ready_rows(2);
        assert_eq!(up_ready, 5);
        let up_band0 = up.snapshot_row_range_rgb8(0, up_ready);
        up.push_rgb8_row(2, &[130, 140, 150, 160, 170, 180]);
        up.push_rgb8_row(3, &[190, 200, 210, 220, 230, 240]);
        let up_band1 = up.snapshot_row_range_rgb8(up_ready, 10);
        let up_full = up.finish_rgb8();
        assert_eq!(up_band0, up_full[..up_band0.len()]);
        assert_eq!(up_band1, up_full[up_band0.len()..]);
    }
}
