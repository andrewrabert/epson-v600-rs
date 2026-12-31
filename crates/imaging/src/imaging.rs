//! Pure-Rust post-processing, embedded ICC color management, streaming downsampling
//! (thumbnails and bed previews), and image format encoders (TIFF/BigTIFF, PNG, PPM,
//! JPEG, and lossless JPEG XL).

use std::fs::{self, File};
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::PathBuf;
use std::sync::Arc;

use chrono::{DateTime, Utc};
use epson_v600::scanner::{
    ColorCorrection, ColorSpace, Depth, DropoutChannel, Format, GammaCorrection, Mode, Rotation,
    ScanSettings, Source,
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

/// Maximum width or height of an in-memory preview JPEG.
pub const PREVIEW_MAX_SIDE: u32 = 1600;

/// Maximum width or height of a scan's archive thumbnail JPEG.
pub const THUMBNAIL_MAX_SIDE: u32 = 128;

/// Uncompressed scan buffers larger than this spill to a temporary staging file during rotation.
pub const ROTATE_IN_MEMORY_LIMIT: usize = 128 * 1024 * 1024;

/// Target memory budget per band pass when rotating from a disk-backed staging file.
const ROTATE_DISK_BAND_BYTES: usize = 32 * 1024 * 1024;

/// Output dimensions after applying `rotation` to a `width × height` image.
pub fn rotated_dimensions(width: u32, height: u32, rotation: Rotation) -> (u32, u32) {
    if rotation.swaps_axes() {
        (height, width)
    } else {
        (width, height)
    }
}

/// Number of encoded bytes per pixel produced by [`encode_mode_and_depth`].
pub fn encoded_bytes_per_pixel(mode: Mode, depth: Depth) -> usize {
    encoded_bytes_per_pixel_advanced(mode, depth, DropoutChannel::None)
}

/// Number of encoded bytes per pixel accounting for optional color dropout.
pub fn encoded_bytes_per_pixel_advanced(mode: Mode, depth: Depth, dropout: DropoutChannel) -> usize {
    let channels = match (dropout, mode) {
        (DropoutChannel::None, Mode::Color) => 3,
        _ => 1,
    };
    let bytes_per_sample = match depth {
        Depth::Bits8 => 1,
        Depth::Bits16 => 2,
    };
    channels * bytes_per_sample
}

/// Losslessly rotates a tightly packed `src_w × src_h` pixel buffer (`bpp` bytes per pixel)
/// clockwise by `rotation`, returning `(dst_w, dst_h, dst_pixels)`.
pub fn rotate_pixels(
    src: &[u8],
    src_w: u32,
    src_h: u32,
    bpp: usize,
    rotation: Rotation,
) -> (u32, u32, Vec<u8>) {
    let (dst_w, dst_h) = rotated_dimensions(src_w, src_h, rotation);
    if rotation == Rotation::Deg0 {
        return (dst_w, dst_h, src.to_vec());
    }
    let sw = src_w as usize;
    let sh = src_h as usize;
    let dw = dst_w as usize;
    let dh = dst_h as usize;
    let mut dst = vec![0u8; dw * dh * bpp];
    let mut row_buf = vec![0u8; dw * bpp];
    for dy in 0..dh {
        extract_rotated_row_from_slice(src, sw, sh, bpp, rotation, dy, &mut row_buf);
        let off = dy * dw * bpp;
        dst[off..off + dw * bpp].copy_from_slice(&row_buf);
    }
    (dst_w, dst_h, dst)
}

fn extract_rotated_row_from_slice(
    src: &[u8],
    sw: usize,
    sh: usize,
    bpp: usize,
    rotation: Rotation,
    dy: usize,
    out_row: &mut [u8],
) {
    match rotation {
        Rotation::Deg0 => {
            let off = dy * sw * bpp;
            out_row.copy_from_slice(&src[off..off + sw * bpp]);
        }
        Rotation::Deg90 => {
            let sx = dy;
            for dx in 0..sh {
                let sy = sh - 1 - dx;
                let src_off = (sy * sw + sx) * bpp;
                let dst_off = dx * bpp;
                out_row[dst_off..dst_off + bpp].copy_from_slice(&src[src_off..src_off + bpp]);
            }
        }
        Rotation::Deg180 => {
            let sy = sh - 1 - dy;
            for dx in 0..sw {
                let sx = sw - 1 - dx;
                let src_off = (sy * sw + sx) * bpp;
                let dst_off = dx * bpp;
                out_row[dst_off..dst_off + bpp].copy_from_slice(&src[src_off..src_off + bpp]);
            }
        }
        Rotation::Deg270 => {
            let sx = sw - 1 - dy;
            for dx in 0..sh {
                let sy = dx;
                let src_off = (sy * sw + sx) * bpp;
                let dst_off = dx * bpp;
                out_row[dst_off..dst_off + bpp].copy_from_slice(&src[src_off..src_off + bpp]);
            }
        }
    }
}

/// Removes a temporary raw pixel buffer on drop if still present.
struct TempRawPath(PathBuf);

impl Drop for TempRawPath {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

/// Wraps [`ScanFileEncoder`] to apply lossless 90°/180°/270° rotation.
///
/// For `0°`, rows stream straight through with zero buffering. For non-zero rotations,
/// rows are buffered in RAM up to 128 MiB and spilled to a temporary staging file above that.
pub struct RotatingScanEncoder<W: Write + 'static = File> {
    inner: RotatingScanEncoderInner<W>,
}

enum RotatingScanEncoderInner<W: Write + 'static> {
    Direct(ScanFileEncoder<W>),
    Memory {
        encoder: ScanFileEncoder<W>,
        src_w: u32,
        src_h: u32,
        bpp: usize,
        rotation: Rotation,
        buf: Vec<u8>,
    },
    Disk {
        encoder: ScanFileEncoder<W>,
        src_w: u32,
        src_h: u32,
        bpp: usize,
        rotation: Rotation,
        writer: BufWriter<File>,
        temp_path: TempRawPath,
    },
}

impl<W: Write + 'static> RotatingScanEncoder<W> {
    pub fn new(
        encoder: ScanFileEncoder<W>,
        src_w: u32,
        src_h: u32,
        bpp: usize,
        rotation: Rotation,
        temp_raw_path: Option<PathBuf>,
    ) -> Result<Self, String> {
        Self::with_memory_limit(
            encoder,
            src_w,
            src_h,
            bpp,
            rotation,
            temp_raw_path,
            ROTATE_IN_MEMORY_LIMIT,
        )
    }

    pub fn with_memory_limit(
        encoder: ScanFileEncoder<W>,
        src_w: u32,
        src_h: u32,
        bpp: usize,
        rotation: Rotation,
        temp_raw_path: Option<PathBuf>,
        memory_limit: usize,
    ) -> Result<Self, String> {
        if rotation == Rotation::Deg0 {
            return Ok(Self {
                inner: RotatingScanEncoderInner::Direct(encoder),
            });
        }
        let total_bytes = (src_w as usize)
            .saturating_mul(src_h as usize)
            .saturating_mul(bpp);
        if total_bytes <= memory_limit {
            Ok(Self {
                inner: RotatingScanEncoderInner::Memory {
                    encoder,
                    src_w,
                    src_h,
                    bpp,
                    rotation,
                    buf: Vec::with_capacity(total_bytes),
                },
            })
        } else {
            let path = temp_raw_path
                .ok_or_else(|| "missing staging path for large rotated scan buffer".to_string())?;
            if let Some(parent) = path.parent() {
                fs::create_dir_all(parent).map_err(|e| format!("failed to create staging dir: {e}"))?;
            }
            let file = File::create(&path)
                .map_err(|e| format!("failed to create temporary rotation buffer: {e}"))?;
            Ok(Self {
                inner: RotatingScanEncoderInner::Disk {
                    encoder,
                    src_w,
                    src_h,
                    bpp,
                    rotation,
                    writer: BufWriter::with_capacity(256 * 1024, file),
                    temp_path: TempRawPath(path),
                },
            })
        }
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        match &mut self.inner {
            RotatingScanEncoderInner::Direct(enc) => enc.write_row(row),
            RotatingScanEncoderInner::Memory { buf, .. } => {
                buf.extend_from_slice(row);
                Ok(())
            }
            RotatingScanEncoderInner::Disk { writer, .. } => writer
                .write_all(row)
                .map_err(|e| format!("failed to write temporary rotation buffer: {e}")),
        }
    }

    /// Emits all rotated rows to the underlying encoder and finalizes the output file.
    /// Returns `Ok(false)` if `is_cancelled()` becomes true mid-rotation.
    pub fn finish(self, is_cancelled: impl Fn() -> bool) -> Result<bool, String> {
        match self.inner {
            RotatingScanEncoderInner::Direct(enc) => {
                if is_cancelled() {
                    return Ok(false);
                }
                enc.finish()?;
                Ok(true)
            }
            RotatingScanEncoderInner::Memory {
                mut encoder,
                src_w,
                src_h,
                bpp,
                rotation,
                buf,
            } => {
                let sw = src_w as usize;
                let sh = src_h as usize;
                let expected = sw * sh * bpp;
                if buf.len() != expected {
                    return Err(format!(
                        "incomplete scan buffer for rotation: got {} bytes, expected {expected}",
                        buf.len()
                    ));
                }
                let (dst_w, dst_h) = rotated_dimensions(src_w, src_h, rotation);
                let mut out_row = vec![0u8; dst_w as usize * bpp];
                for dy in 0..(dst_h as usize) {
                    if (dy & 63) == 0 && is_cancelled() {
                        return Ok(false);
                    }
                    extract_rotated_row_from_slice(&buf, sw, sh, bpp, rotation, dy, &mut out_row);
                    encoder.write_row(&out_row)?;
                }
                if is_cancelled() {
                    return Ok(false);
                }
                encoder.finish()?;
                Ok(true)
            }
            RotatingScanEncoderInner::Disk {
                mut encoder,
                src_w,
                src_h,
                bpp,
                rotation,
                mut writer,
                temp_path,
            } => {
                writer
                    .flush()
                    .map_err(|e| format!("failed to flush temporary rotation buffer: {e}"))?;
                drop(writer);

                let mut file = File::open(&temp_path.0)
                    .map_err(|e| format!("failed to reopen temporary rotation buffer: {e}"))?;
                let sw = src_w as usize;
                let sh = src_h as usize;
                let src_stride = (sw * bpp) as u64;

                match rotation {
                    Rotation::Deg0 => {}
                    Rotation::Deg180 => {
                        let mut src_row = vec![0u8; sw * bpp];
                        let mut out_row = vec![0u8; sw * bpp];
                        for dy in 0..sh {
                            if (dy & 63) == 0 && is_cancelled() {
                                return Ok(false);
                            }
                            let sy = sh - 1 - dy;
                            file.seek(SeekFrom::Start(sy as u64 * src_stride))
                                .and_then(|_| file.read_exact(&mut src_row))
                                .map_err(|e| format!("failed reading temporary rotation buffer: {e}"))?;
                            for dx in 0..sw {
                                let sx = sw - 1 - dx;
                                out_row[dx * bpp..(dx + 1) * bpp]
                                    .copy_from_slice(&src_row[sx * bpp..(sx + 1) * bpp]);
                            }
                            encoder.write_row(&out_row)?;
                        }
                    }
                    Rotation::Deg90 | Rotation::Deg270 => {
                        let band_cols = (ROTATE_DISK_BAND_BYTES / (sh * bpp).max(1)).clamp(1, sw);
                        let mut out_row = vec![0u8; sh * bpp];
                        let mut dy_start = 0;
                        while dy_start < sw {
                            if is_cancelled() {
                                return Ok(false);
                            }
                            let cols = band_cols.min(sw - dy_start);
                            let col_start = match rotation {
                                Rotation::Deg90 => dy_start,
                                Rotation::Deg270 => sw - dy_start - cols,
                                _ => unreachable!(),
                            };
                            let band_row_bytes = cols * bpp;
                            let mut slab = vec![0u8; sh * band_row_bytes];
                            for sy in 0..sh {
                                if (sy & 63) == 0 && is_cancelled() {
                                    return Ok(false);
                                }
                                let off = sy as u64 * src_stride + (col_start * bpp) as u64;
                                file.seek(SeekFrom::Start(off))
                                    .and_then(|_| {
                                        file.read_exact(
                                            &mut slab[sy * band_row_bytes..(sy + 1) * band_row_bytes],
                                        )
                                    })
                                    .map_err(|e| format!("failed reading temporary rotation buffer: {e}"))?;
                            }
                            for k in 0..cols {
                                if (k & 63) == 0 && is_cancelled() {
                                    return Ok(false);
                                }
                                match rotation {
                                    Rotation::Deg90 => {
                                        let c = k;
                                        for dx in 0..sh {
                                            let sy = sh - 1 - dx;
                                            let s = (sy * cols + c) * bpp;
                                            out_row[dx * bpp..(dx + 1) * bpp]
                                                .copy_from_slice(&slab[s..s + bpp]);
                                        }
                                    }
                                    Rotation::Deg270 => {
                                        let c = cols - 1 - k;
                                        for dx in 0..sh {
                                            let sy = dx;
                                            let s = (sy * cols + c) * bpp;
                                            out_row[dx * bpp..(dx + 1) * bpp]
                                                .copy_from_slice(&slab[s..s + bpp]);
                                        }
                                    }
                                    _ => unreachable!(),
                                }
                                encoder.write_row(&out_row)?;
                            }
                            dy_start += cols;
                        }
                    }
                }
                if is_cancelled() {
                    return Ok(false);
                }
                encoder.finish()?;
                Ok(true)
            }
        }
    }
}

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

/// File extension for a scan, honoring [`AdvancedScanOptions::raw_output`].
pub fn format_extension_for_settings(settings: &ScanSettings) -> &'static str {
    if settings.advanced.raw_output {
        ".raw"
    } else {
        format_extension(settings.format)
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
    encode_mode_depth_advanced(
        rgb16,
        mode,
        depth,
        DropoutChannel::None,
        128,
        out_bytes,
        rgb8_preview,
    );
}

/// Like [`encode_mode_and_depth`], also supporting single-channel color dropout and configurable
/// 1-bit binary threshold (`0..=255`).
pub fn encode_mode_depth_advanced(
    rgb16: &[u16],
    mode: Mode,
    depth: Depth,
    dropout: DropoutChannel,
    binary_threshold: u8,
    out_bytes: &mut Vec<u8>,
    rgb8_preview: &mut Vec<u8>,
) {
    let pixels = rgb16.len() / 3;
    rgb8_preview.clear();
    rgb8_preview.reserve(pixels * 3);
    out_bytes.clear();

    if dropout != DropoutChannel::None {
        let ch_idx = match dropout {
            DropoutChannel::Red => 0,
            DropoutChannel::Green => 1,
            DropoutChannel::Blue => 2,
            DropoutChannel::None => unreachable!(),
        };
        let is_binary = matches!(mode, Mode::Binary);
        let thresh16 = u16::from(binary_threshold) * 257;
        match depth {
            Depth::Bits8 => out_bytes.reserve(pixels),
            Depth::Bits16 => out_bytes.reserve(pixels * 2),
        }
        for px in rgb16.as_chunks::<3>().0 {
            let sample = px[ch_idx];
            let val16 = if is_binary {
                if sample >= thresh16 { u16::MAX } else { 0 }
            } else {
                sample
            };
            let val8 = (val16 >> 8) as u8;
            rgb8_preview.extend_from_slice(&[val8, val8, val8]);
            match depth {
                Depth::Bits8 => out_bytes.push(val8),
                Depth::Bits16 => out_bytes.extend_from_slice(&val16.to_le_bytes()),
            }
        }
        return;
    }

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
            let thresh16 = u16::from(binary_threshold) * 257;
            match depth {
                Depth::Bits8 => out_bytes.reserve(pixels),
                Depth::Bits16 => out_bytes.reserve(pixels * 2),
            }
            for px in rgb16.as_chunks::<3>().0 {
                let luma16 =
                    ((2126u32 * u32::from(px[0]) + 7152u32 * u32::from(px[1]) + 722u32 * u32::from(px[2]))
                        / 10_000) as u16;
                let val16 = if is_binary {
                    if luma16 >= thresh16 { u16::MAX } else { 0 }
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

/// Unpack either an 8-bit (`fast_mode`) or 16-bit little-endian RGB hardware scanline into `u16` samples.
pub fn unpack_hw_line_to_u16(bytes: &[u8], hw_bit_depth: u8, out: &mut Vec<u16>) {
    if hw_bit_depth == 8 {
        out.clear();
        out.reserve(bytes.len());
        for &b in bytes {
            out.push(u16::from(b) * 257);
        }
    } else {
        unpack_u16_le(bytes, out);
    }
}

/// Constant-memory 1D horizontal resampler for 16-bit RGB scanlines.
///
/// Uses exact fractional area (box) averaging when downsampling (`src_w > dst_w`)
/// and linear interpolation when upsampling (`src_w < dst_w`), precomputing tap
/// weights once per scan for crisp, artifact-free non-integer ratios such as
/// 400→300 DPI or 200→150 DPI.
pub struct HorizontalResampler {
    src_w: u32,
    dst_w: u32,
    taps: Vec<HorizontalTap>,
}

struct HorizontalTap {
    start_sx: usize,
    /// Fixed-point weights summing to 65536 (1.0).
    weights: Vec<u32>,
}

impl HorizontalResampler {
    pub fn new(src_w: u32, dst_w: u32) -> Self {
        let src_w = src_w.max(1);
        let dst_w = dst_w.max(1);
        if src_w == dst_w {
            return Self {
                src_w,
                dst_w,
                taps: Vec::new(),
            };
        }
        let mut taps = Vec::with_capacity(dst_w as usize);
        if src_w > dst_w {
            // Exact fractional area box filter.
            let scale = src_w as f64 / dst_w as f64;
            for dx in 0..dst_w {
                let x0 = dx as f64 * scale;
                let x1 = (dx + 1) as f64 * scale;
                let sx_start = (x0.floor() as usize).min(src_w as usize - 1);
                let sx_end = (x1.ceil() as usize).clamp(sx_start + 1, src_w as usize);
                let mut fweights = Vec::with_capacity(sx_end - sx_start);
                let mut sum = 0.0f64;
                for sx in sx_start..sx_end {
                    let lo = x0.max(sx as f64);
                    let hi = x1.min((sx + 1) as f64);
                    let w = (hi - lo).max(0.0);
                    fweights.push(w);
                    sum += w;
                }
                let mut weights = Vec::with_capacity(fweights.len());
                let mut assigned = 0u32;
                let last = fweights.len() - 1;
                for (i, w) in fweights.into_iter().enumerate() {
                    if i == last {
                        weights.push(65536u32.saturating_sub(assigned));
                    } else {
                        let q = ((w / sum) * 65536.0).round() as u32;
                        let q = q.min(65536u32.saturating_sub(assigned));
                        weights.push(q);
                        assigned += q;
                    }
                }
                taps.push(HorizontalTap {
                    start_sx: sx_start,
                    weights,
                });
            }
        } else {
            // Linear interpolation for upsampling.
            for dx in 0..dst_w {
                let pos = if dst_w <= 1 {
                    0.0
                } else {
                    (dx as f64) * ((src_w - 1) as f64) / ((dst_w - 1) as f64)
                };
                let sx0 = (pos.floor() as usize).min(src_w as usize - 1);
                let sx1 = (sx0 + 1).min(src_w as usize - 1);
                if sx0 == sx1 {
                    taps.push(HorizontalTap {
                        start_sx: sx0,
                        weights: vec![65536],
                    });
                } else {
                    let frac = (pos - sx0 as f64).clamp(0.0, 1.0);
                    let w1 = (frac * 65536.0).round() as u32;
                    let w0 = 65536 - w1;
                    taps.push(HorizontalTap {
                        start_sx: sx0,
                        weights: vec![w0, w1],
                    });
                }
            }
        }
        Self { src_w, dst_w, taps }
    }

    pub fn is_identity(&self) -> bool {
        self.src_w == self.dst_w
    }

    /// Resample one 16-bit RGB scanline (`src_w * 3` samples) into `out` (`dst_w * 3` samples).
    pub fn resample_rgb16(&self, src: &[u16], out: &mut Vec<u16>) {
        out.clear();
        if self.src_w == self.dst_w {
            out.extend_from_slice(src);
            return;
        }
        out.reserve(self.dst_w as usize * 3);
        for tap in &self.taps {
            let mut r = 32768u64;
            let mut g = 32768u64;
            let mut b = 32768u64;
            for (k, &w) in tap.weights.iter().enumerate() {
                let off = (tap.start_sx + k) * 3;
                let w = u64::from(w);
                r += u64::from(src[off]) * w;
                g += u64::from(src[off + 1]) * w;
                b += u64::from(src[off + 2]) * w;
            }
            out.push((r >> 16).min(65535) as u16);
            out.push((g >> 16).min(65535) as u16);
            out.push((b >> 16).min(65535) as u16);
        }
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
        let (dst_w, dst_h) = fit_within_dimensions(src_w, src_h, max_side);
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

/// Computes dimensions fitting `(src_w, src_h)` inside `max_side × max_side` without upsampling.
pub fn fit_within_dimensions(src_w: u32, src_h: u32, max_side: u32) -> (u32, u32) {
    if src_w >= src_h {
        let w = max_side.min(src_w).max(1);
        let h = ((src_h as f64 * w as f64 / src_w.max(1) as f64).round() as u32).max(1);
        (w, h)
    } else {
        let h = max_side.min(src_h).max(1);
        let w = ((src_w as f64 * h as f64 / src_h.max(1) as f64).round() as u32).max(1);
        (w, h)
    }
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

struct CountingWriter<W> {
    inner: W,
    written: usize,
}

impl<W: Write> CountingWriter<W> {
    fn new(inner: W) -> Self {
        Self { inner, written: 0 }
    }

    fn write_bytes(&mut self, data: &[u8]) -> Result<(), String> {
        self.inner
            .write_all(data)
            .map_err(|e| format!("failed to write PDF output: {e}"))?;
        self.written += data.len();
        Ok(())
    }
}

/// Wrap an already-encoded 8-bit JPEG (RGB or grayscale) inside a minimal, standards-compliant
/// single-page PDF 1.4 document with physical `/MediaBox` dimensions derived from pixel size and DPI.
pub fn encode_jpeg_pdf_to_writer<W: Write>(
    writer: W,
    jpeg_bytes: &[u8],
    width_px: u32,
    height_px: u32,
    channels: u8,
    x_dpi: u32,
    y_dpi: u32,
) -> Result<(), String> {
    let color_space = match channels {
        3 => "/DeviceRGB",
        1 => "/DeviceGray",
        other => return Err(format!("unsupported PDF JPEG channel count {other}")),
    };
    let w_pt = (width_px.max(1) as f64) * 72.0 / (x_dpi.max(1) as f64);
    let h_pt = (height_px.max(1) as f64) * 72.0 / (y_dpi.max(1) as f64);

    let mut out = CountingWriter::new(BufWriter::with_capacity(256 * 1024, writer));
    // PDF 1.4 header + binary marker comment.
    out.write_bytes(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n")?;

    let mut offsets = [0usize; 6];

    // 1: Catalog
    offsets[1] = out.written;
    out.write_bytes(b"1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n")?;

    // 2: Pages
    offsets[2] = out.written;
    out.write_bytes(b"2 0 obj\n<< /Type /Pages /Kids [3 0 R] /Count 1 >>\nendobj\n")?;

    // 3: Page
    offsets[3] = out.written;
    let page = format!(
        "3 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {w_pt:.2} {h_pt:.2}] /Resources << /XObject << /Im0 4 0 R >> >> /Contents 5 0 R >>\nendobj\n"
    );
    out.write_bytes(page.as_bytes())?;

    // 4: Image XObject (embedded JPEG via DCTDecode)
    offsets[4] = out.written;
    let img_header = format!(
        "4 0 obj\n<< /Type /XObject /Subtype /Image /Width {width_px} /Height {height_px} /ColorSpace {color_space} /BitsPerComponent 8 /Filter /DCTDecode /Length {} >>\nstream\n",
        jpeg_bytes.len()
    );
    out.write_bytes(img_header.as_bytes())?;
    out.write_bytes(jpeg_bytes)?;
    out.write_bytes(b"\nendstream\nendobj\n")?;

    // 5: Page content stream placing /Im0 across the full MediaBox
    offsets[5] = out.written;
    let content = format!("q\n{w_pt:.2} 0 0 {h_pt:.2} 0 0 cm\n/Im0 Do\nQ\n");
    let content_obj = format!(
        "5 0 obj\n<< /Length {} >>\nstream\n{content}endstream\nendobj\n",
        content.len()
    );
    out.write_bytes(content_obj.as_bytes())?;

    // xref table (20 bytes per entry per PDF 1.4 §7.5.4)
    let xref_offset = out.written;
    out.write_bytes(b"xref\n0 6\n0000000000 65535 f \n")?;
    for &off in &offsets[1..] {
        let entry = format!("{off:010} 00000 n \n");
        out.write_bytes(entry.as_bytes())?;
    }
    let trailer = format!("trailer\n<< /Size 6 /Root 1 0 R >>\nstartxref\n{xref_offset}\n%%EOF\n");
    out.write_bytes(trailer.as_bytes())?;
    out.inner
        .flush()
        .map_err(|e| format!("failed to flush PDF output: {e}"))
}

/// Unified scan output file encoder supporting all 5 formats in pure Rust.
pub enum ScanFileEncoder<W: Write + 'static = File> {
    Streaming(StreamingImageWriter<W>),
    Jpeg {
        writer: W,
        width: u32,
        height: u32,
        channels: u8,
        input_depth: Depth,
        dpi: u32,
        icc_profile: Option<&'static [u8]>,
        pixels8: Vec<u8>,
    },
    JpegXl {
        writer: W,
        width: u32,
        height: u32,
        channels: u8,
        depth: Depth,
        color_space: ColorSpace,
        pixels: Vec<u8>,
    },
}

impl<W: Write + 'static> ScanFileEncoder<W> {
    pub fn new(
        writer: W,
        settings: &ScanSettings,
        width: u32,
        height: u32,
        dpi: u32,
        now: DateTime<Utc>,
        icc_profile: Option<&'static [u8]>,
    ) -> Result<Self, String> {
        Self::new_xy(writer, settings, width, height, dpi, dpi, now, icc_profile)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_xy(
        writer: W,
        settings: &ScanSettings,
        width: u32,
        height: u32,
        x_dpi: u32,
        y_dpi: u32,
        now: DateTime<Utc>,
        icc_profile: Option<&'static [u8]>,
    ) -> Result<Self, String> {
        let channels = match (settings.advanced.dropout_channel, settings.mode) {
            (DropoutChannel::None, Mode::Color) => 3,
            _ => 1,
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

        if settings.advanced.raw_output {
            return Ok(Self::Streaming(StreamingImageWriter::new(
                ImageFormat::Raw,
                writer,
                spec,
            )?));
        }

        match settings.format {
            Format::Tiff => Ok(Self::Streaming(StreamingImageWriter::new_with_metadata(
                ImageFormat::Tiff,
                writer,
                spec,
                meta,
            )?)),
            Format::Png => Ok(Self::Streaming(StreamingImageWriter::new_with_metadata(
                ImageFormat::Png,
                writer,
                spec,
                meta,
            )?)),
            Format::Ppm => Ok(Self::Streaming(StreamingImageWriter::new(
                ImageFormat::Pnm,
                writer,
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
                    writer,
                    width,
                    height,
                    channels,
                    input_depth: settings.depth,
                    dpi: x_dpi,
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
                    writer,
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
                writer,
                width,
                height,
                channels,
                dpi,
                icc_profile,
                pixels8,
                ..
            } => encode_jpeg_to_writer(
                writer,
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
                mut writer,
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
                writer
                    .write_all(&encoded)
                    .and_then(|()| writer.flush())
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
        assert!(emitted.len() == 20);
        assert_eq!(emitted[0], (0, 0));
        assert_eq!(emitted[19], (19, 65535));
        for pair in emitted.windows(2) {
            assert!(pair[1].1 >= pair[0].1);
        }
    }

    #[test]
    fn horizontal_resampler_preserves_gradients_and_uniform_rows() {
        // 400 -> 300 DPI ratio (40 -> 30 pixels): uniform row must stay exact, ramp must stay monotonic.
        let resampler = HorizontalResampler::new(40, 30);
        assert!(!resampler.is_identity());
        let uniform = [12345u16, 40000, 60000].repeat(40);
        let mut out = Vec::new();
        resampler.resample_rgb16(&uniform, &mut out);
        assert_eq!(out.len(), 30 * 3);
        for px in out.as_chunks::<3>().0 {
            assert_eq!(px, &[12345, 40000, 60000]);
        }

        let mut ramp = Vec::with_capacity(40 * 3);
        for x in 0..40u32 {
            let v = ((x * 65535) / 39) as u16;
            ramp.extend_from_slice(&[v, v, v]);
        }
        resampler.resample_rgb16(&ramp, &mut out);
        for pair in out.as_chunks::<3>().0.windows(2) {
            assert!(pair[1][0] >= pair[0][0]);
        }

        // Identity resampler copies verbatim.
        let id = HorizontalResampler::new(16, 16);
        assert!(id.is_identity());
        let sample = [100u16, 200, 300].repeat(16);
        id.resample_rgb16(&sample, &mut out);
        assert_eq!(out, sample);
    }

    #[test]
    fn jpeg_pdf_wrapper_emits_valid_structure_and_exact_xref_offsets() {
        let pixels = [200u8, 120, 40].repeat(16 * 8);
        let mut jpeg = Vec::new();
        encode_jpeg_to_writer(
            &mut jpeg,
            &pixels,
            JpegOptions {
                width: 16,
                height: 8,
                channels: 3,
                quality: 85,
                dpi: Some(300),
                icc_profile: None,
            },
        )
        .unwrap();

        let mut pdf = Vec::new();
        encode_jpeg_pdf_to_writer(&mut pdf, &jpeg, 16, 8, 3, 300, 300).unwrap();
        assert!(pdf.starts_with(b"%PDF-1.4\n"));
        assert!(pdf.ends_with(b"%%EOF\n"));
        assert!(
            pdf.windows(b"/Filter /DCTDecode".len())
                .any(|w| w == b"/Filter /DCTDecode")
        );
        assert!(
            pdf.windows(b"/ColorSpace /DeviceRGB".len())
                .any(|w| w == b"/ColorSpace /DeviceRGB")
        );
        assert!(pdf.windows(jpeg.len()).any(|w| w == jpeg.as_slice()));

        // Verify startxref points directly to "xref\n" and every object offset points to "<n> 0 obj\n".
        let startxref_marker = b"startxref\n";
        let startxref_pos = pdf
            .windows(startxref_marker.len())
            .rposition(|w| w == startxref_marker)
            .unwrap();
        let tail = std::str::from_utf8(&pdf[startxref_pos + startxref_marker.len()..]).unwrap();
        let xref_off: usize = tail.lines().next().unwrap().parse().unwrap();
        assert!(pdf[xref_off..].starts_with(b"xref\n0 6\n"));
        let xref_block = std::str::from_utf8(&pdf[xref_off..startxref_pos]).unwrap();
        let mut obj_lines = xref_block.lines().skip(3); // skip "xref", "0 6", "0000000000 65535 f "
        for obj_num in 1..=5 {
            let line = obj_lines.next().unwrap();
            let off: usize = line[..10].parse().unwrap();
            let expected = format!("{obj_num} 0 obj\n");
            assert!(
                pdf[off..].starts_with(expected.as_bytes()),
                "object {obj_num} offset {off} mismatch"
            );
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

    #[test]
    fn rotate_pixels_exact_for_all_quarter_turns() {
        // 3x2 image with distinct RGB pixels:
        //   y=0: A(1,2,3)  B(4,5,6)  C(7,8,9)
        //   y=1: D(10,11,12) E(13,14,15) F(16,17,18)
        let src: Vec<u8> = (1..=18).collect();
        let px = |i: u8| [i * 3 - 2, i * 3 - 1, i * 3];
        let [a, b, c, d, e, f] = [px(1), px(2), px(3), px(4), px(5), px(6)];

        let (w0, h0, r0) = rotate_pixels(&src, 3, 2, 3, Rotation::Deg0);
        assert_eq!((w0, h0), (3, 2));
        assert_eq!(r0, src);

        // 90° CW: D A / E B / F C
        let (w90, h90, r90) = rotate_pixels(&src, 3, 2, 3, Rotation::Deg90);
        assert_eq!((w90, h90), (2, 3));
        assert_eq!(r90, [d, a, e, b, f, c].concat());

        // 180°: F E D / C B A
        let (w180, h180, r180) = rotate_pixels(&src, 3, 2, 3, Rotation::Deg180);
        assert_eq!((w180, h180), (3, 2));
        assert_eq!(r180, [f, e, d, c, b, a].concat());

        // 270° CW: C F / B E / A D
        let (w270, h270, r270) = rotate_pixels(&src, 3, 2, 3, Rotation::Deg270);
        assert_eq!((w270, h270), (2, 3));
        assert_eq!(r270, [c, f, b, e, a, d].concat());
    }

    #[test]
    fn rotating_scan_encoder_memory_and_disk_match_rotate_pixels() {
        let dir = tempfile::tempdir().unwrap();
        let (src_w, src_h) = (5u32, 3u32);
        let bpp = 3usize;
        let src: Vec<u8> = (0..(src_w * src_h * bpp as u32) as u8).collect();
        let now = Utc::now();

        for rotation in [
            Rotation::Deg0,
            Rotation::Deg90,
            Rotation::Deg180,
            Rotation::Deg270,
        ] {
            let (expected_w, expected_h, expected_rgb) = rotate_pixels(&src, src_w, src_h, bpp, rotation);
            let settings = ScanSettings {
                mode: Mode::Color,
                depth: Depth::Bits8,
                format: Format::Ppm,
                ..ScanSettings::default()
            };

            // Test both in-memory (large limit) and disk-backed (limit = 0) paths.
            for (tag, limit) in [("mem", usize::MAX), ("disk", 0usize)] {
                let out_path = dir.path().join(format!("rot_{}_{tag}.ppm", rotation.degrees()));
                let file = File::create(&out_path).unwrap();
                let enc =
                    ScanFileEncoder::new(file, &settings, expected_w, expected_h, 200, now, None).unwrap();
                let raw_path = dir.path().join(format!("raw_{}_{tag}.tmp", rotation.degrees()));
                let mut rot_enc = RotatingScanEncoder::with_memory_limit(
                    enc,
                    src_w,
                    src_h,
                    bpp,
                    rotation,
                    Some(raw_path.clone()),
                    limit,
                )
                .unwrap();
                for sy in 0..src_h as usize {
                    let off = sy * src_w as usize * bpp;
                    rot_enc.write_row(&src[off..off + src_w as usize * bpp]).unwrap();
                }
                assert!(rot_enc.finish(|| false).unwrap());
                assert!(!raw_path.exists(), "temp raw file should be cleaned up");

                let ppm = fs::read(&out_path).unwrap();
                let header = format!("P6\n{expected_w} {expected_h}\n255\n");
                assert!(ppm.starts_with(header.as_bytes()));
                assert_eq!(&ppm[header.len()..], expected_rgb.as_slice());
            }
        }
    }
}
