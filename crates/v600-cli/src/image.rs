//! Streaming image writers (TIFF / BigTIFF, PNG, PNM/PBM/PGM/PPM, RAW).
//!
//! All writers operate strictly line-by-line with constant memory overhead, so even
//! multi-gigabyte 16-bit full-bed scans stream cleanly to disk or stdout without
//! buffering the whole image in RAM.

use std::borrow::Cow;
use std::io::{BufWriter, Write};

/// Optional metadata embedded in TIFF and PNG outputs.
#[derive(Debug, Clone, Copy, Default)]
pub struct ImageMetadata<'a> {
    pub make: Option<&'a str>,
    pub model: Option<&'a str>,
    pub software: Option<&'a str>,
    pub date_time: Option<&'a str>,
    pub icc_profile: Option<&'a [u8]>,
}

/// Supported output image formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageFormat {
    Tiff,
    Png,
    Pnm,
    Raw,
}

impl ImageFormat {
    pub fn from_path(path: &str) -> Option<Self> {
        let lower = path.to_ascii_lowercase();
        if lower.ends_with(".tif") || lower.ends_with(".tiff") {
            Some(ImageFormat::Tiff)
        } else if lower.ends_with(".png") {
            Some(ImageFormat::Png)
        } else if lower.ends_with(".pnm")
            || lower.ends_with(".ppm")
            || lower.ends_with(".pgm")
            || lower.ends_with(".pbm")
        {
            Some(ImageFormat::Pnm)
        } else if lower.ends_with(".raw") || lower.ends_with(".bin") {
            Some(ImageFormat::Raw)
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ImageSpec {
    pub width: u32,
    pub height: u32,
    pub channels: u8,
    pub bit_depth: u8,
    pub x_dpi: u32,
    pub y_dpi: u32,
}

impl ImageSpec {
    pub fn row_bytes(&self) -> usize {
        if self.bit_depth == 1 {
            (self.width as usize).div_ceil(8)
        } else {
            self.width as usize * self.channels as usize * (self.bit_depth as usize / 8)
        }
    }
}

/// Streaming row-by-row image encoder.
pub enum StreamingImageWriter<W: Write + 'static> {
    Tiff(TiffStreamWriter<W>),
    Png(Box<PngStreamWriter<W>>),
    Pnm(PnmStreamWriter<W>),
    Raw(BufWriter<W>),
}

impl<W: Write + 'static> StreamingImageWriter<W> {
    pub fn new(format: ImageFormat, writer: W, spec: ImageSpec) -> Result<Self, String> {
        Self::new_with_metadata(format, writer, spec, ImageMetadata::default())
    }

    pub fn new_with_metadata(
        format: ImageFormat,
        writer: W,
        spec: ImageSpec,
        meta: ImageMetadata<'_>,
    ) -> Result<Self, String> {
        match format {
            ImageFormat::Tiff => Ok(Self::Tiff(TiffStreamWriter::new_with_metadata(
                writer, spec, meta,
            )?)),
            ImageFormat::Png => Ok(Self::Png(Box::new(PngStreamWriter::new_with_metadata(
                writer, spec, meta,
            )?))),
            ImageFormat::Pnm => Ok(Self::Pnm(PnmStreamWriter::new(writer, spec)?)),
            ImageFormat::Raw => Ok(Self::Raw(BufWriter::with_capacity(256 * 1024, writer))),
        }
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        match self {
            Self::Tiff(w) => w.write_row(row),
            Self::Png(w) => w.write_row(row),
            Self::Pnm(w) => w.write_row(row),
            Self::Raw(w) => w
                .write_all(row)
                .map_err(|e| format!("failed to write raw row: {}", e)),
        }
    }

    pub fn finish(self) -> Result<(), String> {
        match self {
            Self::Tiff(w) => w.finish(),
            Self::Png(w) => w.finish(),
            Self::Pnm(w) => w.finish(),
            Self::Raw(mut w) => w
                .flush()
                .map_err(|e| format!("failed to flush raw output: {}", e)),
        }
    }
}

// ============================================================================
// Zero-dependency Streaming TIFF / BigTIFF Writer (Little-Endian, Zero-Seek)
// ============================================================================

pub struct TiffStreamWriter<W: Write> {
    out: BufWriter<W>,
    rows_written: u32,
    expected_rows: u32,
    row_bytes: usize,
}

impl<W: Write> TiffStreamWriter<W> {
    pub fn new(writer: W, spec: ImageSpec) -> Result<Self, String> {
        Self::new_with_metadata(writer, spec, ImageMetadata::default())
    }

    pub fn new_with_metadata(writer: W, spec: ImageSpec, meta: ImageMetadata<'_>) -> Result<Self, String> {
        let mut out = BufWriter::with_capacity(256 * 1024, writer);
        let row_bytes = spec.row_bytes();
        let data_bytes = (row_bytes as u64) * (spec.height as u64);

        // Classic TIFF uses 32-bit offsets; switch automatically to BigTIFF if > 3.5 GiB.
        let use_bigtiff = data_bytes > 3_500_000_000;
        let photometric: u16 = if spec.channels == 3 { 2 } else { 1 }; // 2=RGB, 1=MinIsBlack

        write_tiff_header(&mut out, spec, data_bytes, photometric, meta, use_bigtiff)?;

        Ok(Self {
            out,
            rows_written: 0,
            expected_rows: spec.height,
            row_bytes,
        })
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        if row.len() != self.row_bytes {
            return Err(format!(
                "TIFF row size mismatch: got {} bytes, expected {}",
                row.len(),
                self.row_bytes
            ));
        }
        self.out
            .write_all(row)
            .map_err(|e| format!("failed to write TIFF scanline: {}", e))?;
        self.rows_written += 1;
        Ok(())
    }

    pub fn finish(mut self) -> Result<(), String> {
        if self.rows_written != self.expected_rows {
            return Err(format!(
                "incomplete TIFF image: wrote {}/{} rows",
                self.rows_written, self.expected_rows
            ));
        }
        self.out
            .flush()
            .map_err(|e| format!("failed to flush TIFF output: {}", e))
    }
}

struct TiffTag {
    id: u16,
    field_type: u16,
    count: u64,
    data: Vec<u8>,
}

fn ascii_nul(s: &str) -> Vec<u8> {
    let mut b = s.as_bytes().to_vec();
    if b.last() != Some(&0) {
        b.push(0);
    }
    b
}

fn build_tiff_tags(
    spec: ImageSpec,
    data_bytes: u64,
    photometric: u16,
    meta: ImageMetadata<'_>,
    use_bigtiff: bool,
) -> Vec<TiffTag> {
    let mut tags = Vec::with_capacity(17);

    // Tags MUST be in strictly ascending tag-ID order per TIFF 6.0 spec:
    tags.push(TiffTag {
        id: 256,
        field_type: 4,
        count: 1,
        data: spec.width.to_le_bytes().to_vec(),
    });
    tags.push(TiffTag {
        id: 257,
        field_type: 4,
        count: 1,
        data: spec.height.to_le_bytes().to_vec(),
    });
    let bps = (spec.bit_depth as u16).to_le_bytes();
    if spec.channels == 3 {
        tags.push(TiffTag {
            id: 258,
            field_type: 3,
            count: 3,
            data: vec![bps[0], bps[1], bps[0], bps[1], bps[0], bps[1]],
        });
    } else {
        tags.push(TiffTag {
            id: 258,
            field_type: 3,
            count: 1,
            data: bps.to_vec(),
        });
    }
    tags.push(TiffTag {
        id: 259,
        field_type: 3,
        count: 1,
        data: 1u16.to_le_bytes().to_vec(), // Uncompressed
    });
    tags.push(TiffTag {
        id: 262,
        field_type: 3,
        count: 1,
        data: photometric.to_le_bytes().to_vec(),
    });
    if let Some(make) = meta.make {
        let data = ascii_nul(make);
        tags.push(TiffTag {
            id: 271,
            field_type: 2,
            count: data.len() as u64,
            data,
        });
    }
    if let Some(model) = meta.model {
        let data = ascii_nul(model);
        tags.push(TiffTag {
            id: 272,
            field_type: 2,
            count: data.len() as u64,
            data,
        });
    }
    // Tag 273: StripOffsets — patched once data_offset is known.
    tags.push(TiffTag {
        id: 273,
        field_type: if use_bigtiff { 16 } else { 4 },
        count: 1,
        data: if use_bigtiff {
            0u64.to_le_bytes().to_vec()
        } else {
            0u32.to_le_bytes().to_vec()
        },
    });
    tags.push(TiffTag {
        id: 277,
        field_type: 3,
        count: 1,
        data: (spec.channels as u16).to_le_bytes().to_vec(),
    });
    tags.push(TiffTag {
        id: 278,
        field_type: 4,
        count: 1,
        data: spec.height.to_le_bytes().to_vec(),
    });
    tags.push(TiffTag {
        id: 279,
        field_type: if use_bigtiff { 16 } else { 4 },
        count: 1,
        data: if use_bigtiff {
            data_bytes.to_le_bytes().to_vec()
        } else {
            (data_bytes as u32).to_le_bytes().to_vec()
        },
    });
    let mut xres = Vec::with_capacity(8);
    xres.extend_from_slice(&spec.x_dpi.to_le_bytes());
    xres.extend_from_slice(&1u32.to_le_bytes());
    tags.push(TiffTag {
        id: 282,
        field_type: 5,
        count: 1,
        data: xres,
    });
    let mut yres = Vec::with_capacity(8);
    yres.extend_from_slice(&spec.y_dpi.to_le_bytes());
    yres.extend_from_slice(&1u32.to_le_bytes());
    tags.push(TiffTag {
        id: 283,
        field_type: 5,
        count: 1,
        data: yres,
    });
    tags.push(TiffTag {
        id: 296,
        field_type: 3,
        count: 1,
        data: 2u16.to_le_bytes().to_vec(), // ResolutionUnit = inches
    });
    let sw = ascii_nul(meta.software.unwrap_or("v600 (esint-v600)"));
    tags.push(TiffTag {
        id: 305,
        field_type: 2,
        count: sw.len() as u64,
        data: sw,
    });
    if let Some(dt) = meta.date_time {
        let data = ascii_nul(dt);
        tags.push(TiffTag {
            id: 306,
            field_type: 2,
            count: data.len() as u64,
            data,
        });
    }
    if let Some(icc) = meta.icc_profile {
        tags.push(TiffTag {
            id: 34675,
            field_type: 7, // UNDEFINED
            count: icc.len() as u64,
            data: icc.to_vec(),
        });
    }

    tags
}

fn write_tiff_header<W: Write>(
    out: &mut W,
    spec: ImageSpec,
    data_bytes: u64,
    photometric: u16,
    meta: ImageMetadata<'_>,
    use_bigtiff: bool,
) -> Result<(), String> {
    let mut tags = build_tiff_tags(spec, data_bytes, photometric, meta, use_bigtiff);
    let inline_limit = if use_bigtiff { 8usize } else { 4usize };
    let ifd_offset: u64 = if use_bigtiff { 16 } else { 8 };
    let ifd_size: u64 = if use_bigtiff {
        8 + 20 * (tags.len() as u64) + 8
    } else {
        2 + 12 * (tags.len() as u64) + 4
    };

    let mut extra_cursor = ifd_offset + ifd_size;
    let mut offsets: Vec<Option<u64>> = Vec::with_capacity(tags.len());
    for tag in &tags {
        if tag.data.len() > inline_limit {
            offsets.push(Some(extra_cursor));
            extra_cursor += (tag.data.len() as u64 + 1) & !1;
        } else {
            offsets.push(None);
        }
    }
    let pad = (16 - (extra_cursor % 16)) % 16;
    let data_offset = extra_cursor + pad;

    // Patch StripOffsets (tag 273) now that data_offset is known.
    if let Some(strip_tag) = tags.iter_mut().find(|t| t.id == 273) {
        strip_tag.data = if use_bigtiff {
            data_offset.to_le_bytes().to_vec()
        } else {
            (data_offset as u32).to_le_bytes().to_vec()
        };
    }

    let mut hdr = Vec::with_capacity(data_offset as usize);
    hdr.extend_from_slice(b"II");
    if use_bigtiff {
        hdr.extend_from_slice(&43u16.to_le_bytes());
        hdr.extend_from_slice(&8u16.to_le_bytes());
        hdr.extend_from_slice(&0u16.to_le_bytes());
        hdr.extend_from_slice(&ifd_offset.to_le_bytes());
        hdr.extend_from_slice(&(tags.len() as u64).to_le_bytes());
        for (tag, off) in tags.iter().zip(&offsets) {
            hdr.extend_from_slice(&tag.id.to_le_bytes());
            hdr.extend_from_slice(&tag.field_type.to_le_bytes());
            hdr.extend_from_slice(&tag.count.to_le_bytes());
            if let Some(off) = off {
                hdr.extend_from_slice(&off.to_le_bytes());
            } else {
                let mut inline = [0u8; 8];
                inline[..tag.data.len()].copy_from_slice(&tag.data);
                hdr.extend_from_slice(&inline);
            }
        }
        hdr.extend_from_slice(&0u64.to_le_bytes());
    } else {
        hdr.extend_from_slice(&42u16.to_le_bytes());
        hdr.extend_from_slice(&(ifd_offset as u32).to_le_bytes());
        hdr.extend_from_slice(&(tags.len() as u16).to_le_bytes());
        for (tag, off) in tags.iter().zip(&offsets) {
            hdr.extend_from_slice(&tag.id.to_le_bytes());
            hdr.extend_from_slice(&tag.field_type.to_le_bytes());
            hdr.extend_from_slice(&(tag.count as u32).to_le_bytes());
            if let Some(off) = off {
                hdr.extend_from_slice(&(*off as u32).to_le_bytes());
            } else {
                let mut inline = [0u8; 4];
                inline[..tag.data.len()].copy_from_slice(&tag.data);
                hdr.extend_from_slice(&inline);
            }
        }
        hdr.extend_from_slice(&0u32.to_le_bytes());
    }

    for (tag, off) in tags.iter().zip(&offsets) {
        if off.is_some() {
            hdr.extend_from_slice(&tag.data);
            if tag.data.len() % 2 != 0 {
                hdr.push(0);
            }
        }
    }
    hdr.resize(data_offset as usize, 0);

    out.write_all(&hdr)
        .map_err(|e| format!("failed to write TIFF header: {}", e))
}

// ============================================================================
// Streaming PNG Writer (pure-Rust `png` crate)
// ============================================================================

pub struct PngStreamWriter<W: Write + 'static> {
    writer: png::StreamWriter<'static, BufWriter<W>>,
    bit_depth: u8,
    scratch: Vec<u8>,
}

impl<W: Write + 'static> PngStreamWriter<W> {
    pub fn new(writer: W, spec: ImageSpec) -> Result<Self, String> {
        Self::new_with_metadata(writer, spec, ImageMetadata::default())
    }

    pub fn new_with_metadata(writer: W, spec: ImageSpec, meta: ImageMetadata<'_>) -> Result<Self, String> {
        let buf = BufWriter::with_capacity(256 * 1024, writer);
        let mut info = png::Info::with_size(spec.width, spec.height);
        info.color_type = if spec.channels == 3 {
            png::ColorType::Rgb
        } else {
            png::ColorType::Grayscale
        };
        info.bit_depth = match spec.bit_depth {
            1 => png::BitDepth::One,
            8 => png::BitDepth::Eight,
            16 => png::BitDepth::Sixteen,
            d => return Err(format!("unsupported PNG bit depth {}", d)),
        };
        info.pixel_dims = Some(png::PixelDimensions {
            xppu: ((spec.x_dpi as f64) / 0.0254).round() as u32,
            yppu: ((spec.y_dpi as f64) / 0.0254).round() as u32,
            unit: png::Unit::Meter,
        });
        if let Some(icc) = meta.icc_profile {
            info.icc_profile = Some(Cow::Owned(icc.to_vec()));
        }
        let encoder = png::Encoder::with_info(buf, info)
            .map_err(|e| format!("failed to configure PNG encoder: {}", e))?;
        let png_writer = encoder
            .write_header()
            .map_err(|e| format!("failed to write PNG header: {}", e))?;
        let stream = png_writer
            .into_stream_writer_with_size(256 * 1024)
            .map_err(|e| format!("failed to initialize PNG stream writer: {}", e))?;

        Ok(Self {
            writer: stream,
            bit_depth: spec.bit_depth,
            scratch: Vec::new(),
        })
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        if self.bit_depth == 16 {
            // PNG requires big-endian 16-bit samples; scanner outputs little-endian.
            self.scratch.resize(row.len(), 0);
            for (dst, src) in self
                .scratch
                .as_chunks_mut::<2>()
                .0
                .iter_mut()
                .zip(row.as_chunks::<2>().0)
            {
                dst[0] = src[1];
                dst[1] = src[0];
            }
            self.writer
                .write_all(&self.scratch)
                .map_err(|e| format!("failed to write PNG 16-bit row: {}", e))
        } else {
            self.writer
                .write_all(row)
                .map_err(|e| format!("failed to write PNG row: {}", e))
        }
    }

    pub fn finish(self) -> Result<(), String> {
        self.writer
            .finish()
            .map_err(|e| format!("failed to finalize PNG stream: {}", e))
    }
}

// ============================================================================
// Streaming PNM (PBM P4 / PGM P5 / PPM P6) Writer
// ============================================================================

pub struct PnmStreamWriter<W: Write> {
    out: BufWriter<W>,
    bit_depth: u8,
    scratch: Vec<u8>,
}

impl<W: Write> PnmStreamWriter<W> {
    pub fn new(writer: W, spec: ImageSpec) -> Result<Self, String> {
        let mut out = BufWriter::with_capacity(256 * 1024, writer);
        let header = match (spec.channels, spec.bit_depth) {
            (1, 1) => format!("P4\n{} {}\n", spec.width, spec.height),
            (1, 8) => format!("P5\n{} {}\n255\n", spec.width, spec.height),
            (1, 16) => format!("P5\n{} {}\n65535\n", spec.width, spec.height),
            (3, 8) => format!("P6\n{} {}\n255\n", spec.width, spec.height),
            (3, 16) => format!("P6\n{} {}\n65535\n", spec.width, spec.height),
            _ => {
                return Err(format!(
                    "unsupported PNM format ({}ch, {}-bit)",
                    spec.channels, spec.bit_depth
                ));
            }
        };
        out.write_all(header.as_bytes())
            .map_err(|e| format!("failed to write PNM header: {}", e))?;
        Ok(Self {
            out,
            bit_depth: spec.bit_depth,
            scratch: Vec::new(),
        })
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        if self.bit_depth == 1 {
            // PBM P4 uses 1=black, 0=white; scanner 1-bit uses 1=white, 0=black.
            self.scratch.resize(row.len(), 0);
            for (d, &s) in self.scratch.iter_mut().zip(row.iter()) {
                *d = !s;
            }
            self.out
                .write_all(&self.scratch)
                .map_err(|e| format!("failed to write PBM row: {}", e))
        } else if self.bit_depth == 16 {
            // Netpbm 16-bit is big-endian.
            self.scratch.resize(row.len(), 0);
            for (dst, src) in self
                .scratch
                .as_chunks_mut::<2>()
                .0
                .iter_mut()
                .zip(row.as_chunks::<2>().0)
            {
                dst[0] = src[1];
                dst[1] = src[0];
            }
            self.out
                .write_all(&self.scratch)
                .map_err(|e| format!("failed to write 16-bit PNM row: {}", e))
        } else {
            self.out
                .write_all(row)
                .map_err(|e| format!("failed to write PNM row: {}", e))
        }
    }

    pub fn finish(mut self) -> Result<(), String> {
        self.out
            .flush()
            .map_err(|e| format!("failed to flush PNM output: {}", e))
    }
}
