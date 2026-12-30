//! The scanner: its sources, their beds, and the settings a scan is made with.
//!
//! Every option is spelled as the scanner spells it, on the wire and on screen alike.

use serde::{Deserialize, Serialize};
use serde_with::{DeserializeFromStr, SerializeDisplay};
use strum::{Display, EnumString, VariantArray};

use crate::scan::Scan;

/// Where the scanner reads from.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum Source {
    #[default]
    Flatbed,
    #[strum(serialize = "Transparency Unit")]
    TransparencyUnit,
}

impl Source {
    /// The glass this source can read.
    pub fn bed(self) -> Bed {
        match self {
            Self::Flatbed => Bed {
                width: 215.9,
                height: 297.18,
            },
            Self::TransparencyUnit => Bed {
                width: 68.58,
                height: 241.316,
            },
        }
    }
}

/// The extent of glass a source can read, in millimetres from its top left corner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bed {
    pub width: f64,
    pub height: f64,
}

impl Bed {
    /// The paper sizes that lie whole on this bed.
    pub fn papers(self) -> impl Iterator<Item = &'static PaperSize> {
        PaperSize::ALL
            .iter()
            .filter(move |paper| paper.width <= self.width && paper.height <= self.height)
    }
}

/// A well-known paper size, in millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PaperSize {
    pub name: &'static str,
    pub width: f64,
    pub height: f64,
}

impl PaperSize {
    pub const ALL: &[Self] = &[
        Self {
            name: "A3 (Portrait)",
            width: 297.0,
            height: 420.0,
        },
        Self {
            name: "A4 (Portrait)",
            width: 210.0,
            height: 297.0,
        },
        Self {
            name: "A5 (Portrait)",
            width: 148.0,
            height: 210.0,
        },
        Self {
            name: "A5 (Landscape)",
            width: 210.0,
            height: 148.0,
        },
        Self {
            name: "A6 (Portrait)",
            width: 105.0,
            height: 148.0,
        },
        Self {
            name: "A6 (Landscape)",
            width: 148.0,
            height: 105.0,
        },
        Self {
            name: "B3 (Portrait)",
            width: 353.0,
            height: 500.0,
        },
        Self {
            name: "B4 (Portrait)",
            width: 250.0,
            height: 353.0,
        },
        Self {
            name: "B5 (Portrait)",
            width: 176.0,
            height: 250.0,
        },
        Self {
            name: "B5 (Landscape)",
            width: 250.0,
            height: 176.0,
        },
        Self {
            name: "B6 (Portrait)",
            width: 125.0,
            height: 176.0,
        },
        Self {
            name: "B6 (Landscape)",
            width: 176.0,
            height: 125.0,
        },
        Self {
            name: "DIN D3 (Portrait)",
            width: 272.0,
            height: 385.0,
        },
        Self {
            name: "DIN D4 (Portrait)",
            width: 192.0,
            height: 272.0,
        },
        Self {
            name: "DIN D5 (Portrait)",
            width: 136.0,
            height: 192.0,
        },
        Self {
            name: "DIN D5 (Landscape)",
            width: 192.0,
            height: 136.0,
        },
        Self {
            name: "DIN D6 (Portrait)",
            width: 96.0,
            height: 136.0,
        },
        Self {
            name: "DIN D6 (Landscape)",
            width: 136.0,
            height: 96.0,
        },
        Self {
            name: "Letter (Portrait)",
            width: 216.0,
            height: 279.0,
        },
        Self {
            name: "Legal (Portrait)",
            width: 216.0,
            height: 356.0,
        },
        Self {
            name: "Tabloid (Portrait)",
            width: 279.0,
            height: 432.0,
        },
        Self {
            name: "Ledger (Portrait)",
            width: 432.0,
            height: 279.0,
        },
        Self {
            name: "Junior Legal (Portrait)",
            width: 127.0,
            height: 203.0,
        },
        Self {
            name: "Half Letter (Portrait)",
            width: 140.0,
            height: 216.0,
        },
    ];
}

/// The part of a source's bed that is scanned, in millimetres. It always lies on the bed.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "ScanAreaFields")]
pub struct ScanArea {
    source: Source,
    left: f64,
    top: f64,
    width: f64,
    height: f64,
}

impl ScanArea {
    /// The shortest side an area may have.
    pub const MIN_SIDE: f64 = 1.0;

    /// The whole bed of a source.
    pub fn whole(source: Source) -> Self {
        let bed = source.bed();
        Self {
            source,
            left: 0.0,
            top: 0.0,
            width: bed.width,
            height: bed.height,
        }
    }

    /// The area nearest the one asked for that lies on the source's bed: sides are cut to
    /// the bed first, then the area is slid back onto it.
    pub fn clamped(source: Source, left: f64, top: f64, width: f64, height: f64) -> Self {
        let bed = source.bed();
        let width = width.clamp(Self::MIN_SIDE, bed.width);
        let height = height.clamp(Self::MIN_SIDE, bed.height);
        Self {
            source,
            left: left.clamp(0.0, bed.width - width),
            top: top.clamp(0.0, bed.height - height),
            width,
            height,
        }
    }

    pub fn source(self) -> Source {
        self.source
    }

    pub fn left(self) -> f64 {
        self.left
    }

    pub fn top(self) -> f64 {
        self.top
    }

    pub fn width(self) -> f64 {
        self.width
    }

    pub fn height(self) -> f64 {
        self.height
    }

    /// Whether this area covers the entire bed of its source.
    pub fn is_whole(self) -> bool {
        let bed = self.source.bed();
        self.left.abs() < 1e-3
            && self.top.abs() < 1e-3
            && (self.width - bed.width).abs() < 1e-2
            && (self.height - bed.height).abs() < 1e-2
    }

    /// Whether `other` shares the same source and lies completely inside `self`.
    pub fn contains(self, other: Self) -> bool {
        const EPS: f64 = 1e-3;
        self.source == other.source
            && other.left >= self.left - EPS
            && other.top >= self.top - EPS
            && (other.left + other.width) <= (self.left + self.width) + EPS
            && (other.top + other.height) <= (self.top + self.height) + EPS
    }
}

impl Default for ScanArea {
    fn default() -> Self {
        Self::whole(Source::default())
    }
}

#[derive(Deserialize)]
struct ScanAreaFields {
    source: Source,
    left: f64,
    top: f64,
    width: f64,
    height: f64,
}

#[derive(Debug, thiserror::Error)]
#[error("scan area {width}x{height}mm at {left},{top}mm is not on the {bed} bed")]
pub struct ScanAreaError {
    bed: Source,
    left: f64,
    top: f64,
    width: f64,
    height: f64,
}

impl TryFrom<ScanAreaFields> for ScanArea {
    type Error = ScanAreaError;

    fn try_from(fields: ScanAreaFields) -> Result<Self, Self::Error> {
        let ScanAreaFields {
            source,
            left,
            top,
            width,
            height,
        } = fields;
        let refused = ScanAreaError {
            bed: source,
            left,
            top,
            width,
            height,
        };
        if [left, top, width, height].iter().any(|side| !side.is_finite()) {
            return Err(refused);
        }
        let area = Self::clamped(source, left, top, width, height);
        // An area on the bed is its own clamp; the tolerance forgives a sum of decimals.
        let off_bed = [
            (area.left, left),
            (area.top, top),
            (area.width, width),
            (area.height, height),
        ]
        .into_iter()
        .any(|(on_bed, asked)| (on_bed - asked).abs() > 1e-6);
        match off_bed {
            true => Err(refused),
            false => Ok(area),
        }
    }
}

#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum Mode {
    Binary,
    Gray,
    #[default]
    Color,
}

/// Bits per sample.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum Depth {
    #[default]
    #[strum(serialize = "8")]
    Bits8,
    #[strum(serialize = "16")]
    Bits16,
}

/// Dots per inch.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum Resolution {
    #[strum(serialize = "200")]
    Dpi200,
    #[default]
    #[strum(serialize = "400")]
    Dpi400,
    #[strum(serialize = "800")]
    Dpi800,
    #[strum(serialize = "1600")]
    Dpi1600,
    #[strum(serialize = "3200")]
    Dpi3200,
    #[strum(serialize = "6400")]
    Dpi6400,
}

/// The file format a scan is kept in.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum Format {
    #[strum(serialize = "jpeg")]
    Jpeg,
    #[strum(serialize = "jpeg-xl")]
    JpegXl,
    #[strum(serialize = "png")]
    Png,
    #[strum(serialize = "ppm")]
    Ppm,
    #[default]
    #[strum(serialize = "tiff")]
    Tiff,
}

#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum GammaCorrection {
    #[strum(serialize = "1.0")]
    Gamma1_0,
    #[strum(serialize = "1.8")]
    Gamma1_8,
    #[strum(serialize = "2.0")]
    Gamma2_0,
    #[default]
    #[strum(serialize = "2.2")]
    Gamma2_2,
    #[strum(serialize = "2.4")]
    Gamma2_4,
    #[strum(serialize = "2.8")]
    Gamma2_8,
}

/// Whether the source's colour correction profile is applied.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum ColorCorrection {
    #[default]
    #[strum(serialize = "yes")]
    Yes,
    #[strum(serialize = "no")]
    No,
}

/// The colour space a scan is converted to.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum ColorSpace {
    None,
    #[strum(serialize = "Adobe RGB (1998)")]
    AdobeRgb1998,
    #[strum(serialize = "EPSON sRGB")]
    EpsonSrgb,
    #[default]
    #[strum(serialize = "sRGB IEC61966-2.1")]
    SrgbIec61966,
}

/// Clockwise rotation applied to the scanned image and preview.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    Default,
    Display,
    EnumString,
    VariantArray,
    SerializeDisplay,
    DeserializeFromStr,
)]
pub enum Rotation {
    #[default]
    #[strum(serialize = "0°")]
    Deg0,
    #[strum(serialize = "90°")]
    Deg90,
    #[strum(serialize = "180°")]
    Deg180,
    #[strum(serialize = "270°")]
    Deg270,
}

impl Rotation {
    /// Rotate 90° clockwise.
    pub const fn cw(self) -> Self {
        match self {
            Self::Deg0 => Self::Deg90,
            Self::Deg90 => Self::Deg180,
            Self::Deg180 => Self::Deg270,
            Self::Deg270 => Self::Deg0,
        }
    }

    /// Rotate 90° counter-clockwise.
    pub const fn ccw(self) -> Self {
        match self {
            Self::Deg0 => Self::Deg270,
            Self::Deg90 => Self::Deg0,
            Self::Deg180 => Self::Deg90,
            Self::Deg270 => Self::Deg180,
        }
    }

    /// Whether this rotation swaps image width and height (`90°` or `270°`).
    pub const fn swaps_axes(self) -> bool {
        matches!(self, Self::Deg90 | Self::Deg270)
    }

    /// Clockwise angle in degrees (`0`, `90`, `180`, or `270`).
    pub const fn degrees(self) -> u16 {
        match self {
            Self::Deg0 => 0,
            Self::Deg90 => 90,
            Self::Deg180 => 180,
            Self::Deg270 => 270,
        }
    }
}

/// Everything a scan is made with.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ScanSettings {
    pub area: ScanArea,
    pub mode: Mode,
    pub depth: Depth,
    pub resolution: Resolution,
    pub format: Format,
    pub gamma_correction: GammaCorrection,
    pub color_correction: ColorCorrection,
    pub color_space: ColorSpace,
    #[serde(default)]
    pub rotation: Rotation,
}

/// Whether a pass produces a saved scan or only updates the bed preview.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum PassKind {
    Scan,
    Preview,
}

/// The phase a running pass is currently in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum PassStage {
    Preparing,
    WarmingUp,
    Calibrating,
    Scanning,
    Saving,
    Cancelling,
}

/// A pass currently running on the scanner.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ActivePass {
    pub id: u64,
    pub kind: PassKind,
    pub area: ScanArea,
    #[serde(default)]
    pub rotation: Rotation,
    pub stage: PassStage,
    /// Output scanlines received so far.
    pub lines_done: u32,
    /// Total output scanlines expected for this pass.
    pub total_lines: u32,
    /// Width of the progressive preview image for this pass, in pixels.
    pub preview_width: u32,
    /// Height of the progressive preview image for this pass, in pixels.
    pub preview_height: u32,
}

impl ActivePass {
    /// Fraction of output scanlines received so far (`0.0..=1.0`).
    pub fn progress(&self) -> f32 {
        if self.total_lines == 0 {
            0.0
        } else {
            (self.lines_done as f32 / self.total_lines as f32).clamp(0.0, 1.0)
        }
    }
}

/// One horizontal JPEG strip of a running pass's progressive preview.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreviewStrip {
    pub pass_id: u64,
    pub total_width: u32,
    pub total_height: u32,
    pub y: u32,
    pub height: u32,
    pub jpeg: Vec<u8>,
}

impl PreviewStrip {
    const HEADER_LEN: usize = 24;

    /// Serializes this strip into a binary WebSocket frame:
    /// `[pass_id: u64 LE][total_width: u32 LE][total_height: u32 LE][y: u32 LE][height: u32 LE][jpeg...]`.
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(Self::HEADER_LEN + self.jpeg.len());
        out.extend_from_slice(&self.pass_id.to_le_bytes());
        out.extend_from_slice(&self.total_width.to_le_bytes());
        out.extend_from_slice(&self.total_height.to_le_bytes());
        out.extend_from_slice(&self.y.to_le_bytes());
        out.extend_from_slice(&self.height.to_le_bytes());
        out.extend_from_slice(&self.jpeg);
        out
    }

    /// Parses a binary WebSocket frame produced by [`Self::encode`].
    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() <= Self::HEADER_LEN {
            return None;
        }
        let pass_id = u64::from_le_bytes(bytes[0..8].try_into().ok()?);
        let total_width = u32::from_le_bytes(bytes[8..12].try_into().ok()?);
        let total_height = u32::from_le_bytes(bytes[12..16].try_into().ok()?);
        let y = u32::from_le_bytes(bytes[16..20].try_into().ok()?);
        let height = u32::from_le_bytes(bytes[20..24].try_into().ok()?);
        if total_width == 0 || total_height == 0 || height == 0 || y >= total_height {
            return None;
        }
        Some(Self {
            pass_id,
            total_width,
            total_height,
            y,
            height,
            jpeg: bytes[Self::HEADER_LEN..].to_vec(),
        })
    }
}

/// How a finished pass ended.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "camelCase")]
pub enum PassOutcome {
    Scanned { scan: Scan },
    Previewed,
    Cancelled,
    Failed { message: String },
}

/// The most recently finished pass, kept so a reloaded or newly opened UI sees how it ended.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FinishedPass {
    pub id: u64,
    pub kind: PassKind,
    pub outcome: PassOutcome,
}

/// Snapshot of what the scanner is doing right now.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ScannerStatus {
    pub active: Option<ActivePass>,
    pub last: Option<FinishedPass>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_default_to_what_the_scanner_starts_with() {
        let json = serde_json::to_value(ScanSettings::default()).unwrap();
        assert_eq!(
            json,
            serde_json::json!({
                "area": {"source": "Flatbed", "left": 0.0, "top": 0.0, "width": 215.9, "height": 297.18},
                "mode": "Color",
                "depth": "8",
                "resolution": "400",
                "format": "tiff",
                "gammaCorrection": "2.2",
                "colorCorrection": "yes",
                "colorSpace": "sRGB IEC61966-2.1",
                "rotation": "0°",
            })
        );
    }

    #[test]
    fn settings_without_rotation_default_to_zero_degrees() {
        let json = serde_json::json!({
            "area": {"source": "Flatbed", "left": 0.0, "top": 0.0, "width": 215.9, "height": 297.18},
            "mode": "Color",
            "depth": "8",
            "resolution": "400",
            "format": "tiff",
            "gammaCorrection": "2.2",
            "colorCorrection": "yes",
            "colorSpace": "sRGB IEC61966-2.1",
        });
        let settings: ScanSettings = serde_json::from_value(json).unwrap();
        assert_eq!(settings.rotation, Rotation::Deg0);
    }

    #[test]
    fn rotation_steps_and_axes() {
        assert_eq!(Rotation::Deg0.cw(), Rotation::Deg90);
        assert_eq!(Rotation::Deg90.cw(), Rotation::Deg180);
        assert_eq!(Rotation::Deg180.cw(), Rotation::Deg270);
        assert_eq!(Rotation::Deg270.cw(), Rotation::Deg0);
        for &rot in Rotation::VARIANTS {
            assert_eq!(rot.cw().ccw(), rot);
            assert_eq!(rot.ccw().cw(), rot);
        }
        assert!(!Rotation::Deg0.swaps_axes());
        assert!(Rotation::Deg90.swaps_axes());
        assert!(!Rotation::Deg180.swaps_axes());
        assert!(Rotation::Deg270.swaps_axes());
    }

    #[test]
    fn settings_survive_the_wire() {
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::TransparencyUnit, 10.0, 20.0, 30.0, 40.0),
            format: Format::JpegXl,
            ..ScanSettings::default()
        };
        let wire = serde_json::to_string(&settings).unwrap();
        assert_eq!(serde_json::from_str::<ScanSettings>(&wire).unwrap(), settings);
    }

    #[test]
    fn an_area_off_the_bed_is_refused() {
        let wide = r#"{"source": "Transparency Unit", "left": 0, "top": 0, "width": 215.9, "height": 100}"#;
        assert!(serde_json::from_str::<ScanArea>(wide).is_err());
        let shifted = r#"{"source": "Flatbed", "left": 200, "top": 0, "width": 100, "height": 100}"#;
        assert!(serde_json::from_str::<ScanArea>(shifted).is_err());
        let nan = r#"{"source": "Flatbed", "left": null, "top": 0, "width": 100, "height": 100}"#;
        assert!(serde_json::from_str::<ScanArea>(nan).is_err());
    }

    #[test]
    fn an_unknown_option_is_refused() {
        assert!(serde_json::from_str::<Resolution>(r#""999""#).is_err());
        assert!(serde_json::from_str::<Mode>(r#""HDR""#).is_err());
    }

    #[test]
    fn clamping_keeps_the_size_and_slides_the_area_onto_the_bed() {
        let area = ScanArea::clamped(Source::Flatbed, 200.0, -5.0, 100.0, 1000.0);
        assert_eq!(area.width(), 100.0);
        assert_eq!(area.left(), 215.9 - 100.0);
        assert_eq!(area.top(), 0.0);
        assert_eq!(area.height(), 297.18);
    }

    #[test]
    fn scan_area_whole_and_contains() {
        let full_fbf = ScanArea::whole(Source::Flatbed);
        let full_tpu = ScanArea::whole(Source::TransparencyUnit);
        let crop = ScanArea::clamped(Source::Flatbed, 40.0, 60.0, 100.0, 150.0);
        let inner = ScanArea::clamped(Source::Flatbed, 50.0, 70.0, 40.0, 50.0);
        let outside = ScanArea::clamped(Source::Flatbed, 30.0, 60.0, 100.0, 150.0);

        assert!(full_fbf.is_whole());
        assert!(full_tpu.is_whole());
        assert!(!crop.is_whole());

        assert!(full_fbf.contains(crop));
        assert!(crop.contains(crop));
        assert!(crop.contains(inner));
        assert!(!crop.contains(outside));
        assert!(!crop.contains(full_fbf));
        assert!(!full_fbf.contains(full_tpu));
    }

    #[test]
    fn a_bed_offers_only_the_papers_that_fit() {
        let names: Vec<_> = Source::Flatbed.bed().papers().map(|paper| paper.name).collect();
        assert!(names.contains(&"A4 (Portrait)"));
        assert!(!names.contains(&"A3 (Portrait)"));
        assert!(!names.contains(&"Letter (Portrait)"));
    }

    #[test]
    fn scanner_status_survives_the_wire() {
        let status = ScannerStatus {
            active: Some(ActivePass {
                id: 3,
                kind: PassKind::Scan,
                area: ScanArea::clamped(Source::Flatbed, 10.0, 20.0, 100.0, 150.0),
                rotation: Rotation::Deg90,
                stage: PassStage::Scanning,
                lines_done: 500,
                total_lines: 1000,
                preview_width: 400,
                preview_height: 600,
            }),
            last: Some(FinishedPass {
                id: 2,
                kind: PassKind::Preview,
                outcome: PassOutcome::Cancelled,
            }),
        };
        assert_eq!(status.active.as_ref().unwrap().progress(), 0.5);
        let wire = serde_json::to_string(&status).unwrap();
        assert_eq!(serde_json::from_str::<ScannerStatus>(&wire).unwrap(), status);
    }

    #[test]
    fn preview_strip_roundtrips_binary_frame() {
        let strip = PreviewStrip {
            pass_id: 42,
            total_width: 868,
            total_height: 1195,
            y: 120,
            height: 32,
            jpeg: vec![0xFF, 0xD8, 0x01, 0x02, 0xFF, 0xD9],
        };
        let encoded = strip.encode();
        assert_eq!(PreviewStrip::decode(&encoded), Some(strip));
        assert_eq!(PreviewStrip::decode(&encoded[..24]), None);
        assert_eq!(PreviewStrip::decode(&[0u8; 10]), None);
    }
}
