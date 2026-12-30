//! The scanner: its sources, their beds, and the settings a scan is made with.
//!
//! Every option is spelled as the scanner spells it, on the wire and on screen alike.

use serde::{Deserialize, Serialize};
use serde_with::{DeserializeFromStr, SerializeDisplay};
use strum::{Display, EnumString, VariantArray};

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
            })
        );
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
    fn a_bed_offers_only_the_papers_that_fit() {
        let names: Vec<_> = Source::Flatbed.bed().papers().map(|paper| paper.name).collect();
        assert!(names.contains(&"A4 (Portrait)"));
        assert!(!names.contains(&"A3 (Portrait)"));
        assert!(!names.contains(&"Letter (Portrait)"));
    }
}
