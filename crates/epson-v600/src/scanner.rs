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

/// A single scan crop on a source's bed together with its clockwise output rotation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Crop {
    pub area: ScanArea,
    #[serde(default)]
    pub rotation: Rotation,
}

impl Crop {
    pub fn new(area: ScanArea, rotation: Rotation) -> Self {
        Self { area, rotation }
    }

    pub fn whole(source: Source) -> Self {
        Self {
            area: ScanArea::whole(source),
            rotation: Rotation::Deg0,
        }
    }
}

impl Default for Crop {
    fn default() -> Self {
        Self::whole(Source::default())
    }
}

#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum CropsError {
    #[error("at least one scan crop is required")]
    Empty,
    #[error("all scan crops must share the same source ({expected}, found {found})")]
    MixedSources { expected: Source, found: Source },
}

/// One or more crops on the same source's bed.
///
/// Cannot be empty, and every crop lies on the same source's bed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Vec<Crop>", into = "Vec<Crop>")]
pub struct Crops(Vec<Crop>);

impl Crops {
    pub fn single(crop: Crop) -> Self {
        Self(vec![crop])
    }

    pub fn whole(source: Source) -> Self {
        Self(vec![Crop::whole(source)])
    }

    pub fn from_vec(crops: Vec<Crop>) -> Result<Self, CropsError> {
        let Some(first) = crops.first() else {
            return Err(CropsError::Empty);
        };
        let expected = first.area.source();
        if let Some(mismatch) = crops.iter().find(|crop| crop.area.source() != expected) {
            return Err(CropsError::MixedSources {
                expected,
                found: mismatch.area.source(),
            });
        }
        Ok(Self(crops))
    }

    pub fn source(&self) -> Source {
        self.0[0].area.source()
    }

    pub fn as_slice(&self) -> &[Crop] {
        &self.0
    }

    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        false
    }

    pub fn first(&self) -> &Crop {
        &self.0[0]
    }

    pub fn get(&self, index: usize) -> Option<&Crop> {
        self.0.get(index)
    }

    pub fn iter(&self) -> std::slice::Iter<'_, Crop> {
        self.0.iter()
    }

    /// Whether there is only a single crop covering the entire bed of its source.
    pub fn is_whole_single(&self) -> bool {
        self.0.len() == 1 && self.0[0].area.is_whole()
    }

    /// The smallest axis-aligned area on the bed containing every crop.
    pub fn bounding_area(&self) -> ScanArea {
        let source = self.source();
        let mut left = f64::INFINITY;
        let mut top = f64::INFINITY;
        let mut right = f64::NEG_INFINITY;
        let mut bottom = f64::NEG_INFINITY;
        for crop in &self.0 {
            left = left.min(crop.area.left());
            top = top.min(crop.area.top());
            right = right.max(crop.area.left() + crop.area.width());
            bottom = bottom.max(crop.area.top() + crop.area.height());
        }
        ScanArea::clamped(source, left, top, right - left, bottom - top)
    }

    /// The shared rotation if all crops use the same rotation, or `None` if mixed.
    pub fn common_rotation(&self) -> Option<Rotation> {
        let first = self.0[0].rotation;
        self.0.iter().all(|c| c.rotation == first).then_some(first)
    }

    pub fn push(&mut self, crop: Crop) -> Result<(), CropsError> {
        let expected = self.source();
        if crop.area.source() != expected {
            return Err(CropsError::MixedSources {
                expected,
                found: crop.area.source(),
            });
        }
        self.0.push(crop);
        Ok(())
    }

    pub fn set_area(&mut self, index: usize, area: ScanArea) -> Result<(), CropsError> {
        let expected = self.source();
        if area.source() != expected {
            return Err(CropsError::MixedSources {
                expected,
                found: area.source(),
            });
        }
        if let Some(crop) = self.0.get_mut(index) {
            crop.area = area;
        }
        Ok(())
    }

    pub fn set_rotation(&mut self, index: usize, rotation: Rotation) {
        if let Some(crop) = self.0.get_mut(index) {
            crop.rotation = rotation;
        }
    }

    /// Removes the crop at `index` if more than one crop exists.
    pub fn remove(&mut self, index: usize) -> bool {
        if self.0.len() <= 1 || index >= self.0.len() {
            return false;
        }
        self.0.remove(index);
        true
    }

    /// Switches all crops to `source`, keeping whole-bed selection whole or clamping each crop.
    pub fn set_source(&mut self, source: Source) {
        if self.source() == source {
            return;
        }
        if self.is_whole_single() {
            self.0[0].area = ScanArea::whole(source);
        } else {
            for crop in &mut self.0 {
                crop.area = ScanArea::clamped(
                    source,
                    crop.area.left(),
                    crop.area.top(),
                    crop.area.width(),
                    crop.area.height(),
                );
            }
        }
    }
}

impl Default for Crops {
    fn default() -> Self {
        Self::whole(Source::default())
    }
}

impl TryFrom<Vec<Crop>> for Crops {
    type Error = CropsError;

    fn try_from(crops: Vec<Crop>) -> Result<Self, Self::Error> {
        Self::from_vec(crops)
    }
}

impl From<Crops> for Vec<Crop> {
    fn from(crops: Crops) -> Self {
        crops.0
    }
}

/// Optical mode used when [`Source::TransparencyUnit`] is selected.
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
pub enum TpuMode {
    #[default]
    Positive,
    Negative,
    #[strum(serialize = "Area 2 Positive")]
    Area2Positive,
    #[strum(serialize = "Area 2 Negative")]
    Area2Negative,
    #[strum(serialize = "IR (Digital ICE)")]
    Ir,
    #[strum(serialize = "IR Mode 6")]
    IrMode6,
}

/// Optional single-channel color dropout (overrides normal RGB/Gray conversion to one CCD channel).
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
pub enum DropoutChannel {
    #[default]
    None,
    Red,
    Green,
    Blue,
}

/// Flatbed illumination lamp selection.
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
pub enum FbfLampMode {
    #[default]
    Dual,
    Main,
    Sub,
}

/// Flatbed post-calibration lamp PWM attenuation (`ESC 0xD7`).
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
pub enum LampPowerPct {
    #[default]
    #[strum(serialize = "100%")]
    Full100,
    #[strum(serialize = "85%")]
    Pct85,
    #[strum(serialize = "58%")]
    Pct58,
    #[strum(serialize = "3%")]
    Pct3,
}

/// On-device hardware gamma curve (`1E 5A` + optional 256-entry `1E 84` user LUT).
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
pub enum HwGammaMode {
    #[default]
    Linear,
    #[strum(serialize = "Power (~1.8)")]
    Power1_8,
    #[strum(serialize = "Custom LUT")]
    Custom,
}

/// Optional manual AFE & exposure overrides for locked / repeatable scans.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct ManualExposureOptions {
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub skip_calibration: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub afe_offsets: Option<[u16; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub afe_gains: Option<[u8; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lamp_pwm_us: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shutters_us: Option<[u32; 3]>,
}

impl ManualExposureOptions {
    pub fn is_default(&self) -> bool {
        !self.skip_calibration
            && self.afe_offsets.is_none()
            && self.afe_gains.is_none()
            && self.lamp_pwm_us.is_none()
            && self.shutters_us.is_none()
    }
}

fn default_binary_threshold() -> u8 {
    128
}

fn default_hw_gamma_value() -> f64 {
    2.2
}

fn default_warmup_timeout_secs() -> u64 {
    60
}

/// Optional advanced hardware & imaging overrides. Defaults preserve exact standard scan behavior.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct AdvancedScanOptions {
    pub tpu_mode: TpuMode,
    pub dropout_channel: DropoutChannel,
    #[serde(default = "default_binary_threshold")]
    pub binary_threshold: u8,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub custom_x_dpi: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub custom_y_dpi: Option<u32>,
    pub fbf_lamp: FbfLampMode,
    pub lamp_power: LampPowerPct,
    pub high_speed: bool,
    pub fast_mode: bool,
    pub disable_shading: bool,
    pub hw_gamma: HwGammaMode,
    #[serde(default = "default_hw_gamma_value")]
    pub hw_gamma_value: f64,
    #[serde(default = "default_warmup_timeout_secs")]
    pub warmup_timeout_secs: u64,
    pub raw_output: bool,
    pub exposure: ManualExposureOptions,
}

impl Default for AdvancedScanOptions {
    fn default() -> Self {
        Self {
            tpu_mode: TpuMode::default(),
            dropout_channel: DropoutChannel::default(),
            binary_threshold: default_binary_threshold(),
            custom_x_dpi: None,
            custom_y_dpi: None,
            fbf_lamp: FbfLampMode::default(),
            lamp_power: LampPowerPct::default(),
            high_speed: false,
            fast_mode: false,
            disable_shading: false,
            hw_gamma: HwGammaMode::default(),
            hw_gamma_value: default_hw_gamma_value(),
            warmup_timeout_secs: default_warmup_timeout_secs(),
            raw_output: false,
            exposure: ManualExposureOptions::default(),
        }
    }
}

impl AdvancedScanOptions {
    pub fn is_default(&self) -> bool {
        self.tpu_mode == TpuMode::default()
            && self.dropout_channel == DropoutChannel::default()
            && self.binary_threshold == default_binary_threshold()
            && self.custom_x_dpi.is_none()
            && self.custom_y_dpi.is_none()
            && self.fbf_lamp == FbfLampMode::default()
            && self.lamp_power == LampPowerPct::default()
            && !self.high_speed
            && !self.fast_mode
            && !self.disable_shading
            && self.hw_gamma == HwGammaMode::default()
            && (self.hw_gamma_value - default_hw_gamma_value()).abs() < 1e-9
            && self.warmup_timeout_secs == default_warmup_timeout_secs()
            && !self.raw_output
            && self.exposure.is_default()
    }
}

/// Calibrated / active exposure & AFE parameters reported by the hardware for a pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ExposureSnapshot {
    pub afe_offsets: [u16; 3],
    pub afe_gains: [u8; 3],
    pub line_period_us: u32,
    pub lamp1_pwm_us: u32,
    pub lamp2_pwm_us: u32,
    pub tpu_lamp_pwm_us: u32,
    pub shutters_us: [u32; 3],
    pub high_speed_table: bool,
    pub fast_preview_1e68: bool,
}

/// Everything a scan is made with.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(try_from = "ScanSettingsWire", rename_all = "camelCase")]
pub struct ScanSettings {
    pub crops: Crops,
    pub mode: Mode,
    pub depth: Depth,
    pub resolution: Resolution,
    pub format: Format,
    pub gamma_correction: GammaCorrection,
    pub color_correction: ColorCorrection,
    pub color_space: ColorSpace,
    #[serde(default, skip_serializing_if = "AdvancedScanOptions::is_default")]
    pub advanced: AdvancedScanOptions,
}

impl ScanSettings {
    pub fn source(&self) -> Source {
        self.crops.source()
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct ScanSettingsWire {
    crops: Option<Crops>,
    area: Option<ScanArea>,
    #[serde(default)]
    rotation: Rotation,
    mode: Mode,
    depth: Depth,
    resolution: Resolution,
    format: Format,
    gamma_correction: GammaCorrection,
    color_correction: ColorCorrection,
    color_space: ColorSpace,
    #[serde(default)]
    advanced: AdvancedScanOptions,
}

#[derive(Debug, thiserror::Error)]
pub enum ScanSettingsError {
    #[error("scan settings must specify 'crops'")]
    MissingCrops,
    #[error("AFE gain index {0} exceeds hardware maximum 63")]
    InvalidAfeGain(u8),
    #[error("custom DPI must be between 50 and 12800 (got {0})")]
    InvalidCustomDpi(u32),
    #[error("hardware gamma value must be finite and positive")]
    InvalidHwGamma,
}

impl TryFrom<ScanSettingsWire> for ScanSettings {
    type Error = ScanSettingsError;

    fn try_from(wire: ScanSettingsWire) -> Result<Self, Self::Error> {
        let crops = match (wire.crops, wire.area) {
            (Some(crops), _) => crops,
            (None, Some(area)) => Crops::single(Crop::new(area, wire.rotation)),
            (None, None) => return Err(ScanSettingsError::MissingCrops),
        };
        if let Some(gains) = wire.advanced.exposure.afe_gains {
            for g in gains {
                if g > 63 {
                    return Err(ScanSettingsError::InvalidAfeGain(g));
                }
            }
        }
        for dpi in [wire.advanced.custom_x_dpi, wire.advanced.custom_y_dpi]
            .into_iter()
            .flatten()
        {
            if !(50..=12800).contains(&dpi) {
                return Err(ScanSettingsError::InvalidCustomDpi(dpi));
            }
        }
        if !wire.advanced.hw_gamma_value.is_finite() || wire.advanced.hw_gamma_value <= 0.0 {
            return Err(ScanSettingsError::InvalidHwGamma);
        }
        Ok(Self {
            crops,
            mode: wire.mode,
            depth: wire.depth,
            resolution: wire.resolution,
            format: wire.format,
            gamma_correction: wire.gamma_correction,
            color_correction: wire.color_correction,
            color_space: wire.color_space,
            advanced: wire.advanced,
        })
    }
}

/// Metadata for one stored in-memory preview on the appliance.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PreviewInfo {
    pub id: u64,
    pub area: ScanArea,
}

/// How to reset the scanner hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ResetRequest {
    /// Also issue a kernel USB port reset (`USBDEVFS_RESET`) before the firmware `1B 40` reset.
    #[serde(default)]
    pub usb: bool,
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
    /// Bounding hardware area being scanned in this pass.
    pub area: ScanArea,
    /// Individual crops being captured in this pass.
    pub crops: Crops,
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

    /// The rotation to display the active pass in (shared rotation if uniform, otherwise 0°).
    pub fn view_rotation(&self) -> Rotation {
        self.crops.common_rotation().unwrap_or(Rotation::Deg0)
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
    Scanned { scans: Vec<Scan> },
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
    /// Calibrated / locked exposure parameters from the pass, when hardware ran.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<ExposureSnapshot>,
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
                "crops": [{
                    "area": {"source": "Flatbed", "left": 0.0, "top": 0.0, "width": 215.9, "height": 297.18},
                    "rotation": "0°",
                }],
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
    fn legacy_single_area_settings_still_deserialize() {
        let json = serde_json::json!({
            "area": {"source": "Flatbed", "left": 10.0, "top": 20.0, "width": 50.0, "height": 60.0},
            "mode": "Color",
            "depth": "8",
            "resolution": "400",
            "format": "tiff",
            "gammaCorrection": "2.2",
            "colorCorrection": "yes",
            "colorSpace": "sRGB IEC61966-2.1",
            "rotation": "90°",
        });
        let settings: ScanSettings = serde_json::from_value(json).unwrap();
        assert_eq!(settings.crops.len(), 1);
        assert_eq!(
            settings.crops.first().area,
            ScanArea::clamped(Source::Flatbed, 10.0, 20.0, 50.0, 60.0)
        );
        assert_eq!(settings.crops.first().rotation, Rotation::Deg90);
    }

    #[test]
    fn crops_rejects_empty_and_mixed_sources_and_computes_bounding_area() {
        assert!(serde_json::from_str::<Crops>("[]").is_err());
        let mixed = serde_json::json!([
            {"area": {"source": "Flatbed", "left": 0, "top": 0, "width": 20, "height": 20}},
            {"area": {"source": "Transparency Unit", "left": 0, "top": 0, "width": 20, "height": 20}},
        ]);
        assert!(serde_json::from_value::<Crops>(mixed).is_err());

        let c1 = Crop::new(
            ScanArea::clamped(Source::Flatbed, 10.0, 20.0, 30.0, 40.0),
            Rotation::Deg0,
        );
        let c2 = Crop::new(
            ScanArea::clamped(Source::Flatbed, 50.0, 10.0, 40.0, 80.0),
            Rotation::Deg90,
        );
        let crops = Crops::from_vec(vec![c1, c2]).unwrap();
        assert_eq!(crops.source(), Source::Flatbed);
        assert_eq!(crops.common_rotation(), None);
        let bbox = crops.bounding_area();
        assert!((bbox.left() - 10.0).abs() < 1e-6);
        assert!((bbox.top() - 10.0).abs() < 1e-6);
        assert!((bbox.width() - 80.0).abs() < 1e-6);
        assert!((bbox.height() - 80.0).abs() < 1e-6);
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
            crops: Crops::from_vec(vec![
                Crop::new(
                    ScanArea::clamped(Source::TransparencyUnit, 10.0, 20.0, 30.0, 40.0),
                    Rotation::Deg90,
                ),
                Crop::new(
                    ScanArea::clamped(Source::TransparencyUnit, 10.0, 70.0, 30.0, 40.0),
                    Rotation::Deg270,
                ),
            ])
            .unwrap(),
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
        let area = ScanArea::clamped(Source::Flatbed, 10.0, 20.0, 100.0, 150.0);
        let status = ScannerStatus {
            active: Some(ActivePass {
                id: 3,
                kind: PassKind::Scan,
                area,
                crops: Crops::single(Crop::new(area, Rotation::Deg90)),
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
                exposure: None,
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
