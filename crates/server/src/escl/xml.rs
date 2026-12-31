//! eSCL (AirScan / Mopria) XML parsing and serialization.

use epson_v600::scanner::{Depth, Mode, ScanArea, Source};

use crate::scanner::StreamFormat;

/// eSCL protocol version advertised in capabilities, status, and mDNS TXT records.
pub const ESCL_VERSION: &str = "2.63";

/// Discrete symmetric DPIs advertised for the Flatbed platen.
///
/// `200, 400, 600, 800, 1200, 1600, 3200, 6400` are native hardware DPIs;
/// `75, 100, 150, 300` are resampled in 16-bit precision from the next native DPI up
/// so macOS Image Capture, iOS, and Mopria defaults work seamlessly.
pub const FLATBED_RESOLUTIONS: &[u32] = &[75, 100, 150, 200, 300, 400, 600, 800, 1200, 1600, 3200, 6400];

/// Discrete symmetric DPIs advertised for the optional Transparency Unit virtual platen.
pub const TPU_RESOLUTIONS: &[u32] = &[100, 150, 200, 300, 400, 600, 800, 1200, 1600, 3200, 6400];

/// Minimum scan region dimension in 1/300th inch units (~1.35 mm, above `ScanArea::MIN_SIDE`).
pub const MIN_REGION_300: u32 = 16;

/// Convert a source's physical bed dimensions to eSCL's 1/300th-inch coordinate space.
pub fn bed_max_300(source: Source) -> (u32, u32) {
    let bed = source.bed();
    let max_w = ((bed.width / 25.4) * 300.0).round() as u32;
    let max_h = ((bed.height / 25.4) * 300.0).round() as u32;
    (max_w, max_h)
}

/// Supported eSCL color modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EsclColorMode {
    BlackAndWhite1,
    Grayscale8,
    Grayscale16,
    Rgb24,
    Rgb48,
}

impl EsclColorMode {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim() {
            "BlackAndWhite1" => Some(Self::BlackAndWhite1),
            "Grayscale8" => Some(Self::Grayscale8),
            "Grayscale16" => Some(Self::Grayscale16),
            "RGB24" => Some(Self::Rgb24),
            "RGB48" => Some(Self::Rgb48),
            _ => None,
        }
    }

    pub fn mode_and_depth(self) -> (Mode, Depth) {
        match self {
            Self::BlackAndWhite1 => (Mode::Binary, Depth::Bits8),
            Self::Grayscale8 => (Mode::Gray, Depth::Bits8),
            Self::Grayscale16 => (Mode::Gray, Depth::Bits16),
            Self::Rgb24 => (Mode::Color, Depth::Bits8),
            Self::Rgb48 => (Mode::Color, Depth::Bits16),
        }
    }
}

/// Supported eSCL output MIME formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EsclDocumentFormat {
    Jpeg,
    Png,
    Pdf,
}

impl EsclDocumentFormat {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "image/jpeg" | "image/jpg" => Some(Self::Jpeg),
            "image/png" => Some(Self::Png),
            "application/pdf" => Some(Self::Pdf),
            _ => None,
        }
    }

    pub fn to_stream_format(self, jpeg_quality: u8) -> StreamFormat {
        match self {
            Self::Jpeg => StreamFormat::Jpeg {
                quality: jpeg_quality,
            },
            Self::Png => StreamFormat::Png,
            Self::Pdf => StreamFormat::Pdf {
                quality: jpeg_quality,
            },
        }
    }
}

/// Parsed eSCL scan intent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EsclIntent {
    Document,
    TextAndGraphic,
    Photo,
    Preview,
    Object,
    BusinessCard,
}

impl EsclIntent {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim() {
            "Document" => Some(Self::Document),
            "TextAndGraphic" => Some(Self::TextAndGraphic),
            "Photo" => Some(Self::Photo),
            "Preview" => Some(Self::Preview),
            "Object" => Some(Self::Object),
            "BusinessCard" => Some(Self::BusinessCard),
            _ => None,
        }
    }
}

/// Validated eSCL scan job request parsed from `POST /{root}/ScanJobs`.
#[derive(Debug, Clone, PartialEq)]
pub struct EsclScanSettings {
    pub area: ScanArea,
    pub x_dpi: u32,
    pub y_dpi: u32,
    pub color_mode: EsclColorMode,
    pub format: EsclDocumentFormat,
    pub intent: Option<EsclIntent>,
    pub jpeg_quality: u8,
}

#[derive(Debug, thiserror::Error)]
pub enum EsclXmlError {
    #[error("malformed XML in ScanSettings: {0}")]
    Malformed(String),
    #[error("unsupported scan option: {0}")]
    Conflict(String),
}

/// Parse an incoming eSCL `scan:ScanSettings` XML body for `source`.
///
/// Matches elements by local tag name so any XML namespace prefix (`scan:`, `pwg:`,
/// custom prefixes, or default `xmlns`) works reliably across macOS, iOS, Windows,
/// ChromeOS, and `sane-airscan`.
pub fn parse_scan_settings(xml: &str, source: Source) -> Result<EsclScanSettings, EsclXmlError> {
    let doc = roxmltree::Document::parse(xml).map_err(|e| EsclXmlError::Malformed(e.to_string()))?;
    let root = doc.root_element();
    if root.tag_name().name() != "ScanSettings" {
        return Err(EsclXmlError::Malformed(format!(
            "expected root element ScanSettings, found {}",
            root.tag_name().name()
        )));
    }

    // Validate InputSource if specified (only Platen is supported).
    if let Some(input_source) = child_text(root, "InputSource")
        && !input_source.eq_ignore_ascii_case("Platen")
    {
        return Err(EsclXmlError::Conflict(format!(
            "unsupported InputSource '{input_source}' (only Platen is supported)"
        )));
    }

    let intent = child_text(root, "Intent").and_then(EsclIntent::parse);

    // Resolution defaults to 300 DPI (or 150 DPI for Preview intent when omitted).
    let default_dpi = if intent == Some(EsclIntent::Preview) {
        150
    } else {
        300
    };
    let x_dpi = match child_text(root, "XResolution") {
        Some(v) => parse_dpi(v, "XResolution")?,
        None => default_dpi,
    };
    let y_dpi = match child_text(root, "YResolution") {
        Some(v) => parse_dpi(v, "YResolution")?,
        None => x_dpi,
    };

    let color_mode = match child_text(root, "ColorMode") {
        Some(v) => EsclColorMode::parse(v)
            .ok_or_else(|| EsclXmlError::Conflict(format!("unsupported ColorMode '{v}'")))?,
        None => EsclColorMode::Rgb24,
    };

    // DocumentFormatExt takes precedence over DocumentFormat per eSCL 2.6 spec.
    let format = match child_text(root, "DocumentFormatExt").or_else(|| child_text(root, "DocumentFormat")) {
        Some(v) => EsclDocumentFormat::parse(v)
            .ok_or_else(|| EsclXmlError::Conflict(format!("unsupported DocumentFormat '{v}'")))?,
        None => EsclDocumentFormat::Jpeg,
    };

    // CompressionFactor (0 = highest quality / least compression, 100 = max compression).
    let jpeg_quality = match child_text(root, "CompressionFactor") {
        Some(v) => {
            let factor: i32 = v
                .trim()
                .parse()
                .map_err(|_| EsclXmlError::Malformed(format!("invalid CompressionFactor '{v}'")))?;
            // Map 0..=100 linearly into JPEG quality 96..=55 (standard factor 25 -> ~86).
            let clamped = factor.clamp(0, 100);
            (96 - (clamped * 41) / 100) as u8
        }
        None if intent == Some(EsclIntent::Preview) => 82,
        None => 92,
    };

    // Parse ScanRegions -> ScanRegion (default to whole bed if omitted).
    let area = if let Some(regions) = child_elem(root, "ScanRegions") {
        if let Some(region) = child_elem(regions, "ScanRegion") {
            let units_divisor = match child_text(region, "ContentRegionUnits") {
                None | Some("escl:ThreeHundredthsOfInches") | Some("ThreeHundredthsOfInches") => 300.0,
                Some(other) => {
                    return Err(EsclXmlError::Conflict(format!(
                        "unsupported ContentRegionUnits '{other}'"
                    )));
                }
            };
            let (max_w_300, max_h_300) = bed_max_300(source);
            let x_off = parse_u32_child(region, "XOffset")?.unwrap_or(0) as f64;
            let y_off = parse_u32_child(region, "YOffset")?.unwrap_or(0) as f64;
            let width = parse_u32_child(region, "Width")?.unwrap_or(max_w_300) as f64;
            let height = parse_u32_child(region, "Height")?.unwrap_or(max_h_300) as f64;
            if width <= 0.0 || height <= 0.0 {
                return Err(EsclXmlError::Conflict(
                    "ScanRegion Width and Height must be positive".to_string(),
                ));
            }
            let left_mm = x_off * 25.4 / units_divisor;
            let top_mm = y_off * 25.4 / units_divisor;
            let width_mm = width * 25.4 / units_divisor;
            let height_mm = height * 25.4 / units_divisor;
            // Clamp to bed so 1-2 unit rounding overshoot at edges succeeds smoothly.
            ScanArea::clamped(source, left_mm, top_mm, width_mm, height_mm)
        } else {
            ScanArea::whole(source)
        }
    } else {
        ScanArea::whole(source)
    };

    Ok(EsclScanSettings {
        area,
        x_dpi,
        y_dpi,
        color_mode,
        format,
        intent,
        jpeg_quality,
    })
}

fn child_elem<'a, 'input>(
    node: roxmltree::Node<'a, 'input>,
    local_name: &str,
) -> Option<roxmltree::Node<'a, 'input>> {
    node.children()
        .find(|n| n.is_element() && n.tag_name().name() == local_name)
}

fn child_text<'a, 'input>(node: roxmltree::Node<'a, 'input>, local_name: &str) -> Option<&'a str> {
    child_elem(node, local_name)
        .and_then(|n| n.text())
        .map(str::trim)
        .filter(|s| !s.is_empty())
}

fn parse_u32_child(node: roxmltree::Node<'_, '_>, local_name: &str) -> Result<Option<u32>, EsclXmlError> {
    match child_text(node, local_name) {
        Some(v) => {
            // Some clients send integer coordinates as floats like "2550.0".
            let parsed = if let Ok(i) = v.parse::<u32>() {
                i
            } else if let Ok(f) = v.parse::<f64>()
                && f.is_finite()
                && f >= 0.0
            {
                f.round() as u32
            } else {
                return Err(EsclXmlError::Malformed(format!("invalid {local_name} '{v}'")));
            };
            Ok(Some(parsed))
        }
        None => Ok(None),
    }
}

fn parse_dpi(v: &str, field: &str) -> Result<u32, EsclXmlError> {
    let dpi: u32 = v
        .trim()
        .parse()
        .map_err(|_| EsclXmlError::Malformed(format!("invalid {field} '{v}'")))?;
    if !(50..=6400).contains(&dpi) {
        return Err(EsclXmlError::Conflict(format!(
            "{field} {dpi} out of supported range 50..=6400"
        )));
    }
    Ok(dpi)
}

/// Parameters for rendering `GET /{root}/ScannerCapabilities`.
pub struct CapabilitiesParams<'a> {
    pub source: Source,
    pub make_and_model: &'a str,
    pub serial_number: &'a str,
    pub uuid: &'a str,
    pub admin_uri: Option<&'a str>,
    pub icon_uri: Option<&'a str>,
}

/// Render a standards-compliant `scan:ScannerCapabilities` XML response.
pub fn render_capabilities(params: &CapabilitiesParams<'_>) -> String {
    let (max_w, max_h) = bed_max_300(params.source);
    let resolutions = match params.source {
        Source::Flatbed => FLATBED_RESOLUTIONS,
        Source::TransparencyUnit => TPU_RESOLUTIONS,
    };

    let mut res_xml = String::new();
    for &dpi in resolutions {
        res_xml.push_str(&format!(
            "            <scan:DiscreteResolution>\n              <scan:XResolution>{dpi}</scan:XResolution>\n              <scan:YResolution>{dpi}</scan:YResolution>\n            </scan:DiscreteResolution>\n"
        ));
    }

    let admin_xml = params
        .admin_uri
        .map(|u| format!("  <scan:AdminURI>{}</scan:AdminURI>\n", escape_xml(u)))
        .unwrap_or_default();
    let icon_xml = params
        .icon_uri
        .map(|u| format!("  <scan:IconURI>{}</scan:IconURI>\n", escape_xml(u)))
        .unwrap_or_default();

    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<scan:ScannerCapabilities xmlns:scan="http://schemas.hp.com/imaging/escl/2011/05/03" xmlns:pwg="http://www.pwg.org/schemas/2010/12/sm">
  <pwg:Version>{ESCL_VERSION}</pwg:Version>
  <pwg:MakeAndModel>{model}</pwg:MakeAndModel>
  <pwg:SerialNumber>{serial}</pwg:SerialNumber>
  <scan:UUID>{uuid}</scan:UUID>
{admin_xml}{icon_xml}  <scan:Platen>
    <scan:PlatenInputCaps>
      <scan:MinWidth>{MIN_REGION_300}</scan:MinWidth>
      <scan:MaxWidth>{max_w}</scan:MaxWidth>
      <scan:MinHeight>{MIN_REGION_300}</scan:MinHeight>
      <scan:MaxHeight>{max_h}</scan:MaxHeight>
      <scan:MaxScanRegions>1</scan:MaxScanRegions>
      <scan:SettingProfiles>
        <scan:SettingProfile>
          <scan:ColorModes>
            <scan:ColorMode>BlackAndWhite1</scan:ColorMode>
            <scan:ColorMode>Grayscale8</scan:ColorMode>
            <scan:ColorMode>Grayscale16</scan:ColorMode>
            <scan:ColorMode>RGB24</scan:ColorMode>
            <scan:ColorMode>RGB48</scan:ColorMode>
          </scan:ColorModes>
          <scan:ContentTypes>
            <pwg:ContentType>Photo</pwg:ContentType>
            <pwg:ContentType>Text</pwg:ContentType>
            <pwg:ContentType>TextAndPhoto</pwg:ContentType>
          </scan:ContentTypes>
          <scan:DocumentFormats>
            <pwg:DocumentFormat>image/jpeg</pwg:DocumentFormat>
            <pwg:DocumentFormat>application/pdf</pwg:DocumentFormat>
            <pwg:DocumentFormat>image/png</pwg:DocumentFormat>
            <scan:DocumentFormatExt>image/jpeg</scan:DocumentFormatExt>
            <scan:DocumentFormatExt>application/pdf</scan:DocumentFormatExt>
            <scan:DocumentFormatExt>image/png</scan:DocumentFormatExt>
          </scan:DocumentFormats>
          <scan:SupportedResolutions>
            <scan:DiscreteResolutions>
{res_xml}          </scan:DiscreteResolutions>
          </scan:SupportedResolutions>
          <scan:ColorSpaces>
            <scan:ColorSpace>sRGB</scan:ColorSpace>
          </scan:ColorSpaces>
          <scan:CcdChannels>
            <scan:CcdChannel>NTSC</scan:CcdChannel>
          </scan:CcdChannels>
          <scan:BinaryRenderings>
            <scan:BinaryRendering>Threshold</scan:BinaryRendering>
          </scan:BinaryRenderings>
        </scan:SettingProfile>
      </scan:SettingProfiles>
      <scan:SupportedIntents>
        <scan:Intent>Document</scan:Intent>
        <scan:Intent>TextAndGraphic</scan:Intent>
        <scan:Intent>Photo</scan:Intent>
        <scan:Intent>Preview</scan:Intent>
      </scan:SupportedIntents>
      <scan:MaxOpticalXResolution>6400</scan:MaxOpticalXResolution>
      <scan:MaxOpticalYResolution>6400</scan:MaxOpticalYResolution>
      <scan:RiskyLeftMargin>0</scan:RiskyLeftMargin>
      <scan:RiskyRightMargin>0</scan:RiskyRightMargin>
      <scan:RiskyTopMargin>0</scan:RiskyTopMargin>
      <scan:RiskyBottomMargin>0</scan:RiskyBottomMargin>
    </scan:PlatenInputCaps>
  </scan:Platen>
  <scan:CompressionFactorSupport>
    <scan:Min>0</scan:Min>
    <scan:Max>100</scan:Max>
    <scan:Normal>25</scan:Normal>
    <scan:Step>1</scan:Step>
  </scan:CompressionFactorSupport>
</scan:ScannerCapabilities>
"#,
        model = escape_xml(params.make_and_model),
        serial = escape_xml(params.serial_number),
        uuid = escape_xml(params.uuid),
    )
}

/// Snapshot of a single eSCL job for `GET /{root}/ScannerStatus`.
#[derive(Debug, Clone)]
pub struct JobStatusSnapshot {
    pub job_uri: String,
    pub job_uuid: String,
    pub age_secs: u64,
    pub images_completed: u32,
    pub images_to_transfer: u32,
    pub state: &'static str,
    pub reason: &'static str,
}

/// Render a `scan:ScannerStatus` XML response.
pub fn render_status(scanner_busy: bool, jobs: &[JobStatusSnapshot]) -> String {
    let state = if scanner_busy { "Processing" } else { "Idle" };
    let mut jobs_xml = String::new();
    for job in jobs {
        jobs_xml.push_str(&format!(
            r#"    <scan:JobInfo>
      <pwg:JobUri>{uri}</pwg:JobUri>
      <pwg:JobUuid>{uuid}</pwg:JobUuid>
      <scan:Age>{age}</scan:Age>
      <pwg:ImagesCompleted>{done}</pwg:ImagesCompleted>
      <pwg:ImagesToTransfer>{rem}</pwg:ImagesToTransfer>
      <pwg:JobState>{jstate}</pwg:JobState>
      <pwg:JobStateReasons>
        <pwg:JobStateReason>{reason}</pwg:JobStateReason>
      </pwg:JobStateReasons>
    </scan:JobInfo>
"#,
            uri = escape_xml(&job.job_uri),
            uuid = escape_xml(&job.job_uuid),
            age = job.age_secs,
            done = job.images_completed,
            rem = job.images_to_transfer,
            jstate = job.state,
            reason = job.reason,
        ));
    }

    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<scan:ScannerStatus xmlns:scan="http://schemas.hp.com/imaging/escl/2011/05/03" xmlns:pwg="http://www.pwg.org/schemas/2010/12/sm">
  <pwg:Version>{ESCL_VERSION}</pwg:Version>
  <pwg:State>{state}</pwg:State>
  <scan:Jobs>
{jobs_xml}  </scan:Jobs>
</scan:ScannerStatus>
"#
    )
}

fn escape_xml(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_apple_and_sane_scan_settings_with_arbitrary_namespaces() {
        // Prefixed XML (typical sane-airscan / Apple Image Capture payload)
        let xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<scan:ScanSettings xmlns:scan="http://schemas.hp.com/imaging/escl/2011/05/03" xmlns:pwg="http://www.pwg.org/schemas/2010/12/sm">
  <pwg:Version>2.63</pwg:Version>
  <scan:Intent>Document</scan:Intent>
  <pwg:ScanRegions>
    <pwg:ScanRegion>
      <pwg:Height>1500</pwg:Height>
      <pwg:ContentRegionUnits>escl:ThreeHundredthsOfInches</pwg:ContentRegionUnits>
      <pwg:Width>1200</pwg:Width>
      <pwg:XOffset>300</pwg:XOffset>
      <pwg:YOffset>600</pwg:YOffset>
    </pwg:ScanRegion>
  </pwg:ScanRegions>
  <scan:InputSource>Platen</scan:InputSource>
  <scan:ColorMode>RGB24</scan:ColorMode>
  <pwg:DocumentFormat>application/pdf</pwg:DocumentFormat>
  <scan:XResolution>300</scan:XResolution>
  <scan:YResolution>300</scan:YResolution>
</scan:ScanSettings>"#;

        let parsed = parse_scan_settings(xml, Source::Flatbed).unwrap();
        assert_eq!(parsed.x_dpi, 300);
        assert_eq!(parsed.y_dpi, 300);
        assert_eq!(parsed.color_mode, EsclColorMode::Rgb24);
        assert_eq!(parsed.format, EsclDocumentFormat::Pdf);
        assert_eq!(parsed.intent, Some(EsclIntent::Document));
        assert!((parsed.area.left() - 25.4).abs() < 1e-3);
        assert!((parsed.area.top() - 50.8).abs() < 1e-3);
        assert!((parsed.area.width() - 101.6).abs() < 1e-3);
        assert!((parsed.area.height() - 127.0).abs() < 1e-3);
    }

    #[test]
    fn defaults_missing_regions_to_whole_bed_and_clamps_slight_overshoot() {
        let minimal = r#"<ScanSettings xmlns="http://schemas.hp.com/imaging/escl/2011/05/03">
            <Intent>Preview</Intent>
            <ColorMode>Grayscale8</ColorMode>
            <DocumentFormatExt>image/png</DocumentFormatExt>
        </ScanSettings>"#;
        let parsed = parse_scan_settings(minimal, Source::Flatbed).unwrap();
        assert_eq!(parsed.area, ScanArea::whole(Source::Flatbed));
        assert_eq!(parsed.x_dpi, 150);
        assert_eq!(parsed.color_mode, EsclColorMode::Grayscale8);
        assert_eq!(parsed.format, EsclDocumentFormat::Png);

        let overshoot = r#"<ScanSettings>
            <ScanRegions><ScanRegion>
                <XOffset>0</XOffset><YOffset>0</YOffset>
                <Width>2555</Width><Height>3520</Height>
            </ScanRegion></ScanRegions>
        </ScanSettings>"#;
        let clamped = parse_scan_settings(overshoot, Source::Flatbed).unwrap();
        assert_eq!(clamped.area, ScanArea::whole(Source::Flatbed));
    }

    #[test]
    fn rejects_unsupported_feeder_source_and_format() {
        let adf = r#"<ScanSettings><InputSource>Feeder</InputSource></ScanSettings>"#;
        assert!(matches!(
            parse_scan_settings(adf, Source::Flatbed),
            Err(EsclXmlError::Conflict(_))
        ));

        let bad_fmt = r#"<ScanSettings><DocumentFormat>image/bmp</DocumentFormat></ScanSettings>"#;
        assert!(matches!(
            parse_scan_settings(bad_fmt, Source::Flatbed),
            Err(EsclXmlError::Conflict(_))
        ));
    }

    #[test]
    fn rendered_capabilities_and_status_are_well_formed_xml() {
        let caps = render_capabilities(&CapabilitiesParams {
            source: Source::Flatbed,
            make_and_model: "Epson Perfection V600 Photo",
            serial_number: "V600-01020304",
            uuid: "12345678-1234-4123-8123-123456789abc",
            admin_uri: Some("http://epson-v600/"),
            icon_uri: Some("http://epson-v600/eSCL/ScannerIcon.png"),
        });
        let doc = roxmltree::Document::parse(&caps).expect("valid capabilities XML");
        assert_eq!(doc.root_element().tag_name().name(), "ScannerCapabilities");

        let status = render_status(
            true,
            &[JobStatusSnapshot {
                job_uri: "/eSCL/ScanJobs/abc".to_string(),
                job_uuid: "abc".to_string(),
                age_secs: 3,
                images_completed: 0,
                images_to_transfer: 1,
                state: "Processing",
                reason: "JobScanning",
            }],
        );
        let status_doc = roxmltree::Document::parse(&status).expect("valid status XML");
        assert_eq!(status_doc.root_element().tag_name().name(), "ScannerStatus");
    }
}
