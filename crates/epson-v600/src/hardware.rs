//! Wire types for direct hardware controls, status inspection, capabilities, and low-level
//! diagnostics shared between the appliance server, the WebUSB worker, and the UI.

use serde::{Deserialize, Serialize};
use serde_with::{DeserializeFromStr, SerializeDisplay};
use strum::{Display, EnumString, VariantArray};

use crate::scanner::FbfLampMode;

/// Target lamp to turn on via `1E A2`.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, Display, EnumString, VariantArray, SerializeDisplay, DeserializeFromStr,
)]
pub enum LampOnTarget {
    #[strum(serialize = "FBF Dual")]
    FbfDual,
    #[strum(serialize = "FBF Main")]
    FbfMain,
    #[strum(serialize = "FBF Sub")]
    FbfSub,
    #[strum(serialize = "TPU")]
    Tpu,
    #[strum(serialize = "IR 0")]
    Ir0,
    #[strum(serialize = "IR 1")]
    Ir1,
}

/// Target lamp(s) to turn off via `1E A2`.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, Display, EnumString, VariantArray, SerializeDisplay, DeserializeFromStr,
)]
pub enum LampOffTarget {
    All,
    #[strum(serialize = "FBF")]
    Fbf,
    #[strum(serialize = "FBF Dual")]
    FbfDual,
    #[strum(serialize = "FBF Sub")]
    FbfSub,
    #[strum(serialize = "TPU")]
    Tpu,
    #[strum(serialize = "IR 0")]
    Ir0,
    #[strum(serialize = "IR 1")]
    Ir1,
}

/// Which stepper motor to move.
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
pub enum CarriageMotor {
    #[default]
    #[strum(serialize = "Flatbed")]
    Fbf,
    #[strum(serialize = "TPU")]
    Tpu,
}

/// Target for a carriage move command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "camelCase")]
pub enum CarriageMoveTarget {
    Absolute { step: u32 },
    Relative { delta: i32 },
}

/// Optical source for a factory shading reference strip capture.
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
pub enum ShadingStripSource {
    #[default]
    Flatbed,
    #[strum(serialize = "TPU")]
    Tpu,
    #[strum(serialize = "TPU IR")]
    TpuIr,
}

/// Hardware or diagnostic command executed against the scanner.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "command", rename_all = "camelCase")]
pub enum HardwareCommand {
    /// List discovered V600 USB devices.
    UsbDevices,
    /// Offline hardware capabilities (DPIs, bed dimensions, supported modes).
    Capabilities,
    /// Comprehensive live identity, status, EEPROM, AFE, and telemetry snapshot.
    Info,
    /// Query lamp and warm-up status (`1E A1` / `1B 03`).
    LampStatus,
    /// Turn a specific lamp on (`1E A2`).
    LampOn { target: LampOnTarget },
    /// Turn lamp(s) off (`1E A2`).
    LampOff { target: LampOffTarget },
    /// Trigger lamp warm-up (`1E 77`) and optionally wait for it to finish.
    LampWarmup { wait: bool, timeout_secs: u64 },
    /// Read current FBF and TPU carriage step counters (`1E 86` / `1B 25`).
    CarriagePos,
    /// Home the flatbed carriage to its home sensor (`1E FA`).
    CarriageHome,
    /// Slew FBF or TPU carriage to an absolute step or by a relative delta.
    CarriageMove {
        motor: CarriageMotor,
        target: CarriageMoveTarget,
    },
    /// Poll the front-panel scanner buttons once.
    ButtonRead,
    /// Inspect bootloader vs SRAM firmware status (`1B 03`) without uploading firmware.
    FirmwareStatus,
    /// Upload embedded `esfwA1.bin` firmware (optionally forcing re-upload if already active).
    FirmwareUpload { force: bool },
    /// Read all 4 fast-calibration preset slots (`1E 93`: IDs 0, 2, 3, 4).
    DiagPresets,
    /// Read FBF EEPROM, TPU fiducials, TPU home offset, color spacing, and factory lamp cal.
    DiagEeprom,
    /// Read last calibration telemetry block (`1E B0`).
    DiagTelemetry,
    /// Read and decode the 42-byte firmware `stESC_CMD` parameter block (`1E 53`).
    DiagParamBlock,
    /// Read two-phase factory calibration buffer via `1E D4` (or `D5` when `d5 == true`).
    DiagServiceD4 { d5: bool },
    /// Read three-phase factory defect/shading buffer via `1E D6`.
    DiagServiceD6,
    /// Capture a factory 3-plane shading reference strip (`ESC 0xCB/D1/E5/E6`).
    DiagShadingStrip {
        source: ShadingStripSource,
        dark: bool,
        lamp: FbfLampMode,
    },
    /// Synchronize host RTC (`1E E1`) and/or read diagnostic counter (`1E E2`).
    DiagRtc { sync: bool, read_selector: Option<u16> },
    /// Read bytes from scanner SRAM (`1E 83`).
    DiagSramRead { mem_type: u8, addr: u32, len: usize },
    /// Write bytes into scanner SRAM (`1E 84`). Requires `confirm == true`.
    DiagSramWrite {
        mem_type: u8,
        addr: u32,
        data: Vec<u8>,
        confirm: bool,
    },
    /// Read 8/16/32-bit register from 24-bit address space (`1B 23/24/25`).
    DiagRegRead { addr: u32, size: u8 },
    /// Write 8/16/32-bit register in 24-bit address space (`1B 20/21/22`). Requires `confirm == true`.
    DiagRegWrite {
        addr: u32,
        value: u32,
        size: u8,
        confirm: bool,
    },
    /// Write persistent calibration fields (`1E 8A` / `1E 96` / `1E 88`). Requires `confirm == true`.
    DiagEepromWrite {
        tpu_home: Option<u32>,
        color_spacing: Option<[u32; 7]>,
        tpu_fiducial: Option<[u8; 18]>,
        confirm: bool,
    },
    /// Send vendor control byte `1E DE`. Requires `confirm == true`.
    DiagServiceDe { value: u8, confirm: bool },
    /// Send factory maintenance command `1E CE`. Requires `confirm == true`.
    DiagServiceCe { confirm: bool },
    /// Send raw bytes over USB Bulk OUT and optionally read `read_len` bytes from Bulk IN.
    /// Requires `confirm == true`.
    DiagRaw {
        tx: Vec<u8>,
        read_len: usize,
        confirm: bool,
    },
}

/// Discovered USB device entry.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct UsbDeviceInfo {
    pub bus_addr: String,
    pub dev_path: String,
    pub vid: u16,
    pub pid: u16,
    pub product: String,
    pub speed_mbps: String,
    pub accessible: bool,
}

/// Supported geometry and DPI tables for one optical source.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SourceCapabilities {
    pub max_width_in: f64,
    pub max_height_in: f64,
    pub max_width_mm: f64,
    pub max_height_mm: f64,
    pub x_dpis: Vec<u32>,
    pub y_dpis: Vec<u32>,
    pub high_speed_x_dpis: Vec<u32>,
    pub high_speed_y_dpis: Vec<u32>,
}

/// Full offline hardware capability table for the Epson Perfection V600 Photo (GT-X820).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct HardwareCapabilities {
    pub usb_vid_pid: String,
    pub model: String,
    pub firmware_size_bytes: usize,
    pub flatbed: SourceCapabilities,
    pub tpu_visible: SourceCapabilities,
    pub tpu_ir: SourceCapabilities,
    pub color_modes: Vec<String>,
    pub bit_depths: Vec<u8>,
    pub output_formats: Vec<String>,
}

/// Comprehensive hardware identity, status, EEPROM, AFE, and calibration snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct HardwareInfo {
    pub vendor: String,
    pub model: String,
    pub firmware_version: String,
    pub firmware_uploaded_now: bool,
    pub raw_status: [u8; 2],
    pub firmware_active: bool,
    pub busy: bool,
    pub motor_busy: bool,
    pub warming_up: bool,
    pub fatal_error: bool,
    pub tpu_attached: bool,
    pub adf_attached: bool,
    pub ext_cover_status: u8,
    pub lamp_status: u8,
    pub button: u8,
    pub button_name: String,
    pub fbf_pos: u32,
    pub tpu_pos: Option<u16>,
    pub fbf_eeprom_valid: bool,
    pub fbf_eeprom_x_offset: i32,
    pub fbf_eeprom_x_offset_raw: u16,
    pub tpu_home_offset: Option<u32>,
    pub tpu_fiducial_valid: Option<u8>,
    pub color_spacing: [u32; 7],
    pub active_afe_offsets: [u16; 3],
    pub active_afe_gains: [u8; 3],
    pub factory_lamp_cal: Vec<u8>,
}

/// Lamp and warm-up status snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct LampStatusInfo {
    pub lamp_status: u8,
    pub warming_up: bool,
    pub raw_status: [u8; 2],
}

/// Carriage positions.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CarriagePosition {
    pub fbf_pos: u32,
    pub tpu_pos: Option<u16>,
    pub tpu_attached: bool,
}

/// Front-panel button reading.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ButtonReading {
    pub code: u8,
    pub name: String,
}

/// Bootloader / SRAM firmware state.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FirmwareStatusInfo {
    pub image_size_bytes: usize,
    pub payload_checksum: u8,
    pub firmware_active: bool,
    pub raw_status: [u8; 2],
    pub identity: Option<String>,
}

/// Result of uploading firmware.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FirmwareUploadResult {
    pub uploaded: bool,
    pub bytes: usize,
    pub identity: String,
}

/// One fast-calibration preset slot from `1E 93`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CalPresetInfo {
    pub id: u8,
    pub offsets: [u16; 3],
    pub gains: [u8; 3],
    pub exposure_pwm: u32,
}

/// Decoded EEPROM & persistent calibration dump.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct EepromDump {
    pub fbf_eeprom: Vec<u8>,
    pub fbf_valid: bool,
    pub fbf_x_offset: i32,
    pub tpu_fiducial: Option<Vec<u8>>,
    pub tpu_fiducial_valid: Option<u8>,
    pub tpu_fiducial_marks: Option<[u16; 8]>,
    pub tpu_home_offset: Option<u32>,
    pub color_spacing: [u32; 7],
    pub factory_lamp_cal: Vec<u8>,
}

/// Decoded calibration telemetry block (`1E B0`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TelemetryDump {
    pub exposures: [u32; 4],
    pub gain_indices: [u16; 3],
    pub offsets: [u16; 3],
    pub raw: Vec<u8>,
}

/// Decoded 42-byte firmware `stESC_CMD` parameter block (`1E 53`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ParamBlockDump {
    pub x_dpi: u32,
    pub y_dpi: u32,
    pub x_offset: u32,
    pub y_offset: u32,
    pub width: u32,
    pub height: u32,
    pub color_mode: u8,
    pub bit_depth: u8,
    pub option: u8,
    pub speed_mode: u8,
    pub block_lines: u8,
    pub gamma_mode: u8,
    pub threshold: u8,
    pub film_type: u8,
    pub raw: Vec<u8>,
}

/// Per-channel statistics for a factory shading reference strip.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ShadingPlaneStats {
    pub channel: String,
    pub min: u8,
    pub mean: f64,
    pub max: u8,
}

/// Result of capturing a factory 3-plane shading reference strip.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ShadingStripResult {
    pub source: ShadingStripSource,
    pub dark: bool,
    pub width: usize,
    pub planes: Vec<ShadingPlaneStats>,
    /// Visual preview JPEG (expanded vertically for inspection in the UI).
    pub preview_jpeg: Vec<u8>,
}

/// Result of an RTC sync / counter query (`1E E1` / `1E E2`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct RtcResult {
    pub synced: bool,
    pub selector: Option<u16>,
    pub value: Option<u32>,
    pub raw: Option<[u8; 4]>,
}

/// Typed answer to a [`HardwareCommand`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase")]
pub enum HardwareResponse {
    UsbDevices {
        devices: Vec<UsbDeviceInfo>,
    },
    Capabilities(Box<HardwareCapabilities>),
    Info(Box<HardwareInfo>),
    LampStatus(LampStatusInfo),
    Message {
        text: String,
    },
    CarriagePos(CarriagePosition),
    Button(ButtonReading),
    FirmwareStatus(FirmwareStatusInfo),
    FirmwareUpload(FirmwareUploadResult),
    DiagPresets {
        presets: Vec<CalPresetInfo>,
    },
    DiagEeprom(EepromDump),
    DiagTelemetry(TelemetryDump),
    DiagParamBlock(ParamBlockDump),
    DiagServiceD4 {
        subcommand: u8,
        header: Vec<u8>,
        body: Vec<u8>,
    },
    DiagServiceD6 {
        header: Vec<u8>,
        phase1: Vec<u8>,
        phase2: Vec<u8>,
    },
    DiagShadingStrip(ShadingStripResult),
    DiagRtc(RtcResult),
    DiagSramRead {
        mem_type: u8,
        addr: u32,
        data: Vec<u8>,
    },
    DiagRegRead {
        addr: u32,
        size: u8,
        value: u32,
    },
    DiagRaw {
        tx_len: usize,
        rx: Vec<u8>,
    },
}

/// Human-readable front-panel button name matching the GT-X820 / V600 button codes.
pub fn button_name(code: u8) -> &'static str {
    match code {
        0 => "none",
        1 => "Start/Scan",
        2 => "Copy",
        3 => "Email",
        4 => "PDF",
        _ => "unknown",
    }
}

/// Formats bytes as an aligned hex + ASCII dump starting at `base_addr`.
pub fn format_hex_dump(data: &[u8], base_addr: u32) -> String {
    if data.is_empty() {
        return "(empty)".to_owned();
    }
    let mut out = String::new();
    for (i, chunk) in data.chunks(16).enumerate() {
        let off = base_addr.wrapping_add((i * 16) as u32);
        out.push_str(&format!("{off:08X}: "));
        for j in 0..16 {
            if j < chunk.len() {
                out.push_str(&format!("{:02X} ", chunk[j]));
            } else {
                out.push_str("   ");
            }
            if j == 7 {
                out.push(' ');
            }
        }
        out.push_str(" |");
        for &b in chunk {
            let c = if (0x20..=0x7E).contains(&b) {
                b as char
            } else {
                '.'
            };
            out.push(c);
        }
        out.push_str("|\n");
    }
    out
}

/// Parses a whitespace- or comma-separated list of hex bytes (e.g. `"1B 03"` or `"0x1b, 0x03"`),
/// or a contiguous even-length hex string (e.g. `"1b03"`).
pub fn parse_hex_bytes(input: &str) -> Result<Vec<u8>, String> {
    let trimmed = input.trim();
    if trimmed.is_empty() {
        return Ok(Vec::new());
    }
    if trimmed.contains(',') || trimmed.split_whitespace().count() > 1 {
        trimmed
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|t| !t.is_empty())
            .map(|tok| {
                let clean = tok
                    .strip_prefix("0x")
                    .or_else(|| tok.strip_prefix("0X"))
                    .unwrap_or(tok);
                u8::from_str_radix(clean, 16).map_err(|e| format!("invalid hex byte '{tok}': {e}"))
            })
            .collect()
    } else {
        let hex = trimmed
            .strip_prefix("0x")
            .or_else(|| trimmed.strip_prefix("0X"))
            .unwrap_or(trimmed);
        if !hex.len().is_multiple_of(2) {
            return Err(format!("hex string '{trimmed}' has odd length ({})", hex.len()));
        }
        (0..hex.len() / 2)
            .map(|i| {
                let pair = &hex[i * 2..i * 2 + 2];
                u8::from_str_radix(pair, 16).map_err(|e| format!("invalid hex pair '{pair}': {e}"))
            })
            .collect()
    }
}

/// Parses an unsigned integer in decimal or `0x` hex notation.
pub fn parse_u32_hex_or_dec(input: &str) -> Result<u32, String> {
    let t = input.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|e| format!("invalid hex u32 '{input}': {e}"))
    } else {
        t.parse::<u32>()
            .map_err(|e| format!("invalid u32 '{input}': {e}"))
    }
}

/// Parses a `u16` in decimal or `0x` hex notation.
pub fn parse_u16_hex_or_dec(input: &str) -> Result<u16, String> {
    let v = parse_u32_hex_or_dec(input)?;
    u16::try_from(v).map_err(|_| format!("value '{input}' exceeds u16::MAX (65535)"))
}

/// Parses a `u8` in decimal or `0x` hex notation.
pub fn parse_u8_hex_or_dec(input: &str) -> Result<u8, String> {
    let v = parse_u32_hex_or_dec(input)?;
    u8::try_from(v).map_err(|_| format!("value '{input}' exceeds u8::MAX (255)"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hex_parsing_handles_spaces_commas_and_compact() {
        assert_eq!(parse_hex_bytes("1B 03").unwrap(), vec![0x1B, 0x03]);
        assert_eq!(parse_hex_bytes("0x1b, 0x40").unwrap(), vec![0x1B, 0x40]);
        assert_eq!(parse_hex_bytes("1e8700").unwrap(), vec![0x1E, 0x87, 0x00]);
        assert!(parse_hex_bytes("1b0").is_err());
        assert_eq!(parse_u32_hex_or_dec("0x021FFC00").unwrap(), 0x021F_FC00);
        assert_eq!(parse_u32_hex_or_dec("4096").unwrap(), 4096);
    }

    #[test]
    fn hardware_command_and_response_survive_json() {
        let cmd = HardwareCommand::DiagShadingStrip {
            source: ShadingStripSource::Flatbed,
            dark: true,
            lamp: FbfLampMode::Main,
        };
        let wire = serde_json::to_string(&cmd).unwrap();
        assert_eq!(serde_json::from_str::<HardwareCommand>(&wire).unwrap(), cmd);

        let resp = HardwareResponse::CarriagePos(CarriagePosition {
            fbf_pos: 1234,
            tpu_pos: Some(56),
            tpu_attached: true,
        });
        let rwire = serde_json::to_string(&resp).unwrap();
        assert_eq!(serde_json::from_str::<HardwareResponse>(&rwire).unwrap(), resp);
    }
}
