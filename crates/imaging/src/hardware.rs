//! Shared hardware control & diagnostic command execution for both the native
//! appliance server and the browser WebUSB worker.

use std::time::Duration;

use epson_v600::hardware::{
    ButtonReading, CalPresetInfo, CarriageMotor, CarriageMoveTarget, CarriagePosition, EepromDump,
    FirmwareStatusInfo, FirmwareUploadResult, HardwareCapabilities, HardwareCommand, HardwareInfo,
    HardwareResponse, LampOffTarget, LampOnTarget, LampStatusInfo, ParamBlockDump, RtcResult,
    ShadingPlaneStats, ShadingStripResult, ShadingStripSource, SourceCapabilities, TelemetryDump,
    button_name,
};
use epson_v600::scanner::{ExposureSnapshot, FbfLampMode};
use esint_v600::driver::{
    ExposureSummary, FBF_MAX_HEIGHT_IN, FBF_MAX_WIDTH_IN, FbfLamp, LampCommand, ScanSource,
    TPU_MAX_HEIGHT_IN, TPU_MAX_WIDTH_IN, V600Driver,
};
use esint_v600::usb::UsbTransport;

use crate::EMBEDDED_FIRMWARE;
use crate::imaging::{JpegOptions, encode_jpeg_to_writer};

/// Maximum single SRAM or raw USB read size allowed through the hardware API.
const MAX_DIAG_READ_BYTES: usize = 1024 * 1024;

/// Convert a driver [`ExposureSummary`] into a wire [`ExposureSnapshot`].
pub fn exposure_snapshot(ex: ExposureSummary) -> ExposureSnapshot {
    ExposureSnapshot {
        afe_offsets: ex.afe_offsets,
        afe_gains: ex.afe_gains,
        line_period_us: ex.line_period_us,
        lamp1_pwm_us: ex.lamp1_pwm_us,
        lamp2_pwm_us: ex.lamp2_pwm_us,
        tpu_lamp_pwm_us: ex.tpu_lamp_pwm_us,
        shutters_us: ex.shutters_us,
        high_speed_table: ex.high_speed_table,
        fast_preview_1e68: ex.fast_preview_1e68,
    }
}

/// Offline hardware capability table for the Epson Perfection V600 Photo (GT-X820).
pub fn hardware_capabilities() -> HardwareCapabilities {
    let source_caps = |src: ScanSource, max_w_in: f64, max_h_in: f64| SourceCapabilities {
        max_width_in: max_w_in,
        max_height_in: max_h_in,
        max_width_mm: (max_w_in * 25.4 * 10.0).round() / 10.0,
        max_height_mm: (max_h_in * 25.4 * 10.0).round() / 10.0,
        x_dpis: src.supported_x_dpis(false),
        y_dpis: src.supported_y_dpis(false),
        high_speed_x_dpis: src.supported_x_dpis(true),
        high_speed_y_dpis: src.supported_y_dpis(true),
    };
    HardwareCapabilities {
        usb_vid_pid: "04b8:013a".to_owned(),
        model: "Epson Perfection V600 Photo (GT-X820)".to_owned(),
        firmware_size_bytes: EMBEDDED_FIRMWARE.len(),
        flatbed: source_caps(ScanSource::Flatbed, FBF_MAX_WIDTH_IN, FBF_MAX_HEIGHT_IN),
        tpu_visible: source_caps(ScanSource::TpuPositive, TPU_MAX_WIDTH_IN, TPU_MAX_HEIGHT_IN),
        tpu_ir: source_caps(ScanSource::TpuIr, TPU_MAX_WIDTH_IN, TPU_MAX_HEIGHT_IN),
        color_modes: vec![
            "Color".to_owned(),
            "Gray".to_owned(),
            "Binary".to_owned(),
            "Dropout Red".to_owned(),
            "Dropout Green".to_owned(),
            "Dropout Blue".to_owned(),
        ],
        bit_depths: vec![1, 8, 16],
        output_formats: vec![
            "tiff".to_owned(),
            "png".to_owned(),
            "ppm".to_owned(),
            "jpeg".to_owned(),
            "jpeg-xl".to_owned(),
            "raw".to_owned(),
        ],
    }
}

/// Returns `true` if `cmd` must open the device raw (without auto-uploading firmware).
pub fn requires_raw_open(cmd: &HardwareCommand) -> bool {
    matches!(
        cmd,
        HardwareCommand::FirmwareStatus | HardwareCommand::FirmwareUpload { .. }
    )
}

/// Executes raw-open firmware inspection or upload commands against `transport`.
pub fn execute_raw_hardware_command(
    transport: Box<dyn UsbTransport>,
    cmd: &HardwareCommand,
) -> Result<HardwareResponse, String> {
    let mut drv = V600Driver::open_raw(transport);
    let fw = EMBEDDED_FIRMWARE;
    match cmd {
        HardwareCommand::FirmwareStatus => {
            let payload_checksum = if fw.len() > 0x101 {
                let len = (fw.len() - 0x100).min(0x10001);
                fw[0x100..0x100 + len - 1]
                    .iter()
                    .fold(0u8, |a, &b| a.wrapping_add(b))
            } else {
                0
            };
            let raw_status = drv.usb.cmd_status()?;
            let firmware_active = (raw_status[0] & 0x10) != 0;
            let identity = if firmware_active {
                let id = drv.usb.cmd_read_identity()?;
                Some(String::from_utf8_lossy(&id).trim().to_owned())
            } else {
                None
            };
            Ok(HardwareResponse::FirmwareStatus(FirmwareStatusInfo {
                image_size_bytes: fw.len(),
                payload_checksum,
                firmware_active,
                raw_status,
                identity,
            }))
        }
        HardwareCommand::FirmwareUpload { force } => {
            let uploaded = if *force {
                drv.usb.upload_firmware_bytes(fw)?;
                true
            } else {
                drv.usb.ensure_firmware_loaded_bytes(fw)?
            };
            let id = drv.usb.cmd_read_identity()?;
            let identity = String::from_utf8_lossy(&id).trim().to_owned();
            Ok(HardwareResponse::FirmwareUpload(FirmwareUploadResult {
                uploaded,
                bytes: fw.len(),
                identity,
            }))
        }
        _ => Err("internal error: non-raw hardware command dispatched to raw executor".to_owned()),
    }
}

fn decode_signed_mag_x_off(raw: u16) -> i32 {
    if (raw & 0x8000) != 0 {
        -((0x8000u32 - (raw as u32 & 0x7FFF)) as i32)
    } else {
        raw as i32
    }
}

fn map_fbf_lamp(lamp: FbfLampMode) -> FbfLamp {
    match lamp {
        FbfLampMode::Dual => FbfLamp::Dual,
        FbfLampMode::Main => FbfLamp::Main,
        FbfLampMode::Sub => FbfLamp::Sub,
    }
}

/// Renders a captured 3-plane factory shading strip into an inspectable RGB JPEG:
/// top band = composite RGB, followed by R, G, B individual channel bands.
fn encode_shading_strip_preview_jpeg(planar: &[u8], width: usize) -> Vec<u8> {
    if width == 0 || planar.len() < width * 3 {
        return Vec::new();
    }
    let dst_w = width.min(1200);
    let band_h = 20usize;
    let total_h = band_h * 4;
    let mut rgb = vec![0u8; dst_w * total_h * 3];

    let sample_plane = |plane_idx: usize, dx: usize| -> u8 {
        let x0 = (dx * width) / dst_w;
        let x1 = (((dx + 1) * width) / dst_w).max(x0 + 1).min(width);
        let plane = &planar[plane_idx * width..(plane_idx + 1) * width];
        let sum: u32 = plane[x0..x1].iter().map(|&v| u32::from(v)).sum();
        (sum / (x1 - x0) as u32).min(255) as u8
    };

    for dx in 0..dst_w {
        let r = sample_plane(0, dx);
        let g = sample_plane(1, dx);
        let b = sample_plane(2, dx);
        for y in 0..band_h {
            // Composite RGB
            let o0 = (y * dst_w + dx) * 3;
            rgb[o0] = r;
            rgb[o0 + 1] = g;
            rgb[o0 + 2] = b;
            // R plane
            let o1 = ((band_h + y) * dst_w + dx) * 3;
            rgb[o1] = r;
            rgb[o1 + 1] = 0;
            rgb[o1 + 2] = 0;
            // G plane
            let o2 = ((band_h * 2 + y) * dst_w + dx) * 3;
            rgb[o2] = 0;
            rgb[o2 + 1] = g;
            rgb[o2 + 2] = 0;
            // B plane
            let o3 = ((band_h * 3 + y) * dst_w + dx) * 3;
            rgb[o3] = 0;
            rgb[o3 + 1] = 0;
            rgb[o3 + 2] = b;
        }
    }

    let mut jpeg = Vec::new();
    let _ = encode_jpeg_to_writer(
        &mut jpeg,
        &rgb,
        JpegOptions {
            width: dst_w as u32,
            height: total_h as u32,
            channels: 3,
            quality: 88,
            dpi: None,
            icc_profile: None,
        },
    );
    jpeg
}

/// Executes any initialized-driver [`HardwareCommand`] against `drv`.
pub fn execute_hardware_command(
    drv: &mut V600Driver,
    cmd: &HardwareCommand,
) -> Result<HardwareResponse, String> {
    match cmd {
        HardwareCommand::Capabilities => {
            Ok(HardwareResponse::Capabilities(Box::new(hardware_capabilities())))
        }
        HardwareCommand::UsbDevices => {
            Err("UsbDevices command must be handled by the host backend".to_owned())
        }
        HardwareCommand::FirmwareStatus | HardwareCommand::FirmwareUpload { .. } => {
            Err("FirmwareStatus/Upload must be handled by the raw executor".to_owned())
        }
        HardwareCommand::Info => {
            let info = drv.info()?;
            let x_off_raw = u16::from_le_bytes([info.fbf_eeprom[2], info.fbf_eeprom[3]]);
            let x_off_signed = decode_signed_mag_x_off(x_off_raw);
            Ok(HardwareResponse::Info(Box::new(HardwareInfo {
                vendor: info.vendor,
                model: info.model,
                firmware_version: info.firmware_version,
                firmware_uploaded_now: drv.firmware_uploaded_on_open,
                raw_status: info.status.raw_status,
                firmware_active: info.status.firmware_active,
                busy: info.status.busy,
                motor_busy: info.status.motor_busy,
                warming_up: info.status.warming_up,
                fatal_error: info.status.fatal_error,
                tpu_attached: info.status.tpu_attached,
                adf_attached: info.status.adf_attached,
                ext_cover_status: info.status.ext_cover_status,
                lamp_status: info.status.lamp_status,
                button: info.status.button,
                button_name: button_name(info.status.button).to_owned(),
                fbf_pos: info.status.fbf_pos,
                tpu_pos: info.status.tpu_pos,
                fbf_eeprom_valid: info.fbf_eeprom[0] == 1,
                fbf_eeprom_x_offset: x_off_signed,
                fbf_eeprom_x_offset_raw: x_off_raw,
                tpu_home_offset: info.tpu_home_offset,
                tpu_fiducial_valid: info.tpu_fiducial.map(|f| f[0]),
                color_spacing: info.color_spacing,
                active_afe_offsets: info.active_afe_offsets,
                active_afe_gains: info.active_afe_gains,
                factory_lamp_cal: info.factory_lamp_cal.to_vec(),
            })))
        }
        HardwareCommand::LampStatus => {
            let st = drv.status()?;
            Ok(HardwareResponse::LampStatus(LampStatusInfo {
                lamp_status: st.lamp_status,
                warming_up: st.warming_up,
                raw_status: st.raw_status,
            }))
        }
        HardwareCommand::LampOn { target } => {
            let lamp_cmd = match target {
                LampOnTarget::FbfDual => LampCommand::FbfDualOn,
                LampOnTarget::FbfMain => LampCommand::FbfMainOn,
                LampOnTarget::FbfSub => LampCommand::FbfSubOn,
                LampOnTarget::Tpu => LampCommand::TpuOn,
                LampOnTarget::Ir0 => LampCommand::Ir0On,
                LampOnTarget::Ir1 => LampCommand::Ir1On,
            };
            drv.set_lamp(lamp_cmd)?;
            Ok(HardwareResponse::Message {
                text: format!("Lamp ON: {target} (1E A2 0x{:02X})", lamp_cmd as u8),
            })
        }
        HardwareCommand::LampOff { target } => {
            match target {
                LampOffTarget::All => {
                    drv.set_lamp(LampCommand::FbfOff)?;
                    drv.set_lamp(LampCommand::FbfDualOff)?;
                    if drv.tpu_attached {
                        let _ = drv.set_lamp(LampCommand::TpuOff);
                        let _ = drv.set_lamp(LampCommand::Ir0Off);
                        let _ = drv.set_lamp(LampCommand::Ir1Off);
                    }
                }
                LampOffTarget::Fbf => drv.set_lamp(LampCommand::FbfOff)?,
                LampOffTarget::FbfDual => drv.set_lamp(LampCommand::FbfDualOff)?,
                LampOffTarget::FbfSub => drv.set_lamp(LampCommand::FbfSubOff)?,
                LampOffTarget::Tpu => drv.set_lamp(LampCommand::TpuOff)?,
                LampOffTarget::Ir0 => drv.set_lamp(LampCommand::Ir0Off)?,
                LampOffTarget::Ir1 => drv.set_lamp(LampCommand::Ir1Off)?,
            }
            Ok(HardwareResponse::Message {
                text: format!("Lamp OFF: {target}"),
            })
        }
        HardwareCommand::LampWarmup { wait, timeout_secs } => {
            drv.trigger_warmup()?;
            if *wait {
                drv.wait_warmup(Duration::from_secs((*timeout_secs).clamp(1, 300)))?;
                Ok(HardwareResponse::Message {
                    text: "Lamp warm-up complete (ready)".to_owned(),
                })
            } else {
                Ok(HardwareResponse::Message {
                    text: "Triggered lamp warm-up (1E 77)".to_owned(),
                })
            }
        }
        HardwareCommand::CarriagePos => {
            let st = drv.status()?;
            Ok(HardwareResponse::CarriagePos(CarriagePosition {
                fbf_pos: st.fbf_pos,
                tpu_pos: st.tpu_pos,
                tpu_attached: st.tpu_attached,
            }))
        }
        HardwareCommand::CarriageHome => {
            drv.home_fbf()?;
            let st = drv.status()?;
            Ok(HardwareResponse::CarriagePos(CarriagePosition {
                fbf_pos: st.fbf_pos,
                tpu_pos: st.tpu_pos,
                tpu_attached: st.tpu_attached,
            }))
        }
        HardwareCommand::CarriageMove { motor, target } => {
            match (motor, target) {
                (CarriageMotor::Fbf, CarriageMoveTarget::Absolute { step }) => {
                    let _ = drv.move_fbf_to_step(*step)?;
                }
                (CarriageMotor::Tpu, CarriageMoveTarget::Absolute { step }) => {
                    let t = u16::try_from(*step)
                        .map_err(|_| format!("TPU step {step} exceeds u16::MAX (65535)"))?;
                    let _ = drv.move_tpu_to_step(t)?;
                }
                (motor, CarriageMoveTarget::Relative { delta }) => {
                    let steps = delta.unsigned_abs();
                    if steps > 0 {
                        drv.slew_relative(steps, *delta < 0, matches!(motor, CarriageMotor::Tpu))?;
                    }
                }
            }
            let st = drv.status()?;
            Ok(HardwareResponse::CarriagePos(CarriagePosition {
                fbf_pos: st.fbf_pos,
                tpu_pos: st.tpu_pos,
                tpu_attached: st.tpu_attached,
            }))
        }
        HardwareCommand::ButtonRead => {
            let code = drv.usb.cmd_read_button()?;
            Ok(HardwareResponse::Button(ButtonReading {
                code,
                name: button_name(code).to_owned(),
            }))
        }
        HardwareCommand::DiagPresets => {
            let presets = drv
                .read_cal_presets()?
                .into_iter()
                .map(|p| CalPresetInfo {
                    id: p.id,
                    offsets: p.offsets,
                    gains: p.gains,
                    exposure_pwm: p.exposure_pwm,
                })
                .collect();
            Ok(HardwareResponse::DiagPresets { presets })
        }
        HardwareCommand::DiagEeprom => {
            let fbf = drv.usb.cmd_read_fbf_eeprom()?;
            let x_off = u16::from_le_bytes([fbf[2], fbf[3]]);
            let tpu_fid = if drv.tpu_attached {
                Some(drv.usb.cmd_read_tpu_fiducial()?)
            } else {
                None
            };
            let tpu_fiducial_marks = tpu_fid.map(|fid| {
                let mut marks = [0u16; 8];
                for (i, mark) in marks.iter_mut().enumerate() {
                    *mark = u16::from_le_bytes([fid[2 + i * 2], fid[3 + i * 2]]);
                }
                marks
            });
            let tpu_home = if drv.tpu_attached {
                Some(drv.usb.cmd_read_tpu_home()?)
            } else {
                None
            };
            let color_spacing = drv.usb.cmd_read_color_spacing()?;
            let factory_lamp_cal = drv.usb.cmd_read_factory_lamp_cal()?;
            Ok(HardwareResponse::DiagEeprom(EepromDump {
                fbf_eeprom: fbf.to_vec(),
                fbf_valid: fbf[0] == 1,
                fbf_x_offset: decode_signed_mag_x_off(x_off),
                tpu_fiducial: tpu_fid.map(|f| f.to_vec()),
                tpu_fiducial_valid: tpu_fid.map(|f| f[0]),
                tpu_fiducial_marks,
                tpu_home_offset: tpu_home,
                color_spacing,
                factory_lamp_cal: factory_lamp_cal.to_vec(),
            }))
        }
        HardwareCommand::DiagTelemetry => {
            let raw = drv.usb.cmd_read_cal_telemetry()?;
            let exposures = [
                u32::from_le_bytes(raw[0..4].try_into().unwrap()),
                u32::from_le_bytes(raw[4..8].try_into().unwrap()),
                u32::from_le_bytes(raw[8..12].try_into().unwrap()),
                u32::from_le_bytes(raw[12..16].try_into().unwrap()),
            ];
            let gain_indices = [
                u16::from_le_bytes([raw[16], raw[17]]),
                u16::from_le_bytes([raw[18], raw[19]]),
                u16::from_le_bytes([raw[20], raw[21]]),
            ];
            let offsets = [
                u16::from_le_bytes([raw[22], raw[23]]),
                u16::from_le_bytes([raw[24], raw[25]]),
                u16::from_le_bytes([raw[26], raw[27]]),
            ];
            Ok(HardwareResponse::DiagTelemetry(TelemetryDump {
                exposures,
                gain_indices,
                offsets,
                raw: raw.to_vec(),
            }))
        }
        HardwareCommand::DiagParamBlock => {
            let p = drv.read_param_block()?;
            Ok(HardwareResponse::DiagParamBlock(ParamBlockDump {
                x_dpi: u32::from_le_bytes(p[0..4].try_into().unwrap()),
                y_dpi: u32::from_le_bytes(p[4..8].try_into().unwrap()),
                x_offset: u32::from_le_bytes(p[8..12].try_into().unwrap()),
                y_offset: u32::from_le_bytes(p[12..16].try_into().unwrap()),
                width: u32::from_le_bytes(p[16..20].try_into().unwrap()),
                height: u32::from_le_bytes(p[20..24].try_into().unwrap()),
                color_mode: p[24],
                bit_depth: p[25],
                option: p[26],
                speed_mode: p[27],
                block_lines: p[28],
                gamma_mode: p[29],
                threshold: p[33],
                film_type: p[37],
                raw: p.to_vec(),
            }))
        }
        HardwareCommand::DiagServiceD4 { d5 } => {
            let (header, body) = drv.read_service_d4(*d5)?;
            Ok(HardwareResponse::DiagServiceD4 {
                subcommand: if *d5 { 2 } else { 1 },
                header,
                body,
            })
        }
        HardwareCommand::DiagServiceD6 => {
            let (header, phase1, phase2) = drv.read_service_d6()?;
            Ok(HardwareResponse::DiagServiceD6 {
                header,
                phase1,
                phase2,
            })
        }
        HardwareCommand::DiagShadingStrip { source, dark, lamp } => {
            let src = match source {
                ShadingStripSource::Flatbed => ScanSource::Flatbed,
                ShadingStripSource::Tpu => ScanSource::TpuPositive,
                ShadingStripSource::TpuIr => ScanSource::TpuIr,
            };
            let (planar, width) = drv.capture_factory_strip(src, *dark, map_fbf_lamp(*lamp))?;
            let mut planes = Vec::with_capacity(3);
            for (ci, name) in ["R", "G", "B"].iter().enumerate() {
                let plane = &planar[ci * width..(ci + 1) * width];
                let min = *plane.iter().min().unwrap_or(&0);
                let max = *plane.iter().max().unwrap_or(&0);
                let mean = plane.iter().map(|&v| v as f64).sum::<f64>() / width.max(1) as f64;
                planes.push(ShadingPlaneStats {
                    channel: (*name).to_owned(),
                    min,
                    mean,
                    max,
                });
            }
            let preview_jpeg = encode_shading_strip_preview_jpeg(&planar, width);
            Ok(HardwareResponse::DiagShadingStrip(ShadingStripResult {
                source: *source,
                dark: *dark,
                width,
                planes,
                preview_jpeg,
            }))
        }
        HardwareCommand::DiagRtc { sync, read_selector } => {
            if !*sync && read_selector.is_none() {
                return Err("specify sync and/or read_selector for RTC command".to_owned());
            }
            if *sync {
                drv.usb.cmd_set_rtc()?;
            }
            let (value, raw) = if let Some(sel) = read_selector {
                let resp = drv.usb.cmd_read_rtc_counter(*sel)?;
                (Some(u32::from_le_bytes(resp)), Some(resp))
            } else {
                (None, None)
            };
            Ok(HardwareResponse::DiagRtc(RtcResult {
                synced: *sync,
                selector: *read_selector,
                value,
                raw,
            }))
        }
        HardwareCommand::DiagSramRead { mem_type, addr, len } => {
            if *len == 0 || *len > MAX_DIAG_READ_BYTES {
                return Err(format!(
                    "SRAM read length must be between 1 and {MAX_DIAG_READ_BYTES} bytes"
                ));
            }
            let data = drv.usb.cmd_sram_read(*mem_type, *addr, *len)?;
            Ok(HardwareResponse::DiagSramRead {
                mem_type: *mem_type,
                addr: *addr,
                data,
            })
        }
        HardwareCommand::DiagSramWrite {
            mem_type,
            addr,
            data,
            confirm,
        } => {
            if !*confirm {
                return Err("refusing to write scanner SRAM without explicit confirmation".to_owned());
            }
            if data.is_empty() || data.len() > MAX_DIAG_READ_BYTES {
                return Err("SRAM write data must be non-empty and <= 1 MiB".to_owned());
            }
            drv.usb.cmd_sram_write(*mem_type, *addr, data)?;
            Ok(HardwareResponse::Message {
                text: format!(
                    "Wrote {} bytes to SRAM type 0x{:02X} @ 0x{:08X} (1E 84)",
                    data.len(),
                    mem_type,
                    addr
                ),
            })
        }
        HardwareCommand::DiagRegRead { addr, size } => {
            let value = match size {
                1 => u32::from(drv.usb.cmd_read_reg8(*addr)?),
                2 => u32::from(drv.usb.cmd_read_reg16(*addr)?),
                4 => drv.usb.cmd_read_reg32(*addr)?,
                _ => return Err("register size must be 1, 2, or 4 bytes".to_owned()),
            };
            Ok(HardwareResponse::DiagRegRead {
                addr: *addr,
                size: *size,
                value,
            })
        }
        HardwareCommand::DiagRegWrite {
            addr,
            value,
            size,
            confirm,
        } => {
            if !*confirm {
                return Err("refusing to write hardware register without explicit confirmation".to_owned());
            }
            match size {
                1 => {
                    let v =
                        u8::try_from(*value).map_err(|_| format!("value 0x{value:X} does not fit in u8"))?;
                    drv.usb.cmd_write_reg8(*addr, v)?;
                    Ok(HardwareResponse::Message {
                        text: format!("Wrote 0x{v:02X} to 0x{addr:06X} (1B 20)"),
                    })
                }
                2 => {
                    let v = u16::try_from(*value)
                        .map_err(|_| format!("value 0x{value:X} does not fit in u16"))?;
                    drv.usb.cmd_write_reg16(*addr, v)?;
                    Ok(HardwareResponse::Message {
                        text: format!("Wrote 0x{v:04X} to 0x{addr:06X} (1B 21)"),
                    })
                }
                4 => {
                    drv.usb.cmd_write_reg32(*addr, *value)?;
                    Ok(HardwareResponse::Message {
                        text: format!("Wrote 0x{value:08X} to 0x{addr:06X} (1B 22)"),
                    })
                }
                _ => Err("register size must be 1, 2, or 4 bytes".to_owned()),
            }
        }
        HardwareCommand::DiagEepromWrite {
            tpu_home,
            color_spacing,
            tpu_fiducial,
            confirm,
        } => {
            if !*confirm {
                return Err("refusing to write EEPROM/calibration without explicit confirmation".to_owned());
            }
            if tpu_home.is_none() && color_spacing.is_none() && tpu_fiducial.is_none() {
                return Err("specify at least one EEPROM field to write".to_owned());
            }
            let mut written = Vec::new();
            if let Some(h) = tpu_home {
                drv.usb.cmd_write_tpu_home(*h)?;
                written.push(format!("TPU home={h} (1E 8A)"));
            }
            if let Some(vals) = color_spacing {
                let mut raw = [0u8; 28];
                for (i, &v) in vals.iter().enumerate() {
                    raw[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
                }
                drv.usb.cmd_write_color_spacing_raw(&raw)?;
                written.push(format!("color spacing={vals:?} (1E 96)"));
            }
            if let Some(fid) = tpu_fiducial {
                drv.usb.cmd_write_tpu_fiducial(fid)?;
                written.push("TPU fiducial 18B (1E 88)".to_owned());
            }
            Ok(HardwareResponse::Message {
                text: format!("Wrote EEPROM: {}", written.join(", ")),
            })
        }
        HardwareCommand::DiagServiceDe { value, confirm } => {
            if !*confirm {
                return Err("refusing to send 1E DE without explicit confirmation".to_owned());
            }
            drv.usb.cmd_service_de(*value)?;
            Ok(HardwareResponse::Message {
                text: format!("Sent 1E DE 0x{value:02X}"),
            })
        }
        HardwareCommand::DiagServiceCe { confirm } => {
            if !*confirm {
                return Err("refusing to send 1E CE without explicit confirmation".to_owned());
            }
            drv.usb.cmd_service_ce()?;
            Ok(HardwareResponse::Message {
                text: "Sent 1E CE".to_owned(),
            })
        }
        HardwareCommand::DiagRaw {
            tx,
            read_len,
            confirm,
        } => {
            if !*confirm {
                return Err("refusing to send raw USB bulk bytes without explicit confirmation".to_owned());
            }
            if tx.is_empty() {
                return Err("raw USB transmit buffer cannot be empty".to_owned());
            }
            if *read_len > MAX_DIAG_READ_BYTES {
                return Err(format!("raw USB read length exceeds {MAX_DIAG_READ_BYTES} bytes"));
            }
            drv.usb.write_all(tx)?;
            let mut rx = vec![0u8; *read_len];
            if *read_len > 0 {
                drv.usb.read_exact(&mut rx)?;
            }
            Ok(HardwareResponse::DiagRaw { tx_len: tx.len(), rx })
        }
    }
}
