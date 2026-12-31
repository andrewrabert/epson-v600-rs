//! Hardware control, live status inspection, capabilities, and low-level diagnostics tab.
//!
//! Exposes every hardware and diagnostic capability of `epson-v600-rs` / `esint-v600` across
//! both the HTTP appliance server and browser WebUSB backends, gating all write and raw USB
//! operations behind an explicit confirmation modal.

use eframe::egui::{self, Color32, ColorImage, RichText};
use epson_v600::hardware::{
    ButtonReading, CalPresetInfo, CarriageMotor, CarriageMoveTarget, CarriagePosition, EepromDump,
    FirmwareStatusInfo, FirmwareUploadResult, HardwareCapabilities, HardwareCommand, HardwareInfo,
    HardwareResponse, LampOffTarget, LampOnTarget, LampStatusInfo, ParamBlockDump, RtcResult,
    ShadingStripResult, ShadingStripSource, SourceCapabilities, TelemetryDump, UsbDeviceInfo,
    format_hex_dump, parse_hex_bytes, parse_u8_hex_or_dec, parse_u16_hex_or_dec, parse_u32_hex_or_dec,
};
use epson_v600::scanner::{ExposureSnapshot, FbfLampMode};
use strum::VariantArray;

use crate::appliance::Appliance;

const BUTTON_POLL_INTERVAL_SECS: f64 = 0.25;

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum HardwareTab {
    #[default]
    Overview,
    LampAndCarriage,
    FirmwareAndCaps,
    Diagnostics,
    LowLevelWrites,
}

struct PendingDangerOp {
    title: String,
    summary: String,
    command: HardwareCommand,
}

struct ServiceD4View {
    subcommand: u8,
    header: Vec<u8>,
    body: Vec<u8>,
}

struct ServiceD6View {
    header: Vec<u8>,
    phase1: Vec<u8>,
    phase2: Vec<u8>,
}

struct SramReadView {
    mem_type: u8,
    addr: u32,
    data: Vec<u8>,
}

struct RegReadView {
    addr: u32,
    size: u8,
    value: u32,
}

struct ShadingStripView {
    result: ShadingStripResult,
    texture: Option<egui::TextureHandle>,
}

pub struct HardwarePage {
    tab: HardwareTab,
    // Cached readouts
    pub capabilities: Option<HardwareCapabilities>,
    usb_devices: Option<Vec<UsbDeviceInfo>>,
    info: Option<HardwareInfo>,
    lamp_status: Option<LampStatusInfo>,
    carriage_pos: Option<CarriagePosition>,
    last_button: Option<ButtonReading>,
    firmware_status: Option<FirmwareStatusInfo>,
    last_firmware_upload: Option<FirmwareUploadResult>,
    presets: Option<Vec<CalPresetInfo>>,
    eeprom: Option<EepromDump>,
    telemetry: Option<TelemetryDump>,
    param_block: Option<ParamBlockDump>,
    service_d4: Option<ServiceD4View>,
    service_d6: Option<ServiceD6View>,
    shading_strip: Option<ShadingStripView>,
    rtc: Option<RtcResult>,
    sram_read: Option<SramReadView>,
    reg_read: Option<RegReadView>,
    raw_log: Vec<String>,

    // Interactive form inputs
    warmup_wait: bool,
    warmup_timeout_secs: u64,

    carriage_motor: CarriageMotor,
    carriage_abs_step: u32,
    carriage_rel_delta: i32,

    watch_buttons: bool,
    button_poll_in_flight: bool,
    next_button_poll_at: f64,
    last_watched_button: Option<u8>,
    button_events: Vec<String>,

    strip_source: ShadingStripSource,
    strip_dark: bool,
    strip_lamp: FbfLampMode,

    rtc_selector_text: String,

    sram_read_type_text: String,
    sram_read_addr_text: String,
    sram_read_len: usize,

    reg_read_addr_text: String,
    reg_read_size: u8,

    // Low-level write forms
    sram_write_type_text: String,
    sram_write_addr_text: String,
    sram_write_hex: String,

    reg_write_addr_text: String,
    reg_write_val_text: String,
    reg_write_size: u8,

    eeprom_tpu_home_text: String,
    eeprom_color_spacing_text: String,
    eeprom_tpu_fiducial_hex: String,

    service_de_text: String,

    raw_tx_hex: String,
    raw_read_len: usize,

    form_error: Option<String>,
    pending_confirm: Option<PendingDangerOp>,
}

impl Default for HardwarePage {
    fn default() -> Self {
        Self {
            tab: HardwareTab::Overview,
            capabilities: None,
            usb_devices: None,
            info: None,
            lamp_status: None,
            carriage_pos: None,
            last_button: None,
            firmware_status: None,
            last_firmware_upload: None,
            presets: None,
            eeprom: None,
            telemetry: None,
            param_block: None,
            service_d4: None,
            service_d6: None,
            shading_strip: None,
            rtc: None,
            sram_read: None,
            reg_read: None,
            raw_log: Vec::new(),

            warmup_wait: false,
            warmup_timeout_secs: 60,

            carriage_motor: CarriageMotor::Fbf,
            carriage_abs_step: 0,
            carriage_rel_delta: 1000,

            watch_buttons: false,
            button_poll_in_flight: false,
            next_button_poll_at: 0.0,
            last_watched_button: None,
            button_events: Vec::new(),

            strip_source: ShadingStripSource::Flatbed,
            strip_dark: false,
            strip_lamp: FbfLampMode::Dual,

            rtc_selector_text: "0x0000".to_owned(),

            sram_read_type_text: "0x03".to_owned(),
            sram_read_addr_text: "0x021FFC00".to_owned(),
            sram_read_len: 256,

            reg_read_addr_text: "0x0037F844".to_owned(),
            reg_read_size: 4,

            sram_write_type_text: "0x03".to_owned(),
            sram_write_addr_text: "0x021FFC00".to_owned(),
            sram_write_hex: String::new(),

            reg_write_addr_text: "0x0037F844".to_owned(),
            reg_write_val_text: "0x00000000".to_owned(),
            reg_write_size: 4,

            eeprom_tpu_home_text: String::new(),
            eeprom_color_spacing_text: String::new(),
            eeprom_tpu_fiducial_hex: String::new(),

            service_de_text: "0x00".to_owned(),

            raw_tx_hex: "1B 03".to_owned(),
            raw_read_len: 2,

            form_error: None,
            pending_confirm: None,
        }
    }
}

impl HardwarePage {
    /// Stops live button polling on error or disconnect so the UI doesn't spam retries.
    pub fn on_command_failed(&mut self) {
        if self.button_poll_in_flight {
            self.button_poll_in_flight = false;
            self.watch_buttons = false;
        }
    }

    /// Clears device-specific cached readings when switching between WebUSB and appliance backends.
    #[cfg(target_arch = "wasm32")]
    pub fn clear_device_state(&mut self) {
        self.usb_devices = None;
        self.info = None;
        self.lamp_status = None;
        self.carriage_pos = None;
        self.last_button = None;
        self.firmware_status = None;
        self.last_firmware_upload = None;
        self.watch_buttons = false;
        self.button_poll_in_flight = false;
    }

    /// Applies an incoming [`HardwareResponse`], returning an optional toast notice.
    pub fn apply_response(&mut self, ctx: &egui::Context, response: HardwareResponse) -> Option<String> {
        match response {
            HardwareResponse::Capabilities(caps) => {
                self.capabilities = Some(*caps);
                None
            }
            HardwareResponse::UsbDevices { devices } => {
                self.usb_devices = Some(devices);
                None
            }
            HardwareResponse::Info(info) => {
                let info = *info;
                self.lamp_status = Some(LampStatusInfo {
                    lamp_status: info.lamp_status,
                    warming_up: info.warming_up,
                    raw_status: info.raw_status,
                });
                self.carriage_pos = Some(CarriagePosition {
                    fbf_pos: info.fbf_pos,
                    tpu_pos: info.tpu_pos,
                    tpu_attached: info.tpu_attached,
                });
                self.last_button = Some(ButtonReading {
                    code: info.button,
                    name: info.button_name.clone(),
                });
                self.info = Some(info);
                None
            }
            HardwareResponse::LampStatus(status) => {
                self.lamp_status = Some(status);
                None
            }
            HardwareResponse::Message { text } => Some(text),
            HardwareResponse::CarriagePos(pos) => {
                self.carriage_pos = Some(pos);
                None
            }
            HardwareResponse::Button(reading) => {
                let was_polling = self.button_poll_in_flight;
                self.button_poll_in_flight = false;
                if was_polling && self.watch_buttons && self.last_watched_button != Some(reading.code) {
                    let ts = chrono::Local::now().format("%H:%M:%S");
                    let line = if reading.code != 0 {
                        format!("[{ts}] Pressed: {} ({})", reading.code, reading.name)
                    } else if let Some(prev) = self.last_watched_button {
                        format!(
                            "[{ts}] Released: {} ({})",
                            prev,
                            epson_v600::hardware::button_name(prev)
                        )
                    } else {
                        format!("[{ts}] State: {} ({})", reading.code, reading.name)
                    };
                    self.button_events.push(line);
                    if self.button_events.len() > 200 {
                        self.button_events.remove(0);
                    }
                    self.last_watched_button = Some(reading.code);
                }
                self.last_button = Some(reading);
                None
            }
            HardwareResponse::FirmwareStatus(st) => {
                self.firmware_status = Some(st);
                None
            }
            HardwareResponse::FirmwareUpload(res) => {
                let msg = if res.uploaded {
                    format!("Uploaded firmware ({} bytes) — {}", res.bytes, res.identity)
                } else {
                    format!("Firmware already active — {}", res.identity)
                };
                self.last_firmware_upload = Some(res);
                Some(msg)
            }
            HardwareResponse::DiagPresets { presets } => {
                self.presets = Some(presets);
                None
            }
            HardwareResponse::DiagEeprom(eep) => {
                self.eeprom = Some(eep);
                None
            }
            HardwareResponse::DiagTelemetry(tel) => {
                self.telemetry = Some(tel);
                None
            }
            HardwareResponse::DiagParamBlock(pb) => {
                self.param_block = Some(pb);
                None
            }
            HardwareResponse::DiagServiceD4 {
                subcommand,
                header,
                body,
            } => {
                self.service_d4 = Some(ServiceD4View {
                    subcommand,
                    header,
                    body,
                });
                None
            }
            HardwareResponse::DiagServiceD6 {
                header,
                phase1,
                phase2,
            } => {
                self.service_d6 = Some(ServiceD6View {
                    header,
                    phase1,
                    phase2,
                });
                None
            }
            HardwareResponse::DiagShadingStrip(result) => {
                let texture = if !result.preview_jpeg.is_empty() {
                    image::load_from_memory_with_format(&result.preview_jpeg, image::ImageFormat::Jpeg)
                        .ok()
                        .and_then(|img| {
                            let rgb = img.to_rgb8();
                            let (w, h) = rgb.dimensions();
                            (w > 0 && h > 0).then(|| {
                                let ci = ColorImage::from_rgb([w as usize, h as usize], rgb.as_raw());
                                ctx.load_texture("shading-strip-preview", ci, egui::TextureOptions::LINEAR)
                            })
                        })
                } else {
                    None
                };
                self.shading_strip = Some(ShadingStripView { result, texture });
                Some("Captured factory shading strip".to_owned())
            }
            HardwareResponse::DiagRtc(rtc) => {
                let synced = rtc.synced;
                self.rtc = Some(rtc);
                synced.then(|| "Synchronized scanner RTC".to_owned())
            }
            HardwareResponse::DiagSramRead { mem_type, addr, data } => {
                self.sram_read = Some(SramReadView { mem_type, addr, data });
                None
            }
            HardwareResponse::DiagRegRead { addr, size, value } => {
                self.reg_read = Some(RegReadView { addr, size, value });
                None
            }
            HardwareResponse::DiagRaw { tx_len, rx } => {
                let ts = chrono::Local::now().format("%H:%M:%S");
                let entry = if rx.is_empty() {
                    format!("[{ts}] Sent {tx_len} byte(s) (no read)")
                } else {
                    format!(
                        "[{ts}] Sent {tx_len} B -> Read {} B:\n{}",
                        rx.len(),
                        format_hex_dump(&rx, 0)
                    )
                };
                self.raw_log.push(entry);
                if self.raw_log.len() > 50 {
                    self.raw_log.remove(0);
                }
                Some(format!("Raw USB: sent {tx_len} B, read {} B", rx.len()))
            }
        }
    }

    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        appliance: &mut Appliance,
        busy: bool,
        last_exposure: Option<&ExposureSnapshot>,
    ) {
        // Drive background button polling when active on the Lamp & Carriage tab.
        if self.watch_buttons && !busy && self.tab == HardwareTab::LampAndCarriage {
            let now = ui.ctx().input(|i| i.time);
            if !self.button_poll_in_flight && now >= self.next_button_poll_at {
                self.button_poll_in_flight = true;
                self.next_button_poll_at = now + BUTTON_POLL_INTERVAL_SECS;
                appliance.hardware_background(HardwareCommand::ButtonRead);
            }
            ui.ctx()
                .request_repaint_after_secs(BUTTON_POLL_INTERVAL_SECS as f32);
        }

        ui.horizontal_wrapped(|ui| {
            for (tab, label) in [
                (HardwareTab::Overview, "Overview & Info"),
                (HardwareTab::LampAndCarriage, "Lamp & Carriage"),
                (HardwareTab::FirmwareAndCaps, "Firmware & Capabilities"),
                (HardwareTab::Diagnostics, "Diagnostics (Read)"),
                (HardwareTab::LowLevelWrites, "Low-Level & Writes"),
            ] {
                if ui.selectable_label(self.tab == tab, label).clicked() {
                    self.tab = tab;
                    self.form_error = None;
                    if tab == HardwareTab::FirmwareAndCaps && self.capabilities.is_none() {
                        appliance.hardware_background(HardwareCommand::Capabilities);
                    }
                }
            }
        });
        ui.separator();

        egui::ScrollArea::vertical()
            .id_salt("hardware page scroll")
            .show(ui, |ui| match self.tab {
                HardwareTab::Overview => self.overview_ui(ui, appliance, busy, last_exposure),
                HardwareTab::LampAndCarriage => self.lamp_carriage_ui(ui, appliance, busy),
                HardwareTab::FirmwareAndCaps => self.firmware_caps_ui(ui, appliance, busy),
                HardwareTab::Diagnostics => self.diagnostics_ui(ui, appliance, busy),
                HardwareTab::LowLevelWrites => self.low_level_writes_ui(ui, appliance, busy),
            });

        self.confirm_modal_ui(ui, appliance);
    }

    fn overview_ui(
        &mut self,
        ui: &mut egui::Ui,
        appliance: &mut Appliance,
        busy: bool,
        last_exposure: Option<&ExposureSnapshot>,
    ) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(!busy, egui::Button::new("Query Scanner Info"))
                .on_hover_text("Read live identity, status, EEPROM, active AFE, and carriage position")
                .clicked()
            {
                appliance.hardware(HardwareCommand::Info);
            }
            if ui
                .button("List USB Devices")
                .on_hover_text("Enumerate connected Epson V600 (04b8:013a) USB devices")
                .clicked()
            {
                appliance.hardware(HardwareCommand::UsbDevices);
            }
            if ui
                .add_enabled(!busy, egui::Button::new("Soft Reset (1B 40)"))
                .clicked()
            {
                appliance.reset_scanner(false);
            }
            if ui
                .add_enabled(!busy, egui::Button::new("USB Reset + Soft Reset"))
                .clicked()
            {
                appliance.reset_scanner(true);
            }
        });

        ui.add_space(8.0);
        if let Some(devices) = &self.usb_devices {
            ui.strong("USB Devices (04b8:013a)");
            if devices.is_empty() {
                ui.weak("No Epson Perfection V600 USB devices found.");
            } else {
                egui::Grid::new("usb devices grid")
                    .striped(true)
                    .num_columns(6)
                    .show(ui, |ui| {
                        for h in ["Bus:Addr", "Path", "VID:PID", "Product", "Speed", "Access"] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for d in devices {
                            ui.monospace(&d.bus_addr);
                            ui.monospace(&d.dev_path);
                            ui.monospace(format!("{:04x}:{:04x}", d.vid, d.pid));
                            ui.label(&d.product);
                            ui.label(if d.speed_mbps.is_empty() {
                                "?".to_owned()
                            } else {
                                format!("{} Mbps", d.speed_mbps)
                            });
                            if d.accessible {
                                ui.colored_label(Color32::from_rgb(102, 187, 106), "accessible");
                            } else {
                                ui.colored_label(Color32::from_rgb(239, 83, 80), "permission denied");
                            }
                            ui.end_row();
                        }
                    });
            }
            ui.add_space(8.0);
        }

        if let Some(info) = &self.info {
            ui.strong("Scanner Identity & Live Status");
            egui::Grid::new("scanner info grid")
                .striped(true)
                .num_columns(2)
                .show(ui, |ui| {
                    kv(
                        ui,
                        "Scanner",
                        format!("{} {} (FW {})", info.vendor, info.model, info.firmware_version),
                    );
                    kv(
                        ui,
                        "Firmware",
                        if info.firmware_uploaded_now {
                            "Uploaded embedded esfwA1.bin on connect"
                        } else {
                            "Running in SRAM (already loaded)"
                        },
                    );
                    let ready = !info.busy && !info.motor_busy && !info.fatal_error;
                    kv(
                        ui,
                        "Status (1B 03)",
                        format!(
                            "0x{:02X} 0x{:02X} (ready={}, busy={}, motor={}, warmup={}, fatal={})",
                            info.raw_status[0],
                            info.raw_status[1],
                            ready,
                            info.busy,
                            info.motor_busy,
                            info.warming_up,
                            info.fatal_error
                        ),
                    );
                    kv(
                        ui,
                        "Option Unit",
                        if info.tpu_attached {
                            "TPU (Transparency Unit attached)"
                        } else if info.adf_attached {
                            "ADF"
                        } else {
                            "None (Flatbed only)"
                        },
                    );
                    kv(
                        ui,
                        "Cover / Lock",
                        format!(
                            "0x{:02X} (lock_or_fatal={}, tpu_cover_err={})",
                            info.ext_cover_status,
                            (info.ext_cover_status & 0x10) != 0,
                            (info.ext_cover_status & 0x02) != 0
                        ),
                    );
                    kv(ui, "Lamp Status (1E A1)", format!("0x{:02X}", info.lamp_status));
                    kv(
                        ui,
                        "Front-Panel Button",
                        format!("{} ({})", info.button, info.button_name),
                    );
                    kv(
                        ui,
                        "Carriage Position",
                        match info.tpu_pos {
                            Some(tp) => format!("FBF = {} steps, TPU = {} steps", info.fbf_pos, tp),
                            None => format!("FBF = {} steps", info.fbf_pos),
                        },
                    );
                    kv(
                        ui,
                        "FBF EEPROM",
                        format!(
                            "valid={}, x_offset={} (raw 0x{:04X})",
                            info.fbf_eeprom_valid, info.fbf_eeprom_x_offset, info.fbf_eeprom_x_offset_raw
                        ),
                    );
                    if let Some(th) = info.tpu_home_offset {
                        kv(
                            ui,
                            "TPU Home Offset",
                            format!("{} steps (0x{:04X})", th & 0xFFFF, th & 0xFFFF),
                        );
                    }
                    if let Some(fv) = info.tpu_fiducial_valid {
                        kv(ui, "TPU Fiducial Valid", format!("{fv}"));
                    }
                    let spacing: Vec<String> = info
                        .color_spacing
                        .iter()
                        .map(|&v| format!("{:.2}", v as f64 / 100.0))
                        .collect();
                    kv(
                        ui,
                        "CCD Color Spacing",
                        format!("[{}] lines @ 1600 dpi", spacing.join(", ")),
                    );
                    kv(
                        ui,
                        "Active AFE Offsets",
                        format!(
                            "R={}, G={}, B={}",
                            info.active_afe_offsets[0],
                            info.active_afe_offsets[1],
                            info.active_afe_offsets[2]
                        ),
                    );
                    kv(
                        ui,
                        "Active AFE Gains",
                        format!(
                            "R={}, G={}, B={} (0..63)",
                            info.active_afe_gains[0], info.active_afe_gains[1], info.active_afe_gains[2]
                        ),
                    );
                    kv(
                        ui,
                        "Factory Lamp Cal",
                        info.factory_lamp_cal
                            .iter()
                            .map(|b| format!("{b:02X}"))
                            .collect::<Vec<_>>()
                            .join(" "),
                    );
                });
        } else {
            ui.weak("Click \"Query Scanner Info\" to read live status, identity, AFE, and EEPROM from the scanner.");
        }

        if let Some(ex) = last_exposure {
            ui.add_space(10.0);
            ui.strong("Last Pass Calibrated Exposure");
            egui::Grid::new("last pass exposure grid")
                .striped(true)
                .num_columns(2)
                .show(ui, |ui| {
                    kv(ui, "AFE Offsets (R, G, B)", format!("{:?}", ex.afe_offsets));
                    kv(ui, "AFE Gains (R, G, B)", format!("{:?}", ex.afe_gains));
                    kv(ui, "Line Period", format!("{} µs", ex.line_period_us));
                    kv(
                        ui,
                        "Lamp PWM (µs)",
                        format!(
                            "FBF1={}, FBF2={}, TPU={}",
                            ex.lamp1_pwm_us, ex.lamp2_pwm_us, ex.tpu_lamp_pwm_us
                        ),
                    );
                    kv(ui, "Electronic Shutters (µs)", format!("{:?}", ex.shutters_us));
                    kv(
                        ui,
                        "Timing Mode",
                        format!(
                            "high_speed={}, fast_1e68={}",
                            ex.high_speed_table, ex.fast_preview_1e68
                        ),
                    );
                });
        }
    }

    fn lamp_carriage_ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance, busy: bool) {
        ui.strong("Illumination Lamps (1E A1 / 1E A2 / 1E 77)");
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.button("Query Lamp Status").clicked() {
                    appliance.hardware(HardwareCommand::LampStatus);
                }
                if let Some(st) = &self.lamp_status {
                    ui.monospace(format!(
                        "1E A1 = 0x{:02X} | warming_up={} | 1B 03 = [{:02X}, {:02X}]",
                        st.lamp_status, st.warming_up, st.raw_status[0], st.raw_status[1]
                    ));
                }
            });

            ui.horizontal_wrapped(|ui| {
                ui.label("Turn ON:");
                for &target in LampOnTarget::VARIANTS {
                    if ui.button(target.to_string()).clicked() {
                        appliance.hardware(HardwareCommand::LampOn { target });
                    }
                }
            });

            ui.horizontal_wrapped(|ui| {
                ui.label("Turn OFF:");
                for &target in LampOffTarget::VARIANTS {
                    if ui.button(target.to_string()).clicked() {
                        appliance.hardware(HardwareCommand::LampOff { target });
                    }
                }
            });

            ui.horizontal_wrapped(|ui| {
                if ui.button("Trigger Warm-up (1E 77)").clicked() {
                    appliance.hardware(HardwareCommand::LampWarmup {
                        wait: self.warmup_wait,
                        timeout_secs: self.warmup_timeout_secs,
                    });
                }
                ui.checkbox(&mut self.warmup_wait, "Wait until ready");
                ui.label("Timeout (s):");
                ui.add(egui::DragValue::new(&mut self.warmup_timeout_secs).range(1..=300));
            });
        });

        ui.separator();
        ui.strong("Stepper Carriages (1E 86 / 1E FA / Slew)");
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.button("Read Position").clicked() {
                    appliance.hardware(HardwareCommand::CarriagePos);
                }
                if ui
                    .button("Home Flatbed (1E FA)")
                    .on_hover_text("Return the flatbed carriage to its home sensor")
                    .clicked()
                {
                    appliance.hardware(HardwareCommand::CarriageHome);
                }
                if let Some(pos) = &self.carriage_pos {
                    let txt = match pos.tpu_pos {
                        Some(tp) => format!("FBF = {} steps | TPU = {} steps", pos.fbf_pos, tp),
                        None => format!("FBF = {} steps (TPU not attached)", pos.fbf_pos),
                    };
                    ui.monospace(txt);
                }
            });

            ui.horizontal_wrapped(|ui| {
                ui.label("Motor:");
                for &m in CarriageMotor::VARIANTS {
                    ui.selectable_value(&mut self.carriage_motor, m, m.to_string());
                }
            });

            ui.horizontal_wrapped(|ui| {
                ui.label("Absolute step:");
                ui.add(egui::DragValue::new(&mut self.carriage_abs_step).speed(10));
                if ui.button("Move To Step").clicked() {
                    appliance.hardware(HardwareCommand::CarriageMove {
                        motor: self.carriage_motor,
                        target: CarriageMoveTarget::Absolute {
                            step: self.carriage_abs_step,
                        },
                    });
                }
            });

            ui.horizontal_wrapped(|ui| {
                ui.label("Relative steps:");
                ui.add(egui::DragValue::new(&mut self.carriage_rel_delta).speed(10));
                if ui.button("Slew Delta").clicked() {
                    appliance.hardware(HardwareCommand::CarriageMove {
                        motor: self.carriage_motor,
                        target: CarriageMoveTarget::Relative {
                            delta: self.carriage_rel_delta,
                        },
                    });
                }
                for delta in [-1000, -100, 100, 1000] {
                    let lbl = if delta > 0 {
                        format!("+{delta}")
                    } else {
                        delta.to_string()
                    };
                    if ui.small_button(lbl).clicked() {
                        appliance.hardware(HardwareCommand::CarriageMove {
                            motor: self.carriage_motor,
                            target: CarriageMoveTarget::Relative { delta },
                        });
                    }
                }
            });
        });

        ui.separator();
        ui.strong("Front-Panel Buttons (Scan / Copy / Email / PDF)");
        ui.horizontal_wrapped(|ui| {
            if ui.add_enabled(!busy, egui::Button::new("Read Once")).clicked() {
                appliance.hardware(HardwareCommand::ButtonRead);
            }
            let watch_lbl = if self.watch_buttons {
                "Stop Watching"
            } else {
                "Watch Buttons (live)"
            };
            if ui.add_enabled(!busy, egui::Button::new(watch_lbl)).clicked() {
                self.watch_buttons = !self.watch_buttons;
                self.last_watched_button = None;
                self.next_button_poll_at = 0.0;
            }
            if !self.button_events.is_empty() && ui.small_button("Clear Log").clicked() {
                self.button_events.clear();
            }
            if let Some(btn) = &self.last_button {
                ui.monospace(format!("Current: {} ({})", btn.code, btn.name));
            }
        });
        if !self.button_events.is_empty() {
            egui::ScrollArea::vertical()
                .id_salt("button events log")
                .max_height(140.0)
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    for line in &self.button_events {
                        ui.monospace(line);
                    }
                });
        }
    }

    fn firmware_caps_ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance, busy: bool) {
        ui.strong("S1C33 Firmware (esfwA1.bin)");
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(!busy, egui::Button::new("Check Firmware Status"))
                .on_hover_text("Inspect ROM bootloader vs running SRAM firmware without uploading")
                .clicked()
            {
                appliance.hardware(HardwareCommand::FirmwareStatus);
            }
            if ui
                .add_enabled(!busy, egui::Button::new("Upload if Needed"))
                .on_hover_text("Upload embedded esfwA1.bin if the scanner is currently in ROM bootloader")
                .clicked()
            {
                appliance.hardware(HardwareCommand::FirmwareUpload { force: false });
            }
            if ui
                .add_enabled(!busy, egui::Button::new("Force Re-upload"))
                .on_hover_text("Force re-upload of embedded esfwA1.bin even if firmware is already active")
                .clicked()
            {
                self.pending_confirm = Some(PendingDangerOp {
                    title: "Force Firmware Re-upload".to_owned(),
                    summary: "Force-upload embedded esfwA1.bin to scanner SRAM and restart the MCU?"
                        .to_owned(),
                    command: HardwareCommand::FirmwareUpload { force: true },
                });
            }
            if ui
                .button("Download esfwA1.bin")
                .on_hover_text("Extract and download the embedded S1C33 firmware binary")
                .clicked()
            {
                appliance.download_firmware(ui.ctx());
            }
        });

        if let Some(st) = &self.firmware_status {
            egui::Grid::new("firmware status grid")
                .striped(true)
                .num_columns(2)
                .show(ui, |ui| {
                    kv(
                        ui,
                        "Embedded Image",
                        format!(
                            "{} bytes (8-bit payload checksum 0x{:02X})",
                            st.image_size_bytes, st.payload_checksum
                        ),
                    );
                    kv(
                        ui,
                        "Device State",
                        format!(
                            "{} (1B 03 = [{:02X}, {:02X}])",
                            if st.firmware_active {
                                "SRAM firmware running"
                            } else {
                                "ROM bootloader (not loaded)"
                            },
                            st.raw_status[0],
                            st.raw_status[1]
                        ),
                    );
                    if let Some(id) = &st.identity {
                        kv(ui, "Active Identity", id);
                    }
                });
        }
        if let Some(up) = &self.last_firmware_upload {
            ui.monospace(format!(
                "Last upload: uploaded={}, {} bytes, identity=\"{}\"",
                up.uploaded, up.bytes, up.identity
            ));
        }

        ui.separator();
        ui.horizontal(|ui| {
            ui.strong("Hardware Capabilities (Offline Reference)");
            if ui.small_button("Refresh").clicked() {
                appliance.hardware_background(HardwareCommand::Capabilities);
            }
        });
        if let Some(caps) = &self.capabilities {
            ui.label(format!(
                "{} (USB {}) — Embedded firmware: {} bytes",
                caps.model, caps.usb_vid_pid, caps.firmware_size_bytes
            ));
            ui.add_space(4.0);
            source_caps_ui(ui, "Flatbed (FBF)", &caps.flatbed);
            ui.add_space(4.0);
            source_caps_ui(
                ui,
                "TPU Visible (Positive / Negative / Area 2)",
                &caps.tpu_visible,
            );
            ui.add_space(4.0);
            source_caps_ui(ui, "TPU Infrared / Digital ICE", &caps.tpu_ir);
            ui.add_space(4.0);
            ui.label(format!("Color modes: {}", caps.color_modes.join(", ")));
            ui.label(format!(
                "Bit depths: {}",
                caps.bit_depths
                    .iter()
                    .map(ToString::to_string)
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
            ui.label(format!("Output formats: {}", caps.output_formats.join(", ")));
        } else {
            ui.weak("Loading capabilities...");
        }
    }

    fn diagnostics_ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance, busy: bool) {
        if let Some(err) = &self.form_error {
            ui.colored_label(ui.visuals().error_fg_color, err);
        }

        ui.add_enabled_ui(!busy, |ui| {
            // 1. Calibration Presets, EEPROM, Telemetry, Param Block
            ui.horizontal_wrapped(|ui| {
                if ui.button("Read Presets (1E 93)").clicked() {
                    appliance.hardware(HardwareCommand::DiagPresets);
                }
                if ui.button("Read EEPROM").clicked() {
                    appliance.hardware(HardwareCommand::DiagEeprom);
                }
                if ui.button("Read Telemetry (1E B0)").clicked() {
                    appliance.hardware(HardwareCommand::DiagTelemetry);
                }
                if ui.button("Read Param Block (1E 53)").clicked() {
                    appliance.hardware(HardwareCommand::DiagParamBlock);
                }
                if ui.button("Read 1E D4").clicked() {
                    appliance.hardware(HardwareCommand::DiagServiceD4 { d5: false });
                }
                if ui.button("Read 1E D5").clicked() {
                    appliance.hardware(HardwareCommand::DiagServiceD4 { d5: true });
                }
                if ui.button("Read 1E D6").clicked() {
                    appliance.hardware(HardwareCommand::DiagServiceD6);
                }
            });

            if let Some(presets) = &self.presets {
                ui.add_space(6.0);
                ui.strong("Fast-Calibration Presets (1E 93)");
                egui::Grid::new("diag presets grid")
                    .striped(true)
                    .num_columns(4)
                    .show(ui, |ui| {
                        for h in ["Slot ID", "Offsets (R, G, B)", "Gains (R, G, B)", "Exposure PWM"] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for p in presets {
                            ui.monospace(p.id.to_string());
                            ui.monospace(format!("{:?}", p.offsets));
                            ui.monospace(format!("{:?}", p.gains));
                            ui.monospace(format!("{} µs", p.exposure_pwm));
                            ui.end_row();
                        }
                    });
            }

            if let Some(eep) = &self.eeprom {
                ui.add_space(6.0);
                ui.strong("EEPROM & Persistent Calibration");
                egui::Grid::new("diag eeprom grid")
                    .striped(true)
                    .num_columns(2)
                    .show(ui, |ui| {
                        kv(
                            ui,
                            "FBF EEPROM (1E 87 00)",
                            format!(
                                "valid={}, x_off={} | raw={:02X?}",
                                eep.fbf_valid, eep.fbf_x_offset, eep.fbf_eeprom
                            ),
                        );
                        if let (Some(v), Some(marks)) = (eep.tpu_fiducial_valid, eep.tpu_fiducial_marks) {
                            kv(
                                ui,
                                "TPU Fiducials (1E 87 01)",
                                format!("valid={v} | marks={marks:?}"),
                            );
                        }
                        if let Some(th) = eep.tpu_home_offset {
                            kv(ui, "TPU Home (1E 89)", format!("{} (0x{th:08X})", th & 0xFFFF));
                        }
                        kv(ui, "Color Spacing (1E 97)", format!("{:?}", eep.color_spacing));
                        kv(
                            ui,
                            "Factory Lamp Cal (1E A8)",
                            format!("{:02X?}", eep.factory_lamp_cal),
                        );
                    });
            }

            if let Some(tel) = &self.telemetry {
                ui.add_space(6.0);
                ui.strong("Calibration Telemetry (1E B0)");
                ui.monospace(format!(
                    "Exposures: {:?}\nGains:     {:?}\nOffsets:   {:?}",
                    tel.exposures, tel.gain_indices, tel.offsets
                ));
            }

            if let Some(pb) = &self.param_block {
                ui.add_space(6.0);
                ui.strong("Firmware Parameter Block (1E 53, 42 bytes)");
                ui.monospace(format!(
                    "DPI: {}x{}  Window: {}x{} @ ({}, {})\n\
                     Mode: color=0x{:02X} depth={} option={} speed={} block_lines={}\n\
                     Tone/Film: gamma={} threshold={} film_type={}",
                    pb.x_dpi,
                    pb.y_dpi,
                    pb.width,
                    pb.height,
                    pb.x_offset,
                    pb.y_offset,
                    pb.color_mode,
                    pb.bit_depth,
                    pb.option,
                    pb.speed_mode,
                    pb.block_lines,
                    pb.gamma_mode,
                    pb.threshold,
                    pb.film_type
                ));
                hex_box(ui, "param_block_hex", &pb.raw, 0, 110.0);
            }

            if let Some(d4) = &self.service_d4 {
                ui.add_space(6.0);
                ui.strong(format!(
                    "Service Buffer 1E D4 (sub={}) — header {:02X?}, {} payload bytes",
                    d4.subcommand,
                    d4.header,
                    d4.body.len()
                ));
                hex_box(ui, "service_d4_hex", &d4.body, 0, 140.0);
            }

            if let Some(d6) = &self.service_d6 {
                ui.add_space(6.0);
                ui.strong(format!(
                    "Service Buffer 1E D6 — header {:02X?}, phase1={} B, phase2={} B",
                    d6.header,
                    d6.phase1.len(),
                    d6.phase2.len()
                ));
                if !d6.phase1.is_empty() {
                    ui.small("Phase 1:");
                    hex_box(ui, "service_d6_p1_hex", &d6.phase1, 0, 100.0);
                }
                if !d6.phase2.is_empty() {
                    ui.small("Phase 2:");
                    hex_box(ui, "service_d6_p2_hex", &d6.phase2, 0, 100.0);
                }
            }

            ui.separator();
            // 2. Factory Shading Reference Strip
            ui.strong("Factory Shading Reference Strip (ESC 0xCB / D1 / E5 / E6)");
            ui.horizontal_wrapped(|ui| {
                egui::ComboBox::from_id_salt("strip source")
                    .selected_text(self.strip_source.to_string())
                    .show_ui(ui, |ui| {
                        for &s in ShadingStripSource::VARIANTS {
                            ui.selectable_value(&mut self.strip_source, s, s.to_string());
                        }
                    });
                egui::ComboBox::from_id_salt("strip lamp")
                    .selected_text(format!("Lamp: {}", self.strip_lamp))
                    .show_ui(ui, |ui| {
                        for &l in FbfLampMode::VARIANTS {
                            ui.selectable_value(&mut self.strip_lamp, l, l.to_string());
                        }
                    });
                ui.checkbox(&mut self.strip_dark, "Dark reference (lamp off)");
                if ui.button("Capture Shading Strip").clicked() {
                    appliance.hardware(HardwareCommand::DiagShadingStrip {
                        source: self.strip_source,
                        dark: self.strip_dark,
                        lamp: self.strip_lamp,
                    });
                }
            });
            if let Some(view) = &self.shading_strip {
                ui.label(format!(
                    "{} ({}, {} px/plane):",
                    view.result.source,
                    if view.result.dark { "dark" } else { "lit" },
                    view.result.width
                ));
                for p in &view.result.planes {
                    ui.monospace(format!(
                        "  Plane {}: min={:3}  mean={:6.2}  max={:3}",
                        p.channel, p.min, p.mean, p.max
                    ));
                }
                if let Some(tex) = &view.texture {
                    let avail_w = ui.available_width().clamp(200.0, 960.0);
                    ui.add(
                        egui::Image::new((tex.id(), egui::vec2(avail_w, 80.0))).maintain_aspect_ratio(false),
                    )
                    .on_hover_text("Bands top-to-bottom: Composite RGB, Red, Green, Blue");
                }
            }

            ui.separator();
            // 3. RTC Sync & Counter
            ui.strong("RTC Sync & Diagnostic Counter (1E E1 / 1E E2)");
            ui.horizontal_wrapped(|ui| {
                if ui.button("Sync Host RTC (1E E1)").clicked() {
                    self.form_error = None;
                    appliance.hardware(HardwareCommand::DiagRtc {
                        sync: true,
                        read_selector: None,
                    });
                }
                ui.label("Selector (hex/dec):");
                ui.add(egui::TextEdit::singleline(&mut self.rtc_selector_text).desired_width(90.0));
                if ui.button("Read Counter (1E E2)").clicked() {
                    match parse_u16_hex_or_dec(&self.rtc_selector_text) {
                        Ok(sel) => {
                            self.form_error = None;
                            appliance.hardware(HardwareCommand::DiagRtc {
                                sync: false,
                                read_selector: Some(sel),
                            });
                        }
                        Err(e) => self.form_error = Some(e),
                    }
                }
            });
            if let Some(rtc) = &self.rtc
                && let (Some(sel), Some(val), Some(raw)) = (rtc.selector, rtc.value, rtc.raw)
            {
                ui.monospace(format!(
                    "RTC counter [0x{sel:04X}]: {val} (0x{val:08X}, raw {raw:02X?})"
                ));
            }

            ui.separator();
            // 4. SRAM Read
            ui.strong("SRAM Read (1E 83)");
            ui.horizontal_wrapped(|ui| {
                ui.label("Type:");
                ui.add(egui::TextEdit::singleline(&mut self.sram_read_type_text).desired_width(60.0));
                ui.label("Addr:");
                ui.add(egui::TextEdit::singleline(&mut self.sram_read_addr_text).desired_width(110.0));
                ui.label("Len:");
                ui.add(egui::DragValue::new(&mut self.sram_read_len).range(1..=65536));
                if ui.button("Read SRAM").clicked() {
                    match (
                        parse_u8_hex_or_dec(&self.sram_read_type_text),
                        parse_u32_hex_or_dec(&self.sram_read_addr_text),
                    ) {
                        (Ok(mem_type), Ok(addr)) => {
                            self.form_error = None;
                            appliance.hardware(HardwareCommand::DiagSramRead {
                                mem_type,
                                addr,
                                len: self.sram_read_len,
                            });
                        }
                        (Err(e), _) | (_, Err(e)) => self.form_error = Some(e),
                    }
                }
            });
            if let Some(view) = &self.sram_read {
                ui.small(format!(
                    "SRAM type 0x{:02X} @ 0x{:08X} ({} bytes):",
                    view.mem_type,
                    view.addr,
                    view.data.len()
                ));
                hex_box(ui, "sram_read_hex", &view.data, view.addr, 160.0);
            }

            ui.separator();
            // 5. Register Read
            ui.strong("Register Read (1B 23 / 24 / 25)");
            ui.horizontal_wrapped(|ui| {
                ui.label("24-bit Addr:");
                ui.add(egui::TextEdit::singleline(&mut self.reg_read_addr_text).desired_width(110.0));
                ui.label("Width:");
                for sz in [1u8, 2, 4] {
                    ui.selectable_value(&mut self.reg_read_size, sz, format!("u{}", sz * 8));
                }
                if ui.button("Read Register").clicked() {
                    match parse_u32_hex_or_dec(&self.reg_read_addr_text) {
                        Ok(addr) => {
                            self.form_error = None;
                            appliance.hardware(HardwareCommand::DiagRegRead {
                                addr,
                                size: self.reg_read_size,
                            });
                        }
                        Err(e) => self.form_error = Some(e),
                    }
                }
            });
            if let Some(view) = &self.reg_read {
                let formatted = match view.size {
                    1 => format!("0x{:06X} (u8):  0x{:02X} ({})", view.addr, view.value, view.value),
                    2 => format!("0x{:06X} (u16): 0x{:04X} ({})", view.addr, view.value, view.value),
                    _ => format!("0x{:06X} (u32): 0x{:08X} ({})", view.addr, view.value, view.value),
                };
                ui.monospace(formatted);
            }
        });
    }

    fn low_level_writes_ui(&mut self, ui: &mut egui::Ui, _appliance: &mut Appliance, busy: bool) {
        egui::Frame::group(ui.style())
            .fill(Color32::from_rgba_unmultiplied(189, 54, 47, 36))
            .show(ui, |ui| {
                ui.colored_label(
                    Color32::from_rgb(239, 154, 154),
                    "Warning: Commands on this tab write directly to scanner SRAM, hardware registers, \
                     persistent EEPROM, or raw USB Bulk endpoints. Every action requires confirmation.",
                );
            });

        if let Some(err) = &self.form_error {
            ui.colored_label(ui.visuals().error_fg_color, err);
        }

        ui.add_enabled_ui(!busy, |ui| {
            ui.add_space(6.0);
            // 1. SRAM Write
            ui.strong("SRAM Write (1E 84)");
            ui.horizontal_wrapped(|ui| {
                ui.label("Type:");
                ui.add(egui::TextEdit::singleline(&mut self.sram_write_type_text).desired_width(60.0));
                ui.label("Addr:");
                ui.add(egui::TextEdit::singleline(&mut self.sram_write_addr_text).desired_width(110.0));
            });
            ui.label("Hex bytes (e.g. 00 01 02 ...):");
            ui.add(
                egui::TextEdit::multiline(&mut self.sram_write_hex)
                    .desired_rows(2)
                    .desired_width(f32::INFINITY)
                    .code_editor(),
            );
            if ui.button("Write SRAM...").clicked() {
                match (
                    parse_u8_hex_or_dec(&self.sram_write_type_text),
                    parse_u32_hex_or_dec(&self.sram_write_addr_text),
                    parse_hex_bytes(&self.sram_write_hex),
                ) {
                    (Ok(mem_type), Ok(addr), Ok(data)) => {
                        if data.is_empty() {
                            self.form_error = Some("Enter at least one hex byte to write".to_owned());
                        } else {
                            self.form_error = None;
                            self.pending_confirm = Some(PendingDangerOp {
                                title: "Confirm SRAM Write (1E 84)".to_owned(),
                                summary: format!(
                                    "Write {} byte(s) to SRAM type 0x{mem_type:02X} @ 0x{addr:08X}?",
                                    data.len()
                                ),
                                command: HardwareCommand::DiagSramWrite {
                                    mem_type,
                                    addr,
                                    data,
                                    confirm: true,
                                },
                            });
                        }
                    }
                    (Err(e), _, _) | (_, Err(e), _) | (_, _, Err(e)) => self.form_error = Some(e),
                }
            }

            ui.separator();
            // 2. Register Write
            ui.strong("Register Write (1B 20 / 21 / 22)");
            ui.horizontal_wrapped(|ui| {
                ui.label("24-bit Addr:");
                ui.add(egui::TextEdit::singleline(&mut self.reg_write_addr_text).desired_width(110.0));
                ui.label("Value:");
                ui.add(egui::TextEdit::singleline(&mut self.reg_write_val_text).desired_width(110.0));
                ui.label("Width:");
                for sz in [1u8, 2, 4] {
                    ui.selectable_value(&mut self.reg_write_size, sz, format!("u{}", sz * 8));
                }
                if ui.button("Write Register...").clicked() {
                    match (
                        parse_u32_hex_or_dec(&self.reg_write_addr_text),
                        parse_u32_hex_or_dec(&self.reg_write_val_text),
                    ) {
                        (Ok(addr), Ok(value)) => {
                            self.form_error = None;
                            self.pending_confirm = Some(PendingDangerOp {
                                title: "Confirm Register Write".to_owned(),
                                summary: format!(
                                    "Write u{} value 0x{value:X} ({value}) to 24-bit address 0x{addr:06X}?",
                                    self.reg_write_size * 8
                                ),
                                command: HardwareCommand::DiagRegWrite {
                                    addr,
                                    value,
                                    size: self.reg_write_size,
                                    confirm: true,
                                },
                            });
                        }
                        (Err(e), _) | (_, Err(e)) => self.form_error = Some(e),
                    }
                }
            });

            ui.separator();
            // 3. EEPROM Write
            ui.strong("Persistent EEPROM / Calibration Write (1E 8A / 1E 96 / 1E 88)");
            ui.small("Leave any field blank to skip writing it.");
            egui::Grid::new("eeprom write grid")
                .num_columns(2)
                .show(ui, |ui| {
                    ui.label("TPU Home Offset (1E 8A):");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.eeprom_tpu_home_text)
                            .hint_text("e.g. 1234 or 0x04D2")
                            .desired_width(240.0),
                    );
                    ui.end_row();
                    ui.label("Color Spacing ×7 (1E 96):");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.eeprom_color_spacing_text)
                            .hint_text("7 comma-separated u32 values (nominal ~4000)")
                            .desired_width(340.0),
                    );
                    ui.end_row();
                    ui.label("TPU Fiducial 18B (1E 88):");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.eeprom_tpu_fiducial_hex)
                            .hint_text("18 hex bytes (36 hex chars or space-separated)")
                            .desired_width(340.0),
                    );
                    ui.end_row();
                });
            if ui.button("Write EEPROM Fields...").clicked() {
                match self.parse_eeprom_write() {
                    Ok((tpu_home, color_spacing, tpu_fiducial)) => {
                        self.form_error = None;
                        let mut parts = Vec::new();
                        if let Some(h) = tpu_home {
                            parts.push(format!("TPU home = {h}"));
                        }
                        if let Some(cs) = color_spacing {
                            parts.push(format!("color spacing = {cs:?}"));
                        }
                        if tpu_fiducial.is_some() {
                            parts.push("18-byte TPU fiducial".to_owned());
                        }
                        self.pending_confirm = Some(PendingDangerOp {
                            title: "Confirm Persistent EEPROM Write".to_owned(),
                            summary: format!(
                                "Permanently write calibration fields to scanner EEPROM: {}?",
                                parts.join(", ")
                            ),
                            command: HardwareCommand::DiagEepromWrite {
                                tpu_home,
                                color_spacing,
                                tpu_fiducial,
                                confirm: true,
                            },
                        });
                    }
                    Err(e) => self.form_error = Some(e),
                }
            }

            ui.separator();
            // 4. Service Maintenance Commands
            ui.strong("Service Maintenance Commands (1E DE / 1E CE)");
            ui.horizontal_wrapped(|ui| {
                ui.label("1E DE byte:");
                ui.add(egui::TextEdit::singleline(&mut self.service_de_text).desired_width(70.0));
                if ui.button("Send 1E DE...").clicked() {
                    match parse_u8_hex_or_dec(&self.service_de_text) {
                        Ok(value) => {
                            self.form_error = None;
                            self.pending_confirm = Some(PendingDangerOp {
                                title: "Confirm Service 1E DE".to_owned(),
                                summary: format!("Send vendor control command 1E DE 0x{value:02X}?"),
                                command: HardwareCommand::DiagServiceDe { value, confirm: true },
                            });
                        }
                        Err(e) => self.form_error = Some(e),
                    }
                }
                ui.separator();
                if ui.button("Send 1E CE...").clicked() {
                    self.form_error = None;
                    self.pending_confirm = Some(PendingDangerOp {
                        title: "Confirm Service 1E CE".to_owned(),
                        summary: "Send factory maintenance command 1E CE to the scanner?".to_owned(),
                        command: HardwareCommand::DiagServiceCe { confirm: true },
                    });
                }
            });

            ui.separator();
            // 5. Raw USB Bulk Console
            ui.strong("Raw USB Bulk Console");
            ui.horizontal_wrapped(|ui| {
                ui.label("TX Hex:");
                ui.add(
                    egui::TextEdit::singleline(&mut self.raw_tx_hex)
                        .hint_text("e.g. 1B 03")
                        .desired_width(260.0)
                        .code_editor(),
                );
                ui.label("Read bytes:");
                ui.add(egui::DragValue::new(&mut self.raw_read_len).range(0..=65536));
                if ui.button("Send Raw...").clicked() {
                    match parse_hex_bytes(&self.raw_tx_hex) {
                        Ok(tx) => {
                            if tx.is_empty() {
                                self.form_error = Some("Enter at least one hex byte to send".to_owned());
                            } else {
                                self.form_error = None;
                                let preview: String = tx
                                    .iter()
                                    .take(24)
                                    .map(|b| format!("{b:02X}"))
                                    .collect::<Vec<_>>()
                                    .join(" ");
                                self.pending_confirm = Some(PendingDangerOp {
                                    title: "Confirm Raw USB Bulk Transfer".to_owned(),
                                    summary: format!(
                                        "Send {} raw byte(s) [{}{}] and read {} byte(s) from Bulk IN?",
                                        tx.len(),
                                        preview,
                                        if tx.len() > 24 { " ..." } else { "" },
                                        self.raw_read_len
                                    ),
                                    command: HardwareCommand::DiagRaw {
                                        tx,
                                        read_len: self.raw_read_len,
                                        confirm: true,
                                    },
                                });
                            }
                        }
                        Err(e) => self.form_error = Some(e),
                    }
                }
                if !self.raw_log.is_empty() && ui.small_button("Clear Log").clicked() {
                    self.raw_log.clear();
                }
            });
            if !self.raw_log.is_empty() {
                egui::ScrollArea::vertical()
                    .id_salt("raw usb log")
                    .max_height(200.0)
                    .stick_to_bottom(true)
                    .show(ui, |ui| {
                        for entry in &self.raw_log {
                            ui.monospace(entry);
                        }
                    });
            }
        });
    }

    #[allow(clippy::type_complexity)]
    fn parse_eeprom_write(&self) -> Result<(Option<u32>, Option<[u32; 7]>, Option<[u8; 18]>), String> {
        let tpu_home = if self.eeprom_tpu_home_text.trim().is_empty() {
            None
        } else {
            Some(parse_u32_hex_or_dec(&self.eeprom_tpu_home_text)?)
        };
        let color_spacing = if self.eeprom_color_spacing_text.trim().is_empty() {
            None
        } else {
            let vals: Vec<u32> = self
                .eeprom_color_spacing_text
                .split(',')
                .map(|s| parse_u32_hex_or_dec(s.trim()))
                .collect::<Result<Vec<_>, _>>()?;
            let arr: [u32; 7] = vals
                .try_into()
                .map_err(|v: Vec<u32>| format!("color spacing requires exactly 7 values, got {}", v.len()))?;
            Some(arr)
        };
        let tpu_fiducial = if self.eeprom_tpu_fiducial_hex.trim().is_empty() {
            None
        } else {
            let bytes = parse_hex_bytes(&self.eeprom_tpu_fiducial_hex)?;
            let arr: [u8; 18] = bytes
                .try_into()
                .map_err(|v: Vec<u8>| format!("TPU fiducial requires exactly 18 bytes, got {}", v.len()))?;
            Some(arr)
        };
        if tpu_home.is_none() && color_spacing.is_none() && tpu_fiducial.is_none() {
            return Err("Fill in at least one EEPROM field to write".to_owned());
        }
        Ok((tpu_home, color_spacing, tpu_fiducial))
    }

    fn confirm_modal_ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance) {
        let mut execute: Option<HardwareCommand> = None;
        let mut close = false;
        if let Some(op) = &self.pending_confirm {
            let modal = egui::Modal::new(egui::Id::unique("hardware write confirm")).show(ui.ctx(), |ui| {
                ui.set_max_width(420.0);
                ui.heading(&op.title);
                ui.add_space(6.0);
                ui.label(&op.summary);
                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        close = true;
                    }
                    let confirm_btn = egui::Button::new(RichText::new("Execute").color(Color32::WHITE))
                        .fill(Color32::from_rgb(189, 54, 47));
                    if ui.add(confirm_btn).clicked() {
                        execute = Some(op.command.clone());
                        close = true;
                    }
                });
            });
            if modal.should_close() {
                close = true;
            }
        }
        if close {
            self.pending_confirm = None;
        }
        if let Some(cmd) = execute {
            appliance.hardware(cmd);
        }
    }
}

fn kv(ui: &mut egui::Ui, key: &str, value: impl Into<String>) {
    ui.strong(key);
    ui.monospace(value.into());
    ui.end_row();
}

fn source_caps_ui(ui: &mut egui::Ui, title: &str, src: &SourceCapabilities) {
    ui.strong(format!(
        "{title}: {:.2}\" × {:.2}\" ({:.1} × {:.1} mm)",
        src.max_width_in, src.max_height_in, src.max_width_mm, src.max_height_mm
    ));
    let fmt_dpis = |v: &[u32]| v.iter().map(ToString::to_string).collect::<Vec<_>>().join(", ");
    egui::Grid::new(title).num_columns(2).show(ui, |ui| {
        kv(ui, "X DPIs (normal)", fmt_dpis(&src.x_dpis));
        kv(ui, "Y DPIs (normal)", fmt_dpis(&src.y_dpis));
        kv(ui, "X DPIs (high-speed)", fmt_dpis(&src.high_speed_x_dpis));
        kv(ui, "Y DPIs (high-speed)", fmt_dpis(&src.high_speed_y_dpis));
    });
}

fn hex_box(ui: &mut egui::Ui, id: &str, data: &[u8], base_addr: u32, max_height: f32) {
    let text = format_hex_dump(data, base_addr);
    egui::ScrollArea::vertical()
        .id_salt(id)
        .max_height(max_height)
        .show(ui, |ui| {
            ui.monospace(text);
        });
}
