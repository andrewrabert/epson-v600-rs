//! The window: its pages, what the appliance has answered, and what is remembered between visits.

use eframe::egui::{self, Align2, Color32, Sense};
use epson_v600::hardware::HardwareCommand;
use epson_v600::scanner::{
    ActivePass, ExposureSnapshot, PassKind, PassOutcome, PassStage, ScanSettings, ScannerStatus,
};
use serde::{Deserialize, Serialize};

use crate::appliance::{Appliance, Reply};
use crate::hardware_page::HardwarePage;
use crate::scan_page::ScanPage;
use crate::scans_page::ScansPage;

pub struct App {
    appliance: Appliance,
    page: Page,
    scan_page: ScanPage,
    scans_page: ScansPage,
    hardware_page: HardwarePage,
    preferences: Preferences,
    notices: Vec<Notice>,
    active_pass: Option<ActivePass>,
    last_exposure: Option<ExposureSnapshot>,
    status_initialized: bool,
    last_handled_pass_id: Option<u64>,
    cancel_requested_for: Option<u64>,
}

#[derive(Clone, Copy, PartialEq)]
enum Page {
    Scan,
    Scans,
    Hardware,
    Settings,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
struct Preferences {
    show_scans_after_scan: bool,
}

/// What is kept from one visit to the next.
#[derive(Serialize, Deserialize)]
struct Remembered {
    settings: ScanSettings,
    preferences: Preferences,
}

/// A word to the user that goes away by itself.
struct Notice {
    text: String,
    kind: NoticeKind,
    /// When it goes away, in seconds of the window's time.
    until: f64,
}

#[derive(Clone, Copy)]
enum NoticeKind {
    Done,
    Failed,
}

impl App {
    const REMEMBERED: &str = "remembered";

    /// The UI of the appliance served at `origin`.
    pub fn new(cc: &eframe::CreationContext<'_>, origin: String) -> Self {
        egui_extras::install_image_loaders(&cc.egui_ctx);
        let remembered = cc
            .storage
            .and_then(|storage| eframe::get_value(storage, Self::REMEMBERED))
            .unwrap_or(Remembered {
                settings: ScanSettings::default(),
                preferences: Preferences {
                    show_scans_after_scan: true,
                },
            });
        let mut appliance = Appliance::at(origin, cc.egui_ctx.clone());
        appliance.list_previews();
        appliance.hardware_background(HardwareCommand::Capabilities);
        Self {
            appliance,
            page: Page::Scan,
            scan_page: ScanPage::new(remembered.settings),
            scans_page: ScansPage::default(),
            hardware_page: HardwarePage::default(),
            preferences: remembered.preferences,
            notices: Vec::new(),
            active_pass: None,
            last_exposure: None,
            status_initialized: false,
            last_handled_pass_id: None,
            cancel_requested_for: None,
        }
    }

    fn request_cancel(&mut self, pass_id: u64) {
        self.cancel_requested_for = Some(pass_id);
        if let Some(active) = &mut self.active_pass
            && active.id == pass_id
        {
            active.stage = PassStage::Cancelling;
        }
        self.appliance.cancel_pass();
    }

    fn apply_status(&mut self, now: f64, status: ScannerStatus) {
        if let Some(current) = &self.active_pass {
            let response_max_id = status
                .active
                .as_ref()
                .map(|p| p.id)
                .into_iter()
                .chain(status.last.as_ref().map(|p| p.id))
                .max()
                .unwrap_or(0);
            if response_max_id < current.id {
                return;
            }
        }

        if !self.status_initialized {
            self.status_initialized = true;
            // Don't replay notices/navigation for a pass that already ended before this UI opened.
            self.last_handled_pass_id = status.last.as_ref().map(|p| p.id);
        }

        match status.active {
            Some(mut active) => {
                if self.active_pass.as_ref().map(|p| p.id) != Some(active.id) {
                    self.scan_page.on_pass_started(&active);
                    self.cancel_requested_for = None;
                }
                if self.cancel_requested_for == Some(active.id) {
                    active.stage = PassStage::Cancelling;
                }
                self.active_pass = Some(active);
            }
            None => {
                if self.active_pass.is_some() {
                    self.active_pass = None;
                    self.cancel_requested_for = None;
                    self.scan_page.clear_live_preview();
                }
            }
        }

        if let Some(finished) = status.last {
            if let Some(ex) = finished.exposure {
                self.last_exposure = Some(ex);
            }
            if self.last_handled_pass_id.is_none_or(|seen| finished.id > seen) {
                self.last_handled_pass_id = Some(finished.id);
                match finished.outcome {
                    PassOutcome::Scanned { scans } => {
                        // A scan leaves updated previews behind as well.
                        self.appliance.list_previews();
                        if self.preferences.show_scans_after_scan {
                            self.page = Page::Scans;
                            self.appliance.list_scans();
                        } else if self.page == Page::Scans {
                            self.appliance.list_scans();
                        }
                        let text = match scans.as_slice() {
                            [single] => format!("Scanned {}", single.name),
                            many => format!("Scanned {} files", many.len()),
                        };
                        self.notices.push(Notice {
                            text,
                            kind: NoticeKind::Done,
                            until: now + 3.0,
                        });
                    }
                    PassOutcome::Previewed => {
                        self.appliance.list_previews();
                    }
                    PassOutcome::Cancelled => {
                        let what = match finished.kind {
                            PassKind::Scan => "Scan",
                            PassKind::Preview => "Preview",
                        };
                        self.notices.push(Notice {
                            text: format!("{what} cancelled"),
                            kind: NoticeKind::Done,
                            until: now + 3.0,
                        });
                    }
                    PassOutcome::Failed { message } => {
                        self.notices.push(Notice {
                            text: message,
                            kind: NoticeKind::Failed,
                            until: now + 10.0,
                        });
                    }
                }
            }
        }
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = ctx.input(|input| input.time);
        for reply in self.appliance.replies(now) {
            let done = match reply {
                Reply::Scans(scans) => {
                    self.scans_page.list(scans);
                    continue;
                }
                Reply::Previews(infos) => {
                    for missing_id in self.scan_page.sync_previews(&infos) {
                        self.appliance.fetch_preview_by_id(missing_id);
                    }
                    continue;
                }
                Reply::PreviewImage(preview) => {
                    self.scan_page.insert_preview(ctx, preview);
                    continue;
                }
                Reply::PassStarted(active) => {
                    self.status_initialized = true;
                    if self.active_pass.as_ref().map(|p| p.id) != Some(active.id) {
                        self.scan_page.on_pass_started(&active);
                        self.cancel_requested_for = None;
                    }
                    self.active_pass = Some(active);
                    continue;
                }
                Reply::Status(status) | Reply::PassCancelled(status) => {
                    self.apply_status(now, status);
                    continue;
                }
                Reply::PreviewStrip(strip) => {
                    self.scan_page.apply_preview_strip(ctx, &strip);
                    continue;
                }
                Reply::PreviewCleared => {
                    self.scan_page.clear_previews();
                    "Deleted preview".to_owned()
                }
                Reply::ScannerReset { usb } => {
                    if usb {
                        "USB and scanner reset complete".to_owned()
                    } else {
                        "Scanner reset complete".to_owned()
                    }
                }
                Reply::Hardware(response) => match self.hardware_page.apply_response(ctx, response) {
                    Some(msg) => msg,
                    None => continue,
                },
                Reply::Renamed(scan) => {
                    self.appliance.list_scans();
                    format!("Renamed to {}", scan.name)
                }
                Reply::Removed(name) => {
                    self.appliance.list_scans();
                    format!("Deleted {name}")
                }
                #[cfg(target_arch = "wasm32")]
                Reply::WebUsbConnected { device_name } => {
                    self.active_pass = None;
                    self.status_initialized = false;
                    self.last_handled_pass_id = None;
                    self.cancel_requested_for = None;
                    self.scan_page.clear_live_preview();
                    self.scan_page.clear_previews();
                    self.hardware_page.clear_device_state();
                    self.appliance.list_previews();
                    self.appliance.list_scans();
                    self.appliance.hardware_background(HardwareCommand::Capabilities);
                    format!("Connected via WebUSB: {device_name}")
                }
                #[cfg(target_arch = "wasm32")]
                Reply::WebUsbDisconnected => {
                    self.active_pass = None;
                    self.status_initialized = false;
                    self.last_handled_pass_id = None;
                    self.cancel_requested_for = None;
                    self.scan_page.clear_live_preview();
                    self.scan_page.clear_previews();
                    self.hardware_page.clear_device_state();
                    if !self.appliance.is_standalone_usb() {
                        self.appliance.list_previews();
                        if self.page == Page::Scans {
                            self.appliance.list_scans();
                        }
                    } else {
                        self.scans_page.list(Vec::new());
                    }
                    "Disconnected WebUSB scanner".to_owned()
                }
                Reply::Failed(error) => {
                    self.hardware_page.on_command_failed();
                    self.notices.push(Notice {
                        text: error.to_string(),
                        kind: NoticeKind::Failed,
                        until: now + 10.0,
                    });
                    continue;
                }
            };
            self.notices.push(Notice {
                text: done,
                kind: NoticeKind::Done,
                until: now + 2.0,
            });
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::Panel::top("navigation").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.heading(crate::TITLE);
                ui.separator();
                for (page, name) in [
                    (Page::Scan, "Scan"),
                    (Page::Scans, "Files"),
                    (Page::Hardware, "Hardware"),
                    (Page::Settings, "Settings"),
                ] {
                    if ui.selectable_label(self.page == page, name).clicked() && self.page != page {
                        self.page = page;
                        if page == Page::Scans {
                            self.appliance.list_scans();
                        } else if page == Page::Hardware && self.hardware_page.capabilities.is_none() {
                            self.appliance.hardware_background(HardwareCommand::Capabilities);
                        }
                    }
                }
                #[cfg(target_arch = "wasm32")]
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    use crate::webusb::WebUsbSupport;
                    let busy = self.active_pass.is_some();
                    if self.appliance.webusb_is_connected() {
                        if ui
                            .add_enabled(!busy, egui::Button::new("Disconnect USB"))
                            .on_hover_text("Release the local WebUSB scanner and return to appliance mode")
                            .clicked()
                        {
                            self.appliance.disconnect_webusb();
                        }
                        if let Some(label) = self.appliance.webusb_device_label() {
                            ui.colored_label(Color32::from_rgb(102, 187, 106), format!("USB: {label}"));
                        }
                    } else if self.appliance.webusb_support() == WebUsbSupport::Available {
                        let connecting = self.appliance.webusb_is_connecting();
                        let label = if connecting {
                            "Connecting..."
                        } else {
                            "Connect USB"
                        };
                        let btn = if self.appliance.is_standalone_usb() {
                            egui::Button::new(egui::RichText::new(label).color(Color32::WHITE))
                                .fill(Color32::from_rgb(25, 118, 210))
                        } else {
                            egui::Button::new(label)
                        };
                        if ui
                            .add_enabled(!busy && !connecting, btn)
                            .on_hover_text("Connect directly to a locally plugged-in Epson V600 over WebUSB")
                            .clicked()
                        {
                            self.appliance.connect_webusb();
                        }
                    }
                });
            });
        });

        let mut cancel_pass_id = None;
        egui::Panel::bottom("pass status")
            .exact_size(34.0)
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    let Some(active) = &self.active_pass else {
                        #[cfg(target_arch = "wasm32")]
                        if self.appliance.is_standalone_usb() && !self.appliance.webusb_is_connected() {
                            use crate::webusb::WebUsbSupport;
                            match self.appliance.webusb_support() {
                                WebUsbSupport::Available => {
                                    ui.weak("No USB scanner connected — click Connect USB");
                                }
                                WebUsbSupport::NoWebUsb => {
                                    ui.weak("WebUSB requires Chrome, Edge, or Brave over HTTPS");
                                }
                                WebUsbSupport::NotCrossOriginIsolated => {
                                    ui.weak("Waiting for Cross-Origin Isolation (COOP/COEP)...");
                                }
                            }
                            return;
                        }
                        ui.weak("Ready");
                        return;
                    };

                    let cancelling =
                        self.cancel_requested_for == Some(active.id) || active.stage == PassStage::Cancelling;
                    let compact = ui.available_width() < 520.0;

                    ui.add(egui::Spinner::new().size(14.0));
                    let kind = match active.kind {
                        PassKind::Scan => "Scan",
                        PassKind::Preview => "Preview",
                    };
                    if !compact {
                        if active.crops.len() > 1 {
                            ui.strong(format!(
                                "{kind} ({}, {} crops)",
                                active.area.source(),
                                active.crops.len()
                            ));
                        } else {
                            ui.strong(format!("{kind} ({})", active.area.source()));
                        }
                    }

                    let pct = (active.progress() * 100.0).round() as u32;
                    let stage_label = match active.stage {
                        PassStage::Preparing => "Preparing...".to_owned(),
                        PassStage::WarmingUp => {
                            if compact {
                                "Warming up...".to_owned()
                            } else {
                                "Warming up lamp...".to_owned()
                            }
                        }
                        PassStage::Calibrating => "Calibrating...".to_owned(),
                        PassStage::Scanning => {
                            if compact {
                                format!("{kind} {pct}%")
                            } else {
                                format!("Scanning {pct}% ({}/{})", active.lines_done, active.total_lines)
                            }
                        }
                        PassStage::Saving => "Saving...".to_owned(),
                        PassStage::Cancelling => "Cancelling...".to_owned(),
                    };

                    let progress = match active.stage {
                        PassStage::Saving => 1.0,
                        PassStage::Scanning | PassStage::Cancelling => active.progress(),
                        PassStage::Preparing | PassStage::WarmingUp | PassStage::Calibrating => 0.0,
                    };

                    // Place Cancel on the right first so it never clips on narrow phone screens.
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let button_label = if cancelling { "Cancelling..." } else { "Cancel" };
                        let cancel_btn =
                            egui::Button::new(egui::RichText::new(button_label).color(Color32::WHITE))
                                .fill(Color32::from_rgb(189, 54, 47))
                                .min_size(egui::vec2(84.0, 0.0));
                        if ui.add_enabled(!cancelling, cancel_btn).clicked() {
                            cancel_pass_id = Some(active.id);
                        }

                        let bar_width = ui.available_width().max(60.0);
                        ui.add(
                            egui::ProgressBar::new(progress)
                                .desired_width(bar_width)
                                .text(stage_label)
                                .animate(true),
                        );
                    });
                });
            });

        egui::CentralPanel::default().show(ui, |ui| match self.page {
            Page::Scan => self.scan_page.ui(
                ui,
                &mut self.appliance,
                self.active_pass.as_ref(),
                self.last_exposure.as_ref(),
                self.hardware_page.capabilities.as_ref(),
            ),
            Page::Scans => self.scans_page.ui(ui, &mut self.appliance),
            Page::Hardware => self.hardware_page.ui(
                ui,
                &mut self.appliance,
                self.active_pass.is_some(),
                self.last_exposure.as_ref(),
            ),
            Page::Settings => {
                ui.horizontal(|ui| {
                    ui.label("Theme");
                    egui::widgets::global_theme_preference_buttons(ui);
                });
                ui.checkbox(
                    &mut self.preferences.show_scans_after_scan,
                    "Show files after scan completes",
                );
                ui.separator();
                ui.strong("Scanner");
                let busy = self.active_pass.is_some();
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(!busy, egui::Button::new("Reset scanner"))
                        .on_hover_text("Send a soft firmware reset (1B 40) to the scanner")
                        .clicked()
                    {
                        self.appliance.reset_scanner(false);
                    }
                    if ui
                        .add_enabled(!busy, egui::Button::new("USB reset + soft reset"))
                        .on_hover_text(
                            "Issue a USB port reset followed by a soft firmware reset (1B 40) to recover a wedged scanner",
                        )
                        .clicked()
                    {
                        self.appliance.reset_scanner(true);
                    }
                });
                #[cfg(target_arch = "wasm32")]
                {
                    use crate::webusb::WebUsbSupport;
                    ui.separator();
                    ui.strong("Local USB (WebUSB)");
                    match self.appliance.webusb_support() {
                        WebUsbSupport::Available => {
                            if let Some(label) = self.appliance.webusb_device_label() {
                                ui.label(format!("Connected directly to: {label}"));
                                ui.weak(
                                    "Scans are kept in browser memory until downloaded or closed.",
                                );
                                if ui
                                    .add_enabled(!busy, egui::Button::new("Disconnect USB"))
                                    .clicked()
                                {
                                    self.appliance.disconnect_webusb();
                                }
                            } else {
                                ui.weak(
                                    "Connect directly to a locally plugged-in Epson V600 (04b8:013a) without a server.",
                                );
                                let connecting = self.appliance.webusb_is_connecting();
                                if ui
                                    .add_enabled(
                                        !busy && !connecting,
                                        egui::Button::new(if connecting {
                                            "Connecting..."
                                        } else {
                                            "Connect USB scanner"
                                        }),
                                    )
                                    .clicked()
                                {
                                    self.appliance.connect_webusb();
                                }
                            }
                        }
                        WebUsbSupport::NoWebUsb => {
                            ui.weak(
                                "Unavailable: WebUSB requires a Chromium browser (Chrome, Edge, Brave) over HTTPS or localhost.",
                            );
                        }
                        WebUsbSupport::NotCrossOriginIsolated => {
                            ui.weak(
                                "Unavailable: page is not Cross-Origin Isolated (requires COOP: same-origin and COEP: require-corp headers).",
                            );
                        }
                    }
                }
                ui.separator();
                ui.label(format!("{} {}", epson_v600::APP_NAME, epson_v600::APP_VERSION));
            }
        });

        if let Some(pass_id) = cancel_pass_id {
            self.request_cancel(pass_id);
        }

        let ctx = ui.ctx().clone();
        // While the appliance is yet to answer, the window is covered and takes no input.
        if self.appliance.awaited() > 0 {
            egui::Area::new(egui::Id::unique("awaiting the appliance"))
                .order(egui::Order::Foreground)
                .fixed_pos(ctx.content_rect().min)
                .show(&ctx, |ui| {
                    let window = ctx.content_rect();
                    ui.allocate_rect(window, Sense::click_and_drag());
                    ui.painter()
                        .rect_filled(window, 0.0, Color32::from_black_alpha(100));
                    ui.put(
                        egui::Rect::from_center_size(window.center(), egui::vec2(48.0, 48.0)),
                        egui::Spinner::new().size(48.0),
                    );
                });
        }

        let now = ctx.input(|input| input.time);
        self.notices.retain(|notice| notice.until > now);
        if let Some(next_gone) = self.notices.iter().map(|notice| notice.until).reduce(f64::min) {
            ctx.request_repaint_after_secs((next_gone - now) as f32);
        }
        egui::Area::new(egui::Id::unique("notices"))
            .order(egui::Order::Tooltip)
            .anchor(Align2::RIGHT_BOTTOM, egui::vec2(-12.0, -44.0))
            .interactable(false)
            .show(&ctx, |ui| {
                for notice in &self.notices {
                    let fill = match notice.kind {
                        NoticeKind::Done => Color32::from_rgb(25, 118, 210),
                        NoticeKind::Failed => Color32::from_rgb(189, 54, 47),
                    };
                    egui::Frame::popup(ui.style()).fill(fill).show(ui, |ui| {
                        ui.set_max_width(360.0);
                        ui.colored_label(Color32::WHITE, &notice.text);
                    });
                }
            });
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        let remembered = Remembered {
            settings: self.scan_page.settings.clone(),
            preferences: self.preferences,
        };
        eframe::set_value(storage, Self::REMEMBERED, &remembered);
    }
}
