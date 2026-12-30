//! The window: its pages, what the appliance has answered, and what is remembered between visits.

use eframe::egui::{self, Align2, Color32, Sense};
use epson_v600::scanner::ScanSettings;
use serde::{Deserialize, Serialize};

use crate::appliance::{Appliance, Reply};
use crate::scan_page::ScanPage;
use crate::scans_page::ScansPage;

pub struct App {
    appliance: Appliance,
    page: Page,
    scan_page: ScanPage,
    scans_page: ScansPage,
    preferences: Preferences,
    notices: Vec<Notice>,
}

#[derive(Clone, Copy, PartialEq)]
enum Page {
    Scan,
    Scans,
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
        appliance.fetch_preview();
        Self {
            appliance,
            page: Page::Scan,
            scan_page: ScanPage::new(remembered.settings),
            scans_page: ScansPage::default(),
            preferences: remembered.preferences,
            notices: Vec::new(),
        }
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = ctx.input(|input| input.time);
        for reply in self.appliance.replies() {
            let done = match reply {
                Reply::Scans(scans) => {
                    self.scans_page.list(scans);
                    continue;
                }
                Reply::Preview(jpeg) => {
                    self.scan_page.show_preview(ctx, jpeg);
                    continue;
                }
                Reply::Previewed => {
                    self.appliance.fetch_preview();
                    continue;
                }
                Reply::Scanned(scan) => {
                    // A scan leaves a new preview of the bed behind as well.
                    self.appliance.fetch_preview();
                    if self.preferences.show_scans_after_scan {
                        self.page = Page::Scans;
                        self.appliance.list_scans();
                    }
                    format!("Scanned {}", scan.name)
                }
                Reply::PreviewCleared => {
                    self.scan_page.show_preview(ctx, None);
                    "Deleted preview".to_owned()
                }
                Reply::Renamed(scan) => {
                    self.appliance.list_scans();
                    format!("Renamed to {}", scan.name)
                }
                Reply::Removed(name) => {
                    self.appliance.list_scans();
                    format!("Deleted {name}")
                }
                Reply::Failed(error) => {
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
                    (Page::Settings, "Settings"),
                ] {
                    if ui.selectable_label(self.page == page, name).clicked() && self.page != page {
                        self.page = page;
                        if page == Page::Scans {
                            self.appliance.list_scans();
                        }
                    }
                }
            });
        });
        egui::CentralPanel::default().show(ui, |ui| match self.page {
            Page::Scan => self.scan_page.ui(ui, &mut self.appliance),
            Page::Scans => self.scans_page.ui(ui, &mut self.appliance),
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
                ui.label(format!("{} {}", epson_v600::APP_NAME, epson_v600::APP_VERSION));
            }
        });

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
            .anchor(Align2::RIGHT_BOTTOM, egui::vec2(-12.0, -12.0))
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
            settings: self.scan_page.settings,
            preferences: self.preferences,
        };
        eframe::set_value(storage, Self::REMEMBERED, &remembered);
    }
}
