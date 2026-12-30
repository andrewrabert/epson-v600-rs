//! The page the archive's scans are listed on, to be downloaded, renamed and deleted.

use std::collections::BTreeSet;

use eframe::egui::{self, vec2};
use egui_extras::{Column, TableBuilder};
use epson_v600::scan::{Scan, ScanName};

use crate::appliance::Appliance;

#[derive(Default)]
pub struct ScansPage {
    scans: Vec<Scan>,
    selected: BTreeSet<ScanName>,
    renaming: Option<Renaming>,
}

/// A scan being given a new name, as far as it has been typed.
struct Renaming {
    scan: ScanName,
    new_name: String,
}

impl ScansPage {
    /// Lists these scans from now on; a selected scan that is gone is no longer selected.
    pub fn list(&mut self, scans: Vec<Scan>) {
        self.selected
            .retain(|selected| scans.iter().any(|scan| scan.name == *selected));
        self.scans = scans;
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance) {
        ui.horizontal(|ui| {
            let delete = egui::Button::new("Delete Selected");
            if ui.add_enabled(!self.selected.is_empty(), delete).clicked() {
                for name in std::mem::take(&mut self.selected) {
                    appliance.remove(name);
                }
            }
            if ui.button("Refresh").clicked() {
                appliance.list_scans();
            }
        });
        ui.separator();

        TableBuilder::new(ui)
            .striped(true)
            .cell_layout(egui::Layout::left_to_right(egui::Align::Center))
            .column(Column::auto())
            .column(Column::exact(72.0))
            .column(Column::remainder().at_least(160.0).clip(true))
            .column(Column::auto())
            .column(Column::auto())
            .column(Column::auto())
            .header(24.0, |mut header| {
                for heading in ["", "", "Filename", "Date", "Size", "Actions"] {
                    header.col(|ui| {
                        ui.strong(heading);
                    });
                }
            })
            .body(|mut body| {
                for scan in &self.scans {
                    body.row(72.0, |mut row| {
                        row.col(|ui| {
                            let mut selected = self.selected.contains(&scan.name);
                            if ui.checkbox(&mut selected, "").changed() {
                                match selected {
                                    true => self.selected.insert(scan.name.clone()),
                                    false => self.selected.remove(&scan.name),
                                };
                            }
                        });
                        row.col(|ui| {
                            let thumbnail = egui::Image::new(appliance.thumbnail_url(&scan.name));
                            ui.add(thumbnail.max_size(vec2(64.0, 64.0)));
                        });
                        row.col(|ui| {
                            ui.label(scan.name.as_str());
                        });
                        row.col(|ui| {
                            let modified = scan.modified.with_timezone(&chrono::Local);
                            ui.label(modified.format("%Y-%m-%d %H:%M:%S").to_string());
                        });
                        row.col(|ui| {
                            ui.label(humansize::format_size(scan.size, humansize::BINARY));
                        });
                        row.col(|ui| {
                            if ui.button("Download").clicked() {
                                ui.ctx()
                                    .open_url(egui::OpenUrl::same_tab(appliance.scan_url(&scan.name)));
                            }
                            if ui.button("Rename").clicked() {
                                self.renaming = Some(Renaming {
                                    scan: scan.name.clone(),
                                    new_name: scan.name.to_string(),
                                });
                            }
                            if ui.button("Delete").clicked() {
                                appliance.remove(scan.name.clone());
                            }
                        });
                    });
                }
            });

        if let Some(renaming) = &mut self.renaming {
            let mut done = false;
            let modal = egui::Modal::new(egui::Id::unique("rename scan")).show(ui.ctx(), |ui| {
                ui.heading("Change file name");
                let name = ui.text_edit_singleline(&mut renaming.new_name);
                if ui.memory(|memory| memory.focused().is_none()) {
                    name.request_focus();
                }
                let new_name = renaming.new_name.parse::<ScanName>();
                if let Err(unusable) = &new_name {
                    ui.colored_label(ui.visuals().error_fg_color, unusable.to_string());
                }
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        done = true;
                    }
                    let save = ui.add_enabled(new_name.is_ok(), egui::Button::new("Save"));
                    if let (true, Ok(new_name)) = (save.clicked(), &new_name) {
                        appliance.rename(&renaming.scan, new_name);
                        done = true;
                    }
                });
            });
            if done || modal.should_close() {
                self.renaming = None;
            }
        }
    }
}
