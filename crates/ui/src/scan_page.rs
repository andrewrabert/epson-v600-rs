//! The page a scan is made from: the settings, and the bed with the area to scan drawn on it.

use std::fmt::Display;

use eframe::egui::{self, Color32, CursorIcon, Rect, Sense, Stroke, StrokeKind, pos2, vec2};
use epson_v600::scanner::{ScanArea, ScanSettings, Source};
use strum::VariantArray;

use crate::appliance::Appliance;

pub struct ScanPage {
    pub settings: ScanSettings,
    /// The appliance's preview of the bed, a JPEG.
    preview: Option<egui::load::Bytes>,
}

impl ScanPage {
    const PREVIEW_URI: &str = "bytes://bed-preview.jpg";

    pub fn new(settings: ScanSettings) -> Self {
        Self {
            settings,
            preview: None,
        }
    }

    /// Shows this preview of the bed from now on, or the bare bed.
    pub fn show_preview(&mut self, ctx: &egui::Context, jpeg: Option<Vec<u8>>) {
        ctx.forget_image(Self::PREVIEW_URI);
        self.preview = jpeg.map(egui::load::Bytes::from);
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance) {
        egui::Panel::left("scan settings")
            .resizable(false)
            .show(ui, |ui| {
                ui.add_space(8.0);
                self.settings_ui(ui, appliance);
            });
        egui::CentralPanel::default().show(ui, |ui| {
            ui.centered_and_justified(|ui| self.bed_ui(ui));
        });
    }

    fn settings_ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance) {
        let settings = &mut self.settings;
        let area = settings.area;
        let mut source = area.source();
        let (mut left, mut top, mut width, mut height) =
            (area.left(), area.top(), area.width(), area.height());

        egui::Grid::new("scan options").num_columns(2).show(ui, |ui| {
            option_ui(ui, "Source", &mut source);
            option_ui(ui, "Color Correction", &mut settings.color_correction);
            option_ui(ui, "Color Space", &mut settings.color_space);
            option_ui(ui, "Gamma Correction", &mut settings.gamma_correction);
            option_ui(ui, "Depth", &mut settings.depth);
            option_ui(ui, "Resolution", &mut settings.resolution);
            option_ui(ui, "Mode", &mut settings.mode);
            option_ui(ui, "Format", &mut settings.format);
        });

        ui.add_space(8.0);
        ui.label("Scan Area (mm)");
        egui::Grid::new("scan area").num_columns(4).show(ui, |ui| {
            for (name, side) in [("Top", &mut top), ("Left", &mut left)] {
                ui.label(name);
                ui.add(egui::DragValue::new(side).speed(0.1).max_decimals(2));
            }
            ui.end_row();
            for (name, side) in [("Width", &mut width), ("Height", &mut height)] {
                ui.label(name);
                ui.add(egui::DragValue::new(side).speed(0.1).max_decimals(2));
            }
            ui.end_row();
        });
        if (source, left, top, width, height)
            != (
                area.source(),
                area.left(),
                area.top(),
                area.width(),
                area.height(),
            )
        {
            settings.area = ScanArea::clamped(source, left, top, width, height);
        }
        ui.menu_button("Paper", |ui| {
            if ui.button("Maximum").clicked() {
                settings.area = ScanArea::whole(source);
            }
            for paper in source.bed().papers() {
                if ui.button(paper.name).clicked() {
                    settings.area = ScanArea::clamped(source, left, top, paper.width, paper.height);
                }
            }
        });

        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if ui.button("Clear").clicked() {
                settings.area = ScanArea::whole(source);
                appliance.clear_preview();
            }
            if ui.button("Preview").clicked() {
                appliance.preview(settings);
            }
            if ui.button("Scan").clicked() {
                appliance.scan(settings);
            }
        });
    }

    /// Draws the flatbed's glass, which is what a preview pictures, with the scan area on it
    /// to be moved by its middle and resized by its edges and corners.
    fn bed_ui(&mut self, ui: &mut egui::Ui) {
        let glass = Source::Flatbed.bed();
        let room = ui.available_size();
        let px_per_mm = (room.x / glass.width as f32).min(room.y / glass.height as f32);
        let (glass, _) = ui.allocate_exact_size(
            vec2(glass.width as f32, glass.height as f32) * px_per_mm,
            Sense::hover(),
        );
        ui.painter().rect_filled(glass, 0.0, Color32::from_gray(48));
        if let Some(preview) = &self.preview {
            egui::Image::from_bytes(Self::PREVIEW_URI, preview.clone()).paint_at(ui, glass);
        }

        let mut area = self.settings.area;
        let source = area.source();
        let on_glass = |area: ScanArea| {
            Rect::from_min_size(
                glass.min + vec2(area.left() as f32, area.top() as f32) * px_per_mm,
                vec2(area.width() as f32, area.height() as f32) * px_per_mm,
            )
        };

        let middle = ui.interact(on_glass(area), ui.scope_id().with("scan area"), Sense::drag());
        if middle.hovered() || middle.dragged() {
            ui.ctx().set_cursor_icon(CursorIcon::Move);
        }
        if middle.dragged() {
            let moved = middle.drag_delta() / px_per_mm;
            area = ScanArea::clamped(
                source,
                area.left() + f64::from(moved.x),
                area.top() + f64::from(moved.y),
                area.width(),
                area.height(),
            );
        }

        // A handle on each edge and corner: which way it pulls the area's left or right, top or bottom.
        let pulls = [
            (-1, -1),
            (0, -1),
            (1, -1),
            (-1, 0),
            (1, 0),
            (-1, 1),
            (0, 1),
            (1, 1),
        ];
        let shown = on_glass(area);
        for (pull_x, pull_y) in pulls {
            let grip = Rect::from_center_size(
                shown.center() + vec2(pull_x as f32 * shown.width(), pull_y as f32 * shown.height()) / 2.0,
                vec2(14.0, 14.0),
            );
            let handle = ui.interact(
                grip,
                ui.scope_id().with(("scan area handle", pull_x, pull_y)),
                Sense::drag(),
            );
            if handle.hovered() || handle.dragged() {
                ui.ctx().set_cursor_icon(match (pull_x, pull_y) {
                    (0, _) => CursorIcon::ResizeVertical,
                    (_, 0) => CursorIcon::ResizeHorizontal,
                    (x, y) if x == y => CursorIcon::ResizeNwSe,
                    _ => CursorIcon::ResizeNeSw,
                });
            }
            if let (true, Some(pointer)) = (handle.dragged(), handle.interact_pointer_pos()) {
                // The pointer on the glass, to a tenth of a millimetre.
                let pointer = (pointer - glass.min) / px_per_mm;
                let (x, y) = (
                    (f64::from(pointer.x) * 10.0).round() / 10.0,
                    (f64::from(pointer.y) * 10.0).round() / 10.0,
                );
                let bed = source.bed();
                let (mut left, mut right) = (area.left(), area.left() + area.width());
                let (mut top, mut bottom) = (area.top(), area.top() + area.height());
                match pull_x {
                    -1 => left = x.clamp(0.0, right - ScanArea::MIN_SIDE),
                    1 => right = x.clamp(left + ScanArea::MIN_SIDE, bed.width),
                    _ => {}
                }
                match pull_y {
                    -1 => top = y.clamp(0.0, bottom - ScanArea::MIN_SIDE),
                    1 => bottom = y.clamp(top + ScanArea::MIN_SIDE, bed.height),
                    _ => {}
                }
                area = ScanArea::clamped(source, left, top, right - left, bottom - top);
            }
        }
        self.settings.area = area;

        // What will not be scanned is dimmed.
        let shown = on_glass(area);
        let dim = Color32::from_black_alpha(140);
        for dimmed in [
            Rect::from_min_max(glass.min, pos2(glass.max.x, shown.min.y)),
            Rect::from_min_max(pos2(glass.min.x, shown.max.y), glass.max),
            Rect::from_min_max(pos2(glass.min.x, shown.min.y), pos2(shown.min.x, shown.max.y)),
            Rect::from_min_max(pos2(shown.max.x, shown.min.y), pos2(glass.max.x, shown.max.y)),
        ] {
            ui.painter().rect_filled(dimmed, 0.0, dim);
        }
        ui.painter()
            .rect_stroke(shown, 0.0, Stroke::new(1.5, Color32::WHITE), StrokeKind::Inside);
        for (pull_x, pull_y) in pulls {
            let grip =
                shown.center() + vec2(pull_x as f32 * shown.width(), pull_y as f32 * shown.height()) / 2.0;
            ui.painter()
                .rect_filled(Rect::from_center_size(grip, vec2(8.0, 8.0)), 1.0, Color32::WHITE);
        }
    }
}

/// A row of the options grid: one of the scanner's options, chosen among all it offers.
fn option_ui<T: VariantArray + Display + PartialEq + Copy>(ui: &mut egui::Ui, name: &str, chosen: &mut T) {
    ui.label(name);
    egui::ComboBox::from_id_salt(name)
        .width(150.0)
        .selected_text(chosen.to_string())
        .show_ui(ui, |ui| {
            for &option in T::VARIANTS {
                ui.selectable_value(chosen, option, option.to_string());
            }
        });
    ui.end_row();
}
