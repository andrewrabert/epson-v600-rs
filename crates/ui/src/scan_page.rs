//! The page a scan is made from: the settings, and the bed with the area to scan drawn on it.

use std::fmt::Display;

use eframe::egui::{
    self, Color32, ColorImage, CursorIcon, Key, PointerButton, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2,
    pos2, vec2,
};
use epson_v600::scanner::{ActivePass, PassStage, PreviewStrip, Rotation, ScanArea, ScanSettings, Source};
use strum::VariantArray;

use crate::appliance::{Appliance, Preview};

const MIN_ZOOM: f32 = 1.0;
const MAX_ZOOM: f32 = 16.0;
const ZOOM_STEP: f32 = 1.25;
const DOUBLE_CLICK_ZOOM: f32 = 2.5;
const FIT_PADDING: f32 = 12.0;

struct StoredPreview {
    area: ScanArea,
    texture: Option<egui::TextureHandle>,
}

struct LivePreviewTexture {
    pass_id: u64,
    width: u32,
    height: u32,
    rows_revealed: u32,
    texture: egui::TextureHandle,
}

#[derive(Clone, Copy)]
enum ZoomAction {
    ZoomIn,
    ZoomOut,
    ResetFit,
}

#[derive(Clone, Copy)]
struct ViewTransform {
    /// Zoom multiplier relative to fitting the active scope inside the viewport (`1.0` = fit).
    zoom: f32,
    /// Pan offset in screen points from the centered fitted scope.
    pan: Vec2,
    /// Scope and rotation rendered in the previous frame, used to reset zoom/pan on changes.
    last_view: Option<(ScanArea, Rotation)>,
}

impl Default for ViewTransform {
    fn default() -> Self {
        Self {
            zoom: MIN_ZOOM,
            pan: Vec2::ZERO,
            last_view: None,
        }
    }
}

impl ViewTransform {
    fn reset(&mut self) {
        self.zoom = MIN_ZOOM;
        self.pan = Vec2::ZERO;
    }

    fn is_transformed(&self) -> bool {
        self.zoom > MIN_ZOOM + 1e-3 || self.pan.length_sq() > 0.25
    }

    fn sync_view(&mut self, scope: ScanArea, rotation: Rotation) {
        if self
            .last_view
            .is_none_or(|(prev_scope, prev_rot)| prev_rot != rotation || !areas_approx_eq(prev_scope, scope))
        {
            self.reset();
            self.last_view = Some((scope, rotation));
        }
    }

    fn zoom_at(&mut self, factor: f32, focus: Pos2, viewport: Rect) {
        if !factor.is_finite() || factor <= 0.0 {
            return;
        }
        let old_zoom = self.zoom;
        let new_zoom = (old_zoom * factor).clamp(MIN_ZOOM, MAX_ZOOM);
        let ratio = new_zoom / old_zoom;
        let focus_rel = focus - viewport.center();
        self.pan = self.pan * ratio + focus_rel * (1.0 - ratio);
        self.zoom = new_zoom;
    }

    fn clamp_pan(&mut self, scope: ScanArea, rotation: Rotation, viewport: Rect) {
        let base_px_per_mm = fit_px_per_mm(scope, rotation, viewport);
        let (view_w, view_h) = oriented_size_mm(scope, rotation);
        let scope_size = vec2(view_w as f32, view_h as f32) * (base_px_per_mm * self.zoom);
        let max_pan_x = ((scope_size.x + 2.0 * FIT_PADDING - viewport.width()) * 0.5).max(0.0);
        let max_pan_y = ((scope_size.y + 2.0 * FIT_PADDING - viewport.height()) * 0.5).max(0.0);
        self.pan.x = self.pan.x.clamp(-max_pan_x, max_pan_x);
        self.pan.y = self.pan.y.clamp(-max_pan_y, max_pan_y);
    }

    fn mapping(&self, scope: ScanArea, rotation: Rotation, viewport: Rect) -> ViewportMapping {
        let px_per_mm = fit_px_per_mm(scope, rotation, viewport) * self.zoom;
        let (view_w, view_h) = oriented_size_mm(scope, rotation);
        let scope_size = vec2(view_w as f32, view_h as f32) * px_per_mm;
        let scope_rect = Rect::from_center_size(viewport.center() + self.pan, scope_size);
        ViewportMapping {
            scope,
            rotation,
            scope_rect,
            px_per_mm,
        }
    }
}

#[derive(Clone, Copy)]
struct ViewportMapping {
    scope: ScanArea,
    rotation: Rotation,
    scope_rect: Rect,
    px_per_mm: f32,
}

impl ViewportMapping {
    /// Maps a point in physical bed coordinates `(bx, by)` (mm) to screen coordinates.
    fn bed_mm_to_screen(&self, bx: f64, by: f64) -> Pos2 {
        let lx = bx - self.scope.left();
        let ly = by - self.scope.top();
        let (sw, sh) = (self.scope.width(), self.scope.height());
        let (vx, vy) = match self.rotation {
            Rotation::Deg0 => (lx, ly),
            Rotation::Deg90 => (sh - ly, lx),
            Rotation::Deg180 => (sw - lx, sh - ly),
            Rotation::Deg270 => (ly, sw - lx),
        };
        self.scope_rect.min + vec2(vx as f32, vy as f32) * self.px_per_mm
    }

    /// Maps an axis-aligned rectangle in physical bed coordinates (mm) to screen coordinates.
    fn bed_rect_to_screen(&self, left: f64, top: f64, right: f64, bottom: f64) -> Rect {
        Rect::from_two_pos(
            self.bed_mm_to_screen(left, top),
            self.bed_mm_to_screen(right, bottom),
        )
    }

    fn area_to_screen(&self, area: ScanArea) -> Rect {
        self.bed_rect_to_screen(
            area.left(),
            area.top(),
            area.left() + area.width(),
            area.top() + area.height(),
        )
    }

    /// Maps a screen coordinate back to physical bed coordinates `(bx, by)` (mm).
    fn screen_to_bed_mm(&self, pos: Pos2) -> (f64, f64) {
        let rel = (pos - self.scope_rect.min) / self.px_per_mm;
        let (vx, vy) = (f64::from(rel.x), f64::from(rel.y));
        let (sw, sh) = (self.scope.width(), self.scope.height());
        let (lx, ly) = match self.rotation {
            Rotation::Deg0 => (vx, vy),
            Rotation::Deg90 => (vy, sh - vx),
            Rotation::Deg180 => (sw - vx, sh - vy),
            Rotation::Deg270 => (sw - vy, vx),
        };
        (self.scope.left() + lx, self.scope.top() + ly)
    }

    /// Converts a screen-space drag delta (points) into a physical bed delta `(dx, dy)` (mm).
    fn screen_delta_to_bed_mm(&self, delta: Vec2) -> (f64, f64) {
        let dv = delta / self.px_per_mm;
        let (dx, dy) = (f64::from(dv.x), f64::from(dv.y));
        match self.rotation {
            Rotation::Deg0 => (dx, dy),
            Rotation::Deg90 => (dy, -dx),
            Rotation::Deg180 => (-dx, -dy),
            Rotation::Deg270 => (-dy, dx),
        }
    }

    /// Maps a screen-space handle pull direction `(pull_x, pull_y)` into which physical bed edges it pulls.
    fn screen_pull_to_bed_pull(&self, pull_x: i32, pull_y: i32) -> (i32, i32) {
        match self.rotation {
            Rotation::Deg0 => (pull_x, pull_y),
            Rotation::Deg90 => (pull_y, -pull_x),
            Rotation::Deg180 => (-pull_x, -pull_y),
            Rotation::Deg270 => (-pull_y, pull_x),
        }
    }
}

fn oriented_size_mm(area: ScanArea, rotation: Rotation) -> (f64, f64) {
    if rotation.swaps_axes() {
        (area.height(), area.width())
    } else {
        (area.width(), area.height())
    }
}

fn fit_px_per_mm(scope: ScanArea, rotation: Rotation, viewport: Rect) -> f32 {
    let inner_w = (viewport.width() - 2.0 * FIT_PADDING).max(1.0);
    let inner_h = (viewport.height() - 2.0 * FIT_PADDING).max(1.0);
    let (view_w, view_h) = oriented_size_mm(scope, rotation);
    (inner_w / view_w.max(ScanArea::MIN_SIDE) as f32).min(inner_h / view_h.max(ScanArea::MIN_SIDE) as f32)
}

fn areas_approx_eq(a: ScanArea, b: ScanArea) -> bool {
    const EPS: f64 = 1e-3;
    a.source() == b.source()
        && (a.left() - b.left()).abs() < EPS
        && (a.top() - b.top()).abs() < EPS
        && (a.width() - b.width()).abs() < EPS
        && (a.height() - b.height()).abs() < EPS
}

fn paint_rotated_texture(
    painter: &egui::Painter,
    texture_id: egui::TextureId,
    rect: Rect,
    uv: Rect,
    rotation: Rotation,
) {
    let (uv_lt, uv_rt, uv_lb, uv_rb) = match rotation {
        Rotation::Deg0 => (uv.left_top(), uv.right_top(), uv.left_bottom(), uv.right_bottom()),
        Rotation::Deg90 => (uv.left_bottom(), uv.left_top(), uv.right_bottom(), uv.right_top()),
        Rotation::Deg180 => (uv.right_bottom(), uv.left_bottom(), uv.right_top(), uv.left_top()),
        Rotation::Deg270 => (uv.right_top(), uv.right_bottom(), uv.left_top(), uv.left_bottom()),
    };
    let mut mesh = egui::Mesh::with_texture(texture_id);
    mesh.indices.extend_from_slice(&[0, 1, 2, 2, 1, 3]);
    mesh.vertices.extend_from_slice(&[
        egui::epaint::Vertex {
            pos: rect.left_top(),
            uv: uv_lt,
            color: Color32::WHITE,
        },
        egui::epaint::Vertex {
            pos: rect.right_top(),
            uv: uv_rt,
            color: Color32::WHITE,
        },
        egui::epaint::Vertex {
            pos: rect.left_bottom(),
            uv: uv_lb,
            color: Color32::WHITE,
        },
        egui::epaint::Vertex {
            pos: rect.right_bottom(),
            uv: uv_rb,
            color: Color32::WHITE,
        },
    ]);
    painter.add(egui::Shape::mesh(mesh));
}

pub struct ScanPage {
    pub settings: ScanSettings,
    /// The appliance's stored preview of the last scanned/previewed area (in bed orientation).
    preview: Option<StoredPreview>,
    preview_seq: u64,
    /// Single GPU texture patched incrementally via `set_partial` as preview strips arrive.
    live_preview: Option<LivePreviewTexture>,
    view: ViewTransform,
}

impl ScanPage {
    pub fn new(settings: ScanSettings) -> Self {
        Self {
            settings,
            preview: None,
            preview_seq: 0,
            live_preview: None,
            view: ViewTransform::default(),
        }
    }

    /// Shows this preview from now on, or the bare bed.
    pub fn show_preview(&mut self, ctx: &egui::Context, preview: Option<Preview>) {
        let old_area = self.preview.as_ref().map(|p| p.area);
        self.preview_seq += 1;
        let new_area = preview.as_ref().map(|p| p.area);
        self.preview = preview.and_then(|preview| {
            let decoded =
                image::load_from_memory_with_format(&preview.jpeg, image::ImageFormat::Jpeg).ok()?;
            let rgb = decoded.to_rgb8();
            let (w, h) = rgb.dimensions();
            if w == 0 || h == 0 {
                return None;
            }
            let image = ColorImage::from_rgb([w as usize, h as usize], rgb.as_raw());
            let texture = ctx.load_texture(
                format!("bed-preview-{}", self.preview_seq),
                image,
                egui::TextureOptions::LINEAR,
            );
            Some(StoredPreview {
                area: preview.area,
                texture: Some(texture),
            })
        });
        if old_area != new_area {
            self.view.reset();
            self.view.last_view = None;
        }
    }

    /// Decodes an incremental JPEG strip and uploads only its rows into the live GPU texture.
    pub fn apply_preview_strip(&mut self, ctx: &egui::Context, strip: &PreviewStrip) {
        let Ok(decoded) = image::load_from_memory_with_format(&strip.jpeg, image::ImageFormat::Jpeg) else {
            return;
        };
        let rgb = decoded.to_rgb8();
        let (strip_w, strip_h) = rgb.dimensions();
        if strip_w == 0 || strip_h == 0 || strip.y >= strip.total_height {
            return;
        }

        let needs_alloc = self.live_preview.as_ref().is_none_or(|lp| {
            lp.pass_id != strip.pass_id || lp.width != strip.total_width || lp.height != strip.total_height
        });
        if needs_alloc {
            let blank = ColorImage::filled(
                [strip.total_width as usize, strip.total_height as usize],
                Color32::TRANSPARENT,
            );
            let texture = ctx.load_texture(
                format!("live-preview-{}", strip.pass_id),
                blank,
                egui::TextureOptions::LINEAR,
            );
            self.live_preview = Some(LivePreviewTexture {
                pass_id: strip.pass_id,
                width: strip.total_width,
                height: strip.total_height,
                rows_revealed: 0,
                texture,
            });
        }

        if let Some(live) = &mut self.live_preview {
            let usable_w = strip_w.min(live.width);
            let usable_h = strip_h.min(live.height - strip.y);
            if usable_w == 0 || usable_h == 0 {
                return;
            }
            let image = if usable_w == strip_w && usable_h == strip_h {
                ColorImage::from_rgb([usable_w as usize, usable_h as usize], rgb.as_raw())
            } else {
                let mut cropped = Vec::with_capacity((usable_w * usable_h * 3) as usize);
                let src_stride = (strip_w * 3) as usize;
                let copy_stride = (usable_w * 3) as usize;
                let raw = rgb.as_raw();
                for row in 0..(usable_h as usize) {
                    let off = row * src_stride;
                    cropped.extend_from_slice(&raw[off..off + copy_stride]);
                }
                ColorImage::from_rgb([usable_w as usize, usable_h as usize], &cropped)
            };
            live.texture
                .set_partial([0, strip.y as usize], image, egui::TextureOptions::LINEAR);
            live.rows_revealed = live.rows_revealed.max(strip.y + usable_h);
        }
    }

    /// Releases the live progressive preview texture once a pass ends.
    pub fn clear_live_preview(&mut self) {
        self.live_preview = None;
    }

    /// The physical bed region visible in the viewport:
    /// - while a pass is running, only the active pass's area (out-of-scope area is hidden);
    /// - while idle, the stored preview's area when it contains the current selection (so a
    ///   cropped preview fills the viewport without out-of-scope padding);
    /// - otherwise the full bed of the selected source.
    fn viewport_scope(&self, active_pass: Option<&ActivePass>) -> ScanArea {
        if let Some(active) = active_pass {
            return active.area;
        }
        let area = self.settings.area;
        if let Some(preview) = &self.preview
            && preview.area.contains(area)
        {
            return preview.area;
        }
        ScanArea::whole(area.source())
    }

    fn active_rotation(&self, active_pass: Option<&ActivePass>) -> Rotation {
        active_pass.map_or(self.settings.rotation, |p| p.rotation)
    }

    fn reset_crop(&mut self) {
        let source = self.settings.area.source();
        self.settings.area = ScanArea::whole(source);
        self.view.reset();
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, appliance: &mut Appliance, active_pass: Option<&ActivePass>) {
        egui::Panel::left("scan settings")
            .resizable(false)
            .show(ui, |ui| {
                ui.add_space(8.0);
                self.settings_ui(ui, appliance, active_pass);
            });
        egui::CentralPanel::default().show(ui, |ui| {
            let zoom_action = self.toolbar_ui(ui, active_pass);
            ui.separator();
            let scope = self.viewport_scope(active_pass);
            let rotation = self.active_rotation(active_pass);
            self.view.sync_view(scope, rotation);
            self.bed_ui(ui, scope, rotation, active_pass, zoom_action);
        });
    }

    fn settings_ui(
        &mut self,
        ui: &mut egui::Ui,
        appliance: &mut Appliance,
        active_pass: Option<&ActivePass>,
    ) {
        let busy = active_pass.is_some();
        let mut reset_crop = false;
        let area = self.settings.area;
        let mut source = area.source();
        let (mut left, mut top, mut width, mut height) =
            (area.left(), area.top(), area.width(), area.height());

        ui.add_enabled_ui(!busy, |ui| {
            egui::Grid::new("scan options").num_columns(2).show(ui, |ui| {
                option_ui(ui, "Source", &mut source);
                option_ui(ui, "Color Correction", &mut self.settings.color_correction);
                option_ui(ui, "Color Space", &mut self.settings.color_space);
                option_ui(ui, "Gamma Correction", &mut self.settings.gamma_correction);
                option_ui(ui, "Depth", &mut self.settings.depth);
                option_ui(ui, "Resolution", &mut self.settings.resolution);
                option_ui(ui, "Mode", &mut self.settings.mode);
                option_ui(ui, "Format", &mut self.settings.format);
                option_ui(ui, "Rotation", &mut self.settings.rotation);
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
            if source != area.source() {
                self.settings.area = if area.is_whole() {
                    ScanArea::whole(source)
                } else {
                    ScanArea::clamped(source, left, top, width, height)
                };
            } else if (left, top, width, height) != (area.left(), area.top(), area.width(), area.height()) {
                self.settings.area = ScanArea::clamped(source, left, top, width, height);
            }
            ui.horizontal(|ui| {
                ui.menu_button("Paper", |ui| {
                    if ui.button("Maximum").clicked() {
                        reset_crop = true;
                    }
                    for paper in source.bed().papers() {
                        if ui.button(paper.name).clicked() {
                            self.settings.area =
                                ScanArea::clamped(source, left, top, paper.width, paper.height);
                        }
                    }
                });
                let cropped = !self.settings.area.is_whole();
                if ui
                    .add_enabled(cropped, egui::Button::new("Reset crop"))
                    .on_hover_text("Reset scan area to the full bed")
                    .clicked()
                {
                    reset_crop = true;
                }
            });
        });

        if reset_crop {
            self.reset_crop();
        }

        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!busy, egui::Button::new("Clear"))
                .on_hover_text("Clear preview and reset scan area")
                .clicked()
            {
                self.reset_crop();
                appliance.clear_preview();
            }
            if ui.add_enabled(!busy, egui::Button::new("Preview")).clicked() {
                appliance.preview(&self.settings);
            }
            if ui.add_enabled(!busy, egui::Button::new("Scan")).clicked() {
                appliance.scan(&self.settings);
            }
        });
    }

    fn toolbar_ui(&mut self, ui: &mut egui::Ui, active_pass: Option<&ActivePass>) -> Option<ZoomAction> {
        let busy = active_pass.is_some();
        let displayed = active_pass.map_or(self.settings.area, |p| p.area);
        let rotation = self.active_rotation(active_pass);
        let (view_w, view_h) = oriented_size_mm(displayed, rotation);
        let cropped = !displayed.is_whole();
        let compact = ui.available_width() < 560.0;
        let mut action = None;

        ui.horizontal(|ui| {
            if cropped {
                let dims = format!("{view_w:.1} × {view_h:.1} mm");
                let label = if compact { dims } else { format!("Cropped: {dims}") };
                ui.strong(label);

                let reset_btn = egui::Button::new(egui::RichText::new("Reset crop").color(Color32::WHITE))
                    .fill(Color32::from_rgb(25, 118, 210));
                if ui
                    .add_enabled(!busy, reset_btn)
                    .on_hover_text("Reset scan area to the full bed")
                    .clicked()
                {
                    self.reset_crop();
                }
            } else {
                let label = match displayed.source() {
                    Source::Flatbed => {
                        if compact {
                            "Full bed".to_owned()
                        } else {
                            format!("Full bed ({view_w:.1} × {view_h:.1} mm)")
                        }
                    }
                    Source::TransparencyUnit => {
                        if compact {
                            "Full TPU".to_owned()
                        } else {
                            format!("Full Transparency Unit ({view_w:.1} × {view_h:.1} mm)")
                        }
                    }
                };
                ui.weak(label);
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(self.view.is_transformed(), egui::Button::new("Fit"))
                    .on_hover_text("Reset zoom to fit view")
                    .clicked()
                {
                    action = Some(ZoomAction::ResetFit);
                }
                if ui
                    .add_enabled(self.view.zoom < MAX_ZOOM - 1e-3, egui::Button::new("+"))
                    .on_hover_text("Zoom in (scroll wheel)")
                    .clicked()
                {
                    action = Some(ZoomAction::ZoomIn);
                }
                let zoom_pct = (self.view.zoom * 100.0).round() as u32;
                if ui
                    .add(egui::Button::new(format!("{zoom_pct}%")).min_size(vec2(48.0, 0.0)))
                    .on_hover_text("Click to fit")
                    .clicked()
                {
                    action = Some(ZoomAction::ResetFit);
                }
                if ui
                    .add_enabled(self.view.zoom > MIN_ZOOM + 1e-3, egui::Button::new("−"))
                    .on_hover_text("Zoom out (scroll wheel)")
                    .clicked()
                {
                    action = Some(ZoomAction::ZoomOut);
                }

                ui.separator();

                if ui
                    .add_enabled(!busy, egui::Button::new("↻"))
                    .on_hover_text("Rotate 90° clockwise")
                    .clicked()
                {
                    self.settings.rotation = self.settings.rotation.cw();
                }
                if ui
                    .add_enabled(
                        !busy && rotation != Rotation::Deg0,
                        egui::Button::new(rotation.to_string()).min_size(vec2(40.0, 0.0)),
                    )
                    .on_hover_text("Click to reset rotation to 0°")
                    .clicked()
                {
                    self.settings.rotation = Rotation::Deg0;
                }
                if ui
                    .add_enabled(!busy, egui::Button::new("↺"))
                    .on_hover_text("Rotate 90° counter-clockwise")
                    .clicked()
                {
                    self.settings.rotation = self.settings.rotation.ccw();
                }
            });
        });

        action
    }

    /// Draws the active viewport scope (either the cropped pass/preview region or the full bed)
    /// rotated by `rotation`, with zoom/pan controls and interactive crop handles.
    fn bed_ui(
        &mut self,
        ui: &mut egui::Ui,
        scope: ScanArea,
        rotation: Rotation,
        active_pass: Option<&ActivePass>,
        zoom_action: Option<ZoomAction>,
    ) {
        let viewport = ui.available_rect_before_wrap();
        if !viewport.is_positive() {
            return;
        }
        let viewport_response = ui.allocate_rect(viewport, Sense::click_and_drag());

        match zoom_action {
            Some(ZoomAction::ZoomIn) => self.view.zoom_at(ZOOM_STEP, viewport.center(), viewport),
            Some(ZoomAction::ZoomOut) => self.view.zoom_at(1.0 / ZOOM_STEP, viewport.center(), viewport),
            Some(ZoomAction::ResetFit) => self.view.reset(),
            None => {}
        }

        if ui.rect_contains_pointer(viewport) {
            let (multi_touch, zoom_delta, scroll_delta, hover_pos) = ui.input(|i| {
                (
                    i.multi_touch(),
                    i.zoom_delta(),
                    i.smooth_scroll_delta(),
                    i.pointer.hover_pos(),
                )
            });
            if let Some(touch) = multi_touch {
                if (touch.zoom_delta - 1.0).abs() > 1e-4 {
                    self.view.zoom_at(touch.zoom_delta, touch.center_pos, viewport);
                }
                if self.view.zoom > MIN_ZOOM {
                    self.view.pan += touch.translation_delta;
                }
            } else if (zoom_delta - 1.0).abs() > 1e-4 {
                let focus = hover_pos.unwrap_or_else(|| viewport.center());
                self.view.zoom_at(zoom_delta, focus, viewport);
            } else if scroll_delta.y.abs() > 0.0 {
                let factor = (scroll_delta.y * 0.003).exp();
                let focus = hover_pos.unwrap_or_else(|| viewport.center());
                self.view.zoom_at(factor, focus, viewport);
            }
        }

        self.view.clamp_pan(scope, rotation, viewport);
        let mut mapping = self.view.mapping(scope, rotation, viewport);

        if let Some(active) = active_pass {
            if self.view.zoom > MIN_ZOOM && viewport_response.dragged() {
                self.view.pan += viewport_response.drag_delta();
                self.view.clamp_pan(scope, rotation, viewport);
                mapping = self.view.mapping(scope, rotation, viewport);
                ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
            } else if self.view.zoom > MIN_ZOOM && viewport_response.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Grab);
            }
            if viewport_response.double_clicked() {
                let focus = viewport_response
                    .interact_pointer_pos()
                    .unwrap_or_else(|| viewport.center());
                if self.view.is_transformed() {
                    self.view.reset();
                } else {
                    self.view.zoom_at(DOUBLE_CLICK_ZOOM, focus, viewport);
                }
                self.view.clamp_pan(scope, rotation, viewport);
                mapping = self.view.mapping(scope, rotation, viewport);
            }

            let canvas_painter = ui.painter().with_clip_rect(viewport);
            canvas_painter.rect_filled(viewport, 0.0, ui.visuals().extreme_bg_color);
            canvas_painter.rect_filled(mapping.scope_rect, 0.0, Color32::from_gray(48));
            self.paint_stored_preview(ui, viewport, mapping, scope);

            let shown = mapping.area_to_screen(active.area);
            let live = self.live_preview.as_ref().filter(|lp| lp.pass_id == active.id);
            let revealed_fraction = live
                .map(|lp| (lp.rows_revealed as f32 / lp.height.max(1) as f32).clamp(0.0, 1.0))
                .unwrap_or(0.0);

            if let Some(live) = live
                && revealed_fraction > 0.0
            {
                let revealed_bottom = active.area.top() + active.area.height() * f64::from(revealed_fraction);
                let revealed = mapping.bed_rect_to_screen(
                    active.area.left(),
                    active.area.top(),
                    active.area.left() + active.area.width(),
                    revealed_bottom,
                );
                let uv = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, revealed_fraction));
                paint_rotated_texture(&canvas_painter, live.texture.id(), revealed, uv, rotation);
            }

            // Lightly shade the portion of the active area not yet scanned and draw the scan-head line.
            let head_fraction = match active.stage {
                PassStage::Saving => 1.0,
                _ => active.progress().max(revealed_fraction).clamp(0.0, 1.0),
            };
            let head_bed_y = active.area.top() + active.area.height() * f64::from(head_fraction);
            if head_fraction < 1.0 {
                let unscanned = mapping.bed_rect_to_screen(
                    active.area.left(),
                    head_bed_y,
                    active.area.left() + active.area.width(),
                    active.area.top() + active.area.height(),
                );
                canvas_painter.rect_filled(unscanned, 0.0, Color32::from_black_alpha(80));
            }
            let accent = if active.stage == PassStage::Cancelling {
                Color32::from_rgb(245, 166, 35)
            } else {
                Color32::from_rgb(66, 165, 245)
            };
            if head_fraction > 0.0 && head_fraction < 1.0 {
                let head_a = mapping.bed_mm_to_screen(active.area.left(), head_bed_y);
                let head_b = mapping.bed_mm_to_screen(active.area.left() + active.area.width(), head_bed_y);
                canvas_painter.line_segment([head_a, head_b], Stroke::new(2.0, accent));
            }
            canvas_painter.rect_stroke(shown, 0.0, Stroke::new(1.5, accent), StrokeKind::Inside);
            return;
        }

        let mut area = self.settings.area;
        let source = area.source();
        let can_pan = self.view.zoom > MIN_ZOOM;
        let space_pan =
            can_pan && !ui.ctx().egui_wants_keyboard_input() && ui.input(|i| i.key_down(Key::Space));
        let aux_pan = can_pan
            && ui.input(|i| {
                !i.pointer.primary_down() && (i.pointer.middle_down() || i.pointer.secondary_down())
            });
        let force_pan = space_pan || aux_pan;

        // A handle on each screen edge and corner: which way it pulls on screen.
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

        let mut handle_or_area_active = false;
        if !force_pan {
            let shown = mapping.area_to_screen(area);
            let area_fills_scope = area.contains(scope);

            if !area_fills_scope {
                let clipped_shown = shown.intersect(viewport);
                if clipped_shown.is_positive() {
                    let middle = ui.interact(clipped_shown, ui.scope_id().with("scan area"), Sense::drag());
                    if middle.hovered() || middle.dragged_by(PointerButton::Primary) {
                        ui.ctx().set_cursor_icon(CursorIcon::Move);
                        handle_or_area_active = true;
                    }
                    if middle.dragged_by(PointerButton::Primary) {
                        let (dx, dy) = mapping.screen_delta_to_bed_mm(middle.drag_delta());
                        let max_left = (scope.left() + scope.width() - area.width()).max(scope.left());
                        let max_top = (scope.top() + scope.height() - area.height()).max(scope.top());
                        let left = (area.left() + dx).clamp(scope.left(), max_left);
                        let top = (area.top() + dy).clamp(scope.top(), max_top);
                        area = ScanArea::clamped(source, left, top, area.width(), area.height());
                    }
                }
            }

            let scope_left = scope.left();
            let scope_top = scope.top();
            let scope_right = scope.left() + scope.width();
            let scope_bottom = scope.top() + scope.height();

            for (pull_x, pull_y) in pulls {
                let grip = Rect::from_center_size(
                    shown.center()
                        + vec2(pull_x as f32 * shown.width(), pull_y as f32 * shown.height()) / 2.0,
                    vec2(14.0, 14.0),
                );
                let clipped_grip = grip.intersect(viewport);
                if !clipped_grip.is_positive() {
                    continue;
                }
                let handle = ui.interact(
                    clipped_grip,
                    ui.scope_id().with(("scan area handle", pull_x, pull_y)),
                    Sense::drag(),
                );
                if handle.hovered() || handle.dragged_by(PointerButton::Primary) {
                    handle_or_area_active = true;
                    ui.ctx().set_cursor_icon(match (pull_x, pull_y) {
                        (0, _) => CursorIcon::ResizeVertical,
                        (_, 0) => CursorIcon::ResizeHorizontal,
                        (x, y) if x == y => CursorIcon::ResizeNwSe,
                        _ => CursorIcon::ResizeNeSw,
                    });
                }
                if let (true, Some(pointer)) = (
                    handle.dragged_by(PointerButton::Primary),
                    handle.interact_pointer_pos(),
                ) {
                    // The pointer in bed coordinates, snapped to a tenth of a millimetre.
                    let (px, py) = mapping.screen_to_bed_mm(pointer);
                    let x = (px * 10.0).round() / 10.0;
                    let y = (py * 10.0).round() / 10.0;
                    let (bed_pull_x, bed_pull_y) = mapping.screen_pull_to_bed_pull(pull_x, pull_y);
                    let (mut left, mut right) = (area.left(), area.left() + area.width());
                    let (mut top, mut bottom) = (area.top(), area.top() + area.height());
                    match bed_pull_x {
                        -1 => left = x.clamp(scope_left, right - ScanArea::MIN_SIDE),
                        1 => right = x.clamp(left + ScanArea::MIN_SIDE, scope_right),
                        _ => {}
                    }
                    match bed_pull_y {
                        -1 => top = y.clamp(scope_top, bottom - ScanArea::MIN_SIDE),
                        1 => bottom = y.clamp(top + ScanArea::MIN_SIDE, scope_bottom),
                        _ => {}
                    }
                    area = ScanArea::clamped(source, left, top, right - left, bottom - top);
                }
            }
        }
        self.settings.area = area;

        if can_pan && !handle_or_area_active {
            let panning = if force_pan {
                viewport_response.dragged()
            } else {
                viewport_response.dragged_by(PointerButton::Primary)
                    || viewport_response.dragged_by(PointerButton::Middle)
                    || viewport_response.dragged_by(PointerButton::Secondary)
            };
            if panning {
                self.view.pan += viewport_response.drag_delta();
                self.view.clamp_pan(scope, rotation, viewport);
                mapping = self.view.mapping(scope, rotation, viewport);
                ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
            } else if viewport_response.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Grab);
            }
        }

        if !handle_or_area_active && viewport_response.double_clicked() {
            let focus = viewport_response
                .interact_pointer_pos()
                .unwrap_or_else(|| viewport.center());
            if self.view.is_transformed() {
                self.view.reset();
            } else {
                self.view.zoom_at(DOUBLE_CLICK_ZOOM, focus, viewport);
            }
            self.view.clamp_pan(scope, rotation, viewport);
            mapping = self.view.mapping(scope, rotation, viewport);
        }

        // Paint backdrop, stored preview, dimmed outside-crop area, outline, and handles
        // using the final pan/zoom mapping so image and overlay stay locked together.
        let canvas_painter = ui.painter().with_clip_rect(viewport);
        canvas_painter.rect_filled(viewport, 0.0, ui.visuals().extreme_bg_color);
        canvas_painter.rect_filled(mapping.scope_rect, 0.0, Color32::from_gray(48));
        self.paint_stored_preview(ui, viewport, mapping, scope);

        // What lies inside the visible scope but outside the selected scan area is dimmed.
        let shown = mapping.area_to_screen(area);
        let dim = Color32::from_black_alpha(140);
        for dimmed in [
            Rect::from_min_max(
                mapping.scope_rect.min,
                pos2(mapping.scope_rect.max.x, shown.min.y),
            ),
            Rect::from_min_max(
                pos2(mapping.scope_rect.min.x, shown.max.y),
                mapping.scope_rect.max,
            ),
            Rect::from_min_max(
                pos2(mapping.scope_rect.min.x, shown.min.y),
                pos2(shown.min.x, shown.max.y),
            ),
            Rect::from_min_max(
                pos2(shown.max.x, shown.min.y),
                pos2(mapping.scope_rect.max.x, shown.max.y),
            ),
        ] {
            if dimmed.is_positive() {
                canvas_painter.rect_filled(dimmed, 0.0, dim);
            }
        }
        canvas_painter.rect_stroke(shown, 0.0, Stroke::new(1.5, Color32::WHITE), StrokeKind::Inside);
        for (pull_x, pull_y) in pulls {
            let grip =
                shown.center() + vec2(pull_x as f32 * shown.width(), pull_y as f32 * shown.height()) / 2.0;
            let handle_rect = Rect::from_center_size(grip, vec2(8.0, 8.0));
            canvas_painter.rect_filled(handle_rect, 1.0, Color32::WHITE);
            canvas_painter.rect_stroke(
                handle_rect,
                1.0,
                Stroke::new(1.0, Color32::from_black_alpha(180)),
                StrokeKind::Outside,
            );
        }
    }

    /// Paints the stored preview rotated and clipped strictly to `scope_rect` within `viewport`
    /// so out-of-scope parts of an earlier full-bed preview never appear around a cropped pass.
    fn paint_stored_preview(
        &self,
        ui: &mut egui::Ui,
        viewport: Rect,
        mapping: ViewportMapping,
        scope: ScanArea,
    ) {
        if let Some(preview) = &self.preview
            && preview.area.source() == scope.source()
            && let Some(texture) = &preview.texture
        {
            let preview_rect = mapping.area_to_screen(preview.area);
            let scope_clip = viewport.intersect(mapping.scope_rect);
            if scope_clip.is_positive() {
                let painter = ui.painter().with_clip_rect(scope_clip);
                let full_uv = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
                paint_rotated_texture(&painter, texture.id(), preview_rect, full_uv, mapping.rotation);
            }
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

#[cfg(test)]
mod tests {
    use super::*;
    use epson_v600::scanner::PassKind;

    fn page_with_preview(settings_area: ScanArea, preview_area: Option<ScanArea>) -> ScanPage {
        let mut page = ScanPage::new(ScanSettings {
            area: settings_area,
            ..ScanSettings::default()
        });
        page.preview = preview_area.map(|area| StoredPreview { area, texture: None });
        page
    }

    #[test]
    fn scope_hides_out_of_scope_area_during_active_cropped_pass() {
        let full = ScanArea::whole(Source::Flatbed);
        let crop = ScanArea::clamped(Source::Flatbed, 40.0, 60.0, 100.0, 150.0);
        let page = page_with_preview(crop, Some(full));
        let active = ActivePass {
            id: 1,
            kind: PassKind::Scan,
            area: crop,
            rotation: Rotation::Deg90,
            stage: PassStage::Scanning,
            lines_done: 10,
            total_lines: 100,
            preview_width: 400,
            preview_height: 600,
        };
        assert_eq!(page.viewport_scope(Some(&active)), crop);
        assert_eq!(page.active_rotation(Some(&active)), Rotation::Deg90);
    }

    #[test]
    fn scope_frames_cropped_preview_and_expands_on_reset() {
        let full = ScanArea::whole(Source::Flatbed);
        let crop = ScanArea::clamped(Source::Flatbed, 40.0, 60.0, 100.0, 150.0);
        let inner = ScanArea::clamped(Source::Flatbed, 50.0, 70.0, 50.0, 80.0);

        // Cropped preview stays framed to the cropped region.
        let mut page = page_with_preview(crop, Some(crop));
        assert_eq!(page.viewport_scope(None), crop);

        // Refining the crop inside the cropped preview keeps the cropped scope.
        page.settings.area = inner;
        assert_eq!(page.viewport_scope(None), crop);

        // Resetting the crop immediately restores the full bed scope.
        page.reset_crop();
        assert_eq!(page.settings.area, full);
        assert_eq!(page.viewport_scope(None), full);
    }

    #[test]
    fn scope_uses_tpu_bed_when_tpu_selected_without_tpu_preview() {
        let fbf_full = ScanArea::whole(Source::Flatbed);
        let tpu_full = ScanArea::whole(Source::TransparencyUnit);
        let page = page_with_preview(tpu_full, Some(fbf_full));
        assert_eq!(page.viewport_scope(None), tpu_full);
    }

    #[test]
    fn zoom_at_keeps_focal_point_stationary_and_clamps_pan() {
        let viewport = Rect::from_min_size(pos2(200.0, 40.0), vec2(800.0, 600.0));
        let scope = ScanArea::clamped(Source::Flatbed, 40.0, 60.0, 100.0, 150.0);
        let focus = pos2(680.0, 260.0);

        for &rotation in Rotation::VARIANTS {
            let mut view = ViewTransform::default();
            let before = view.mapping(scope, rotation, viewport).screen_to_bed_mm(focus);

            view.zoom_at(2.5, focus, viewport);
            let after = view.mapping(scope, rotation, viewport).screen_to_bed_mm(focus);
            assert!((before.0 - after.0).abs() < 1e-3);
            assert!((before.1 - after.1).abs() < 1e-3);

            // At 1.0x fit zoom, pan is always clamped back to zero.
            view.zoom_at(0.1, focus, viewport);
            assert_eq!(view.zoom, MIN_ZOOM);
            view.clamp_pan(scope, rotation, viewport);
            assert_eq!(view.pan, Vec2::ZERO);
        }
    }

    #[test]
    fn cropped_area_renders_larger_than_on_full_bed() {
        let viewport = Rect::from_min_size(pos2(0.0, 0.0), vec2(800.0, 600.0));
        let full = ScanArea::whole(Source::Flatbed);
        let crop = ScanArea::clamped(Source::Flatbed, 40.0, 60.0, 36.0, 24.0);
        let view = ViewTransform::default();

        let on_full = view.mapping(full, Rotation::Deg0, viewport).area_to_screen(crop);
        let on_crop = view.mapping(crop, Rotation::Deg0, viewport).area_to_screen(crop);

        assert!(on_crop.width() > on_full.width() * 5.0);
        assert!(on_crop.height() > on_full.height() * 5.0);
    }

    #[test]
    fn rotated_mapping_roundtrips_corners_deltas_and_handles() {
        let viewport = Rect::from_min_size(pos2(100.0, 50.0), vec2(900.0, 600.0));
        let scope = ScanArea::clamped(Source::Flatbed, 20.0, 30.0, 100.0, 160.0);
        let view = ViewTransform::default();

        for &rotation in Rotation::VARIANTS {
            let m = view.mapping(scope, rotation, viewport);

            // Roundtrip bed -> screen -> bed for an interior point.
            let pt = (55.0, 110.0);
            let screen = m.bed_mm_to_screen(pt.0, pt.1);
            let back = m.screen_to_bed_mm(screen);
            assert!((back.0 - pt.0).abs() < 1e-3);
            assert!((back.1 - pt.1).abs() < 1e-3);

            // Verify screen_delta_to_bed_mm matches finite difference of screen_to_bed_mm.
            let delta = vec2(24.0, -16.0);
            let (dx, dy) = m.screen_delta_to_bed_mm(delta);
            let shifted = m.screen_to_bed_mm(screen + delta);
            assert!(((shifted.0 - pt.0) - dx).abs() < 1e-3);
            assert!(((shifted.1 - pt.1) - dy).abs() < 1e-3);

            // Verify each screen edge pull moves the bed edge lying on that screen side.
            for (pull_x, pull_y) in [(-1, 0), (1, 0), (0, -1), (0, 1)] {
                let (bx, by) = m.screen_pull_to_bed_pull(pull_x, pull_y);
                let edge_screen = m.scope_rect.center()
                    + vec2(
                        pull_x as f32 * m.scope_rect.width() * 0.5,
                        pull_y as f32 * m.scope_rect.height() * 0.5,
                    );
                let (edge_x, edge_y) = m.screen_to_bed_mm(edge_screen);
                match bx {
                    -1 => assert!((edge_x - scope.left()).abs() < 1e-3),
                    1 => assert!((edge_x - (scope.left() + scope.width())).abs() < 1e-3),
                    _ => {}
                }
                match by {
                    -1 => assert!((edge_y - scope.top()).abs() < 1e-3),
                    1 => assert!((edge_y - (scope.top() + scope.height())).abs() < 1e-3),
                    _ => {}
                }
            }
        }

        // Bed top-left moves clockwise: LT (0°) -> RT (90°) -> RB (180°) -> LB (270°).
        let tl_0 = view
            .mapping(scope, Rotation::Deg0, viewport)
            .bed_mm_to_screen(scope.left(), scope.top());
        let tl_90 = view
            .mapping(scope, Rotation::Deg90, viewport)
            .bed_mm_to_screen(scope.left(), scope.top());
        let tl_180 = view
            .mapping(scope, Rotation::Deg180, viewport)
            .bed_mm_to_screen(scope.left(), scope.top());
        let tl_270 = view
            .mapping(scope, Rotation::Deg270, viewport)
            .bed_mm_to_screen(scope.left(), scope.top());

        assert!(
            (tl_0
                - view
                    .mapping(scope, Rotation::Deg0, viewport)
                    .scope_rect
                    .left_top())
            .length()
                < 1e-2
        );
        assert!(
            (tl_90
                - view
                    .mapping(scope, Rotation::Deg90, viewport)
                    .scope_rect
                    .right_top())
            .length()
                < 1e-2
        );
        assert!(
            (tl_180
                - view
                    .mapping(scope, Rotation::Deg180, viewport)
                    .scope_rect
                    .right_bottom())
            .length()
                < 1e-2
        );
        assert!(
            (tl_270
                - view
                    .mapping(scope, Rotation::Deg270, viewport)
                    .scope_rect
                    .left_bottom())
            .length()
                < 1e-2
        );
    }
}
