//! The page a scan is made from: the settings, and the bed with one or more crop areas drawn on it.

use std::collections::HashMap;
use std::fmt::Display;

use eframe::egui::{
    self, Align2, Color32, ColorImage, CursorIcon, FontId, Key, PointerButton, Pos2, Rect, Sense, Stroke,
    StrokeKind, Vec2, pos2, vec2,
};
use epson_v600::hardware::HardwareCapabilities;
use epson_v600::scanner::{
    ActivePass, AdvancedScanOptions, Crop, Crops, ExposureSnapshot, FbfLampMode, HwGammaMode, LampPowerPct,
    PassStage, PreviewInfo, PreviewStrip, Resolution, Rotation, ScanArea, ScanSettings, Source, TpuMode,
};
use strum::VariantArray;

use crate::appliance::{Appliance, Preview};

const MIN_ZOOM: f32 = 1.0;
const MAX_ZOOM: f32 = 64.0;
const ZOOM_STEP: f32 = 1.25;
const DOUBLE_CLICK_ZOOM: f32 = 2.5;
const FIT_PADDING: f32 = 12.0;

const CROP_COLORS: &[Color32] = &[
    Color32::from_rgb(66, 165, 245),  // Blue
    Color32::from_rgb(102, 187, 106), // Green
    Color32::from_rgb(255, 167, 38),  // Amber
    Color32::from_rgb(171, 71, 188),  // Purple
    Color32::from_rgb(239, 83, 80),   // Coral
    Color32::from_rgb(38, 166, 154),  // Teal
];

fn crop_color(index: usize) -> Color32 {
    CROP_COLORS[index % CROP_COLORS.len()]
}

struct StoredPreview {
    id: u64,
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
    /// Zoom multiplier relative to fitting the full bed inside the viewport (`1.0` = full bed fit).
    zoom: f32,
    /// Pan offset in screen points from the centered fitted bed.
    pan: Vec2,
    /// Source and rotation rendered in the previous frame, used to adapt zoom/pan on changes.
    last_view: Option<(Source, Rotation)>,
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

    fn sync_view(&mut self, bed: ScanArea, rotation: Rotation, focus_area: ScanArea, viewport: Rect) {
        match self.last_view {
            None => {
                self.last_view = Some((bed.source(), rotation));
            }
            Some((prev_source, _)) if prev_source != bed.source() => {
                self.reset();
                self.last_view = Some((bed.source(), rotation));
            }
            Some((_, prev_rot)) if prev_rot != rotation => {
                if self.is_transformed() && !focus_area.is_whole() {
                    self.zoom_to_area(focus_area, bed, rotation, viewport);
                } else {
                    self.reset();
                }
                self.last_view = Some((bed.source(), rotation));
            }
            Some(_) => {}
        }
    }

    /// Zooms and pans the full-bed canvas so `target` fits cleanly inside `viewport`
    /// while still allowing the user to zoom back out to the full bed (`zoom = 1.0`).
    fn zoom_to_area(&mut self, target: ScanArea, bed: ScanArea, rotation: Rotation, viewport: Rect) {
        if target.is_whole() {
            self.reset();
            return;
        }
        let base_px_per_mm = fit_px_per_mm(bed, rotation, viewport);
        let target_px_per_mm = fit_px_per_mm(target, rotation, viewport);
        let desired_zoom = (target_px_per_mm / base_px_per_mm).clamp(MIN_ZOOM, MAX_ZOOM);
        self.zoom = desired_zoom;
        self.pan = Vec2::ZERO;
        let unpanned = self.mapping(bed, rotation, viewport);
        let target_center = unpanned.area_to_screen(target).center();
        self.pan = viewport.center() - target_center;
        self.clamp_pan(bed, rotation, viewport);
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

    fn clamp_pan(&mut self, bed: ScanArea, rotation: Rotation, viewport: Rect) {
        let base_px_per_mm = fit_px_per_mm(bed, rotation, viewport);
        let (view_w, view_h) = oriented_size_mm(bed, rotation);
        let scope_size = vec2(view_w as f32, view_h as f32) * (base_px_per_mm * self.zoom);
        let max_pan_x = ((scope_size.x + 2.0 * FIT_PADDING - viewport.width()) * 0.5).max(0.0);
        let max_pan_y = ((scope_size.y + 2.0 * FIT_PADDING - viewport.height()) * 0.5).max(0.0);
        self.pan.x = self.pan.x.clamp(-max_pan_x, max_pan_x);
        self.pan.y = self.pan.y.clamp(-max_pan_y, max_pan_y);
    }

    fn mapping(&self, bed: ScanArea, rotation: Rotation, viewport: Rect) -> ViewportMapping {
        let px_per_mm = fit_px_per_mm(bed, rotation, viewport) * self.zoom;
        let (view_w, view_h) = oriented_size_mm(bed, rotation);
        let scope_size = vec2(view_w as f32, view_h as f32) * px_per_mm;
        let scope_rect = Rect::from_center_size(viewport.center() + self.pan, scope_size);
        ViewportMapping {
            scope: bed,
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

    /// Screen segment of the edge of `area` that becomes the top of the image after `crop_rotation`.
    fn crop_top_edge_screen(&self, area: ScanArea, crop_rotation: Rotation) -> [Pos2; 2] {
        let (l, t, r, b) = (
            area.left(),
            area.top(),
            area.left() + area.width(),
            area.top() + area.height(),
        );
        let ((x0, y0), (x1, y1)) = match crop_rotation {
            Rotation::Deg0 => ((l, t), (r, t)),
            Rotation::Deg90 => ((l, t), (l, b)),
            Rotation::Deg180 => ((l, b), (r, b)),
            Rotation::Deg270 => ((r, t), (r, b)),
        };
        [self.bed_mm_to_screen(x0, y0), self.bed_mm_to_screen(x1, y1)]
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

/// Computes the complement of `crops` inside `bed_rect` as non-overlapping screen rectangles
/// so the dimmed region outside multiple (even overlapping) crops never double-blends.
fn outside_crop_rects(bed_rect: Rect, crops: &[Rect]) -> Vec<Rect> {
    let clipped: Vec<Rect> = crops
        .iter()
        .map(|r| r.intersect(bed_rect))
        .filter(|r| r.is_positive())
        .collect();
    if clipped.is_empty() {
        return vec![bed_rect];
    }

    let mut ys = Vec::with_capacity(2 + clipped.len() * 2);
    ys.push(bed_rect.min.y);
    ys.push(bed_rect.max.y);
    for r in &clipped {
        ys.push(r.min.y);
        ys.push(r.max.y);
    }
    ys.sort_by(f32::total_cmp);
    ys.dedup_by(|a, b| (*a - *b).abs() < 1e-3);

    let mut out = Vec::new();
    let mut intervals = Vec::with_capacity(clipped.len());
    for pair in ys.windows(2) {
        let (y0, y1) = (pair[0], pair[1]);
        if y1 - y0 < 1e-3 {
            continue;
        }
        let ym = 0.5 * (y0 + y1);
        intervals.clear();
        for r in &clipped {
            if r.min.y <= ym && ym <= r.max.y {
                intervals.push((r.min.x, r.max.x));
            }
        }
        intervals.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut cursor = bed_rect.min.x;
        for &(x0, x1) in &intervals {
            if x0 > cursor + 1e-3 {
                out.push(Rect::from_min_max(pos2(cursor, y0), pos2(x0, y1)));
            }
            cursor = cursor.max(x1);
        }
        if bed_rect.max.x > cursor + 1e-3 {
            out.push(Rect::from_min_max(pos2(cursor, y0), pos2(bed_rect.max.x, y1)));
        }
    }
    out
}

fn area_overlap_fraction(a: ScanArea, b: ScanArea) -> f64 {
    let x0 = a.left().max(b.left());
    let y0 = a.top().max(b.top());
    let x1 = (a.left() + a.width()).min(b.left() + b.width());
    let y1 = (a.top() + a.height()).min(b.top() + b.height());
    if x1 <= x0 || y1 <= y0 {
        return 0.0;
    }
    let inter = (x1 - x0) * (y1 - y0);
    let denom = (a.width() * a.height()).max(1e-6);
    inter / denom
}

/// Picks a clean bed position for a newly added/duplicated crop matching `template`'s size.
fn next_crop_area(source: Source, template: ScanArea, existing: &[Crop]) -> ScanArea {
    let bed = source.bed();
    let w = template.width();
    let h = template.height();
    let gap = (w.min(h) * 0.08).clamp(2.0, 8.0);

    let candidates = [
        (template.left() + w + gap, template.top()),
        (template.left(), template.top() + h + gap),
        (gap, template.top() + h + gap),
        (template.left() - w - gap, template.top()),
        (template.left(), template.top() - h - gap),
        (gap, gap),
    ];

    for (left, top) in candidates {
        if left < -1e-6 || top < -1e-6 || left + w > bed.width + 1e-6 || top + h > bed.height + 1e-6 {
            continue;
        }
        let candidate = ScanArea::clamped(source, left, top, w, h);
        let clear = existing
            .iter()
            .all(|crop| area_overlap_fraction(candidate, crop.area) < 0.25);
        if clear {
            return candidate;
        }
    }

    let step = (w.min(h) * 0.2).clamp(4.0, 12.0);
    let fallback_left = if template.left() + w + step <= bed.width {
        template.left() + step
    } else {
        (template.left() - step).max(0.0)
    };
    let fallback_top = if template.top() + h + step <= bed.height {
        template.top() + step
    } else {
        (template.top() - step).max(0.0)
    };
    ScanArea::clamped(source, fallback_left, fallback_top, w, h)
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum AreaUnit {
    #[default]
    Mm,
    In,
    Px,
}

impl AreaUnit {
    fn label(self) -> &'static str {
        match self {
            Self::Mm => "mm",
            Self::In => "in",
            Self::Px => "px",
        }
    }

    fn display_from_mm(self, mm: f64, dpi: u32) -> f64 {
        match self {
            Self::Mm => mm,
            Self::In => mm / 25.4,
            Self::Px => (mm / 25.4) * f64::from(dpi),
        }
    }

    fn to_mm(self, val: f64, dpi: u32) -> f64 {
        match self {
            Self::Mm => val,
            Self::In => val * 25.4,
            Self::Px => (val / f64::from(dpi.max(1))) * 25.4,
        }
    }

    fn drag_speed(self) -> f64 {
        match self {
            Self::Mm => 0.1,
            Self::In => 0.01,
            Self::Px => 1.0,
        }
    }

    fn max_decimals(self) -> usize {
        match self {
            Self::Mm | Self::In => 2,
            Self::Px => 0,
        }
    }
}

fn resolution_u32(res: Resolution) -> u32 {
    match res {
        Resolution::Dpi200 => 200,
        Resolution::Dpi400 => 400,
        Resolution::Dpi800 => 800,
        Resolution::Dpi1600 => 1600,
        Resolution::Dpi3200 => 3200,
        Resolution::Dpi6400 => 6400,
    }
}

const FILM_AND_PHOTO_PRESETS: &[(&str, f64, f64)] = &[
    ("35mm Frame (24×36 mm)", 24.0, 36.0),
    ("35mm Landscape (36×24 mm)", 36.0, 24.0),
    ("120 Film 6×6 (60×60 mm)", 60.0, 60.0),
    ("4×6 Photo (101.6×152.4 mm)", 101.6, 152.4),
    ("5×7 Photo (127.0×177.8 mm)", 127.0, 177.8),
];

pub struct ScanPage {
    pub settings: ScanSettings,
    selected_crop: usize,
    /// Display/input unit for scan area coordinates (always stored internally as mm).
    area_unit: AreaUnit,
    /// Stored previews layered oldest-to-newest (painted in order on the full bed).
    previews: Vec<StoredPreview>,
    /// Single GPU texture patched incrementally via `set_partial` as preview strips arrive.
    live_preview: Option<LivePreviewTexture>,
    view: ViewTransform,
    /// Deferred zoom target applied once the viewport rect is available.
    pending_zoom_to: Option<ScanArea>,
    /// Rubber-band drag `(start_mm, current_mm)` for drawing a new crop on the bed.
    drawing_crop: Option<((f64, f64), (f64, f64))>,
}

impl ScanPage {
    pub fn new(settings: ScanSettings) -> Self {
        Self {
            settings,
            selected_crop: 0,
            area_unit: AreaUnit::Mm,
            previews: Vec::new(),
            live_preview: None,
            view: ViewTransform::default(),
            pending_zoom_to: None,
            drawing_crop: None,
        }
    }

    fn clamped_selected_index(&mut self) -> usize {
        let len = self.settings.crops.len();
        if self.selected_crop >= len {
            self.selected_crop = len - 1;
        }
        self.selected_crop
    }

    fn selected_crop(&self) -> Crop {
        let idx = self.selected_crop.min(self.settings.crops.len() - 1);
        *self
            .settings
            .crops
            .get(idx)
            .unwrap_or(self.settings.crops.first())
    }

    /// Reconciles local preview textures with the server's list, returning IDs that need fetching.
    pub fn sync_previews(&mut self, infos: &[PreviewInfo]) -> Vec<u64> {
        let mut existing: HashMap<u64, StoredPreview> =
            self.previews.drain(..).map(|entry| (entry.id, entry)).collect();
        let mut missing = Vec::new();
        for info in infos {
            if let Some(mut kept) = existing.remove(&info.id) {
                kept.area = info.area;
                if kept.texture.is_none() {
                    missing.push(info.id);
                }
                self.previews.push(kept);
            } else {
                missing.push(info.id);
                self.previews.push(StoredPreview {
                    id: info.id,
                    area: info.area,
                    texture: None,
                });
            }
        }
        missing
    }

    /// Decodes a fetched preview JPEG and attaches it to its matching stored preview slot.
    pub fn insert_preview(&mut self, ctx: &egui::Context, preview: Preview) {
        let Some(slot) = self.previews.iter_mut().find(|p| p.id == preview.id) else {
            return;
        };
        let Ok(decoded) = image::load_from_memory_with_format(&preview.jpeg, image::ImageFormat::Jpeg) else {
            return;
        };
        let rgb = decoded.to_rgb8();
        let (w, h) = rgb.dimensions();
        if w == 0 || h == 0 {
            return;
        }
        let image = ColorImage::from_rgb([w as usize, h as usize], rgb.as_raw());
        let texture = ctx.load_texture(
            format!("bed-preview-{}", preview.id),
            image,
            egui::TextureOptions::LINEAR,
        );
        slot.area = preview.area;
        slot.texture = Some(texture);
    }

    /// Removes all stored previews from the bed canvas.
    pub fn clear_previews(&mut self) {
        self.previews.clear();
    }

    /// Prepares the canvas for a newly started pass: clears stale live texture and queues
    /// zoom-to-crop when the pass covers a cropped region (still zoomable out to full bed).
    pub fn on_pass_started(&mut self, active: &ActivePass) {
        self.live_preview = None;
        self.drawing_crop = None;
        if active.area.is_whole() {
            self.pending_zoom_to = None;
            self.view.reset();
        } else {
            self.pending_zoom_to = Some(active.area);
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

    fn active_bed(&self, active_pass: Option<&ActivePass>) -> ScanArea {
        let source = active_pass.map_or_else(|| self.settings.source(), |p| p.area.source());
        ScanArea::whole(source)
    }

    fn active_rotation(&self, active_pass: Option<&ActivePass>) -> Rotation {
        active_pass.map_or_else(|| self.selected_crop().rotation, ActivePass::view_rotation)
    }

    fn reset_crops(&mut self) {
        let source = self.settings.source();
        self.settings.crops = Crops::whole(source);
        self.selected_crop = 0;
        self.drawing_crop = None;
        self.pending_zoom_to = None;
        self.view.reset();
    }

    fn add_crop(&mut self) {
        let source = self.settings.source();
        if self.settings.crops.is_whole_single() {
            let bed = source.bed();
            let rot = self.settings.crops.first().rotation;
            let (first_area, second_area) = if bed.width > bed.height * 0.5 {
                (
                    ScanArea::clamped(
                        source,
                        bed.width * 0.05,
                        bed.height * 0.05,
                        bed.width * 0.42,
                        bed.height * 0.42,
                    ),
                    ScanArea::clamped(
                        source,
                        bed.width * 0.53,
                        bed.height * 0.05,
                        bed.width * 0.42,
                        bed.height * 0.42,
                    ),
                )
            } else {
                // Tall narrow bed (e.g. Transparency Unit film strip): stack vertically.
                (
                    ScanArea::clamped(
                        source,
                        bed.width * 0.05,
                        bed.height * 0.04,
                        bed.width * 0.90,
                        bed.height * 0.40,
                    ),
                    ScanArea::clamped(
                        source,
                        bed.width * 0.05,
                        bed.height * 0.48,
                        bed.width * 0.90,
                        bed.height * 0.40,
                    ),
                )
            };
            let _ = self.settings.crops.set_area(0, first_area);
            let _ = self.settings.crops.push(Crop::new(second_area, rot));
            self.selected_crop = 1;
            return;
        }
        let template = self.selected_crop();
        let next_area = next_crop_area(source, template.area, self.settings.crops.as_slice());
        let _ = self.settings.crops.push(Crop::new(next_area, template.rotation));
        self.selected_crop = self.settings.crops.len() - 1;
    }

    fn remove_crop(&mut self, index: usize) {
        if self.settings.crops.remove(index) {
            if self.selected_crop >= self.settings.crops.len() {
                self.selected_crop = self.settings.crops.len() - 1;
            } else if index < self.selected_crop {
                self.selected_crop -= 1;
            }
        }
    }

    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        appliance: &mut Appliance,
        active_pass: Option<&ActivePass>,
        last_exposure: Option<&ExposureSnapshot>,
        capabilities: Option<&HardwareCapabilities>,
    ) {
        self.clamped_selected_index();
        egui::Panel::left("scan settings")
            .resizable(false)
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("scan settings scroll")
                    .show(ui, |ui| {
                        ui.add_space(8.0);
                        self.settings_ui(ui, appliance, active_pass, last_exposure, capabilities);
                    });
            });
        egui::CentralPanel::default().show(ui, |ui| {
            let zoom_action = self.toolbar_ui(ui, active_pass);
            ui.separator();
            let bed = self.active_bed(active_pass);
            let rotation = self.active_rotation(active_pass);
            self.bed_ui(ui, bed, rotation, active_pass, zoom_action);
        });
    }

    fn settings_ui(
        &mut self,
        ui: &mut egui::Ui,
        appliance: &mut Appliance,
        active_pass: Option<&ActivePass>,
        last_exposure: Option<&ExposureSnapshot>,
        capabilities: Option<&HardwareCapabilities>,
    ) {
        let busy = active_pass.is_some();
        let mut reset_crops = false;
        let mut add_crop = false;
        let mut remove_idx: Option<usize> = None;
        let mut focus_area: Option<ScanArea> = None;

        let selected_idx = self.clamped_selected_index();
        let selected = self.selected_crop();
        let mut source = self.settings.source();
        let (mut left, mut top, mut width, mut height) = (
            selected.area.left(),
            selected.area.top(),
            selected.area.width(),
            selected.area.height(),
        );
        let mut crop_rotation = selected.rotation;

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
            });

            if source != self.settings.source() {
                self.settings.crops.set_source(source);
                let updated = self.selected_crop();
                left = updated.area.left();
                top = updated.area.top();
                width = updated.area.width();
                height = updated.area.height();
            }

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                let count = self.settings.crops.len();
                let heading = if count > 1 {
                    format!("Crops ({count})")
                } else {
                    "Crops".to_owned()
                };
                ui.strong(heading);
                if ui
                    .button("+ Add")
                    .on_hover_text("Add another crop (or drag on empty bed / Shift+drag)")
                    .clicked()
                {
                    add_crop = true;
                }
                let can_reset = !self.settings.crops.is_whole_single();
                if ui
                    .add_enabled(can_reset, egui::Button::new("Reset"))
                    .on_hover_text("Reset to a single full-bed crop")
                    .clicked()
                {
                    reset_crops = true;
                }
            });

            if self.settings.crops.len() > 1 {
                let crops_snapshot: Vec<Crop> = self.settings.crops.as_slice().to_vec();
                egui::ScrollArea::vertical()
                    .id_salt("crops list")
                    .max_height(132.0)
                    .show(ui, |ui| {
                        for (idx, crop) in crops_snapshot.iter().enumerate() {
                            let is_selected = idx == selected_idx;
                            let color = crop_color(idx);
                            let (ow, oh) = oriented_size_mm(crop.area, crop.rotation);
                            ui.horizontal(|ui| {
                                let (dot_rect, _) = ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
                                ui.painter().circle_filled(dot_rect.center(), 4.5, color);

                                let label = if crop.rotation == Rotation::Deg0 {
                                    format!("#{}  {ow:.0}×{oh:.0} mm", idx + 1)
                                } else {
                                    format!("#{}  {ow:.0}×{oh:.0} mm  {}", idx + 1, crop.rotation)
                                };
                                let resp = ui.selectable_label(is_selected, label);
                                if resp.clicked() {
                                    self.selected_crop = idx;
                                }
                                if resp.double_clicked() {
                                    self.selected_crop = idx;
                                    focus_area = Some(crop.area);
                                }
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if ui.small_button("×").on_hover_text("Remove crop").clicked() {
                                        remove_idx = Some(idx);
                                    }
                                    if ui
                                        .small_button("Zoom")
                                        .on_hover_text("Zoom viewport to this crop")
                                        .clicked()
                                    {
                                        self.selected_crop = idx;
                                        focus_area = Some(crop.area);
                                    }
                                });
                            });
                        }
                    });
            }

            ui.add_space(6.0);
            let x_dpi = self
                .settings
                .advanced
                .custom_x_dpi
                .unwrap_or_else(|| resolution_u32(self.settings.resolution));
            let y_dpi = self
                .settings
                .advanced
                .custom_y_dpi
                .unwrap_or_else(|| resolution_u32(self.settings.resolution));
            let unit = self.area_unit;
            let area_heading = if self.settings.crops.len() > 1 {
                format!("Crop #{} ({})", selected_idx + 1, unit.label())
            } else {
                format!("Scan Area ({})", unit.label())
            };
            ui.label(area_heading);
            let (mut disp_left, mut disp_top, mut disp_width, mut disp_height) = (
                unit.display_from_mm(left, x_dpi),
                unit.display_from_mm(top, y_dpi),
                unit.display_from_mm(width, x_dpi),
                unit.display_from_mm(height, y_dpi),
            );
            let before_disp = (disp_left, disp_top, disp_width, disp_height);
            egui::Grid::new("scan area").num_columns(4).show(ui, |ui| {
                for (name, side) in [("Top", &mut disp_top), ("Left", &mut disp_left)] {
                    ui.label(name);
                    ui.add(
                        egui::DragValue::new(side)
                            .speed(unit.drag_speed())
                            .max_decimals(unit.max_decimals()),
                    );
                }
                ui.end_row();
                for (name, side) in [("Width", &mut disp_width), ("Height", &mut disp_height)] {
                    ui.label(name);
                    ui.add(
                        egui::DragValue::new(side)
                            .speed(unit.drag_speed())
                            .max_decimals(unit.max_decimals()),
                    );
                }
                ui.end_row();
            });
            if (disp_left, disp_top, disp_width, disp_height) != before_disp {
                left = unit.to_mm(disp_left, x_dpi);
                top = unit.to_mm(disp_top, y_dpi);
                width = unit.to_mm(disp_width, x_dpi);
                height = unit.to_mm(disp_height, y_dpi);
            }
            egui::Grid::new("crop rotation").num_columns(2).show(ui, |ui| {
                option_ui(ui, "Rotation", &mut crop_rotation);
            });

            if (left, top, width, height)
                != (
                    selected.area.left(),
                    selected.area.top(),
                    selected.area.width(),
                    selected.area.height(),
                )
            {
                let clamped = ScanArea::clamped(source, left, top, width, height);
                let _ = self.settings.crops.set_area(selected_idx, clamped);
            }
            if crop_rotation != selected.rotation {
                self.settings.crops.set_rotation(selected_idx, crop_rotation);
            }

            ui.horizontal(|ui| {
                ui.menu_button("Paper", |ui| {
                    if ui.button("Maximum").clicked() {
                        let _ = self
                            .settings
                            .crops
                            .set_area(selected_idx, ScanArea::whole(source));
                    }
                    for paper in source.bed().papers() {
                        if ui.button(paper.name).clicked() {
                            let clamped = ScanArea::clamped(source, left, top, paper.width, paper.height);
                            let _ = self.settings.crops.set_area(selected_idx, clamped);
                        }
                    }
                    let bed = source.bed();
                    let fitting_film: Vec<_> = FILM_AND_PHOTO_PRESETS
                        .iter()
                        .copied()
                        .filter(|&(_, w, h)| w <= bed.width && h <= bed.height)
                        .collect();
                    if !fitting_film.is_empty() {
                        ui.separator();
                        for (name, w, h) in fitting_film {
                            if ui.button(name).clicked() {
                                let clamped = ScanArea::clamped(source, left, top, w, h);
                                let _ = self.settings.crops.set_area(selected_idx, clamped);
                            }
                        }
                    }
                });
                if !selected.area.is_whole()
                    && ui
                        .button("Zoom to crop")
                        .on_hover_text("Zoom viewport to fit the selected crop")
                        .clicked()
                {
                    focus_area = Some(selected.area);
                }
            });

            ui.add_space(6.0);
            self.advanced_settings_ui(ui, source, last_exposure, capabilities);
        });

        if add_crop {
            self.add_crop();
        }
        if let Some(idx) = remove_idx {
            self.remove_crop(idx);
        }
        if reset_crops {
            self.reset_crops();
        }
        if let Some(area) = focus_area {
            self.pending_zoom_to = Some(area);
        }

        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!busy, egui::Button::new("Clear"))
                .on_hover_text("Clear previews and reset crops")
                .clicked()
            {
                self.reset_crops();
                appliance.clear_preview();
            }
            if ui
                .add_enabled(!busy, egui::Button::new("Preview"))
                .on_hover_text("Preview the full bed at 200 DPI")
                .clicked()
            {
                let full_bed_settings = ScanSettings {
                    crops: Crops::whole(self.settings.source()),
                    ..self.settings.clone()
                };
                appliance.preview(&full_bed_settings);
            }
            let scan_label = if self.settings.crops.len() > 1 {
                format!("Scan ({})", self.settings.crops.len())
            } else {
                "Scan".to_owned()
            };
            if ui.add_enabled(!busy, egui::Button::new(scan_label)).clicked() {
                appliance.scan(&self.settings);
            }
        });
    }

    fn advanced_settings_ui(
        &mut self,
        ui: &mut egui::Ui,
        source: Source,
        last_exposure: Option<&ExposureSnapshot>,
        capabilities: Option<&HardwareCapabilities>,
    ) {
        let is_customized = !self.settings.advanced.is_default() || self.area_unit != AreaUnit::Mm;
        let header_title = if is_customized {
            "Advanced (active)"
        } else {
            "Advanced"
        };
        egui::CollapsingHeader::new(header_title)
            .id_salt("scan advanced options")
            .default_open(false)
            .show(ui, |ui| {
                if is_customized
                    && ui
                        .small_button("Reset advanced defaults")
                        .on_hover_text("Restore all advanced scan options to default values")
                        .clicked()
                {
                    self.settings.advanced = AdvancedScanOptions::default();
                    self.area_unit = AreaUnit::Mm;
                }

                let adv = &mut self.settings.advanced;

                // Area unit
                ui.horizontal(|ui| {
                    ui.label("Area Unit");
                    for u in [AreaUnit::Mm, AreaUnit::In, AreaUnit::Px] {
                        ui.selectable_value(&mut self.area_unit, u, u.label());
                    }
                });

                egui::Grid::new("advanced options grid").num_columns(2).show(ui, |ui| {
                    // TPU Optical / Film Mode
                    ui.add_enabled_ui(source == Source::TransparencyUnit, |ui| {
                        ui.label("TPU Mode");
                    });
                    ui.add_enabled_ui(source == Source::TransparencyUnit, |ui| {
                        egui::ComboBox::from_id_salt("adv tpu mode")
                            .selected_text(adv.tpu_mode.to_string())
                            .show_ui(ui, |ui| {
                                for &m in TpuMode::VARIANTS {
                                    ui.selectable_value(&mut adv.tpu_mode, m, m.to_string());
                                }
                            });
                    })
                    .response
                    .on_disabled_hover_text("Select Source = Transparency Unit to choose film / IR modes");
                    ui.end_row();

                    // Color Dropout
                    option_ui(ui, "Dropout", &mut adv.dropout_channel);

                    // Binary threshold
                    ui.label("Threshold");
                    ui.add(egui::Slider::new(&mut adv.binary_threshold, 0..=255))
                        .on_hover_text("1-bit binarization threshold used in Binary mode");
                    ui.end_row();

                    // Flatbed lamp & power
                    ui.add_enabled_ui(source == Source::Flatbed, |ui| {
                        ui.label("FBF Lamp");
                    });
                    ui.add_enabled_ui(source == Source::Flatbed, |ui| {
                        egui::ComboBox::from_id_salt("adv fbf lamp")
                            .selected_text(adv.fbf_lamp.to_string())
                            .show_ui(ui, |ui| {
                                for &l in FbfLampMode::VARIANTS {
                                    ui.selectable_value(&mut adv.fbf_lamp, l, l.to_string());
                                }
                            });
                    });
                    ui.end_row();

                    ui.add_enabled_ui(source == Source::Flatbed, |ui| {
                        ui.label("Lamp Power");
                    });
                    ui.add_enabled_ui(source == Source::Flatbed, |ui| {
                        egui::ComboBox::from_id_salt("adv lamp power")
                            .selected_text(adv.lamp_power.to_string())
                            .show_ui(ui, |ui| {
                                for &p in LampPowerPct::VARIANTS {
                                    ui.selectable_value(&mut adv.lamp_power, p, p.to_string());
                                }
                            });
                    });
                    ui.end_row();

                    // Hardware Gamma
                    option_ui(ui, "HW Gamma", &mut adv.hw_gamma);
                    if adv.hw_gamma == HwGammaMode::Custom {
                        ui.label("LUT Gamma");
                        ui.add(
                            egui::DragValue::new(&mut adv.hw_gamma_value)
                                .range(0.1..=5.0)
                                .speed(0.05)
                                .max_decimals(2),
                        );
                        ui.end_row();
                    }

                    // Warmup timeout
                    ui.label("Warm-up (s)");
                    ui.add(egui::DragValue::new(&mut adv.warmup_timeout_secs).range(1..=600));
                    ui.end_row();
                });

                // Custom X/Y DPI
                let mut use_custom_dpi = adv.custom_x_dpi.is_some() || adv.custom_y_dpi.is_some();
                if ui
                    .checkbox(&mut use_custom_dpi, "Custom X / Y DPI")
                    .on_hover_text("Override Resolution with independent horizontal and vertical DPIs")
                    .changed()
                {
                    if use_custom_dpi {
                        let base = resolution_u32(self.settings.resolution);
                        adv.custom_x_dpi = Some(base);
                        adv.custom_y_dpi = Some(base);
                    } else {
                        adv.custom_x_dpi = None;
                        adv.custom_y_dpi = None;
                    }
                }
                if use_custom_dpi {
                    let base = resolution_u32(self.settings.resolution);
                    let mut x = adv.custom_x_dpi.unwrap_or(base);
                    let mut y = adv.custom_y_dpi.unwrap_or(base);
                    let (hw_x_list, hw_y_list) = native_dpis_for(source, adv.tpu_mode, adv.high_speed, capabilities);
                    ui.horizontal(|ui| {
                        ui.label("X");
                        ui.add(egui::DragValue::new(&mut x).range(50..=12800).speed(10));
                        if !hw_x_list.is_empty() {
                            ui.menu_button("▾", |ui| {
                                for d in hw_x_list {
                                    if ui.button(d.to_string()).clicked() {
                                        x = d;
                                    }
                                }
                            });
                        }
                        ui.label("Y");
                        ui.add(egui::DragValue::new(&mut y).range(50..=12800).speed(10));
                        if !hw_y_list.is_empty() {
                            ui.menu_button("▾", |ui| {
                                for d in hw_y_list {
                                    if ui.button(d.to_string()).clicked() {
                                        y = d;
                                    }
                                }
                            });
                        }
                    });
                    adv.custom_x_dpi = Some(x);
                    adv.custom_y_dpi = Some(y);
                }

                ui.checkbox(&mut adv.high_speed, "High-speed timing tables")
                    .on_hover_text("Select faster FBF line periods and unlock 533 dpi FBF / 960, 4000, 5600, 8000 dpi TPU Y");
                ui.checkbox(&mut adv.fast_mode, "Fast preview preset (1E 68 / 1E 48)")
                    .on_hover_text("Hardware preset mode: requires Flatbed, Dual lamp, full-width 200 or 400 dpi");
                ui.checkbox(&mut adv.disable_shading, "Disable shading correction")
                    .on_hover_text("Capture raw CCD pixels without dark/white hardware shading compensation");
                ui.checkbox(&mut adv.raw_output, "Output raw pixel bytes (.raw)")
                    .on_hover_text("Write unframed raw pixel bytes instead of Format container");

                ui.separator();
                ui.strong("Manual Exposure / AFE Lock");
                if let Some(ex) = last_exposure {
                    let pwm = if source == Source::TransparencyUnit {
                        ex.tpu_lamp_pwm_us
                    } else {
                        ex.lamp1_pwm_us.max(ex.lamp2_pwm_us)
                    };
                    ui.small(format!(
                        "Last pass: off={:?} gain={:?} pwm={}µs sh={:?}µs",
                        ex.afe_offsets, ex.afe_gains, pwm, ex.shutters_us
                    ));
                    if ui
                        .small_button("Lock from last pass")
                        .on_hover_text("Copy last pass's calibrated AFE offsets, gains, lamp PWM, and shutters and skip auto-calibration")
                        .clicked()
                    {
                        adv.exposure.skip_calibration = true;
                        adv.exposure.afe_offsets = Some(ex.afe_offsets);
                        adv.exposure.afe_gains = Some(ex.afe_gains);
                        adv.exposure.lamp_pwm_us = Some(pwm);
                        adv.exposure.shutters_us = Some(ex.shutters_us);
                    }
                }

                ui.checkbox(&mut adv.exposure.skip_calibration, "Skip auto-calibration")
                    .on_hover_text("Skip AFE / shutter calibration loop and reuse active or manual values");

                // AFE offsets
                let mut has_off = adv.exposure.afe_offsets.is_some();
                if ui.checkbox(&mut has_off, "AFE Offsets (R, G, B)").changed() {
                    adv.exposure.afe_offsets = has_off.then_some([150, 150, 150]);
                }
                if let Some(off) = &mut adv.exposure.afe_offsets {
                    ui.horizontal(|ui| {
                        for (lbl, val) in ["R", "G", "B"].into_iter().zip(off.iter_mut()) {
                            ui.label(lbl);
                            ui.add(egui::DragValue::new(val).range(0..=511));
                        }
                    });
                }

                // AFE gains
                let mut has_gain = adv.exposure.afe_gains.is_some();
                if ui.checkbox(&mut has_gain, "AFE Gains 0..63 (R, G, B)").changed() {
                    adv.exposure.afe_gains = has_gain.then_some([30, 30, 30]);
                }
                if let Some(gain) = &mut adv.exposure.afe_gains {
                    ui.horizontal(|ui| {
                        for (lbl, val) in ["R", "G", "B"].into_iter().zip(gain.iter_mut()) {
                            ui.label(lbl);
                            ui.add(egui::DragValue::new(val).range(0..=63));
                        }
                    });
                }

                // Lamp PWM
                let mut has_pwm = adv.exposure.lamp_pwm_us.is_some();
                if ui.checkbox(&mut has_pwm, "Lamp PWM (µs)").changed() {
                    adv.exposure.lamp_pwm_us = has_pwm.then_some(1000);
                }
                if let Some(pwm) = &mut adv.exposure.lamp_pwm_us {
                    ui.add(egui::DragValue::new(pwm).range(0..=1_000_000).speed(10));
                }

                // Electronic shutters
                let mut has_shutter = adv.exposure.shutters_us.is_some();
                if ui.checkbox(&mut has_shutter, "Shutters µs (R, G, B)").changed() {
                    adv.exposure.shutters_us = has_shutter.then_some([0, 0, 0]);
                }
                if let Some(sh) = &mut adv.exposure.shutters_us {
                    ui.horizontal(|ui| {
                        for (lbl, val) in ["R", "G", "B"].into_iter().zip(sh.iter_mut()) {
                            ui.label(lbl);
                            ui.add(egui::DragValue::new(val).range(0..=1_000_000).speed(10));
                        }
                    });
                }
            });
    }

    fn toolbar_ui(&mut self, ui: &mut egui::Ui, active_pass: Option<&ActivePass>) -> Option<ZoomAction> {
        let busy = active_pass.is_some();
        let rotation = self.active_rotation(active_pass);
        let selected_idx = self.clamped_selected_index();
        let selected = self.selected_crop();
        let crop_count = active_pass.map_or_else(|| self.settings.crops.len(), |p| p.crops.len());
        let displayed = active_pass.map_or(selected.area, |p| p.area);
        let (view_w, view_h) = oriented_size_mm(displayed, rotation);
        let cropped = active_pass.map_or_else(
            || !self.settings.crops.is_whole_single(),
            |p| p.crops.len() > 1 || !p.area.is_whole(),
        );
        let compact = ui.available_width() < 560.0;
        let mut action = None;

        ui.horizontal(|ui| {
            if crop_count > 1 {
                let label = if compact {
                    format!("{crop_count} crops")
                } else if active_pass.is_some() {
                    format!("{crop_count} crops ({view_w:.1} × {view_h:.1} mm)")
                } else {
                    format!(
                        "{crop_count} crops · #{}: {view_w:.1} × {view_h:.1} mm",
                        selected_idx + 1
                    )
                };
                ui.strong(label);

                let reset_btn = egui::Button::new(egui::RichText::new("Reset crops").color(Color32::WHITE))
                    .fill(Color32::from_rgb(25, 118, 210));
                if ui
                    .add_enabled(!busy, reset_btn)
                    .on_hover_text("Reset to a single full-bed crop")
                    .clicked()
                {
                    self.reset_crops();
                }
            } else if cropped {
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
                    self.reset_crops();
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
                    .add_enabled(self.view.is_transformed(), egui::Button::new("Full bed"))
                    .on_hover_text("Zoom out to fit the full bed")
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
                    .add(egui::Button::new(format!("{zoom_pct}%")).min_size(vec2(52.0, 0.0)))
                    .on_hover_text("Click to zoom out to full bed")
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
                    .on_hover_text("Rotate selected crop 90° clockwise")
                    .clicked()
                {
                    self.settings
                        .crops
                        .set_rotation(selected_idx, selected.rotation.cw());
                }
                if ui
                    .add_enabled(
                        !busy && rotation != Rotation::Deg0,
                        egui::Button::new(rotation.to_string()).min_size(vec2(40.0, 0.0)),
                    )
                    .on_hover_text("Click to reset selected crop rotation to 0°")
                    .clicked()
                {
                    self.settings.crops.set_rotation(selected_idx, Rotation::Deg0);
                }
                if ui
                    .add_enabled(!busy, egui::Button::new("↺"))
                    .on_hover_text("Rotate selected crop 90° counter-clockwise")
                    .clicked()
                {
                    self.settings
                        .crops
                        .set_rotation(selected_idx, selected.rotation.ccw());
                }
            });
        });

        action
    }

    /// Draws the full bed rotated by `rotation`, with all stored previews composited in place,
    /// real zoom-to-crop (always zoomable back out to the full bed), and multi-crop editing.
    fn bed_ui(
        &mut self,
        ui: &mut egui::Ui,
        bed: ScanArea,
        rotation: Rotation,
        active_pass: Option<&ActivePass>,
        zoom_action: Option<ZoomAction>,
    ) {
        let viewport = ui.available_rect_before_wrap();
        if !viewport.is_positive() {
            return;
        }
        let viewport_response = ui.allocate_rect(viewport, Sense::click_and_drag());

        let focus_area = active_pass.map_or_else(|| self.selected_crop().area, |p| p.area);
        self.view.sync_view(bed, rotation, focus_area, viewport);
        if let Some(target) = self.pending_zoom_to.take() {
            self.view.zoom_to_area(target, bed, rotation, viewport);
        }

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

        self.view.clamp_pan(bed, rotation, viewport);
        let mut mapping = self.view.mapping(bed, rotation, viewport);

        if let Some(active) = active_pass {
            if self.view.zoom > MIN_ZOOM + 1e-3 && viewport_response.dragged() {
                self.view.pan += viewport_response.drag_delta();
                self.view.clamp_pan(bed, rotation, viewport);
                mapping = self.view.mapping(bed, rotation, viewport);
                ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
            } else if self.view.zoom > MIN_ZOOM + 1e-3 && viewport_response.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Grab);
            }
            if viewport_response.double_clicked() {
                if self.view.is_transformed() {
                    self.view.reset();
                } else if !active.area.is_whole() {
                    self.view.zoom_to_area(active.area, bed, rotation, viewport);
                } else {
                    let focus = viewport_response
                        .interact_pointer_pos()
                        .unwrap_or_else(|| viewport.center());
                    self.view.zoom_at(DOUBLE_CLICK_ZOOM, focus, viewport);
                }
                self.view.clamp_pan(bed, rotation, viewport);
                mapping = self.view.mapping(bed, rotation, viewport);
            }

            let canvas_painter = ui.painter().with_clip_rect(viewport);
            canvas_painter.rect_filled(viewport, 0.0, ui.visuals().extreme_bg_color);
            canvas_painter.rect_filled(mapping.scope_rect, 0.0, Color32::from_gray(48));
            self.paint_stored_previews(ui, viewport, mapping, bed.source());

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

            // Dim outside the active bounding area so the full bed context stays visible when zoomed out.
            let dim = Color32::from_black_alpha(120);
            for dimmed in outside_crop_rects(mapping.scope_rect, &[shown]) {
                canvas_painter.rect_filled(dimmed, 0.0, dim);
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

            if active.crops.len() > 1 {
                for (idx, crop) in active.crops.iter().enumerate() {
                    let rect = mapping.area_to_screen(crop.area);
                    let color = crop_color(idx);
                    canvas_painter.rect_stroke(rect, 0.0, Stroke::new(1.5, color), StrokeKind::Inside);
                    paint_crop_badge(&canvas_painter, rect, idx, crop.rotation, color, true);
                }
            }
            return;
        }

        // Keyboard shortcuts while idle.
        if !ui.ctx().egui_wants_keyboard_input() {
            if ui.input(|i| i.key_pressed(Key::Escape)) {
                self.drawing_crop = None;
            }
            if self.settings.crops.len() > 1
                && ui.input(|i| i.key_pressed(Key::Delete) || i.key_pressed(Key::Backspace))
            {
                let idx = self.clamped_selected_index();
                self.remove_crop(idx);
            }
        }

        let source = bed.source();
        let selected_idx = self.clamped_selected_index();
        let mut selected_area = self.selected_crop().area;
        let can_pan = self.view.zoom > MIN_ZOOM + 1e-3;
        let shift_draw = ui.input(|i| i.modifiers.shift);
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
        let mut clicked_crop: Option<usize> = None;
        let mut double_clicked_crop: Option<usize> = None;

        if !force_pan && !shift_draw && self.drawing_crop.is_none() {
            let shown = mapping.area_to_screen(selected_area);
            let bed_left = bed.left();
            let bed_top = bed.top();
            let bed_right = bed.left() + bed.width();
            let bed_bottom = bed.top() + bed.height();

            // 1. Resize handles of the selected crop take priority so small/edge crops stay grabbable.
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
                    let (mut left, mut right) =
                        (selected_area.left(), selected_area.left() + selected_area.width());
                    let (mut top, mut bottom) =
                        (selected_area.top(), selected_area.top() + selected_area.height());
                    match bed_pull_x {
                        -1 => left = x.clamp(bed_left, right - ScanArea::MIN_SIDE),
                        1 => right = x.clamp(left + ScanArea::MIN_SIDE, bed_right),
                        _ => {}
                    }
                    match bed_pull_y {
                        -1 => top = y.clamp(bed_top, bottom - ScanArea::MIN_SIDE),
                        1 => bottom = y.clamp(top + ScanArea::MIN_SIDE, bed_bottom),
                        _ => {}
                    }
                    selected_area = ScanArea::clamped(source, left, top, right - left, bottom - top);
                }
            }

            // 2. Dragging inside the selected crop moves it; double-clicking zooms to it.
            if !selected_area.is_whole() && !handle_or_area_active {
                let clipped_shown = shown.intersect(viewport);
                if clipped_shown.is_positive() {
                    let middle = ui.interact(
                        clipped_shown,
                        ui.scope_id().with(("scan area", selected_idx)),
                        Sense::click_and_drag(),
                    );
                    if middle.hovered() || middle.dragged_by(PointerButton::Primary) {
                        ui.ctx().set_cursor_icon(CursorIcon::Move);
                        handle_or_area_active = true;
                    }
                    if middle.dragged_by(PointerButton::Primary) {
                        let (dx, dy) = mapping.screen_delta_to_bed_mm(middle.drag_delta());
                        let max_left = (bed.width() - selected_area.width()).max(0.0);
                        let max_top = (bed.height() - selected_area.height()).max(0.0);
                        let left = (selected_area.left() + dx).clamp(0.0, max_left);
                        let top = (selected_area.top() + dy).clamp(0.0, max_top);
                        selected_area = ScanArea::clamped(
                            source,
                            left,
                            top,
                            selected_area.width(),
                            selected_area.height(),
                        );
                    }
                    if middle.double_clicked() {
                        double_clicked_crop = Some(selected_idx);
                    }
                }
            }

            // 3. Clicking or double-clicking an unselected crop selects (or focuses) it.
            if !handle_or_area_active && self.settings.crops.len() > 1 {
                for idx in (0..self.settings.crops.len()).rev() {
                    if idx == selected_idx {
                        continue;
                    }
                    let crop_rect = mapping
                        .area_to_screen(self.settings.crops.as_slice()[idx].area)
                        .intersect(viewport);
                    if !crop_rect.is_positive() {
                        continue;
                    }
                    let resp = ui.interact(
                        crop_rect,
                        ui.scope_id().with(("unselected crop", idx)),
                        Sense::click_and_drag(),
                    );
                    if resp.hovered() {
                        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
                        handle_or_area_active = true;
                    }
                    if resp.double_clicked() {
                        double_clicked_crop = Some(idx);
                        handle_or_area_active = true;
                        break;
                    }
                    if resp.clicked() || resp.drag_started_by(PointerButton::Primary) {
                        clicked_crop = Some(idx);
                        handle_or_area_active = true;
                        break;
                    }
                }
            }
        }
        let _ = self.settings.crops.set_area(selected_idx, selected_area);

        let mut rotation = rotation;
        if let Some(idx) = double_clicked_crop {
            self.selected_crop = idx;
            let chosen = self.selected_crop();
            rotation = chosen.rotation;
            self.view.last_view = Some((bed.source(), rotation));
            self.view.zoom_to_area(chosen.area, bed, rotation, viewport);
            mapping = self.view.mapping(bed, rotation, viewport);
        } else if let Some(idx) = clicked_crop {
            self.selected_crop = idx;
        }

        // Rubber-band draw a new crop: Shift+drag anywhere, or primary-drag on empty bed at 100% fit zoom.
        let allow_draw = !force_pan && !handle_or_area_active && (shift_draw || !can_pan);
        if allow_draw
            && self.drawing_crop.is_none()
            && viewport_response.drag_started_by(PointerButton::Primary)
            && let Some(pos) = viewport_response.interact_pointer_pos()
            && mapping.scope_rect.contains(pos)
        {
            let (bx, by) = clamp_bed_point(mapping.screen_to_bed_mm(pos), bed);
            self.drawing_crop = Some(((bx, by), (bx, by)));
        }

        if let Some((start_mm, ref mut end_mm)) = self.drawing_crop {
            handle_or_area_active = true;
            ui.ctx().set_cursor_icon(CursorIcon::Crosshair);
            if let Some(pos) = ui.input(|i| i.pointer.latest_pos()) {
                *end_mm = clamp_bed_point(mapping.screen_to_bed_mm(pos), bed);
            }
            if !ui.input(|i| i.pointer.primary_down()) {
                let ((x0, y0), (x1, y1)) = (start_mm, *end_mm);
                let left = ((x0.min(x1)) * 10.0).round() / 10.0;
                let top = ((y0.min(y1)) * 10.0).round() / 10.0;
                let w = ((x0 - x1).abs() * 10.0).round() / 10.0;
                let h = ((y0 - y1).abs() * 10.0).round() / 10.0;
                if w >= ScanArea::MIN_SIDE && h >= ScanArea::MIN_SIDE {
                    let drawn = ScanArea::clamped(source, left, top, w, h);
                    if self.settings.crops.is_whole_single() {
                        let _ = self.settings.crops.set_area(0, drawn);
                        self.selected_crop = 0;
                    } else {
                        let rot = self.selected_crop().rotation;
                        let _ = self.settings.crops.push(Crop::new(drawn, rot));
                        self.selected_crop = self.settings.crops.len() - 1;
                    }
                }
                self.drawing_crop = None;
            }
        }

        if can_pan && !handle_or_area_active && !shift_draw {
            let panning = if force_pan {
                viewport_response.dragged()
            } else {
                viewport_response.dragged_by(PointerButton::Primary)
                    || viewport_response.dragged_by(PointerButton::Middle)
                    || viewport_response.dragged_by(PointerButton::Secondary)
            };
            if panning {
                self.view.pan += viewport_response.drag_delta();
                self.view.clamp_pan(bed, rotation, viewport);
                mapping = self.view.mapping(bed, rotation, viewport);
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
            self.view.clamp_pan(bed, rotation, viewport);
            mapping = self.view.mapping(bed, rotation, viewport);
        }

        // Paint backdrop, layered stored previews, outside-crops dimming, crop outlines, and handles.
        let canvas_painter = ui.painter().with_clip_rect(viewport);
        canvas_painter.rect_filled(viewport, 0.0, ui.visuals().extreme_bg_color);
        canvas_painter.rect_filled(mapping.scope_rect, 0.0, Color32::from_gray(48));
        self.paint_stored_previews(ui, viewport, mapping, source);

        let selected_idx = self.clamped_selected_index();
        let crops_slice = self.settings.crops.as_slice();
        let multi = crops_slice.len() > 1;
        let crop_screen_rects: Vec<Rect> = crops_slice
            .iter()
            .map(|c| mapping.area_to_screen(c.area))
            .collect();

        // Dim everything on the bed outside the union of all crop rectangles.
        let dim = Color32::from_black_alpha(140);
        for dimmed in outside_crop_rects(mapping.scope_rect, &crop_screen_rects) {
            canvas_painter.rect_filled(dimmed, 0.0, dim);
        }

        // Paint unselected crops first, then selected crop on top with its resize handles.
        for (idx, (crop, &rect)) in crops_slice.iter().zip(&crop_screen_rects).enumerate() {
            if idx == selected_idx {
                continue;
            }
            let color = crop_color(idx);
            canvas_painter.rect_stroke(rect, 0.0, Stroke::new(1.5, color), StrokeKind::Inside);
            if crop.rotation != rotation {
                let top_edge = mapping.crop_top_edge_screen(crop.area, crop.rotation);
                canvas_painter.line_segment(top_edge, Stroke::new(3.0, color));
            }
            paint_crop_badge(&canvas_painter, rect, idx, crop.rotation, color, false);
        }

        let sel_crop = crops_slice[selected_idx];
        let sel_rect = crop_screen_rects[selected_idx];
        let sel_color = if multi {
            crop_color(selected_idx)
        } else {
            Color32::WHITE
        };
        if multi {
            canvas_painter.rect_stroke(
                sel_rect,
                0.0,
                Stroke::new(2.0, Color32::WHITE),
                StrokeKind::Inside,
            );
            canvas_painter.rect_stroke(
                sel_rect.shrink(2.0),
                0.0,
                Stroke::new(1.5, sel_color),
                StrokeKind::Inside,
            );
            paint_crop_badge(
                &canvas_painter,
                sel_rect,
                selected_idx,
                sel_crop.rotation,
                sel_color,
                true,
            );
        } else {
            canvas_painter.rect_stroke(
                sel_rect,
                0.0,
                Stroke::new(1.5, Color32::WHITE),
                StrokeKind::Inside,
            );
        }

        for (pull_x, pull_y) in pulls {
            let grip = sel_rect.center()
                + vec2(
                    pull_x as f32 * sel_rect.width(),
                    pull_y as f32 * sel_rect.height(),
                ) / 2.0;
            let handle_rect = Rect::from_center_size(grip, vec2(8.0, 8.0));
            canvas_painter.rect_filled(handle_rect, 1.0, Color32::WHITE);
            canvas_painter.rect_stroke(
                handle_rect,
                1.0,
                Stroke::new(1.0, Color32::from_black_alpha(180)),
                StrokeKind::Outside,
            );
        }

        // Paint live rubber-band rectangle while drawing a new crop.
        if let Some(((x0, y0), (x1, y1))) = self.drawing_crop {
            let draw_rect = mapping.bed_rect_to_screen(x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1));
            let next_color = crop_color(crops_slice.len());
            canvas_painter.rect_filled(draw_rect, 0.0, next_color.gamma_multiply(0.18));
            canvas_painter.rect_stroke(draw_rect, 0.0, Stroke::new(1.5, next_color), StrokeKind::Inside);
        }
    }

    /// Paints all stored previews for `source` in oldest-to-newest order so newer cropped
    /// previews composite cleanly on top of any earlier full-bed preview.
    fn paint_stored_previews(
        &self,
        ui: &mut egui::Ui,
        viewport: Rect,
        mapping: ViewportMapping,
        source: Source,
    ) {
        let scope_clip = viewport.intersect(mapping.scope_rect);
        if !scope_clip.is_positive() {
            return;
        }
        let painter = ui.painter().with_clip_rect(scope_clip);
        let full_uv = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
        for preview in &self.previews {
            if preview.area.source() != source {
                continue;
            }
            if let Some(texture) = &preview.texture {
                let preview_rect = mapping.area_to_screen(preview.area);
                paint_rotated_texture(&painter, texture.id(), preview_rect, full_uv, mapping.rotation);
            }
        }
    }
}

fn clamp_bed_point((x, y): (f64, f64), bed: ScanArea) -> (f64, f64) {
    (
        x.clamp(bed.left(), bed.left() + bed.width()),
        y.clamp(bed.top(), bed.top() + bed.height()),
    )
}

fn paint_crop_badge(
    painter: &egui::Painter,
    rect: Rect,
    index: usize,
    rotation: Rotation,
    color: Color32,
    selected: bool,
) {
    if rect.width() < 18.0 || rect.height() < 16.0 {
        return;
    }
    let text = if rotation == Rotation::Deg0 {
        format!("#{}", index + 1)
    } else {
        format!("#{} {}", index + 1, rotation)
    };
    let font = FontId::proportional(11.0);
    let galley = painter.layout_no_wrap(text, font, Color32::WHITE);
    let pad = vec2(5.0, 2.0);
    let pill_size = galley.size() + pad * 2.0;
    let pill_rect = Rect::from_min_size(rect.min + vec2(4.0, 4.0), pill_size);
    let fill = if selected {
        color
    } else {
        Color32::from_black_alpha(185)
    };
    painter.rect_filled(pill_rect, 3.0, fill);
    if !selected {
        painter.rect_stroke(pill_rect, 3.0, Stroke::new(1.0, color), StrokeKind::Inside);
    }
    painter.galley(
        Align2::LEFT_TOP
            .align_size_within_rect(galley.size(), pill_rect.shrink2(pad))
            .min,
        galley,
        Color32::WHITE,
    );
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

fn native_dpis_for(
    source: Source,
    tpu_mode: TpuMode,
    high_speed: bool,
    capabilities: Option<&HardwareCapabilities>,
) -> (Vec<u32>, Vec<u32>) {
    if let Some(caps) = capabilities {
        let src = match source {
            Source::Flatbed => &caps.flatbed,
            Source::TransparencyUnit => match tpu_mode {
                TpuMode::Ir | TpuMode::IrMode6 => &caps.tpu_ir,
                _ => &caps.tpu_visible,
            },
        };
        if high_speed && !matches!(tpu_mode, TpuMode::Ir | TpuMode::IrMode6) {
            (src.high_speed_x_dpis.clone(), src.high_speed_y_dpis.clone())
        } else {
            (src.x_dpis.clone(), src.y_dpis.clone())
        }
    } else {
        (
            vec![200, 300, 400, 600, 800, 1200, 1600, 2400, 3200, 4800, 6400],
            vec![200, 300, 400, 600, 800, 1200, 1600, 2400, 3200, 4800, 6400],
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epson_v600::scanner::PassKind;

    #[test]
    fn zoom_to_crop_centers_crop_and_allows_zooming_out_to_full_bed() {
        let viewport = Rect::from_min_size(pos2(200.0, 40.0), vec2(800.0, 600.0));
        let bed = ScanArea::whole(Source::Flatbed);
        let crop = ScanArea::clamped(Source::Flatbed, 60.0, 80.0, 60.0, 90.0);

        for &rotation in Rotation::VARIANTS {
            let mut view = ViewTransform::default();
            view.zoom_to_area(crop, bed, rotation, viewport);
            assert!(
                view.zoom > 2.5,
                "zoom_to_area should actually zoom in on the crop, got {}",
                view.zoom
            );

            let zoomed_rect = view.mapping(bed, rotation, viewport).area_to_screen(crop);
            assert!(
                (zoomed_rect.center() - viewport.center()).length() < 1.0,
                "zoom_to_area should center the crop in the viewport"
            );

            // Zooming out returns cleanly to zoom = 1.0 showing the full bed.
            view.zoom_at(0.05, viewport.center(), viewport);
            view.clamp_pan(bed, rotation, viewport);
            assert_eq!(view.zoom, MIN_ZOOM);
            assert_eq!(view.pan, Vec2::ZERO);
            let full_rect = view.mapping(bed, rotation, viewport).scope_rect;
            assert!(viewport.contains_rect(full_rect.shrink(0.5)));
        }
    }

    #[test]
    fn on_pass_started_queues_zoom_for_cropped_pass_and_resets_for_full_bed() {
        let full = ScanArea::whole(Source::Flatbed);
        let crop = ScanArea::clamped(Source::Flatbed, 40.0, 60.0, 100.0, 150.0);
        let mut page = ScanPage::new(ScanSettings::default());

        let cropped_pass = ActivePass {
            id: 1,
            kind: PassKind::Scan,
            area: crop,
            crops: Crops::single(Crop::new(crop, Rotation::Deg90)),
            stage: PassStage::Scanning,
            lines_done: 0,
            total_lines: 100,
            preview_width: 400,
            preview_height: 600,
        };
        page.on_pass_started(&cropped_pass);
        assert_eq!(page.pending_zoom_to, Some(crop));
        assert_eq!(page.active_bed(Some(&cropped_pass)), full);
        assert_eq!(page.active_rotation(Some(&cropped_pass)), Rotation::Deg90);

        let full_pass = ActivePass {
            id: 2,
            kind: PassKind::Preview,
            area: full,
            crops: Crops::whole(Source::Flatbed),
            stage: PassStage::Scanning,
            lines_done: 0,
            total_lines: 100,
            preview_width: 400,
            preview_height: 600,
        };
        page.on_pass_started(&full_pass);
        assert_eq!(page.pending_zoom_to, None);
        assert_eq!(page.view.zoom, MIN_ZOOM);
    }

    #[test]
    fn outside_crop_rects_covers_exact_complement_for_multiple_and_overlapping_crops() {
        let bed = Rect::from_min_max(pos2(0.0, 0.0), pos2(100.0, 100.0));
        let c1 = Rect::from_min_max(pos2(10.0, 10.0), pos2(50.0, 50.0));
        let c2 = Rect::from_min_max(pos2(30.0, 30.0), pos2(80.0, 70.0));

        let outside = outside_crop_rects(bed, &[c1, c2]);
        // Union area of c1 (40*40=1600) and c2 (50*40=2000) minus overlap (20*20=400) = 3200.
        let outside_area: f32 = outside.iter().map(|r| r.width() * r.height()).sum();
        assert!((outside_area - (10000.0 - 3200.0)).abs() < 1e-2);

        // No outside rectangle overlaps either crop or another outside rectangle.
        for (i, r) in outside.iter().enumerate() {
            assert!(!r.intersect(c1).is_positive());
            assert!(!r.intersect(c2).is_positive());
            for other in &outside[i + 1..] {
                assert!(!r.intersect(*other).is_positive());
            }
        }
    }

    #[test]
    fn add_crop_places_non_overlapping_crops_on_flatbed_and_tpu() {
        let mut fbf = ScanPage::new(ScanSettings::default());
        assert_eq!(fbf.settings.crops.len(), 1);
        fbf.add_crop();
        assert_eq!(fbf.settings.crops.len(), 2);
        let c0 = fbf.settings.crops.as_slice()[0].area;
        let c1 = fbf.settings.crops.as_slice()[1].area;
        assert_eq!(area_overlap_fraction(c0, c1), 0.0);

        // Adding a third crop places it cleanly without heavily overlapping existing crops.
        fbf.add_crop();
        assert_eq!(fbf.settings.crops.len(), 3);
        let c2 = fbf.settings.crops.as_slice()[2].area;
        assert!(area_overlap_fraction(c2, c0) < 0.25);
        assert!(area_overlap_fraction(c2, c1) < 0.25);

        // TPU splits vertically for narrow film strips.
        let mut tpu = ScanPage::new(ScanSettings {
            crops: Crops::whole(Source::TransparencyUnit),
            ..ScanSettings::default()
        });
        tpu.add_crop();
        assert_eq!(tpu.settings.crops.len(), 2);
        let t0 = tpu.settings.crops.as_slice()[0].area;
        let t1 = tpu.settings.crops.as_slice()[1].area;
        assert!(t1.top() > t0.top() + t0.height());
    }

    #[test]
    fn sync_previews_fetches_only_new_ids_and_drops_removed_ones() {
        let mut page = ScanPage::new(ScanSettings::default());
        let a1 = ScanArea::whole(Source::Flatbed);
        let a2 = ScanArea::clamped(Source::Flatbed, 10.0, 10.0, 40.0, 40.0);

        let missing1 = page.sync_previews(&[PreviewInfo { id: 1, area: a1 }]);
        assert_eq!(missing1, vec![1]);
        assert_eq!(page.previews.len(), 1);

        let missing2 =
            page.sync_previews(&[PreviewInfo { id: 1, area: a1 }, PreviewInfo { id: 2, area: a2 }]);
        assert_eq!(missing2, vec![1, 2]);
        assert_eq!(page.previews.len(), 2);

        let missing3 = page.sync_previews(&[PreviewInfo { id: 3, area: a1 }]);
        assert_eq!(missing3, vec![3]);
        assert_eq!(page.previews.len(), 1);
        assert_eq!(page.previews[0].id, 3);
    }

    #[test]
    fn zoom_at_keeps_focal_point_stationary_and_clamps_pan() {
        let viewport = Rect::from_min_size(pos2(200.0, 40.0), vec2(800.0, 600.0));
        let bed = ScanArea::whole(Source::Flatbed);
        let focus = pos2(680.0, 260.0);

        for &rotation in Rotation::VARIANTS {
            let mut view = ViewTransform::default();
            let before = view.mapping(bed, rotation, viewport).screen_to_bed_mm(focus);

            view.zoom_at(2.5, focus, viewport);
            let after = view.mapping(bed, rotation, viewport).screen_to_bed_mm(focus);
            assert!((before.0 - after.0).abs() < 1e-3);
            assert!((before.1 - after.1).abs() < 1e-3);

            // At 1.0x fit zoom, pan is always clamped back to zero.
            view.zoom_at(0.1, focus, viewport);
            assert_eq!(view.zoom, MIN_ZOOM);
            view.clamp_pan(bed, rotation, viewport);
            assert_eq!(view.pan, Vec2::ZERO);
        }
    }

    #[test]
    fn rotated_mapping_roundtrips_corners_deltas_and_handles() {
        let viewport = Rect::from_min_size(pos2(100.0, 50.0), vec2(900.0, 600.0));
        let bed = ScanArea::whole(Source::Flatbed);
        let view = ViewTransform::default();

        for &rotation in Rotation::VARIANTS {
            let m = view.mapping(bed, rotation, viewport);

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
                    -1 => assert!((edge_x - bed.left()).abs() < 1e-3),
                    1 => assert!((edge_x - (bed.left() + bed.width())).abs() < 1e-3),
                    _ => {}
                }
                match by {
                    -1 => assert!((edge_y - bed.top()).abs() < 1e-3),
                    1 => assert!((edge_y - (bed.top() + bed.height())).abs() < 1e-3),
                    _ => {}
                }
            }
        }
    }
}
