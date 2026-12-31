//! Browser-side WebUSB backend for talking directly to a locally plugged-in
//! Epson Perfection V600 Photo (`04b8:013a`) without any local server binary.
//!
//! Architecture:
//! - The UI runs on the browser main thread and interacts with `navigator.usb`
//!   (`requestDevice`, `open`, `claimInterface`, `transferOut`, `transferIn`, `reset`).
//! - A dedicated module Web Worker instantiates the same embedded WASM module and runs
//!   the synchronous `esint-v600` driver + `epson-v600-imaging` pipeline off the UI thread.
//! - Bulk USB I/O bridges Worker -> Main Thread via a 256 KiB `SharedArrayBuffer` and
//!   `Atomics.wait` / `Atomics.notify`; live stage updates, progress, progressive JPEG strips,
//!   and finished scan files stream back via `postMessage` with transferable `ArrayBuffer`s.

use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;
use std::sync::Arc;
use std::sync::mpsc::Sender;

use chrono::{DateTime, Utc};
use eframe::egui;
use epson_v600::hardware::{HardwareCommand, HardwareResponse, UsbDeviceInfo};
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::{
    ActivePass, Crops, ExposureSnapshot, FinishedPass, Format, PassKind, PassOutcome, PassStage,
    PreviewStrip, ScanArea, ScanSettings, ScannerStatus,
};
use epson_v600_imaging::EMBEDDED_FIRMWARE;
use epson_v600_imaging::hardware::{
    execute_hardware_command, execute_raw_hardware_command, exposure_snapshot, hardware_capabilities,
    requires_raw_open,
};
use epson_v600_imaging::imaging::{
    ColorProcessor, HorizontalResampler, JpegOptions, PREVIEW_MAX_SIDE, RotatingScanEncoder, ScanFileEncoder,
    StreamingRgbResizer, THUMBNAIL_MAX_SIDE, VerticalResampler, encode_jpeg_to_writer,
    encode_mode_depth_advanced, encoded_bytes_per_pixel_advanced, fit_within_dimensions,
    format_extension_for_settings, rotate_pixels, rotated_dimensions, unpack_hw_line_to_u16,
};
use epson_v600_imaging::pipeline::{
    CropPixelRect, PREVIEW_RESOLUTION, PreviewStore, build_hw_scan_config_from_settings, crop_pixel_rect_xy,
    resolution_dpi,
};
use esint_v600::driver::{ScanSetupStage, V600Driver};
use esint_v600::usb::UsbTransport;
use js_sys::{Array, Function, Int32Array, Object, Promise, Reflect, SharedArrayBuffer, Uint8Array};
use serde::{Deserialize, Serialize};
use wasm_bindgen::JsCast as _;
use wasm_bindgen::JsValue;
use wasm_bindgen::closure::Closure;
use wasm_bindgen_futures::{JsFuture, spawn_local};
use web_sys::{
    Blob, BlobPropertyBag, HtmlAnchorElement, MessageEvent, Url, Worker, WorkerOptions, WorkerType,
};

use crate::appliance::{ApplianceError, PendingReply, Preview, Reply};

const EPSON_VID: u16 = 0x04B8;
const V600_PID: u16 = 0x013A;

/// SharedArrayBuffer total size: 64-byte header + 262,080-byte bulk payload buffer.
const SAB_TOTAL_BYTES: u32 = 256 * 1024;
const SAB_HEADER_BYTES: u32 = 64;

const CTRL_STATE: u32 = 0;
const CTRL_OP: u32 = 1;
const CTRL_REQ_LEN: u32 = 2;
const CTRL_RESP_LEN: u32 = 3;
const CTRL_CANCEL: u32 = 4;
const CTRL_TIMEOUT_MS: u32 = 5;

const STATE_IDLE: i32 = 0;
const STATE_PENDING: i32 = 1;
const STATE_OK: i32 = 2;
const STATE_ERR: i32 = 3;

const OP_WRITE_BULK: i32 = 1;
const OP_READ_BULK: i32 = 2;
const OP_USB_RESET: i32 = 3;

const USB_BULK_TIMEOUT_MS: u32 = 60_000;
const USB_RESET_TIMEOUT_MS: u32 = 15_000;

const PROGRESS_UPDATE_INTERVAL_MS: f64 = 100.0;
const PROGRESSIVE_STRIP_INTERVAL_MS: f64 = 200.0;

/// Browser capability status for WebUSB + worker execution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WebUsbSupport {
    Available,
    NoWebUsb,
    NotCrossOriginIsolated,
}

/// Checks whether the current browser context supports WebUSB and `SharedArrayBuffer`.
pub fn webusb_support() -> WebUsbSupport {
    let Some(window) = web_sys::window() else {
        return WebUsbSupport::NoWebUsb;
    };
    let navigator = window.navigator();
    let has_usb = Reflect::get(&navigator, &JsValue::from_str("usb"))
        .map(|v| !v.is_undefined() && !v.is_null())
        .unwrap_or(false);
    if !has_usb {
        return WebUsbSupport::NoWebUsb;
    }
    let isolated = Reflect::get(&window, &JsValue::from_str("crossOriginIsolated"))
        .ok()
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let has_sab = Reflect::get(&window, &JsValue::from_str("SharedArrayBuffer"))
        .map(|v| !v.is_undefined() && !v.is_null())
        .unwrap_or(false);
    if !isolated || !has_sab {
        return WebUsbSupport::NotCrossOriginIsolated;
    }
    WebUsbSupport::Available
}

/// Returns `true` when the page is running in standalone WebUSB mode (static GitHub Pages
/// bootstrap `globalThis.__V600_STANDALONE_USB === true`, or `?usb` / `?mode=usb` query param).
pub fn is_standalone_usb_url() -> bool {
    let Some(window) = web_sys::window() else {
        return false;
    };
    if Reflect::get(&window, &JsValue::from_str("__V600_STANDALONE_USB"))
        .ok()
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        return true;
    }
    let Ok(search) = window.location().search() else {
        return false;
    };
    let query = search.trim_start_matches('?');
    query
        .split('&')
        .any(|part| matches!(part, "usb" | "usb=1" | "usb=true" | "mode=usb"))
}

// ============================================================================
// Worker-side execution (`v600_webusb_worker_exec`)
// ============================================================================

#[derive(Serialize, Deserialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
enum WorkerCommand {
    Pass {
        pass_id: u64,
        kind: PassKind,
        settings: ScanSettings,
        now_rfc3339: String,
    },
    Reset {
        usb: bool,
    },
    Hardware {
        request: HardwareCommand,
    },
}

#[derive(Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
enum WorkerResult {
    PassDone {
        kind: PassKind,
        exposure: Option<ExposureSnapshot>,
    },
    ResetDone {
        usb: bool,
    },
    HardwareDone {
        response: HardwareResponse,
    },
    Cancelled,
    Error {
        message: String,
    },
}

#[derive(Serialize, Deserialize)]
struct StripEventMeta {
    pass_id: u64,
    total_width: u32,
    total_height: u32,
    y: u32,
    height: u32,
}

#[derive(Serialize, Deserialize)]
struct ScanEventMeta {
    index: usize,
    ext: String,
    mime: String,
}

/// Shared in-memory buffer writer passed into `ScanFileEncoder` inside the Worker.
struct SharedVecWriter(Rc<RefCell<Vec<u8>>>);

impl Write for SharedVecWriter {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

struct WorkerUsbTransport {
    io_fn: Function,
    sleep_fn: Function,
}

impl WorkerUsbTransport {
    fn call_io(&self, op: i32, req_bytes: JsValue, req_len: u32, timeout_ms: u32) -> Result<JsValue, String> {
        let args = Array::new();
        args.push(&JsValue::from(op));
        args.push(&req_bytes);
        args.push(&JsValue::from(req_len));
        args.push(&JsValue::from(timeout_ms));
        self.io_fn.apply(&JsValue::NULL, &args).map_err(js_error_string)
    }

    fn usb_port_reset(&self) -> Result<(), String> {
        let _ = self.call_io(OP_USB_RESET, JsValue::NULL, 0, USB_RESET_TIMEOUT_MS)?;
        Ok(())
    }
}

impl UsbTransport for WorkerUsbTransport {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        if data.is_empty() {
            return Ok(0);
        }
        let max_payload = (SAB_TOTAL_BYTES - SAB_HEADER_BYTES) as usize;
        let chunk = &data[..data.len().min(max_payload)];
        let arr = Uint8Array::from(chunk);
        let res = self.call_io(OP_WRITE_BULK, arr.into(), chunk.len() as u32, USB_BULK_TIMEOUT_MS)?;
        Ok(res.as_f64().unwrap_or(0.0) as usize)
    }

    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        if buf.is_empty() {
            return Ok(0);
        }
        let max_payload = (SAB_TOTAL_BYTES - SAB_HEADER_BYTES) as usize;
        let want = buf.len().min(max_payload);
        let res = self.call_io(OP_READ_BULK, JsValue::NULL, want as u32, USB_BULK_TIMEOUT_MS)?;
        let arr = Uint8Array::new(&res);
        let got = (arr.length() as usize).min(want);
        arr.subarray(0, got as u32).copy_to(&mut buf[..got]);
        Ok(got)
    }

    fn sleep_ms(&mut self, ms: u64) {
        if ms == 0 {
            return;
        }
        let _ = self
            .sleep_fn
            .call1(&JsValue::NULL, &JsValue::from(ms.min(u32::MAX as u64) as u32));
    }

    fn now_ms(&self) -> u64 {
        js_sys::Date::now().max(0.0) as u64
    }

    fn unix_timestamp_secs(&self) -> i64 {
        (js_sys::Date::now() / 1000.0) as i64
    }
}

fn emit_worker_event(event_fn: &Function, kind: &str, json: &str, bin: Option<&[u8]>) {
    let bin_val = match bin {
        Some(bytes) => Uint8Array::from(bytes).into(),
        None => JsValue::NULL,
    };
    let _ = event_fn.call3(
        &JsValue::NULL,
        &JsValue::from_str(kind),
        &JsValue::from_str(json),
        &bin_val,
    );
}

fn check_cancelled(is_cancelled_fn: &Function) -> bool {
    is_cancelled_fn
        .call0(&JsValue::NULL)
        .ok()
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
}

/// Entry point invoked inside the dedicated WebUSB Web Worker.
pub fn worker_exec(
    cmd_json: &str,
    io_fn: &Function,
    sleep_fn: &Function,
    is_cancelled_fn: &Function,
    event_fn: &Function,
) -> String {
    let cmd: WorkerCommand = match serde_json::from_str(cmd_json) {
        Ok(c) => c,
        Err(e) => {
            return serde_json::to_string(&WorkerResult::Error {
                message: format!("invalid worker command: {e}"),
            })
            .unwrap_or_default();
        }
    };

    let result = match cmd {
        WorkerCommand::Reset { usb } => run_worker_reset(usb, io_fn, sleep_fn),
        WorkerCommand::Hardware { request } => run_worker_hardware(&request, io_fn, sleep_fn),
        WorkerCommand::Pass {
            pass_id,
            kind,
            settings,
            now_rfc3339,
        } => run_worker_pass(
            pass_id,
            kind,
            &settings,
            &now_rfc3339,
            io_fn,
            sleep_fn,
            is_cancelled_fn,
            event_fn,
        ),
    };

    serde_json::to_string(&result).unwrap_or_else(|e| {
        format!(r#"{{"status":"error","message":"failed to serialize worker result: {e}"}}"#)
    })
}

fn run_worker_reset(usb: bool, io_fn: &Function, sleep_fn: &Function) -> WorkerResult {
    let mut transport = WorkerUsbTransport {
        io_fn: io_fn.clone(),
        sleep_fn: sleep_fn.clone(),
    };
    if usb {
        if let Err(message) = transport.usb_port_reset() {
            return WorkerResult::Error { message };
        }
        transport.sleep_ms(1000);
    }
    let mut driver = match V600Driver::open(Box::new(transport), EMBEDDED_FIRMWARE) {
        Ok(d) => d,
        Err(message) => return WorkerResult::Error { message },
    };
    match driver.reset() {
        Ok(()) => WorkerResult::ResetDone { usb },
        Err(message) => WorkerResult::Error { message },
    }
}

fn run_worker_hardware(cmd: &HardwareCommand, io_fn: &Function, sleep_fn: &Function) -> WorkerResult {
    if matches!(cmd, HardwareCommand::Capabilities) {
        return WorkerResult::HardwareDone {
            response: HardwareResponse::Capabilities(Box::new(hardware_capabilities())),
        };
    }
    let transport = WorkerUsbTransport {
        io_fn: io_fn.clone(),
        sleep_fn: sleep_fn.clone(),
    };
    let result = if requires_raw_open(cmd) {
        execute_raw_hardware_command(Box::new(transport), cmd)
    } else {
        match V600Driver::open(Box::new(transport), EMBEDDED_FIRMWARE) {
            Ok(mut driver) => execute_hardware_command(&mut driver, cmd),
            Err(message) => Err(message),
        }
    };
    match result {
        Ok(response) => WorkerResult::HardwareDone { response },
        Err(message) => WorkerResult::Error { message },
    }
}

struct WorkerCropScanOutput {
    buf: Rc<RefCell<Vec<u8>>>,
    encoder: RotatingScanEncoder<SharedVecWriter>,
    thumb_resizer: StreamingRgbResizer,
}

struct WorkerCropStage {
    crop: epson_v600::scanner::Crop,
    rect: CropPixelRect,
    preview_resizer: Option<StreamingRgbResizer>,
    scan_out: Option<WorkerCropScanOutput>,
}

#[allow(clippy::too_many_arguments)]
fn run_worker_pass(
    pass_id: u64,
    kind: PassKind,
    settings: &ScanSettings,
    now_rfc3339: &str,
    io_fn: &Function,
    sleep_fn: &Function,
    is_cancelled_fn: &Function,
    event_fn: &Function,
) -> WorkerResult {
    if check_cancelled(is_cancelled_fn) {
        return WorkerResult::Cancelled;
    }

    let now = DateTime::parse_from_rfc3339(now_rfc3339)
        .map(|dt| dt.with_timezone(&Utc))
        .unwrap_or_else(|_| Utc::now());

    let target_dpi_override = match kind {
        PassKind::Scan => None,
        PassKind::Preview => Some(resolution_dpi(PREVIEW_RESOLUTION)),
    };
    let bounding = settings.crops.bounding_area();
    let (hw_cfg, out_width, out_height, target_x_dpi, target_y_dpi) =
        build_hw_scan_config_from_settings(bounding, settings, target_dpi_override);
    let is_single = settings.crops.len() == 1;
    let bpp =
        encoded_bytes_per_pixel_advanced(settings.mode, settings.depth, settings.advanced.dropout_channel);

    let color = match ColorProcessor::new(
        bounding.source(),
        settings.gamma_correction,
        settings.color_correction,
        settings.color_space,
    ) {
        Ok(c) => c,
        Err(message) => return WorkerResult::Error { message },
    };

    let transport = WorkerUsbTransport {
        io_fn: io_fn.clone(),
        sleep_fn: sleep_fn.clone(),
    };
    let mut driver = match V600Driver::open(Box::new(transport), EMBEDDED_FIRMWARE) {
        Ok(d) => d,
        Err(message) => {
            return if check_cancelled(is_cancelled_fn) {
                WorkerResult::Cancelled
            } else {
                WorkerResult::Error { message }
            };
        }
    };

    let emit_stage = |stage: PassStage| {
        if let Ok(json) = serde_json::to_string(&stage) {
            emit_worker_event(event_fn, "stage", &json, None);
        }
    };

    let mut session = match driver.start_scan_with_hooks(
        &hw_cfg,
        |stage| {
            emit_stage(match stage {
                ScanSetupStage::Preparing => PassStage::Preparing,
                ScanSetupStage::WarmingUp => PassStage::WarmingUp,
                ScanSetupStage::Calibrating => PassStage::Calibrating,
            });
        },
        || check_cancelled(is_cancelled_fn),
    ) {
        Ok(s) => s,
        Err(message) => {
            return if check_cancelled(is_cancelled_fn) {
                WorkerResult::Cancelled
            } else {
                WorkerResult::Error { message }
            };
        }
    };

    if check_cancelled(is_cancelled_fn) {
        let _ = session.cancel();
        return WorkerResult::Cancelled;
    }

    let exposure = Some(exposure_snapshot(session.exposure_summary()));
    emit_stage(PassStage::Scanning);

    let mut crop_stages = Vec::with_capacity(settings.crops.len());
    for &crop in settings.crops.iter() {
        let rect = crop_pixel_rect_xy(
            bounding,
            crop.area,
            target_x_dpi,
            target_y_dpi,
            out_width,
            out_height,
            is_single,
        );
        let preview_resizer = if is_single {
            None
        } else {
            Some(StreamingRgbResizer::fit_within(
                rect.width,
                rect.height,
                PREVIEW_MAX_SIDE,
            ))
        };
        let scan_out = if kind == PassKind::Scan {
            let buf = Rc::new(RefCell::new(Vec::new()));
            let (out_rot_w, out_rot_h) = rotated_dimensions(rect.width, rect.height, crop.rotation);
            let (rot_x_dpi, rot_y_dpi) = if crop.rotation.swaps_axes() {
                (target_y_dpi, target_x_dpi)
            } else {
                (target_x_dpi, target_y_dpi)
            };
            let encoder = match ScanFileEncoder::new_xy(
                SharedVecWriter(Rc::clone(&buf)),
                settings,
                out_rot_w,
                out_rot_h,
                rot_x_dpi,
                rot_y_dpi,
                now,
                color.output_icc(),
            ) {
                Ok(e) => e,
                Err(message) => return WorkerResult::Error { message },
            };
            let encoder = match RotatingScanEncoder::with_memory_limit(
                encoder,
                rect.width,
                rect.height,
                bpp,
                crop.rotation,
                None,
                usize::MAX,
            ) {
                Ok(e) => e,
                Err(message) => return WorkerResult::Error { message },
            };
            let thumb_resizer = StreamingRgbResizer::fit_within(rect.width, rect.height, THUMBNAIL_MAX_SIDE);
            Some(WorkerCropScanOutput {
                buf,
                encoder,
                thumb_resizer,
            })
        } else {
            None
        };
        crop_stages.push(WorkerCropStage {
            crop,
            rect,
            preview_resizer,
            scan_out,
        });
    }

    let (pv_w, pv_h) = fit_within_dimensions(out_width, out_height, PREVIEW_MAX_SIDE);
    let mut preview_resizer = StreamingRgbResizer::new(out_width, out_height, pv_w, pv_h);
    let horizontal = HorizontalResampler::new(hw_cfg.width, out_width);
    let mut vertical = VerticalResampler::new(hw_cfg.height, out_height);

    let mut raw_u16 = Vec::with_capacity(hw_cfg.width as usize * 3);
    let mut icc_scratch = Vec::with_capacity(hw_cfg.width as usize * 3);
    let mut horiz_u16 = Vec::with_capacity(out_width as usize * 3);
    let mut row_bytes = Vec::new();
    let mut row_rgb8 = Vec::with_capacity(out_width as usize * 3);

    let mut hw_y: u32 = 0;
    let mut last_progress_ms: Option<f64> = None;
    let mut last_strip_ms: Option<f64> = None;
    let mut last_strip_y: u32 = 0;

    loop {
        if check_cancelled(is_cancelled_fn) {
            let _ = session.cancel();
            return WorkerResult::Cancelled;
        }
        let raw_line = match session.next_line() {
            Ok(Some(line)) => line,
            Ok(None) => break,
            Err(message) => {
                return if check_cancelled(is_cancelled_fn) {
                    WorkerResult::Cancelled
                } else {
                    WorkerResult::Error { message }
                };
            }
        };
        if check_cancelled(is_cancelled_fn) {
            let _ = session.cancel();
            return WorkerResult::Cancelled;
        }

        unpack_hw_line_to_u16(&raw_line, hw_cfg.bit_depth, &mut raw_u16);
        if let Err(message) = color.process_rgb16(&mut raw_u16, &mut icc_scratch) {
            let _ = session.cancel();
            return WorkerResult::Error { message };
        }

        let row_for_vert: &[u16] = if horizontal.is_identity() {
            &raw_u16
        } else {
            horizontal.resample_rgb16(&raw_u16, &mut horiz_u16);
            &horiz_u16
        };

        let push_res = vertical.push_row(hw_y, row_for_vert, |out_y, rgb16| -> Result<(), String> {
            encode_mode_depth_advanced(
                rgb16,
                settings.mode,
                settings.depth,
                settings.advanced.dropout_channel,
                settings.advanced.binary_threshold,
                &mut row_bytes,
                &mut row_rgb8,
            );
            preview_resizer.push_rgb8_row(out_y, &row_rgb8);

            for stage in &mut crop_stages {
                let r = stage.rect;
                if out_y < r.y || out_y >= r.y + r.height {
                    continue;
                }
                let local_y = out_y - r.y;
                let rgb_start = r.x as usize * 3;
                let rgb_end = (r.x + r.width) as usize * 3;
                let rgb_slice = &row_rgb8[rgb_start..rgb_end];

                if let Some(crop_pv) = &mut stage.preview_resizer {
                    crop_pv.push_rgb8_row(local_y, rgb_slice);
                }
                if let Some(scan_out) = &mut stage.scan_out {
                    scan_out.thumb_resizer.push_rgb8_row(local_y, rgb_slice);
                    let enc_start = r.x as usize * bpp;
                    let enc_end = (r.x + r.width) as usize * bpp;
                    scan_out.encoder.write_row(&row_bytes[enc_start..enc_end])?;
                }
            }

            let lines_done = out_y + 1;
            let finished_lines = lines_done >= out_height;
            let now_ms = js_sys::Date::now();
            if finished_lines || last_progress_ms.is_none_or(|t| (now_ms - t) >= PROGRESS_UPDATE_INTERVAL_MS)
            {
                emit_worker_event(event_fn, "progress", &lines_done.to_string(), None);
                last_progress_ms = Some(now_ms);
            }

            let ready_rows = preview_resizer.ready_rows(lines_done);
            if ready_rows > last_strip_y
                && (finished_lines
                    || last_strip_ms.is_none_or(|t| (now_ms - t) >= PROGRESSIVE_STRIP_INTERVAL_MS))
            {
                let strip_h = ready_rows - last_strip_y;
                let strip_rgb = preview_resizer.snapshot_row_range_rgb8(last_strip_y, ready_rows);
                let mut jpeg = Vec::new();
                if encode_jpeg_to_writer(
                    &mut jpeg,
                    &strip_rgb,
                    JpegOptions {
                        width: pv_w,
                        height: strip_h,
                        channels: 3,
                        quality: 75,
                        dpi: None,
                        icc_profile: None,
                    },
                )
                .is_ok()
                {
                    let meta = StripEventMeta {
                        pass_id,
                        total_width: pv_w,
                        total_height: pv_h,
                        y: last_strip_y,
                        height: strip_h,
                    };
                    if let Ok(json) = serde_json::to_string(&meta) {
                        emit_worker_event(event_fn, "strip", &json, Some(&jpeg));
                    }
                    last_strip_y = ready_rows;
                    last_strip_ms = Some(now_ms);
                }
            }
            Ok(())
        });

        if let Err(message) = push_res {
            let _ = session.cancel();
            return WorkerResult::Error { message };
        }
        hw_y += 1;
    }

    drop(session);
    drop(driver);

    if check_cancelled(is_cancelled_fn) {
        return WorkerResult::Cancelled;
    }

    emit_worker_event(event_fn, "progress", &out_height.to_string(), None);
    emit_stage(PassStage::Saving);

    // Emit stored preview JPEGs (one per crop).
    if is_single {
        let preview_rgb = preview_resizer.finish_rgb8();
        let mut preview_jpeg = Vec::new();
        if let Err(message) = encode_jpeg_to_writer(
            &mut preview_jpeg,
            &preview_rgb,
            JpegOptions {
                width: pv_w,
                height: pv_h,
                channels: 3,
                quality: 85,
                dpi: None,
                icc_profile: color.output_icc(),
            },
        ) {
            return WorkerResult::Error { message };
        }
        if let Ok(area_json) = serde_json::to_string(&crop_stages[0].crop.area) {
            emit_worker_event(event_fn, "preview", &area_json, Some(&preview_jpeg));
        }
    } else {
        drop(preview_resizer);
        for stage in &mut crop_stages {
            if check_cancelled(is_cancelled_fn) {
                return WorkerResult::Cancelled;
            }
            let crop_pv = stage
                .preview_resizer
                .take()
                .expect("multi-crop stage always has a preview resizer");
            let cw = crop_pv.dst_width();
            let ch = crop_pv.dst_height();
            let crop_rgb = crop_pv.finish_rgb8();
            let mut jpeg = Vec::new();
            if let Err(message) = encode_jpeg_to_writer(
                &mut jpeg,
                &crop_rgb,
                JpegOptions {
                    width: cw,
                    height: ch,
                    channels: 3,
                    quality: 85,
                    dpi: None,
                    icc_profile: color.output_icc(),
                },
            ) {
                return WorkerResult::Error { message };
            }
            if let Ok(area_json) = serde_json::to_string(&stage.crop.area) {
                emit_worker_event(event_fn, "preview", &area_json, Some(&jpeg));
            }
        }
    }

    // Finish scan file encoders & thumbnails for scan passes.
    if kind == PassKind::Scan {
        let ext = format_extension_for_settings(settings).to_owned();
        let mime = if settings.advanced.raw_output {
            "application/octet-stream".to_owned()
        } else {
            format_mime(settings.format).to_owned()
        };
        for (index, stage) in crop_stages.into_iter().enumerate() {
            if check_cancelled(is_cancelled_fn) {
                return WorkerResult::Cancelled;
            }
            let scan_out = stage
                .scan_out
                .expect("scan pass always prepares scan output per crop");
            match scan_out.encoder.finish(|| check_cancelled(is_cancelled_fn)) {
                Ok(true) => {}
                Ok(false) => return WorkerResult::Cancelled,
                Err(message) => return WorkerResult::Error { message },
            }

            let tw = scan_out.thumb_resizer.dst_width();
            let th = scan_out.thumb_resizer.dst_height();
            let thumb_rgb = scan_out.thumb_resizer.finish_rgb8();
            let (rot_tw, rot_th, rot_thumb_rgb) = rotate_pixels(&thumb_rgb, tw, th, 3, stage.crop.rotation);
            let mut thumb_jpeg = Vec::new();
            if let Err(message) = encode_jpeg_to_writer(
                &mut thumb_jpeg,
                &rot_thumb_rgb,
                JpegOptions {
                    width: rot_tw,
                    height: rot_th,
                    channels: 3,
                    quality: 85,
                    dpi: None,
                    icc_profile: color.output_icc(),
                },
            ) {
                return WorkerResult::Error { message };
            }

            let meta = ScanEventMeta {
                index,
                ext: ext.clone(),
                mime: mime.clone(),
            };
            if let Ok(meta_json) = serde_json::to_string(&meta) {
                let bytes = scan_out.buf.borrow();
                emit_worker_event(event_fn, "scan_file", &meta_json, Some(&bytes));
                emit_worker_event(event_fn, "scan_thumb", &meta_json, Some(&thumb_jpeg));
            }
        }
    }

    WorkerResult::PassDone { kind, exposure }
}

fn format_mime(format: Format) -> &'static str {
    match format {
        Format::Jpeg => "image/jpeg",
        Format::JpegXl => "image/jxl",
        Format::Png => "image/png",
        Format::Ppm => "image/x-portable-pixmap",
        Format::Tiff => "image/tiff",
    }
}

// ============================================================================
// Main-thread WebUSB controller & local in-memory scan/preview store
// ============================================================================

struct LocalScan {
    meta: Scan,
    mime: String,
    bytes: Arc<[u8]>,
    thumbnail: Arc<[u8]>,
}

struct PendingScanArtifact {
    ext: String,
    mime: String,
    bytes: Option<Vec<u8>>,
    thumbnail: Option<Vec<u8>>,
}

struct ActiveWorker {
    worker: Worker,
    worker_url: String,
    glue_url: String,
    _sab: SharedArrayBuffer,
    ctrl: Int32Array,
    payload: Uint8Array,
    ready: bool,
    pending_cmd: Option<String>,
    _onmessage: Closure<dyn FnMut(MessageEvent)>,
    _onerror: Closure<dyn FnMut(JsValue)>,
}

impl ActiveWorker {
    fn terminate(self) {
        self.worker.terminate();
        let _ = Url::revoke_object_url(&self.worker_url);
        let _ = Url::revoke_object_url(&self.glue_url);
    }
}

struct ConnectedDevice {
    device: JsValue,
    label: String,
    ep_in: u8,
    ep_out: u8,
}

struct WebUsbInner {
    ctx: egui::Context,
    answered: Sender<PendingReply>,
    connected: Option<ConnectedDevice>,
    connecting: bool,
    worker: Option<ActiveWorker>,
    previews: PreviewStore,
    scans: Vec<LocalScan>,
    next_pass_id: u64,
    active_pass: Option<ActivePass>,
    last_pass: Option<FinishedPass>,
    pending_reset_usb: Option<bool>,
    pending_hardware: Option<bool>,
    pending_previews: Vec<(ScanArea, Vec<u8>)>,
    pending_scans: Vec<PendingScanArtifact>,
    pending_now: DateTime<Utc>,
    _disconnect_listener: Option<Closure<dyn FnMut(JsValue)>>,
}

impl WebUsbInner {
    fn send_reply(&self, foreground: bool, reply: Reply) {
        let _ = self.answered.send(PendingReply { foreground, reply });
        self.ctx.request_repaint();
    }

    fn status_snapshot(&self) -> ScannerStatus {
        ScannerStatus {
            active: self.active_pass.clone(),
            last: self.last_pass.clone(),
        }
    }

    fn pick_unique_names(&self, now: DateTime<Utc>, ext: &str, count: usize) -> Vec<ScanName> {
        let base = now.format("scan_%Y%m%d_%H%M%S");
        let mut names = Vec::with_capacity(count);
        let mut suffix: u32 = if count > 1 { 1 } else { 0 };
        while names.len() < count {
            let candidate = if suffix == 0 {
                format!("{base}{ext}")
            } else {
                format!("{base}_{suffix}{ext}")
            };
            suffix += 1;
            if let Ok(name) = candidate.parse::<ScanName>()
                && !self.scans.iter().any(|s| s.meta.name == name)
                && !names.contains(&name)
            {
                names.push(name);
            }
        }
        names
    }

    fn fail_pending_io(&self, message: &str) {
        if let Some(w) = &self.worker
            && js_sys::Atomics::load(&w.ctrl, CTRL_STATE).unwrap_or(0) == STATE_PENDING
        {
            write_sab_error(&w.ctrl, &w.payload, message);
        }
    }

    fn tear_down_device(&mut self) {
        self.fail_pending_io("USB device disconnected");
        if let Some(worker) = self.worker.take() {
            worker.terminate();
        }
        if let Some(dev) = self.connected.take() {
            let device = dev.device;
            spawn_local(async move {
                let _ = call_js_promise(&device, "releaseInterface", &[JsValue::from(0)]).await;
                let _ = call_js_promise(&device, "close", &[]).await;
            });
        }
        if let Some(active) = self.active_pass.take() {
            self.last_pass = Some(FinishedPass {
                id: active.id,
                kind: active.kind,
                outcome: PassOutcome::Failed {
                    message: "USB device disconnected".to_owned(),
                },
                exposure: None,
            });
            self.send_reply(false, Reply::Status(self.status_snapshot()));
        }
        if self.pending_reset_usb.take().is_some() {
            self.send_reply(
                true,
                Reply::Failed(ApplianceError::Refused("USB device disconnected".to_owned())),
            );
        }
        if let Some(foreground) = self.pending_hardware.take() {
            self.send_reply(
                foreground,
                Reply::Failed(ApplianceError::Refused("USB device disconnected".to_owned())),
            );
        }
        self.pending_previews.clear();
        self.pending_scans.clear();
    }
}

/// Main-thread handle to the browser WebUSB backend.
pub struct WebUsbBackend {
    inner: Rc<RefCell<WebUsbInner>>,
}

impl WebUsbBackend {
    pub(crate) fn new(ctx: egui::Context, answered: Sender<PendingReply>) -> Self {
        let inner = Rc::new(RefCell::new(WebUsbInner {
            ctx,
            answered,
            connected: None,
            connecting: false,
            worker: None,
            previews: PreviewStore::default(),
            scans: Vec::new(),
            next_pass_id: 1,
            active_pass: None,
            last_pass: None,
            pending_reset_usb: None,
            pending_hardware: None,
            pending_previews: Vec::new(),
            pending_scans: Vec::new(),
            pending_now: Utc::now(),
            _disconnect_listener: None,
        }));

        install_disconnect_listener(Rc::clone(&inner));
        Self { inner }
    }

    pub fn device_label(&self) -> Option<String> {
        self.inner.borrow().connected.as_ref().map(|c| c.label.clone())
    }

    pub fn is_connected(&self) -> bool {
        self.inner.borrow().connected.is_some()
    }

    pub fn is_connecting(&self) -> bool {
        self.inner.borrow().connecting
    }

    /// Prompts the user to pick an Epson Perfection V600 (`04b8:013a`) via WebUSB.
    pub fn connect(&self) {
        match webusb_support() {
            WebUsbSupport::Available => {}
            WebUsbSupport::NoWebUsb => {
                self.inner.borrow().send_reply(
                    false,
                    Reply::Failed(ApplianceError::Refused(
                        "WebUSB is not available in this browser (requires Chromium over HTTPS or localhost)"
                            .to_owned(),
                    )),
                );
                return;
            }
            WebUsbSupport::NotCrossOriginIsolated => {
                self.inner.borrow().send_reply(
                    false,
                    Reply::Failed(ApplianceError::Refused(
                        "WebUSB requires Cross-Origin Isolation (COOP: same-origin and COEP: require-corp headers)"
                            .to_owned(),
                    )),
                );
                return;
            }
        }

        {
            let mut st = self.inner.borrow_mut();
            if st.connecting {
                return;
            }
            st.connecting = true;
        }

        let inner = Rc::clone(&self.inner);
        spawn_local(async move {
            match request_and_open_v600().await {
                Ok(dev) => {
                    let label = dev.label.clone();
                    let mut st = inner.borrow_mut();
                    st.connecting = false;
                    st.tear_down_device();
                    st.connected = Some(dev);
                    st.send_reply(false, Reply::WebUsbConnected { device_name: label });
                    st.send_reply(false, Reply::Status(st.status_snapshot()));
                    st.send_reply(false, Reply::Previews(st.previews.infos()));
                }
                Err(err) => {
                    let mut st = inner.borrow_mut();
                    st.connecting = false;
                    // User cancelling the browser's USB picker is not an error toast.
                    if !err.contains("No device selected") && !err.contains("NotFoundError") {
                        st.send_reply(false, Reply::Failed(ApplianceError::Refused(err)));
                    }
                }
            }
        });
    }

    /// Reconnects automatically to a previously permitted V600 (used in standalone `?usb` mode).
    pub fn try_auto_reconnect(&self) {
        if webusb_support() != WebUsbSupport::Available {
            return;
        }
        let inner = Rc::clone(&self.inner);
        spawn_local(async move {
            if let Ok(Some(dev)) = find_permitted_and_open_v600().await {
                let label = dev.label.clone();
                let mut st = inner.borrow_mut();
                if st.connected.is_none() {
                    st.connected = Some(dev);
                    st.send_reply(false, Reply::WebUsbConnected { device_name: label });
                    st.send_reply(false, Reply::Status(st.status_snapshot()));
                    st.send_reply(false, Reply::Previews(st.previews.infos()));
                }
            }
        });
    }

    pub fn disconnect(&self) {
        let mut st = self.inner.borrow_mut();
        st.tear_down_device();
        st.send_reply(false, Reply::WebUsbDisconnected);
    }

    pub fn list_scans(&self) -> Vec<Scan> {
        self.inner.borrow().scans.iter().map(|s| s.meta.clone()).collect()
    }

    pub fn list_previews(&self) -> Vec<epson_v600::scanner::PreviewInfo> {
        self.inner.borrow().previews.infos()
    }

    pub fn preview_by_id(&self, id: u64) -> Option<Preview> {
        self.inner.borrow().previews.get(id).map(|p| Preview {
            id: p.id,
            area: p.area,
            jpeg: p.jpeg.clone(),
        })
    }

    pub fn clear_preview(&self) {
        self.inner.borrow_mut().previews.clear();
    }

    pub fn thumbnail_bytes(&self, name: &ScanName) -> Option<Arc<[u8]>> {
        self.inner
            .borrow()
            .scans
            .iter()
            .find(|s| s.meta.name == *name)
            .map(|s| Arc::clone(&s.thumbnail))
    }

    pub fn download_scan(&self, name: &ScanName) -> Result<(), String> {
        let st = self.inner.borrow();
        let Some(scan) = st.scans.iter().find(|s| s.meta.name == *name) else {
            return Err(format!("scan '{name}' not found"));
        };
        trigger_browser_download(scan.meta.name.as_str(), &scan.mime, &scan.bytes)
    }

    pub fn rename(&self, name: &ScanName, new_name: &ScanName) -> Result<Scan, String> {
        let mut st = self.inner.borrow_mut();
        if st.scans.iter().any(|s| s.meta.name == *new_name) {
            return Err(format!("a scan named '{new_name}' already exists"));
        }
        let Some(scan) = st.scans.iter_mut().find(|s| s.meta.name == *name) else {
            return Err(format!("scan '{name}' not found"));
        };
        scan.meta.name = new_name.clone();
        Ok(scan.meta.clone())
    }

    pub fn remove(&self, name: &ScanName) -> Result<(), String> {
        let mut st = self.inner.borrow_mut();
        let before = st.scans.len();
        st.scans.retain(|s| s.meta.name != *name);
        if st.scans.len() == before {
            return Err(format!("scan '{name}' not found"));
        }
        Ok(())
    }

    pub fn start_pass(&self, kind: PassKind, settings: &ScanSettings) -> Result<ActivePass, String> {
        let mut st = self.inner.borrow_mut();
        if st.connected.is_none() {
            return Err("no WebUSB scanner connected; click 'Connect USB' first".to_owned());
        }
        if st.active_pass.is_some() || st.pending_reset_usb.is_some() || st.pending_hardware.is_some() {
            return Err("the scanner is busy with another operation".to_owned());
        }

        let settings = match kind {
            PassKind::Preview => ScanSettings {
                crops: Crops::whole(settings.source()),
                ..settings.clone()
            },
            PassKind::Scan => settings.clone(),
        };
        let target_dpi_override = match kind {
            PassKind::Scan => None,
            PassKind::Preview => Some(resolution_dpi(PREVIEW_RESOLUTION)),
        };
        let bounding = settings.crops.bounding_area();
        let (_hw_cfg, out_width, total_lines, _tx_dpi, _ty_dpi) =
            build_hw_scan_config_from_settings(bounding, &settings, target_dpi_override);
        let (pv_w, pv_h) = fit_within_dimensions(out_width, total_lines, PREVIEW_MAX_SIDE);

        let id = st.next_pass_id;
        st.next_pass_id += 1;
        let active = ActivePass {
            id,
            kind,
            area: bounding,
            crops: settings.crops.clone(),
            stage: PassStage::Preparing,
            lines_done: 0,
            total_lines,
            preview_width: pv_w,
            preview_height: pv_h,
        };
        let now = Utc::now();
        st.active_pass = Some(active.clone());
        st.pending_previews.clear();
        st.pending_scans.clear();
        st.pending_now = now;

        let cmd = WorkerCommand::Pass {
            pass_id: id,
            kind,
            settings,
            now_rfc3339: now.to_rfc3339(),
        };
        let cmd_json = serde_json::to_string(&cmd).map_err(|e| e.to_string())?;
        drop(st);

        if let Err(err) = dispatch_worker_command(Rc::clone(&self.inner), cmd_json) {
            let mut st = self.inner.borrow_mut();
            st.active_pass = None;
            return Err(err);
        }
        Ok(active)
    }

    pub fn cancel_pass(&self) -> ScannerStatus {
        let mut st = self.inner.borrow_mut();
        if let Some(active) = &mut st.active_pass {
            active.stage = PassStage::Cancelling;
        }
        if let Some(w) = &st.worker {
            let _ = js_sys::Atomics::store(&w.ctrl, CTRL_CANCEL, 1);
            let _ = js_sys::Atomics::notify(&w.ctrl, CTRL_CANCEL);
        }
        st.status_snapshot()
    }

    pub fn reset_scanner(&self, usb: bool) -> Result<(), String> {
        let mut st = self.inner.borrow_mut();
        if st.connected.is_none() {
            return Err("no WebUSB scanner connected; click 'Connect USB' first".to_owned());
        }
        if st.active_pass.is_some() || st.pending_reset_usb.is_some() || st.pending_hardware.is_some() {
            return Err("the scanner is busy with another operation".to_owned());
        }
        st.pending_reset_usb = Some(usb);
        let cmd_json = serde_json::to_string(&WorkerCommand::Reset { usb }).map_err(|e| e.to_string())?;
        drop(st);

        if let Err(err) = dispatch_worker_command(Rc::clone(&self.inner), cmd_json) {
            self.inner.borrow_mut().pending_reset_usb = None;
            return Err(err);
        }
        Ok(())
    }

    pub fn hardware(&self, cmd: HardwareCommand, foreground: bool) -> Result<(), String> {
        match cmd {
            HardwareCommand::Capabilities => {
                self.inner.borrow().send_reply(
                    foreground,
                    Reply::Hardware(HardwareResponse::Capabilities(Box::new(hardware_capabilities()))),
                );
                return Ok(());
            }
            HardwareCommand::UsbDevices => {
                let st = self.inner.borrow();
                let devices = st
                    .connected
                    .as_ref()
                    .map(|dev| {
                        vec![UsbDeviceInfo {
                            bus_addr: "webusb".to_owned(),
                            dev_path: "navigator.usb".to_owned(),
                            vid: EPSON_VID,
                            pid: V600_PID,
                            product: dev.label.clone(),
                            speed_mbps: "480".to_owned(),
                            accessible: true,
                        }]
                    })
                    .unwrap_or_default();
                st.send_reply(
                    foreground,
                    Reply::Hardware(HardwareResponse::UsbDevices { devices }),
                );
                return Ok(());
            }
            _ => {}
        }

        let mut st = self.inner.borrow_mut();
        if st.connected.is_none() {
            return Err("no WebUSB scanner connected; click 'Connect USB' first".to_owned());
        }
        if st.active_pass.is_some() || st.pending_reset_usb.is_some() || st.pending_hardware.is_some() {
            return Err("the scanner is busy with another operation".to_owned());
        }
        st.pending_hardware = Some(foreground);
        let cmd_json =
            serde_json::to_string(&WorkerCommand::Hardware { request: cmd }).map_err(|e| e.to_string())?;
        drop(st);

        if let Err(err) = dispatch_worker_command(Rc::clone(&self.inner), cmd_json) {
            self.inner.borrow_mut().pending_hardware = None;
            return Err(err);
        }
        Ok(())
    }

    pub fn download_firmware(&self) -> Result<(), String> {
        trigger_browser_download("esfwA1.bin", "application/octet-stream", EMBEDDED_FIRMWARE)
    }
}

impl Drop for WebUsbBackend {
    fn drop(&mut self) {
        self.inner.borrow_mut().tear_down_device();
    }
}

// ============================================================================
// Worker spawning & SharedArrayBuffer I/O pump
// ============================================================================

const WORKER_SCRIPT: &str = r#"
let mod = null;
let sab = null;
let ctrl = null;
let payload = null;
const dec = new TextDecoder();

function ioCall(op, reqBytes, reqLen, timeoutMs) {
  if (reqBytes && reqBytes.length > 0) {
    payload.set(reqBytes, 0);
  }
  Atomics.store(ctrl, 1, op);
  Atomics.store(ctrl, 2, reqLen >>> 0);
  Atomics.store(ctrl, 5, timeoutMs >>> 0);
  Atomics.store(ctrl, 0, 1);
  self.postMessage({ type: "io" });
  while (Atomics.load(ctrl, 0) === 1) {
    Atomics.wait(ctrl, 0, 1, 250);
  }
  const st = Atomics.load(ctrl, 0);
  const respLen = Atomics.load(ctrl, 3) >>> 0;
  Atomics.store(ctrl, 0, 0);
  if (st === 2) {
    if (op === 2) {
      return payload.slice(0, respLen);
    }
    return respLen;
  }
  const msg = dec.decode(payload.slice(0, respLen));
  throw new Error(msg || "WebUSB I/O failed");
}

function sleepMs(ms) {
  if (ms <= 0) return;
  const end = performance.now() + ms;
  while (true) {
    const rem = end - performance.now();
    if (rem <= 0) return;
    Atomics.wait(ctrl, 6, 0, Math.min(rem, 100));
  }
}

self.onmessage = async (ev) => {
  const msg = ev.data;
  if (msg.type === "init") {
    try {
      sab = msg.sab;
      ctrl = new Int32Array(sab, 0, 16);
      payload = new Uint8Array(sab, 64);
      mod = await import(msg.glueUrl);
      await mod.default({ module_or_path: msg.wasmBytes });
      self.postMessage({ type: "ready" });
    } catch (e) {
      self.postMessage({ type: "init_error", error: String(e) });
    }
  } else if (msg.type === "run") {
    try {
      const res = mod.v600_webusb_worker_exec(
        msg.cmdJson,
        (op, bytes, len, timeoutMs) => ioCall(op, bytes, len, timeoutMs),
        (ms) => sleepMs(ms),
        () => Atomics.load(ctrl, 4) !== 0,
        (kind, json, bin) => {
          if (bin) {
            const copy = bin.slice();
            self.postMessage({ type: "event", kind, json, bin: copy.buffer }, [copy.buffer]);
          } else {
            self.postMessage({ type: "event", kind, json });
          }
        }
      );
      self.postMessage({ type: "done", resultJson: res });
    } catch (e) {
      self.postMessage({ type: "fatal", error: String(e) });
    }
  }
};
"#;

fn dispatch_worker_command(inner: Rc<RefCell<WebUsbInner>>, cmd_json: String) -> Result<(), String> {
    {
        let mut st = inner.borrow_mut();
        if let Some(w) = &mut st.worker {
            let _ = js_sys::Atomics::store(&w.ctrl, CTRL_STATE, STATE_IDLE);
            let _ = js_sys::Atomics::store(&w.ctrl, CTRL_CANCEL, 0);
            if w.ready {
                post_run_message(&w.worker, &cmd_json)?;
            } else {
                w.pending_cmd = Some(cmd_json);
            }
            return Ok(());
        }
    }

    let worker = spawn_webusb_worker(Rc::clone(&inner), cmd_json)?;
    inner.borrow_mut().worker = Some(worker);
    Ok(())
}

fn post_run_message(worker: &Worker, cmd_json: &str) -> Result<(), String> {
    let msg = Object::new();
    let _ = Reflect::set(&msg, &JsValue::from_str("type"), &JsValue::from_str("run"));
    let _ = Reflect::set(&msg, &JsValue::from_str("cmdJson"), &JsValue::from_str(cmd_json));
    worker.post_message(&msg).map_err(js_error_string)
}

fn spawn_webusb_worker(inner: Rc<RefCell<WebUsbInner>>, initial_cmd: String) -> Result<ActiveWorker, String> {
    let window = web_sys::window().ok_or_else(|| "missing browser window".to_owned())?;
    let boot = Reflect::get(&window, &JsValue::from_str("__V600_WEBUSB_BOOT")).map_err(js_error_string)?;
    if boot.is_undefined() || boot.is_null() {
        return Err(
            "WebUSB worker bootstrap missing (only available in the single-file bundle served by epson-v600-rs)"
                .to_owned(),
        );
    }
    let wasm_bytes = Reflect::get(&boot, &JsValue::from_str("wasmBytes")).map_err(js_error_string)?;
    let get_glue_fn = Reflect::get(&boot, &JsValue::from_str("getGlueJs"))
        .map_err(js_error_string)?
        .dyn_into::<Function>()
        .map_err(|_| "invalid getGlueJs bootstrap".to_owned())?;
    let glue_js = get_glue_fn
        .call0(&JsValue::NULL)
        .map_err(js_error_string)?
        .as_string()
        .ok_or_else(|| "could not read embedded WASM JS glue for worker".to_owned())?;

    let glue_url = create_js_blob_url(&glue_js)?;
    let worker_url = match create_js_blob_url(WORKER_SCRIPT) {
        Ok(u) => u,
        Err(e) => {
            let _ = Url::revoke_object_url(&glue_url);
            return Err(e);
        }
    };

    let opts = WorkerOptions::new();
    opts.set_type(WorkerType::Module);
    let worker = Worker::new_with_options(&worker_url, &opts).map_err(|e| {
        let _ = Url::revoke_object_url(&worker_url);
        let _ = Url::revoke_object_url(&glue_url);
        format!("failed to start WebUSB worker: {}", js_error_string(e))
    })?;

    let sab = SharedArrayBuffer::new(SAB_TOTAL_BYTES);
    let ctrl = Int32Array::new_with_byte_offset_and_length(&sab, 0, 16);
    let payload = Uint8Array::new_with_byte_offset_and_length(
        &sab,
        SAB_HEADER_BYTES,
        SAB_TOTAL_BYTES - SAB_HEADER_BYTES,
    );

    let inner_msg = Rc::clone(&inner);
    let onmessage = Closure::<dyn FnMut(MessageEvent)>::new(move |ev: MessageEvent| {
        handle_worker_message(Rc::clone(&inner_msg), ev.data());
    });
    worker.set_onmessage(Some(onmessage.as_ref().unchecked_ref()));

    let inner_err = Rc::clone(&inner);
    let onerror = Closure::<dyn FnMut(JsValue)>::new(move |ev: JsValue| {
        let msg = Reflect::get(&ev, &JsValue::from_str("message"))
            .ok()
            .and_then(|v| v.as_string())
            .unwrap_or_else(|| "WebUSB worker crashed".to_owned());
        handle_worker_failure(Rc::clone(&inner_err), msg);
    });
    worker.set_onerror(Some(onerror.as_ref().unchecked_ref()));

    let init_msg = Object::new();
    let _ = Reflect::set(&init_msg, &JsValue::from_str("type"), &JsValue::from_str("init"));
    let _ = Reflect::set(
        &init_msg,
        &JsValue::from_str("glueUrl"),
        &JsValue::from_str(&glue_url),
    );
    let _ = Reflect::set(&init_msg, &JsValue::from_str("wasmBytes"), &wasm_bytes);
    let _ = Reflect::set(&init_msg, &JsValue::from_str("sab"), &sab);
    worker.post_message(&init_msg).map_err(js_error_string)?;

    Ok(ActiveWorker {
        worker,
        worker_url,
        glue_url,
        _sab: sab,
        ctrl,
        payload,
        ready: false,
        pending_cmd: Some(initial_cmd),
        _onmessage: onmessage,
        _onerror: onerror,
    })
}

fn handle_worker_message(inner: Rc<RefCell<WebUsbInner>>, data: JsValue) {
    let msg_type = Reflect::get(&data, &JsValue::from_str("type"))
        .ok()
        .and_then(|v| v.as_string())
        .unwrap_or_default();

    match msg_type.as_str() {
        "ready" => {
            let pending = {
                let mut st = inner.borrow_mut();
                if let Some(w) = &mut st.worker {
                    w.ready = true;
                    w.pending_cmd.take().map(|cmd| (w.worker.clone(), cmd))
                } else {
                    None
                }
            };
            if let Some((worker, cmd)) = pending
                && let Err(e) = post_run_message(&worker, &cmd)
            {
                handle_worker_failure(inner, e);
            }
        }
        "init_error" | "fatal" => {
            let err = Reflect::get(&data, &JsValue::from_str("error"))
                .ok()
                .and_then(|v| v.as_string())
                .unwrap_or_else(|| "WebUSB worker error".to_owned());
            handle_worker_failure(inner, err);
        }
        "io" => {
            spawn_local(async move {
                service_sab_io(inner).await;
            });
        }
        "event" => {
            handle_worker_event(inner, data);
        }
        "done" => {
            let result_json = Reflect::get(&data, &JsValue::from_str("resultJson"))
                .ok()
                .and_then(|v| v.as_string())
                .unwrap_or_default();
            handle_worker_done(inner, &result_json);
        }
        _ => {}
    }
}

fn handle_worker_event(inner: Rc<RefCell<WebUsbInner>>, data: JsValue) {
    let kind = Reflect::get(&data, &JsValue::from_str("kind"))
        .ok()
        .and_then(|v| v.as_string())
        .unwrap_or_default();
    let json = Reflect::get(&data, &JsValue::from_str("json"))
        .ok()
        .and_then(|v| v.as_string())
        .unwrap_or_default();
    let bin = Reflect::get(&data, &JsValue::from_str("bin"))
        .ok()
        .filter(|v| !v.is_undefined() && !v.is_null())
        .map(|v| Uint8Array::new(&v).to_vec());

    let mut st = inner.borrow_mut();
    match kind.as_str() {
        "stage" => {
            if let Ok(stage) = serde_json::from_str::<PassStage>(&json)
                && let Some(active) = &mut st.active_pass
                && active.stage != PassStage::Cancelling
                && active.stage != stage
            {
                active.stage = stage;
                st.send_reply(false, Reply::Status(st.status_snapshot()));
            }
        }
        "progress" => {
            if let Ok(lines_done) = json.parse::<u32>()
                && let Some(active) = &mut st.active_pass
            {
                let clamped = lines_done.min(active.total_lines);
                if active.lines_done != clamped {
                    active.lines_done = clamped;
                    st.send_reply(false, Reply::Status(st.status_snapshot()));
                }
            }
        }
        "strip" => {
            if let (Ok(meta), Some(jpeg)) = (serde_json::from_str::<StripEventMeta>(&json), bin) {
                st.send_reply(
                    false,
                    Reply::PreviewStrip(PreviewStrip {
                        pass_id: meta.pass_id,
                        total_width: meta.total_width,
                        total_height: meta.total_height,
                        y: meta.y,
                        height: meta.height,
                        jpeg,
                    }),
                );
            }
        }
        "preview" => {
            if let (Ok(area), Some(jpeg)) = (serde_json::from_str::<ScanArea>(&json), bin) {
                st.pending_previews.push((area, jpeg));
            }
        }
        "scan_file" => {
            if let (Ok(meta), Some(bytes)) = (serde_json::from_str::<ScanEventMeta>(&json), bin) {
                while st.pending_scans.len() <= meta.index {
                    st.pending_scans.push(PendingScanArtifact {
                        ext: meta.ext.clone(),
                        mime: meta.mime.clone(),
                        bytes: None,
                        thumbnail: None,
                    });
                }
                let entry = &mut st.pending_scans[meta.index];
                entry.ext = meta.ext;
                entry.mime = meta.mime;
                entry.bytes = Some(bytes);
            }
        }
        "scan_thumb" => {
            if let (Ok(meta), Some(thumb)) = (serde_json::from_str::<ScanEventMeta>(&json), bin) {
                while st.pending_scans.len() <= meta.index {
                    st.pending_scans.push(PendingScanArtifact {
                        ext: meta.ext.clone(),
                        mime: meta.mime.clone(),
                        bytes: None,
                        thumbnail: None,
                    });
                }
                st.pending_scans[meta.index].thumbnail = Some(thumb);
            }
        }
        _ => {}
    }
}

fn handle_worker_done(inner: Rc<RefCell<WebUsbInner>>, result_json: &str) {
    let parsed: WorkerResult = serde_json::from_str(result_json).unwrap_or_else(|e| WorkerResult::Error {
        message: format!("invalid worker response: {e}"),
    });

    let mut st = inner.borrow_mut();
    if let Some(usb) = st.pending_reset_usb.take() {
        match parsed {
            WorkerResult::ResetDone { usb } => st.send_reply(true, Reply::ScannerReset { usb }),
            WorkerResult::Error { message } => {
                st.send_reply(true, Reply::Failed(ApplianceError::Refused(message)));
            }
            _ => st.send_reply(true, Reply::ScannerReset { usb }),
        }
        return;
    }
    if let Some(foreground) = st.pending_hardware.take() {
        match parsed {
            WorkerResult::HardwareDone { response } => st.send_reply(foreground, Reply::Hardware(response)),
            WorkerResult::Error { message } => {
                st.send_reply(foreground, Reply::Failed(ApplianceError::Refused(message)));
            }
            WorkerResult::Cancelled => {
                st.send_reply(
                    foreground,
                    Reply::Failed(ApplianceError::Refused("hardware command cancelled".to_owned())),
                );
            }
            _ => {}
        }
        return;
    }

    let Some(active) = st.active_pass.take() else {
        return;
    };
    let pending_previews = std::mem::take(&mut st.pending_previews);
    let pending_scans = std::mem::take(&mut st.pending_scans);
    let now = st.pending_now;

    let (outcome, exposure) = match parsed {
        WorkerResult::PassDone { kind, exposure } => {
            st.previews.push_batch(pending_previews);
            if kind == PassKind::Scan && !pending_scans.is_empty() {
                let ext = pending_scans[0].ext.clone();
                let names = st.pick_unique_names(now, &ext, pending_scans.len());
                let mut created = Vec::with_capacity(names.len());
                for (name, artifact) in names.into_iter().zip(pending_scans) {
                    let bytes = artifact.bytes.unwrap_or_default();
                    let thumbnail = artifact.thumbnail.unwrap_or_default();
                    let scan = Scan {
                        name,
                        modified: now,
                        size: bytes.len() as u64,
                    };
                    created.push(scan.clone());
                    st.scans.insert(
                        0,
                        LocalScan {
                            meta: scan,
                            mime: artifact.mime,
                            bytes: bytes.into(),
                            thumbnail: thumbnail.into(),
                        },
                    );
                }
                (PassOutcome::Scanned { scans: created }, exposure)
            } else {
                (PassOutcome::Previewed, exposure)
            }
        }
        WorkerResult::Cancelled => (PassOutcome::Cancelled, None),
        WorkerResult::Error { message } => (PassOutcome::Failed { message }, None),
        WorkerResult::ResetDone { .. } | WorkerResult::HardwareDone { .. } => (PassOutcome::Previewed, None),
    };

    st.last_pass = Some(FinishedPass {
        id: active.id,
        kind: active.kind,
        outcome,
        exposure,
    });
    st.send_reply(false, Reply::Status(st.status_snapshot()));
}

fn handle_worker_failure(inner: Rc<RefCell<WebUsbInner>>, message: String) {
    let mut st = inner.borrow_mut();
    if let Some(worker) = st.worker.take() {
        worker.terminate();
    }
    st.pending_previews.clear();
    st.pending_scans.clear();
    if st.pending_reset_usb.take().is_some() {
        st.send_reply(true, Reply::Failed(ApplianceError::Refused(message)));
        return;
    }
    if let Some(foreground) = st.pending_hardware.take() {
        st.send_reply(foreground, Reply::Failed(ApplianceError::Refused(message)));
        return;
    }
    if let Some(active) = st.active_pass.take() {
        st.last_pass = Some(FinishedPass {
            id: active.id,
            kind: active.kind,
            outcome: PassOutcome::Failed { message },
            exposure: None,
        });
        st.send_reply(false, Reply::Status(st.status_snapshot()));
    } else {
        st.send_reply(false, Reply::Failed(ApplianceError::Refused(message)));
    }
}

async fn service_sab_io(inner: Rc<RefCell<WebUsbInner>>) {
    let (device, ep_in, ep_out, ctrl, payload) = {
        let st = inner.borrow();
        let Some(w) = &st.worker else {
            return;
        };
        let Some(dev) = &st.connected else {
            write_sab_error(&w.ctrl, &w.payload, "USB device is not connected");
            return;
        };
        (
            dev.device.clone(),
            dev.ep_in,
            dev.ep_out,
            w.ctrl.clone(),
            w.payload.clone(),
        )
    };

    let op = js_sys::Atomics::load(&ctrl, CTRL_OP).unwrap_or(0);
    let req_len = js_sys::Atomics::load(&ctrl, CTRL_REQ_LEN).unwrap_or(0) as u32;
    let timeout_ms =
        js_sys::Atomics::load(&ctrl, CTRL_TIMEOUT_MS).unwrap_or(USB_BULK_TIMEOUT_MS as i32) as u32;

    match op {
        OP_WRITE_BULK => {
            // WebUSB rejects SharedArrayBuffer-backed views; `.slice()` makes a regular Uint8Array.
            let bytes = payload.slice(0, req_len);
            let res = race_timeout(
                call_js_promise(&device, "transferOut", &[JsValue::from(ep_out), bytes.into()]),
                timeout_ms,
                format!("USB bulk OUT timed out after {timeout_ms}ms"),
            )
            .await;
            match res {
                Ok(val) => {
                    let status = Reflect::get(&val, &JsValue::from_str("status"))
                        .ok()
                        .and_then(|v| v.as_string())
                        .unwrap_or_default();
                    match status.as_str() {
                        "ok" => {
                            let written = Reflect::get(&val, &JsValue::from_str("bytesWritten"))
                                .ok()
                                .and_then(|v| v.as_f64())
                                .unwrap_or(0.0) as i32;
                            let _ = js_sys::Atomics::store(&ctrl, CTRL_RESP_LEN, written);
                            let _ = js_sys::Atomics::store(&ctrl, CTRL_STATE, STATE_OK);
                            let _ = js_sys::Atomics::notify(&ctrl, CTRL_STATE);
                        }
                        "stall" => {
                            let _ = call_js_promise(
                                &device,
                                "clearHalt",
                                &[JsValue::from_str("out"), JsValue::from(ep_out)],
                            )
                            .await;
                            write_sab_error(&ctrl, &payload, "USB OUT endpoint stalled (halt cleared)");
                        }
                        other => {
                            write_sab_error(&ctrl, &payload, &format!("USB bulk OUT status '{other}'"));
                        }
                    }
                }
                Err(err) => write_sab_error(&ctrl, &payload, &err),
            }
        }
        OP_READ_BULK => {
            let res = race_timeout(
                call_js_promise(
                    &device,
                    "transferIn",
                    &[JsValue::from(ep_in), JsValue::from(req_len)],
                ),
                timeout_ms,
                format!("USB bulk IN timed out after {timeout_ms}ms"),
            )
            .await;
            match res {
                Ok(val) => {
                    let status = Reflect::get(&val, &JsValue::from_str("status"))
                        .ok()
                        .and_then(|v| v.as_string())
                        .unwrap_or_default();
                    match status.as_str() {
                        "ok" => {
                            let data_view =
                                Reflect::get(&val, &JsValue::from_str("data")).unwrap_or(JsValue::NULL);
                            let len = copy_dataview_to_payload(&data_view, &payload);
                            let _ = js_sys::Atomics::store(&ctrl, CTRL_RESP_LEN, len as i32);
                            let _ = js_sys::Atomics::store(&ctrl, CTRL_STATE, STATE_OK);
                            let _ = js_sys::Atomics::notify(&ctrl, CTRL_STATE);
                        }
                        "stall" => {
                            let _ = call_js_promise(
                                &device,
                                "clearHalt",
                                &[JsValue::from_str("in"), JsValue::from(ep_in)],
                            )
                            .await;
                            write_sab_error(&ctrl, &payload, "USB IN endpoint stalled (halt cleared)");
                        }
                        "babble" => {
                            write_sab_error(&ctrl, &payload, "USB IN endpoint babble");
                        }
                        other => {
                            write_sab_error(&ctrl, &payload, &format!("USB bulk IN status '{other}'"));
                        }
                    }
                }
                Err(err) => write_sab_error(&ctrl, &payload, &err),
            }
        }
        OP_USB_RESET => {
            let res = race_timeout(
                async {
                    call_js_promise(&device, "reset", &[]).await?;
                    ensure_claimed(&device).await
                },
                timeout_ms,
                format!("USB reset timed out after {timeout_ms}ms"),
            )
            .await;
            match res {
                Ok(()) => {
                    let _ = js_sys::Atomics::store(&ctrl, CTRL_RESP_LEN, 0);
                    let _ = js_sys::Atomics::store(&ctrl, CTRL_STATE, STATE_OK);
                    let _ = js_sys::Atomics::notify(&ctrl, CTRL_STATE);
                }
                Err(err) => write_sab_error(&ctrl, &payload, &err),
            }
        }
        other => write_sab_error(&ctrl, &payload, &format!("unknown WebUSB op {other}")),
    }
}

fn copy_dataview_to_payload(data_view: &JsValue, payload: &Uint8Array) -> u32 {
    if data_view.is_null() || data_view.is_undefined() {
        return 0;
    }
    let Ok(buffer) = Reflect::get(data_view, &JsValue::from_str("buffer")) else {
        return 0;
    };
    let byte_offset = Reflect::get(data_view, &JsValue::from_str("byteOffset"))
        .ok()
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0) as u32;
    let byte_length = Reflect::get(data_view, &JsValue::from_str("byteLength"))
        .ok()
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0) as u32;
    let clamped = byte_length.min(payload.length());
    let view = Uint8Array::new_with_byte_offset_and_length(&buffer, byte_offset, clamped);
    payload.set(&view, 0);
    clamped
}

fn write_sab_error(ctrl: &Int32Array, payload: &Uint8Array, message: &str) {
    let bytes = message.as_bytes();
    let len = bytes.len().min(payload.length() as usize);
    let tmp = Uint8Array::from(&bytes[..len]);
    payload.set(&tmp, 0);
    let _ = js_sys::Atomics::store(ctrl, CTRL_RESP_LEN, len as i32);
    let _ = js_sys::Atomics::store(ctrl, CTRL_STATE, STATE_ERR);
    let _ = js_sys::Atomics::notify(ctrl, CTRL_STATE);
}

// ============================================================================
// WebUSB JS helpers (no unstable web-sys feature flags required)
// ============================================================================

fn navigator_usb() -> Result<JsValue, String> {
    let window = web_sys::window().ok_or_else(|| "missing browser window".to_owned())?;
    let usb = Reflect::get(&window.navigator(), &JsValue::from_str("usb")).map_err(js_error_string)?;
    if usb.is_undefined() || usb.is_null() {
        return Err("WebUSB is not available in this browser".to_owned());
    }
    Ok(usb)
}

fn install_disconnect_listener(inner: Rc<RefCell<WebUsbInner>>) {
    let Ok(usb) = navigator_usb() else {
        return;
    };
    let inner_cb = Rc::clone(&inner);
    let cb = Closure::<dyn FnMut(JsValue)>::new(move |ev: JsValue| {
        let ev_dev = Reflect::get(&ev, &JsValue::from_str("device")).unwrap_or(JsValue::NULL);
        let mut st = inner_cb.borrow_mut();
        let is_ours = st
            .connected
            .as_ref()
            .is_some_and(|c| Object::is(&c.device, &ev_dev));
        if is_ours {
            st.tear_down_device();
            st.send_reply(false, Reply::WebUsbDisconnected);
        }
    });
    if let Ok(add_fn) = Reflect::get(&usb, &JsValue::from_str("addEventListener"))
        && let Ok(func) = add_fn.dyn_into::<Function>()
    {
        let _ = func.call2(
            &usb,
            &JsValue::from_str("disconnect"),
            cb.as_ref().unchecked_ref(),
        );
        inner.borrow_mut()._disconnect_listener = Some(cb);
    }
}

async fn request_and_open_v600() -> Result<ConnectedDevice, String> {
    let usb = navigator_usb()?;
    let filter = Object::new();
    let _ = Reflect::set(&filter, &JsValue::from_str("vendorId"), &JsValue::from(EPSON_VID));
    let _ = Reflect::set(&filter, &JsValue::from_str("productId"), &JsValue::from(V600_PID));
    let filters = Array::new();
    filters.push(&filter);
    let options = Object::new();
    let _ = Reflect::set(&options, &JsValue::from_str("filters"), &filters);

    let device = call_js_promise(&usb, "requestDevice", &[options.into()]).await?;
    open_v600_device(device).await
}

async fn find_permitted_and_open_v600() -> Result<Option<ConnectedDevice>, String> {
    let usb = navigator_usb()?;
    let devices_val = call_js_promise(&usb, "getDevices", &[]).await?;
    let devices = Array::from(&devices_val);
    for i in 0..devices.length() {
        let dev = devices.get(i);
        let vid = Reflect::get(&dev, &JsValue::from_str("vendorId"))
            .ok()
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0) as u16;
        let pid = Reflect::get(&dev, &JsValue::from_str("productId"))
            .ok()
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0) as u16;
        if vid == EPSON_VID && pid == V600_PID {
            return Ok(Some(open_v600_device(dev).await?));
        }
    }
    Ok(None)
}

async fn open_v600_device(device: JsValue) -> Result<ConnectedDevice, String> {
    let opened = Reflect::get(&device, &JsValue::from_str("opened"))
        .ok()
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if !opened {
        call_js_promise(&device, "open", &[]).await.map_err(|e| {
            format!("failed to open USB device: {e} (close Image Capture / Epson Scan if open)")
        })?;
    }
    ensure_claimed(&device).await?;
    let (ep_in, ep_out) = detect_bulk_endpoints(&device);

    let product = Reflect::get(&device, &JsValue::from_str("productName"))
        .ok()
        .and_then(|v| v.as_string())
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "Perfection V600 Photo".to_owned());

    Ok(ConnectedDevice {
        device,
        label: product,
        ep_in,
        ep_out,
    })
}

async fn ensure_claimed(device: &JsValue) -> Result<(), String> {
    let cfg = Reflect::get(device, &JsValue::from_str("configuration")).unwrap_or(JsValue::NULL);
    let cfg_val = if cfg.is_null() || cfg.is_undefined() {
        None
    } else {
        Reflect::get(&cfg, &JsValue::from_str("configurationValue"))
            .ok()
            .and_then(|v| v.as_f64())
            .map(|v| v as u32)
    };
    if cfg_val != Some(1) {
        call_js_promise(device, "selectConfiguration", &[JsValue::from(1)]).await?;
    }
    call_js_promise(device, "claimInterface", &[JsValue::from(0)])
        .await
        .map_err(|e| {
            format!("failed to claim USB interface 0: {e} (another app or driver may be using the scanner)")
        })?;
    Ok(())
}

/// Inspects WebUSB `device.configuration.interfaces[0].alternate.endpoints` to find
/// interface 0's Bulk IN and Bulk OUT endpoint numbers (without the `0x80` direction bit).
fn detect_bulk_endpoints(device: &JsValue) -> (u8, u8) {
    let mut ep_in = 1u8;
    let mut ep_out = 2u8;
    let mut found_in = false;
    let mut found_out = false;

    let Ok(cfg) = Reflect::get(device, &JsValue::from_str("configuration")) else {
        return (ep_in, ep_out);
    };
    let Ok(ifaces_val) = Reflect::get(&cfg, &JsValue::from_str("interfaces")) else {
        return (ep_in, ep_out);
    };
    let ifaces = Array::from(&ifaces_val);
    for i in 0..ifaces.length() {
        let iface = ifaces.get(i);
        let iface_num = Reflect::get(&iface, &JsValue::from_str("interfaceNumber"))
            .ok()
            .and_then(|v| v.as_f64())
            .unwrap_or(-1.0) as i32;
        if iface_num != 0 {
            continue;
        }
        let Ok(alt) = Reflect::get(&iface, &JsValue::from_str("alternate")) else {
            continue;
        };
        let Ok(eps_val) = Reflect::get(&alt, &JsValue::from_str("endpoints")) else {
            continue;
        };
        let eps = Array::from(&eps_val);
        for j in 0..eps.length() {
            let ep = eps.get(j);
            let ty = Reflect::get(&ep, &JsValue::from_str("type"))
                .ok()
                .and_then(|v| v.as_string())
                .unwrap_or_default();
            if ty != "bulk" {
                continue;
            }
            let dir = Reflect::get(&ep, &JsValue::from_str("direction"))
                .ok()
                .and_then(|v| v.as_string())
                .unwrap_or_default();
            let num = Reflect::get(&ep, &JsValue::from_str("endpointNumber"))
                .ok()
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0) as u8;
            if dir == "in" && !found_in && num != 0 {
                ep_in = num;
                found_in = true;
            } else if dir == "out" && !found_out && num != 0 {
                ep_out = num;
                found_out = true;
            }
        }
    }
    (ep_in, ep_out)
}

async fn call_js_promise(target: &JsValue, method: &str, args: &[JsValue]) -> Result<JsValue, String> {
    let func_val = Reflect::get(target, &JsValue::from_str(method)).map_err(js_error_string)?;
    let func = func_val
        .dyn_into::<Function>()
        .map_err(|_| format!("JS method '{method}' not found"))?;
    let js_args = Array::new();
    for a in args {
        js_args.push(a);
    }
    let promise_val = func.apply(target, &js_args).map_err(js_error_string)?;
    let promise = promise_val
        .dyn_into::<Promise>()
        .map_err(|_| format!("JS method '{method}' did not return a Promise"))?;
    JsFuture::from(promise).await.map_err(js_error_string)
}

async fn race_timeout<F, T>(fut: F, timeout_ms: u32, timeout_msg: String) -> Result<T, String>
where
    F: std::future::Future<Output = Result<T, String>>,
{
    let Some(window) = web_sys::window() else {
        return fut.await;
    };
    let timeout_promise = Promise::new(&mut |resolve, _| {
        let _ = window.set_timeout_with_callback_and_timeout_and_arguments_0(&resolve, timeout_ms as i32);
    });
    let mut fut = std::pin::pin!(fut);
    let mut timeout_fut = std::pin::pin!(JsFuture::from(timeout_promise));
    std::future::poll_fn(|cx| {
        if let std::task::Poll::Ready(res) = fut.as_mut().poll(cx) {
            return std::task::Poll::Ready(res);
        }
        if timeout_fut.as_mut().poll(cx).is_ready() {
            return std::task::Poll::Ready(Err(timeout_msg.clone()));
        }
        std::task::Poll::Pending
    })
    .await
}

fn create_js_blob_url(script: &str) -> Result<String, String> {
    let parts = Array::new();
    parts.push(&JsValue::from_str(script));
    let opts = BlobPropertyBag::new();
    opts.set_type("text/javascript");
    let blob = Blob::new_with_str_sequence_and_options(&parts, &opts).map_err(js_error_string)?;
    Url::create_object_url_with_blob(&blob).map_err(js_error_string)
}

fn trigger_browser_download(filename: &str, mime: &str, bytes: &[u8]) -> Result<(), String> {
    let window = web_sys::window().ok_or_else(|| "missing browser window".to_owned())?;
    let document = window
        .document()
        .ok_or_else(|| "missing browser document".to_owned())?;
    let parts = Array::new();
    parts.push(&Uint8Array::from(bytes));
    let opts = BlobPropertyBag::new();
    opts.set_type(mime);
    let blob = Blob::new_with_u8_array_sequence_and_options(&parts, &opts).map_err(js_error_string)?;
    let url = Url::create_object_url_with_blob(&blob).map_err(js_error_string)?;

    let anchor: HtmlAnchorElement = document
        .create_element("a")
        .map_err(js_error_string)?
        .dyn_into()
        .map_err(|_| "failed to create anchor element".to_owned())?;
    anchor.set_href(&url);
    anchor.set_download(filename);
    if let Some(body) = document.body() {
        let _ = body.append_child(&anchor);
        anchor.click();
        let _ = body.remove_child(&anchor);
    } else {
        anchor.click();
    }

    // Revoke after a short delay so the browser finishes initiating the download.
    let revoke_url = url.clone();
    let cb = Closure::once(move || {
        let _ = Url::revoke_object_url(&revoke_url);
    });
    let _ = window.set_timeout_with_callback_and_timeout_and_arguments_0(cb.as_ref().unchecked_ref(), 60_000);
    cb.forget();
    Ok(())
}

fn js_error_string(val: JsValue) -> String {
    if let Some(s) = val.as_string() {
        return s;
    }
    if let Ok(msg) = Reflect::get(&val, &JsValue::from_str("message"))
        && let Some(s) = msg.as_string()
    {
        if let Ok(name) = Reflect::get(&val, &JsValue::from_str("name"))
            && let Some(n) = name.as_string()
        {
            return format!("{n}: {s}");
        }
        return s;
    }
    format!("{val:?}")
}
