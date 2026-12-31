//! The typed edge to the appliance's HTTP + WebSocket API (and, in browser builds, an optional
//! local WebUSB backend talking directly to a plugged-in Epson Perfection V600). Nothing asked of
//! the appliance is waited for: each answer arrives later as a [`Reply`], and live pass progress
//! and incremental preview strips stream asynchronously.

use std::sync::mpsc::{Receiver, Sender, channel};

use eframe::egui;
use epson_v600::hardware::{HardwareCommand, HardwareResponse};
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::{
    ActivePass, PreviewInfo, PreviewStrip, ResetRequest, ScanArea, ScanSettings, ScannerStatus, Source,
};
use ewebsock::{WsEvent, WsMessage, WsReceiver, WsSender};

#[cfg(target_arch = "wasm32")]
use crate::webusb::{WebUsbBackend, WebUsbSupport, is_standalone_usb_url, webusb_support};

const WS_RECONNECT_DELAY_SECS: f64 = 2.0;
const PREVIEW_AREA_HEADER: &str = "x-preview-area";

/// A stored preview fetched from the appliance: its ID, scanned area, and JPEG bytes.
pub struct Preview {
    pub id: u64,
    pub area: ScanArea,
    pub jpeg: Vec<u8>,
}

pub(crate) struct PendingReply {
    pub(crate) foreground: bool,
    pub(crate) reply: Reply,
}

struct WsConnection {
    _sender: WsSender,
    receiver: WsReceiver,
}

pub struct Appliance {
    origin: String,
    ctx: egui::Context,
    answered: Sender<PendingReply>,
    replies: Receiver<PendingReply>,
    awaited: usize,
    ws: Option<WsConnection>,
    ws_reconnect_at: Option<f64>,
    #[cfg(target_arch = "wasm32")]
    webusb: WebUsbBackend,
    #[cfg(target_arch = "wasm32")]
    use_webusb: bool,
    #[cfg(target_arch = "wasm32")]
    standalone_usb: bool,
}

/// The appliance's answer to one thing asked of it, or a live push event.
pub enum Reply {
    Scans(Vec<Scan>),
    PassStarted(ActivePass),
    Status(ScannerStatus),
    PassCancelled(ScannerStatus),
    /// An incremental horizontal JPEG strip of the active pass's preview.
    PreviewStrip(PreviewStrip),
    /// Metadata of all stored previews currently kept on the appliance.
    Previews(Vec<PreviewInfo>),
    /// One fetched stored preview JPEG.
    PreviewImage(Preview),
    PreviewCleared,
    ScannerReset {
        usb: bool,
    },
    Hardware(HardwareResponse),
    Renamed(Scan),
    Removed(ScanName),
    #[cfg(target_arch = "wasm32")]
    WebUsbConnected {
        device_name: String,
    },
    #[cfg(target_arch = "wasm32")]
    WebUsbDisconnected,
    Failed(ApplianceError),
}

#[derive(Debug, thiserror::Error)]
pub enum ApplianceError {
    #[error("cannot reach the appliance: {0}")]
    Unreachable(String),
    /// The appliance's own words for why it did not do what was asked.
    #[error("{0}")]
    Refused(String),
    #[error("the appliance and this UI do not understand each other: {0}")]
    Misunderstood(#[from] serde_json::Error),
}

impl Appliance {
    /// The appliance served at `origin`, such as `http://epson-v600`.
    pub fn at(origin: String, ctx: egui::Context) -> Self {
        let (answered, replies) = channel();
        #[cfg(target_arch = "wasm32")]
        let standalone_usb = is_standalone_usb_url();
        #[cfg(target_arch = "wasm32")]
        let webusb = WebUsbBackend::new(ctx.clone(), answered.clone());

        let mut appliance = Self {
            origin: origin.trim_end_matches('/').to_owned(),
            ctx,
            answered,
            replies,
            awaited: 0,
            ws: None,
            ws_reconnect_at: None,
            #[cfg(target_arch = "wasm32")]
            webusb,
            #[cfg(target_arch = "wasm32")]
            use_webusb: standalone_usb,
            #[cfg(target_arch = "wasm32")]
            standalone_usb,
        };

        #[cfg(target_arch = "wasm32")]
        if appliance.standalone_usb {
            appliance.webusb.try_auto_reconnect();
            return appliance;
        }

        appliance.connect_ws(0.0);
        appliance
    }

    #[cfg(target_arch = "wasm32")]
    pub fn is_standalone_usb(&self) -> bool {
        self.standalone_usb
    }

    #[cfg(target_arch = "wasm32")]
    pub fn webusb_device_label(&self) -> Option<String> {
        self.webusb.device_label()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn webusb_is_connected(&self) -> bool {
        self.webusb.is_connected()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn webusb_is_connecting(&self) -> bool {
        self.webusb.is_connecting()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn webusb_support(&self) -> WebUsbSupport {
        webusb_support()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn connect_webusb(&mut self) {
        self.webusb.connect();
    }

    #[cfg(target_arch = "wasm32")]
    pub fn disconnect_webusb(&mut self) {
        self.webusb.disconnect();
    }

    fn ws_url(&self) -> String {
        let base = if let Some(rest) = self.origin.strip_prefix("https://") {
            format!("wss://{rest}")
        } else if let Some(rest) = self.origin.strip_prefix("http://") {
            format!("ws://{rest}")
        } else {
            self.origin.clone()
        };
        format!("{base}/api/v1/pass/ws")
    }

    fn connect_ws(&mut self, now: f64) {
        let url = self.ws_url();
        let ctx = self.ctx.clone();
        match ewebsock::connect_with_wakeup(url, ewebsock::Options::default(), move || {
            ctx.request_repaint();
        }) {
            Ok((sender, receiver)) => {
                self.ws = Some(WsConnection {
                    _sender: sender,
                    receiver,
                });
                self.ws_reconnect_at = None;
            }
            Err(_) => {
                self.ws = None;
                self.ws_reconnect_at = Some(now + WS_RECONNECT_DELAY_SECS);
            }
        }
    }

    #[cfg(target_arch = "wasm32")]
    fn push_local(&self, foreground: bool, reply: Reply) {
        let _ = self.answered.send(PendingReply { foreground, reply });
        self.ctx.request_repaint();
    }

    /// How many foreground replies are still to come.
    pub fn awaited(&self) -> usize {
        self.awaited
    }

    /// The replies and WebSocket push events that have arrived since the last call.
    pub fn replies(&mut self, now: f64) -> Vec<Reply> {
        let mut out = Vec::new();
        #[cfg(target_arch = "wasm32")]
        let mut reconnect_ws = false;
        while let Ok(pending) = self.replies.try_recv() {
            if pending.foreground {
                self.awaited = self.awaited.saturating_sub(1);
            }
            #[cfg(target_arch = "wasm32")]
            match &pending.reply {
                Reply::WebUsbConnected { .. } => {
                    self.use_webusb = true;
                    self.ws = None;
                    self.ws_reconnect_at = None;
                    reconnect_ws = false;
                }
                Reply::WebUsbDisconnected if !self.standalone_usb => {
                    self.use_webusb = false;
                    reconnect_ws = true;
                }
                _ => {}
            }
            out.push(pending.reply);
        }

        #[cfg(target_arch = "wasm32")]
        if reconnect_ws {
            self.connect_ws(now);
        }

        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            return out;
        }

        let mut disconnected = false;
        if let Some(ws) = &self.ws {
            while let Some(event) = ws.receiver.try_recv() {
                match event {
                    WsEvent::Opened => {}
                    WsEvent::Message(WsMessage::Text(text)) => {
                        if let Ok(status) = serde_json::from_str::<ScannerStatus>(&text) {
                            out.push(Reply::Status(status));
                        }
                    }
                    WsEvent::Message(WsMessage::Binary(bytes)) => {
                        if let Some(strip) = PreviewStrip::decode(&bytes) {
                            out.push(Reply::PreviewStrip(strip));
                        }
                    }
                    WsEvent::Message(_) => {}
                    WsEvent::Error(_) | WsEvent::Closed => {
                        disconnected = true;
                        break;
                    }
                }
            }
        }
        if disconnected {
            self.ws = None;
            self.ws_reconnect_at = Some(now + WS_RECONNECT_DELAY_SECS);
        }
        if self.ws.is_none()
            && let Some(at) = self.ws_reconnect_at
        {
            if now >= at {
                self.connect_ws(now);
            } else {
                self.ctx.request_repaint_after_secs((at - now).max(0.1) as f32);
            }
        }

        out
    }

    /// Where a scan is downloaded from.
    pub fn scan_url(&self, name: &ScanName) -> String {
        format!(
            "{}/api/v1/scans/{}",
            self.origin,
            urlencoding::encode(name.as_str())
        )
    }

    pub fn thumbnail_url(&self, name: &ScanName) -> String {
        format!("{}/thumbnail", self.scan_url(name))
    }

    /// Image source for a scan's thumbnail (HTTP URL in appliance mode, in-memory bytes in WebUSB mode).
    pub fn thumbnail_image(&self, name: &ScanName) -> egui::ImageSource<'static> {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb
            && let Some(bytes) = self.webusb.thumbnail_bytes(name)
        {
            return egui::ImageSource::Bytes {
                uri: format!("bytes://webusb-thumb/{name}.jpg").into(),
                bytes: egui::load::Bytes::Shared(bytes),
            };
        }
        egui::ImageSource::Uri(self.thumbnail_url(name).into())
    }

    /// Initiates a download of `name` (opens the appliance URL, or triggers a browser Blob download in WebUSB mode).
    pub fn download_scan(&self, ctx: &egui::Context, name: &ScanName) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            if let Err(err) = self.webusb.download_scan(name) {
                self.push_local(false, Reply::Failed(ApplianceError::Refused(err)));
            }
            return;
        }
        ctx.open_url(egui::OpenUrl::same_tab(self.scan_url(name)));
    }

    pub fn list_scans(&mut self) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            let scans = self.webusb.list_scans();
            self.push_local(false, Reply::Scans(scans));
            return;
        }
        let request = ehttp::Request::get(format!("{}/api/v1/scans", self.origin));
        self.ask(Ok(request), |response| Ok(Reply::Scans(response.json()?)));
    }

    pub fn scan(&mut self, settings: &ScanSettings) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            match self
                .webusb
                .start_pass(epson_v600::scanner::PassKind::Scan, settings)
            {
                Ok(active) => self.push_local(false, Reply::PassStarted(active)),
                Err(err) => self.push_local(false, Reply::Failed(ApplianceError::Refused(err))),
            }
            return;
        }
        let request = ehttp::Request::post_json(format!("{}/api/v1/scans", self.origin), settings);
        self.ask(request, |response| Ok(Reply::PassStarted(response.json()?)));
    }

    pub fn preview(&mut self, settings: &ScanSettings) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            match self
                .webusb
                .start_pass(epson_v600::scanner::PassKind::Preview, settings)
            {
                Ok(active) => self.push_local(false, Reply::PassStarted(active)),
                Err(err) => self.push_local(false, Reply::Failed(ApplianceError::Refused(err))),
            }
            return;
        }
        let request = ehttp::Request::post_json(format!("{}/api/v1/preview", self.origin), settings);
        self.ask(request, |response| Ok(Reply::PassStarted(response.json()?)));
    }

    pub fn cancel_pass(&mut self) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            let status = self.webusb.cancel_pass();
            self.push_local(false, Reply::PassCancelled(status));
            return;
        }
        let request = ehttp::Request::delete(&format!("{}/api/v1/pass", self.origin));
        self.send(false, Ok(request), |response| {
            Ok(Reply::PassCancelled(response.json()?))
        });
    }

    pub fn list_previews(&mut self) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            let infos = self.webusb.list_previews();
            self.push_local(false, Reply::Previews(infos));
            return;
        }
        let request = ehttp::Request::get(format!("{}/api/v1/previews", self.origin));
        self.send(false, Ok(request), |response| {
            Ok(Reply::Previews(response.json()?))
        });
    }

    pub fn fetch_preview_by_id(&mut self, id: u64) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            if let Some(preview) = self.webusb.preview_by_id(id) {
                self.push_local(false, Reply::PreviewImage(preview));
            }
            return;
        }
        let request = ehttp::Request::get(format!("{}/api/v1/previews/{id}", self.origin));
        let (answered, ctx) = (self.answered.clone(), self.ctx.clone());
        ehttp::fetch(request.with_timeout(None), move |response| {
            let reply = match response {
                Err(unreachable) => Reply::Failed(ApplianceError::Unreachable(unreachable)),
                // A preview may be evicted/cleared while its fetch is in flight; ignore 404.
                Ok(response) if response.status == 404 => return,
                Ok(response) if !response.ok => {
                    let reason = response.text().unwrap_or(&response.status_text).to_owned();
                    Reply::Failed(ApplianceError::Refused(reason))
                }
                Ok(response) => {
                    let parsed = match response.headers.get(PREVIEW_AREA_HEADER) {
                        Some(raw) => serde_json::from_str::<ScanArea>(raw).map_err(ApplianceError::from),
                        None => Ok(ScanArea::whole(Source::Flatbed)),
                    };
                    match parsed {
                        Ok(area) => Reply::PreviewImage(Preview {
                            id,
                            area,
                            jpeg: response.bytes,
                        }),
                        Err(err) => Reply::Failed(err),
                    }
                }
            };
            let _ = answered.send(PendingReply {
                foreground: false,
                reply,
            });
            ctx.request_repaint();
        });
    }

    pub fn clear_preview(&mut self) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            self.webusb.clear_preview();
            self.push_local(false, Reply::PreviewCleared);
            return;
        }
        let request = ehttp::Request::delete(&format!("{}/api/v1/preview", self.origin));
        self.ask(Ok(request), |_| Ok(Reply::PreviewCleared));
    }

    pub fn reset_scanner(&mut self, usb: bool) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            self.awaited += 1;
            if let Err(err) = self.webusb.reset_scanner(usb) {
                self.push_local(true, Reply::Failed(ApplianceError::Refused(err)));
            }
            return;
        }
        let request = ehttp::Request::post_json(
            format!("{}/api/v1/scanner/reset", self.origin),
            &ResetRequest { usb },
        );
        self.ask(request, move |_| Ok(Reply::ScannerReset { usb }));
    }

    /// Executes a hardware or diagnostic command in the foreground (shows busy spinner overlay).
    pub fn hardware(&mut self, cmd: HardwareCommand) {
        self.hardware_request(cmd, true);
    }

    /// Executes a hardware or diagnostic command in the background (no modal overlay; used for
    /// offline capability fetches and live button polling).
    pub fn hardware_background(&mut self, cmd: HardwareCommand) {
        self.hardware_request(cmd, false);
    }

    fn hardware_request(&mut self, cmd: HardwareCommand, foreground: bool) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            if foreground {
                self.awaited += 1;
            }
            if let Err(err) = self.webusb.hardware(cmd, foreground) {
                self.push_local(foreground, Reply::Failed(ApplianceError::Refused(err)));
            }
            return;
        }
        let request = ehttp::Request::post_json(format!("{}/api/v1/hardware", self.origin), &cmd);
        self.send(foreground, request, |response| {
            Ok(Reply::Hardware(response.json()?))
        });
    }

    /// Downloads the embedded `esfwA1.bin` firmware image.
    pub fn download_firmware(&self, ctx: &egui::Context) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            if let Err(err) = self.webusb.download_firmware() {
                self.push_local(false, Reply::Failed(ApplianceError::Refused(err)));
            }
            return;
        }
        ctx.open_url(egui::OpenUrl::same_tab(format!(
            "{}/api/v1/firmware",
            self.origin
        )));
    }

    pub fn rename(&mut self, name: &ScanName, new_name: &ScanName) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            match self.webusb.rename(name, new_name) {
                Ok(scan) => self.push_local(false, Reply::Renamed(scan)),
                Err(err) => self.push_local(false, Reply::Failed(ApplianceError::Refused(err))),
            }
            return;
        }
        let request = ehttp::Request::put_json(self.scan_url(name), new_name);
        self.ask(request, |response| Ok(Reply::Renamed(response.json()?)));
    }

    pub fn remove(&mut self, name: ScanName) {
        #[cfg(target_arch = "wasm32")]
        if self.use_webusb {
            match self.webusb.remove(&name) {
                Ok(()) => self.push_local(false, Reply::Removed(name)),
                Err(err) => self.push_local(false, Reply::Failed(ApplianceError::Refused(err))),
            }
            return;
        }
        let request = ehttp::Request::delete(&self.scan_url(&name));
        self.ask(Ok(request), |_| Ok(Reply::Removed(name)));
    }

    /// Sends a foreground request; `read` turns the appliance's agreement into the reply.
    fn ask(
        &mut self,
        request: serde_json::Result<ehttp::Request>,
        read: impl FnOnce(ehttp::Response) -> Result<Reply, ApplianceError> + Send + 'static,
    ) {
        self.send(true, request, read);
    }

    fn send(
        &mut self,
        foreground: bool,
        request: serde_json::Result<ehttp::Request>,
        read: impl FnOnce(ehttp::Response) -> Result<Reply, ApplianceError> + Send + 'static,
    ) {
        if foreground {
            self.awaited += 1;
        }
        let (answered, ctx) = (self.answered.clone(), self.ctx.clone());
        // A reply nobody is left to receive is a reply to a window that has closed.
        let answer = move |reply| {
            let _ = answered.send(PendingReply { foreground, reply });
            ctx.request_repaint();
        };
        match request {
            Err(unsendable) => answer(Reply::Failed(unsendable.into())),
            Ok(request) => ehttp::fetch(request.with_timeout(None), move |response| {
                answer(match response {
                    Err(unreachable) => Reply::Failed(ApplianceError::Unreachable(unreachable)),
                    Ok(response) if !response.ok => {
                        let reason = response.text().unwrap_or(&response.status_text).to_owned();
                        Reply::Failed(ApplianceError::Refused(reason))
                    }
                    Ok(response) => read(response).unwrap_or_else(Reply::Failed),
                });
            }),
        }
    }
}
