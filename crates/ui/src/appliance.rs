//! The typed edge to the appliance's HTTP + WebSocket API. Nothing asked of the appliance is
//! waited for: each answer arrives later as a [`Reply`], and live pass progress and incremental
//! preview strips stream over a persistent WebSocket.

use std::sync::mpsc::{Receiver, Sender, channel};

use eframe::egui;
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::{
    ActivePass, PreviewInfo, PreviewStrip, ResetRequest, ScanArea, ScanSettings, ScannerStatus, Source,
};
use ewebsock::{WsEvent, WsMessage, WsReceiver, WsSender};

const WS_RECONNECT_DELAY_SECS: f64 = 2.0;
const PREVIEW_AREA_HEADER: &str = "x-preview-area";

/// A stored preview fetched from the appliance: its ID, scanned area, and JPEG bytes.
pub struct Preview {
    pub id: u64,
    pub area: ScanArea,
    pub jpeg: Vec<u8>,
}

struct PendingReply {
    foreground: bool,
    reply: Reply,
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
}

/// The appliance's answer to one thing asked of it, or a live WebSocket event.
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
    Renamed(Scan),
    Removed(ScanName),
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
        let mut appliance = Self {
            origin: origin.trim_end_matches('/').to_owned(),
            ctx,
            answered,
            replies,
            awaited: 0,
            ws: None,
            ws_reconnect_at: None,
        };
        appliance.connect_ws(0.0);
        appliance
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

    /// How many foreground replies are still to come.
    pub fn awaited(&self) -> usize {
        self.awaited
    }

    /// The replies and WebSocket push events that have arrived since the last call.
    pub fn replies(&mut self, now: f64) -> Vec<Reply> {
        let mut out = Vec::new();
        for pending in self.replies.try_iter() {
            if pending.foreground {
                self.awaited -= 1;
            }
            out.push(pending.reply);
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

    pub fn list_scans(&mut self) {
        let request = ehttp::Request::get(format!("{}/api/v1/scans", self.origin));
        self.ask(Ok(request), |response| Ok(Reply::Scans(response.json()?)));
    }

    pub fn scan(&mut self, settings: &ScanSettings) {
        let request = ehttp::Request::post_json(format!("{}/api/v1/scans", self.origin), settings);
        self.ask(request, |response| Ok(Reply::PassStarted(response.json()?)));
    }

    pub fn preview(&mut self, settings: &ScanSettings) {
        let request = ehttp::Request::post_json(format!("{}/api/v1/preview", self.origin), settings);
        self.ask(request, |response| Ok(Reply::PassStarted(response.json()?)));
    }

    pub fn cancel_pass(&mut self) {
        let request = ehttp::Request::delete(&format!("{}/api/v1/pass", self.origin));
        self.send(false, Ok(request), |response| {
            Ok(Reply::PassCancelled(response.json()?))
        });
    }

    pub fn list_previews(&mut self) {
        let request = ehttp::Request::get(format!("{}/api/v1/previews", self.origin));
        self.send(false, Ok(request), |response| {
            Ok(Reply::Previews(response.json()?))
        });
    }

    pub fn fetch_preview_by_id(&mut self, id: u64) {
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
        let request = ehttp::Request::delete(&format!("{}/api/v1/preview", self.origin));
        self.ask(Ok(request), |_| Ok(Reply::PreviewCleared));
    }

    pub fn reset_scanner(&mut self, usb: bool) {
        let request = ehttp::Request::post_json(
            format!("{}/api/v1/scanner/reset", self.origin),
            &ResetRequest { usb },
        );
        self.ask(request, move |_| Ok(Reply::ScannerReset { usb }));
    }

    pub fn rename(&mut self, name: &ScanName, new_name: &ScanName) {
        let request = ehttp::Request::put_json(self.scan_url(name), new_name);
        self.ask(request, |response| Ok(Reply::Renamed(response.json()?)));
    }

    pub fn remove(&mut self, name: ScanName) {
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
