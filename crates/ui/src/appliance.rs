//! The typed edge to the appliance's HTTP API. Nothing asked of the appliance is waited for:
//! each answer arrives later as a [`Reply`].

use std::sync::mpsc::{Receiver, Sender, channel};

use eframe::egui;
use epson_v600::scan::{Scan, ScanName};
use epson_v600::scanner::ScanSettings;

pub struct Appliance {
    origin: String,
    ctx: egui::Context,
    answered: Sender<Reply>,
    replies: Receiver<Reply>,
    awaited: usize,
}

/// The appliance's answer to one thing asked of it.
pub enum Reply {
    Scans(Vec<Scan>),
    Scanned(Scan),
    Previewed,
    /// The preview of the bed, a JPEG, if the appliance keeps one.
    Preview(Option<Vec<u8>>),
    PreviewCleared,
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
        Self {
            origin: origin.trim_end_matches('/').to_owned(),
            ctx,
            answered,
            replies,
            awaited: 0,
        }
    }

    /// How many replies are still to come.
    pub fn awaited(&self) -> usize {
        self.awaited
    }

    /// The replies that have arrived since the last call.
    pub fn replies(&mut self) -> Vec<Reply> {
        let replies: Vec<_> = self.replies.try_iter().collect();
        self.awaited -= replies.len();
        replies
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
        self.ask(request, |response| Ok(Reply::Scanned(response.json()?)));
    }

    pub fn preview(&mut self, settings: &ScanSettings) {
        let request = ehttp::Request::post_json(format!("{}/api/v1/preview", self.origin), settings);
        self.ask(request, |_| Ok(Reply::Previewed));
    }

    pub fn fetch_preview(&mut self) {
        let request = ehttp::Request::get(format!("{}/api/v1/preview", self.origin));
        self.ask(Ok(request), |response| {
            Ok(Reply::Preview(match response.status {
                204 => None,
                _ => Some(response.bytes),
            }))
        });
    }

    pub fn clear_preview(&mut self) {
        let request = ehttp::Request::delete(&format!("{}/api/v1/preview", self.origin));
        self.ask(Ok(request), |_| Ok(Reply::PreviewCleared));
    }

    pub fn rename(&mut self, name: &ScanName, new_name: &ScanName) {
        let request = ehttp::Request::put_json(self.scan_url(name), new_name);
        self.ask(request, |response| Ok(Reply::Renamed(response.json()?)));
    }

    pub fn remove(&mut self, name: ScanName) {
        let request = ehttp::Request::delete(&self.scan_url(&name));
        self.ask(Ok(request), |_| Ok(Reply::Removed(name)));
    }

    /// Sends a request; `read` turns the appliance's agreement into the reply.
    fn ask(
        &mut self,
        request: serde_json::Result<ehttp::Request>,
        read: impl FnOnce(ehttp::Response) -> Result<Reply, ApplianceError> + Send + 'static,
    ) {
        self.awaited += 1;
        let (answered, ctx) = (self.answered.clone(), self.ctx.clone());
        // A reply nobody is left to receive is a reply to a window that has closed.
        let answer = move |reply| {
            let _ = answered.send(reply);
            ctx.request_repaint();
        };
        match request {
            Err(unsendable) => answer(Reply::Failed(unsendable.into())),
            // A pass of the scanner outlasts any timeout worth setting here; the appliance has its own.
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
