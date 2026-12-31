//! The appliance's UI: a page in the browser it serves, or a window on a desktop.

mod app;
mod appliance;
mod hardware_page;
mod scan_page;
mod scans_page;
#[cfg(target_arch = "wasm32")]
pub mod webusb;

pub use app::App;

pub const TITLE: &str = "Epson Perfection V600 Photo";

/// Runs the UI in a native desktop window talking to the appliance at `appliance`.
#[cfg(not(target_arch = "wasm32"))]
pub fn run_native(appliance: String) -> eframe::Result {
    eframe::run_native(
        TITLE,
        eframe::NativeOptions::default(),
        Box::new(move |cc| Ok(Box::new(App::new(cc, appliance)))),
    )
}
