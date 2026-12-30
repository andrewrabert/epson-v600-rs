//! The appliance's UI: a page in the browser it serves, or a window on a desktop.

use crate::app::App;

mod app;
mod appliance;
mod scan_page;
mod scans_page;

const TITLE: &str = "Epson Perfection V600 Photo";

#[cfg(not(target_arch = "wasm32"))]
#[derive(clap::Parser)]
#[command(name = epson_v600::APP_NAME, version = epson_v600::APP_VERSION)]
struct Cli {
    /// Where the appliance is served
    #[arg(long, default_value = "http://epson-v600")]
    appliance: String,
}

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    let cli = <Cli as clap::Parser>::parse();
    eframe::run_native(
        TITLE,
        eframe::NativeOptions::default(),
        Box::new(move |cc| Ok(Box::new(App::new(cc, cli.appliance)))),
    )
}

/// The page is served by the appliance itself, so the appliance is wherever the page came from.
#[cfg(target_arch = "wasm32")]
fn main() {
    use wasm_bindgen::JsCast as _;

    eframe::WebLogger::init(log::LevelFilter::Info).ok();
    wasm_bindgen_futures::spawn_local(async {
        let canvas = web_sys::window()
            .and_then(|window| window.document())
            .and_then(|document| document.get_element_by_id("canvas"))
            .and_then(|canvas| canvas.dyn_into::<web_sys::HtmlCanvasElement>().ok())
            .expect("index.html holds a canvas with the id `canvas`");
        eframe::WebRunner::new()
            .start(
                canvas,
                eframe::WebOptions::default(),
                Box::new(|cc| {
                    let location = &cc.integration_info.web_info.location;
                    let origin = format!("{}//{}", location.protocol, location.host);
                    Ok(Box::new(App::new(cc, origin)))
                }),
            )
            .await
            .expect("the browser can draw the UI");
    });
}
