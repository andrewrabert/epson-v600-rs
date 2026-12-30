//! The browser entry point compiled to wasm32 and inlined into the single HTML document
//! served by `epson-v600-rs server` (`crates/server/build.rs`).
//! For the desktop window, run `epson-v600-rs ui`.

#[cfg(not(target_arch = "wasm32"))]
fn main() {
    eprintln!("Use `epson-v600-rs ui` to launch the desktop UI (this target is for wasm32/trunk).");
    std::process::exit(1);
}

/// Exported entry point invoked inside the dedicated WebUSB Web Worker.
#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen]
pub fn v600_webusb_worker_exec(
    cmd_json: &str,
    io_fn: &js_sys::Function,
    sleep_fn: &js_sys::Function,
    is_cancelled_fn: &js_sys::Function,
    event_fn: &js_sys::Function,
) -> String {
    epson_v600_ui::webusb::worker_exec(cmd_json, io_fn, sleep_fn, is_cancelled_fn, event_fn)
}

/// The page is served by the appliance itself, so the appliance is wherever the page came from.
#[cfg(target_arch = "wasm32")]
fn main() {
    use wasm_bindgen::JsCast as _;

    // When instantiated inside our WebUSB Web Worker, `window()` is None — skip UI boot.
    let Some(window) = web_sys::window() else {
        return;
    };

    eframe::WebLogger::init(log::LevelFilter::Info).ok();
    wasm_bindgen_futures::spawn_local(async move {
        let canvas = window
            .document()
            .and_then(|document| document.get_element_by_id("canvas"))
            .and_then(|canvas| canvas.dyn_into::<web_sys::HtmlCanvasElement>().ok())
            .expect("the served HTML document holds a canvas with the id `canvas`");
        eframe::WebRunner::new()
            .start(
                canvas,
                eframe::WebOptions::default(),
                Box::new(|cc| {
                    let location = &cc.integration_info.web_info.location;
                    let origin = format!("{}//{}", location.protocol, location.host);
                    Ok(Box::new(epson_v600_ui::App::new(cc, origin)))
                }),
            )
            .await
            .expect("the browser can draw the UI");
    });
}
