# epson-v600-rs

A self-contained Rust CLI, HTTP server, and UI for the Epson Perfection V600 Photo scanner.

| Appliance | WebUSB |
|-----------|--------|
| ![The UI served by the appliance](docs/screenshot.jpg) | ![The UI driving the scanner over WebUSB from GitHub Pages](docs/screenshot-webusb.jpg) |

- **HTTP server & web UI** (`epson-v600-rs server`) — REST API under `/api/v1` and a self-contained WebAssembly egui UI served at `/`
- **WebUSB** ([andrewrabert.github.io/epson-v600-rs](https://andrewrabert.github.io/epson-v600-rs/)) — the same UI driving the scanner straight from a WebUSB-capable browser, no server required
- **Desktop UI** (`epson-v600-rs ui`) — native egui window connected to a running server
- **CLI** (`epson-v600-rs <command>`) — direct hardware scanning, lamp/carriage control, front-panel button monitoring, firmware management, and low-level diagnostics

Embeds the `esfwA1.bin` firmware, ICC profiles, and web UI directly into the binary and speaks the scanner's `0x1B`/`0x1E` USB Bulk protocol in-process over Linux `usbdevfs` (`/dev/bus/usb`) — no SANE, `epkowa`, `libesintA1.so`, or `libusb` required.

## Building

Building requires the `wasm32-unknown-unknown` target (for the embedded web UI):

```sh
rustup target add wasm32-unknown-unknown
cargo build --release
```

Or install directly:

```sh
cargo install --path crates/v600-cli
```

`crates/server/build.rs` compiles `crates/ui` to WebAssembly and inlines the JS glue and base64-encoded module into a single self-contained HTML document; no external tool beyond the rustup target is required.

> Note: Direct USB access uses Linux `usbdevfs` (`/dev/bus/usb`). Ensure your user has read/write permissions on the scanner's USB device node (e.g. via a udev rule for `ATTRS{idVendor}=="04b8", ATTRS{idProduct}=="013a"`).

## Usage

```
epson-v600-rs <command>

  server        Run the appliance HTTP server (API + embedded web UI)
  ui            Run the native desktop UI window
  list          List connected Epson V600 (04b8:013a) USB devices
  info          Display scanner identity, status, EEPROM, AFE, and calibration info
  capabilities  Display hardware capabilities, supported DPIs, and bed geometry (offline)
  scan          Acquire an image from flatbed, TPU (positive/negative), or Digital ICE (IR)
  lamp          Control illumination lamps and warm-up
  carriage      Inspect, home, or slew the flatbed / TPU stepper carriages
  button        Read or monitor front-panel scanner buttons (Scan / Copy / Email / PDF)
  reset         Reset scanner firmware/hardware (and optionally the USB port)
  firmware      Inspect, upload, or extract the embedded S1C33 firmware
  diag          Low-level hardware diagnostics, EEPROM, presets, shading strips, SRAM/registers
```

Global hardware flags (`--device <BUS:ADDR|/dev/bus/usb/...>`, `--timeout <SECONDS>`, `--debug`) apply to commands that open the scanner.

### Server

```sh
epson-v600-rs server --port 8080 --scans ./scans --thumbnails ./thumbnails
```

Open `http://localhost:8080` for the web UI.

| Flag | Default | Description |
| --- | --- | --- |
| `--host` | `::` | Address to bind the HTTP server to |
| `--port` | `80` | TCP port to listen on |
| `--scans` | `epson-v600-rs/scans` | Directory where archived scans are stored |
| `--thumbnails` | `epson-v600-rs/thumbnails` | Directory where JPEG thumbnails are stored |
| `--scan-timeout` | `600` | Maximum duration of a single scan or preview pass (seconds) |
| `--log-level` | `info` | Log verbosity (`error`, `warn`, `info`, `debug`, `trace`) |

The server supports flatbed and Transparency Unit sources, `Color` / `Gray` / `Binary` modes, `8`- and `16`-bit depths, `200`–`6400` DPI, pure-Rust gamma and embedded ICC color management, and `tiff`, `png`, `ppm`, `jpeg`, and `jpeg-xl` output. Bed previews (200 DPI JPEG) are kept in memory until cleared.

### Desktop UI

```sh
epson-v600-rs ui --appliance http://epson-v600
```

### CLI

```sh
# List attached scanners and inspect hardware state
epson-v600-rs list
epson-v600-rs info

# Scan an A4 flatbed page at 400 DPI to TIFF
epson-v600-rs scan --preset a4 --dpi 400 -o page.tiff

# Scan 35mm negative film from the Transparency Unit at 3200 DPI, 16-bit PNG
epson-v600-rs scan --source tpu-neg --preset 35mm --dpi 3200 --depth 16 -o frame.png

# Watch front-panel button presses
epson-v600-rs button --watch
```

Run `epson-v600-rs <command> --help` for the full set of options (manual AFE gain/offset/shutter exposure, lamp selection, fast preview preset, shading strip capture, SRAM/register access, etc.).

## HTTP API

| Method & Route | Description |
| --- | --- |
| `GET /` | Self-contained WebAssembly UI |
| `GET /api/v1/scans` | List archived scans |
| `POST /api/v1/scans` | Run a scan (`ScanSettings` JSON body); returns the new `Scan` |
| `GET /api/v1/scans/{name}` | Download a scan |
| `PUT /api/v1/scans/{name}` | Rename a scan (JSON string body) |
| `DELETE /api/v1/scans/{name}` | Delete a scan and its thumbnail |
| `GET /api/v1/scans/{name}/thumbnail` | Fetch a scan's JPEG thumbnail |
| `GET /api/v1/preview` | Fetch the current 200 DPI preview JPEG (`204 No Content` if none) |
| `POST /api/v1/preview` | Acquire a 200 DPI bed preview (`ScanSettings` JSON body) |
| `DELETE /api/v1/preview` | Clear the in-memory preview |

Errors return an HTTP status code with the reason as plain text.

## Protocol Documentation

The reverse-engineered GT-X820 / Epson V600 protocol, hardware control, calibration/shading, image pipeline, and timing specifications live in [`docs/spec/`](docs/spec/README.md) alongside [`docs/spec/tables.json`](docs/spec/tables.json) and the engineering log in [`docs/LOG.md`](docs/LOG.md).

## Development

Workspace crates:

- `epson-v600` (`crates/epson-v600`) — shared domain types (`Source`, `Bed`, `ScanArea`, `ScanSettings`, `Scan`, `ScanName`) and wire format.
- `esint-v600` (`crates/esint-v600`) — clean-room, zero-dependency Rust driver and `libesintA1` C-ABI reimplementation (`cdylib` + `rlib`) speaking the scanner's `0x1B`/`0x1E` USB Bulk protocol.
- `epson-v600-server` (`crates/server`) — axum HTTP server, archive, pure-Rust `usbdevfs` transport, embedded firmware/ICC profiles, pure-Rust imaging & encoders, and embedded web UI.
- `epson-v600-ui` (`crates/ui`) — egui UI library for both native desktop (`epson-v600-rs ui`) and `wasm32-unknown-unknown`.
- `v600-cli` (`crates/v600-cli`) — the `epson-v600-rs` binary combining `server`, `ui`, and direct hardware CLI commands.
- `v600-harness` (`crates/v600-harness`) — isolated differential test harness and `VirtualV600` emulator comparing `esint-v600` against `blobs/libesintA1.so.2.0.1`.

Uses [just](https://github.com/casey/just):

```
build      Build the single `epson-v600-rs` binary
server     Run the server (e.g. `just server --port 8080`)
ui         Run the desktop UI (e.g. `just ui --appliance http://epson-v600`)
web-setup  Install the wasm32-unknown-unknown target
test       Run workspace tests (including differential harness)
fmt        Format the sources
clippy     Lint with clippy for desktop and wasm32 (warnings are errors)
outdated   List direct dependencies with newer versions
machete    Find unused dependencies
```

## License

Licensed under either of:

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Vendor files under `blobs/` (`esfwA1.bin`, `libesintA1.so.2.0.1`, and `blobs/icc/`) are Epson's proprietary firmware, reference library, and ICC profiles and are not covered by the above licenses.
