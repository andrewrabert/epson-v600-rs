# epson-v600-rs

The software of an Epson Perfection V600 Photo scanner appliance: a server on the appliance and
the UI it serves. A Rust and egui rewrite of scanservjs-epsonv600 (Vue UI, axum server).

## dev
- Use `just` for all dev tasks; run `just` to list them. `just fmt`, `just clippy`, `just test`
  and `just machete` pass before a change is done.
- The web UI (`crates/ui`, built with `trunk` for `wasm32-unknown-unknown`) is compiled and
  embedded directly into `epson-v600-server` during `cargo build`; run `just web-setup` once to
  install `trunk` and the `wasm32-unknown-unknown` target (set `EPSON_V600_WEB_UI_DIR` to embed a
  prebuilt directory instead).
- `config.example.toml`: complete example config. Any change to the config format MUST update it.
- Never run anything on the `epson-v600` host unless asked to.

## Layout
- `crates/epson-v600`: the domain, shared by both ends and the only wire format between them.
    - `scanner`: `Source`, its `Bed`, `ScanArea`, the scanner's options, `ScanSettings`, `PaperSize`
    - `scan`: `ScanName`, `Scan`
- `crates/server`: `epson-v600-server`, library crate for the appliance's HTTP server (axum), USB transport, and imaging.
    - `archive`: `Archive`, the scans on disk beside their thumbnails
    - `scanner`: `Scanner`, native Rust USB driver over `esint-v600` + `usbfs` (no subprocess)
    - `usbfs`, `image`: pure-Rust Linux `usbdevfs` bulk transport, embedded `esfwA1.bin` firmware, and streaming TIFF/PNG/PNM writers
    - `imaging`: pure-Rust gamma, embedded ICC color management (`moxcms`), thumbnails/previews, and TIFF/PNG/PPM/JPEG/JXL encoders
    - `api`: the routes under `/api/v1` and the embedded web UI served beside them
- `crates/ui`: `epson-v600-ui`, the egui UI library (`run_native` for `epson-v600-rs ui`) and wasm entry point (trunk).
    - `appliance`: `Appliance`, the typed edge to the server's API; answers arrive as `Reply`s
    - `scan_page`, `scans_page`: the pages; `app`: the window around them
- `crates/esint-v600`: clean-room zero-dependency Rust driver and `libesintA1` C-ABI reimplementation (`cdylib` + `rlib`) speaking the scanner's `0x1B`/`0x1E` USB Bulk protocol directly.
- `crates/v600-cli`: the single workspace binary (`epson-v600-rs`, only default workspace member) exposing `epson-v600-rs server`, `epson-v600-rs ui`, and direct hardware CLI commands (`scan`, `info`, `lamp`, `carriage`, `diag`, etc.).
- `crates/v600-harness`: isolated differential test harness (`v600-harness`) and `VirtualV600` device emulator comparing Rust implementations against `blobs/libesintA1.so.2.0.1` (excluded from `default-members`).
- `docs/spec`: reverse-engineered GT-X820 / Epson V600 protocol, timing, calibration, shading, and image-pipeline specification plus `tables.json`; `docs/LOG.md` records the RE engineering log.
- `blobs/`: `esfwA1.bin` S1C33 device firmware, `icc/` scanner & color-space ICC profiles, and original `libesintA1.so.2.0.1` reference blob for differential testing.

## Domain
| Term | Type | Notes |
|------|------|-------|
| Source | `Source` | Flatbed or Transparency Unit; each has a `Bed` |
| Bed | `Bed` | the glass a source can read, in millimetres |
| Scan area | `ScanArea` | carries its source and always lies on that source's bed |
| Scan settings | `ScanSettings` | everything a scan is made with |
| Pass | `Scanner::scan`, `Scanner::preview` | one run of the scanner |
| Preview | JPEG | the picture of the flatbed's glass the last pass left; one at a time |
| Scan | `Scan`, named by `ScanName` | a file in the archive |
| Archive | `Archive` | the scans and their thumbnails |
| Appliance | `Appliance` | the scanner and its server, as the UI sees them |

## Key decisions
- The scanner's options are spelled as the scanner spells them (`"Transparency Unit"`, `"400"`,
  `"jpeg-xl"`) in the UI and on the wire: one spelling per option, declared on its enum.
- A value that would be a bug cannot be built: a `ScanArea` off its bed or a `ScanName` that leaves
  the archive fails to parse at the edge (JSON body, URL path, text field), so nothing inward checks.
- The server drives the scanner natively in-process using `esint-v600` + `v600-cli` (`usbdevfs`,
  embedded `esfwA1.bin` firmware, and embedded `blobs/icc/` profiles), streaming rows through
  pure-Rust post-processing and image encoders with no subprocesses.
- The UI never waits on the appliance: `Appliance` owns both ends of the channel its replies
  arrive on, and the window is covered while a reply is awaited.
- The web page is served by the appliance, so it finds the appliance at its own origin; the desktop
  window is told with `--appliance`.
- API errors are a status code and the reason as plain text.
