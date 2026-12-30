# epson-v600-rs

The software of an Epson Perfection V600 Photo scanner appliance: a server on the appliance and
the UI it serves. A Rust and egui rewrite of scanservjs-epsonv600 (Vue UI, axum server).

## dev
- Use `just` for all dev tasks; run `just` to list them. `just fmt`, `just clippy`, `just test`
  and `just machete` pass before a change is done.
- `just web-build` builds the web UI into `dist/`; the server serves it from its `ui_dir`.
- `config.example.toml`: complete example config. Any change to the config format MUST update it.
- Never run anything on the `epson-v600` host unless asked to.

## Layout
- `crates/epson-v600`: the domain, shared by both ends and the only wire format between them.
    - `scanner`: `Source`, its `Bed`, `ScanArea`, the scanner's options, `ScanSettings`, `PaperSize`
    - `scan`: `ScanName`, `Scan`
- `crates/server`: `epson-v600-server`, the appliance's HTTP server (axum).
    - `archive`: `Archive`, the scans on disk beside their thumbnails
    - `scanimage`: `Scanimage`, the typed edge to the external scanimage command
    - `api`: the routes under `/api/v1` and the web UI served beside them
- `crates/ui`: `epson-v600-ui`, the egui UI, built for the browser (wasm, trunk) and the desktop.
    - `appliance`: `Appliance`, the typed edge to the server's API; answers arrive as `Reply`s
    - `scan_page`, `scans_page`: the pages; `app`: the window around them

## Domain
| Term | Type | Notes |
|------|------|-------|
| Source | `Source` | Flatbed or Transparency Unit; each has a `Bed` |
| Bed | `Bed` | the glass a source can read, in millimetres |
| Scan area | `ScanArea` | carries its source and always lies on that source's bed |
| Scan settings | `ScanSettings` | everything a scan is made with |
| Pass | `Scanimage::scan`, `Scanimage::preview` | one run of the scanner |
| Preview | JPEG | the picture of the flatbed's glass the last pass left; one at a time |
| Scan | `Scan`, named by `ScanName` | a file in the archive |
| Archive | `Archive` | the scans and their thumbnails |
| Appliance | `Appliance` | the scanner and its server, as the UI sees them |

## Key decisions
- The scanner's options are spelled as the scanner spells them (`"Transparency Unit"`, `"400"`,
  `"jpeg-xl"`) in the UI, on the wire and on the scanimage command line: one spelling per option,
  declared on its enum.
- A value that would be a bug cannot be built: a `ScanArea` off its bed or a `ScanName` that leaves
  the archive fails to parse at the edge (JSON body, URL path, text field), so nothing inward checks.
- The server never drives the scanner itself. The scanimage command does the scanning and image
  processing, names the scan, and writes the scan, its thumbnail and the preview.
- The UI never waits on the appliance: `Appliance` owns both ends of the channel its replies
  arrive on, and the window is covered while a reply is awaited.
- The web page is served by the appliance, so it finds the appliance at its own origin; the desktop
  window is told with `--appliance`.
- API errors are a status code and the reason as plain text.
