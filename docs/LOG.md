# Engineering Log

## 2026-12-30 — Reverse Engineering, Spec, Differential Harness & Rust Reimplementation of Epson V600 (`libesintA1.so.2.0.1`)

### Goal
Reverse engineer the proprietary Epson Perfection V600 Photo (`GT-X820`, USB `04b8:013a`) `iscan` interpreter plugin (`libesintA1.so.2.0.1`) and firmware (`esfwA1.bin`) into a standalone Rust-ready specification, build an isolated offline differential test harness, and produce a clean-room Rust reimplementation verified bit-exact against the original blob.

### What Was Done

1. **Binary Extraction & Analysis (`re/blobs/`)**
   - Retrieved `libesintA1.so.2.0.1`, `libesintA1_orig.so.2.0.1`, and `esfwA1.bin` from `ssh epson-v600` (no physical V600 was attached to either host).
   - Decompiled all 372 non-thunk functions of `libesintA1.so.2.0.1` via Ghidra headless and extracted all static `.rodata` tables (`CCD_MODE_GEOMETRY`, AFE gain LUT, scan X/Y tables, slew ramps, TG seeds, gamma curves, streak thresholds).
   - Analyzed `esfwA1.bin`: 256-byte `EDLA` header + 65,536-byte Seiko Epson S1C33 SRAM image (`0x02000000`) + 1-byte trailer overwritten on upload with `sum(payload) & 0xFF = 0xD8`; mapped `0x1B` (`0x0200D5D8`) and `0x1E` (`0x0200D6D4`) command jump tables.

2. **Rust-Ready Specification (`docs/spec/`)**
   - [`docs/spec/README.md`](spec/README.md) — overview, capabilities, and architecture.
   - [`docs/spec/01-firmware-and-usb-protocol.md`](spec/01-firmware-and-usb-protocol.md) — bulk-only USB transport, ROM bootloader upload (`1B 06` / `1B 16 80`), and complete `0x1B`/`0x1E` wire command catalog.
   - [`docs/spec/02-hardware-control-and-timing.md`](spec/02-hardware-control-and-timing.md) — CCD binning geometry, scan X/Y table lookup, fast-dump `StShift` math, 64-entry TG compiler, stepper ramp kinematics, and `SYMBOL_807`/`808` scan setup.
   - [`docs/spec/03-calibration-and-shading.md`](spec/03-calibration-and-shading.md) — SAR optical-black offset, FBF/TPU/IR gain & shutter loops, `1E 93` fast-preset verification, TPU edge/lamp/fiducial detection, orange-mask negative balance, and shading RAM packing.
   - [`docs/spec/04-image-pipeline-and-esci.md`](spec/04-image-pipeline-and-esci.md) — multi-block 8-byte trailers, 1/2/4-stagger CCD L2L deinterlacing, despike, 4/6-tap FIR, 3-line streak filter + 3×3 chroma smoother, software X/Y resampling, gamma handling, and ESC/I compatibility reference.
   - [`docs/spec/05-timing-and-synchronization.md`](spec/05-timing-and-synchronization.md) — TG clock domains (3.333 MHz vs 2.0 MHz), stepper/CCD lockstep, real-hardware host sleeps (`SYMBOL_511` travel + 401/701 ms, `1E 18` 1000 ms, IR lamp-off 300 ms, `1E 68` 2000 ms), warm-up polling (`1B 03` bit `0x01`), and 30 s USB timeouts.
   - [`docs/spec/tables.json`](spec/tables.json) — verbatim machine-extracted `.rodata` tables (417 KB).

3. **Isolated Differential Test Harness (`re/harness/`)**
   - Built zero-dependency Rust crate `v600-harness` with a deterministic virtual GT-X820 USB device (`VirtualV600`) and subprocess-isolated `.so` runner (`dlopen(RTLD_LAZY)` to tolerate unresolved PICE symbols and keep `.bss` pristine per scenario).
   - Expanded coverage to **21 scenarios** spanning cold-boot firmware upload, FBF 200/400/600/800/1600/3200/6400 dpi, 1/8/16-bit depth, grayscale, user gamma LUTs (`ESC z`), defects/streak filtering, 2/4-stagger CCD L2L, `sw_x_scale=50000`, `hw_x_scale=75000`, asymmetric DPI & nonzero crops, 2-line/4-line vertical moving averages (`y_dpi = 2400/4800`), FBF-only (`tpu_attached = false`), TPU positive/negative/area-2/IR, mid-scan cancel (`CAN` → `1E 18`), lamp warm-up retry (`ESC w` → `1E 77` → `FS F` WU bit → `FS G` reject & retry), multi-scan sessions without reset, and legacy ESC/I queries + multi-block `ESC G`.
   - Compares output images, main-scan ASIC registers (`1E 11/31/21/22/25/41/42/43/5A/01`), uploaded SRAM tables (`1E 84`), and ESC/I query/status replies.

4. **Clean-Room Rust Reimplementation (`re/esint-v600/`)**
   - Built zero-dependency Rust `cdylib` + `rlib` crate (`libesint_v600.so`) exporting drop-in `int_init`/`int_fini`/`int_read`/`int_write` plus a clean internal `V600Usb` / `EsciInterpreter` architecture.
   - Preserves real-hardware settling sleeps by default (`ESINT_NO_SLEEP=1` opt-out for fast mock runs).

### Key Subtleties Uncovered by Differential Testing
- **Per-block 8-byte trailers**: `1E 47`/`1E 48` appends an 8-byte trailer after every `block_lines` block, not just once at end of scan.
- **Hardware 3-channel RGB capture**: `1E 41` byte 13 (`mono_flag`) stays `0` even for grayscale, 1-bit lineart, and dropout modes; conversion happens host-side.
- **On-device gamma composition**: `SYMBOL_799` (4096-entry host LUT upload via `1E 84` type `0x02`) is dead code; `ESC z` uploads 256-byte tables via `1E 84` type `0x03` (`0x021FFC00..E00`) and `esfwA1.bin` builds the 4096-entry LUT on-device using `1E 5A`.
- **TPU Negative gain/shift split**: SAR offset, OB pedestal, and white shading use pre-equalization gains + expanded negative shutter (`SYMBOL_473`); dark shading and main scan switch to equalized gains (`SYMBOL_855`), `tpu_lamp_pwm = shutter_r`, and unexpanded `main_shift`.
- **`y_dpi = 2400` FBF table quirk**: `SYMBOL_834` (`SCAN_Y_FBF_A`) duplicates `3200` where `2400` should sit and `SYMBOL_797`'s `!= 9600` loop overruns into adjacent `SYMBOL_836` (`SCAN_Y_FBF_B`); Rust handles this cleanly by falling back to `SCAN_Y_FBF_B`.
- **`1E 93` preset cache**: 600×600 FBF 8-bit hits the `1E 93` preset + `SYMBOL_748` 1-line white-strip verification (`180 <= max <= 253 && min > 0`).
- **Cached status during active scans**: `SYMBOL_605` must not send `1B 03` once `1E 47` has started streaming, or it reads pixel bytes from the scan stream as status.
- **FBF-only carriage position**: `SYMBOL_848` uses `1E 86` when TPU is attached and `1B 25 0x0037F844` when FBF-only.

### Verification Results
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so all`: **21/21 PASS** (`diff_samples=0`, `max_diff=0`, `mae=0.0000`, 0 register/SRAM/ESC/I diffs).
- `cargo test --release` in `re/harness/`: **2/2 PASS** across all 21 scenarios.
- `cargo check --all-targets` in both `re/esint-v600` and `re/harness`: **0 warnings**.

### Next Steps (When Physical Hardware Is Available)
- Smoke-test `libesint_v600.so` on a real Epson V600 over USB (`04b8:013a`) via `epkowa` or a direct `nusb`/`rusb` transport (with real sleeps enabled and 30 s bulk timeouts) to validate physical lamp warm-up, carriage homing/backtracking, and real CCD calibration convergence.

---

## 2026-12-30 — Live Hardware Bring-Up, Exhaustive Differential Harness & Bug Fixes

### Goal
Deploy `libesint_v600.so` onto `ssh epson-v600` with a physical Epson Perfection V600 Photo attached, benchmark and pixel-compare full-bed 1600 dpi 16-bit TIFF output against `libesintA1_orig.so.2.0.1`, and expand `v600-harness` into an exhaustive differential + fuzzing suite.

### Live Hardware Testing (`ssh epson-v600`, USB `04b8:013a`)
- **Initial C ABI check**: Verified `epkowa_ip.c` requires 6 exports (`int_init`, `int_fini`, `int_read`, `int_write`, `function_s_0`, `function_s_1`; `int_power_saving_mode` optional). Deployed `libesint_v600.so` to `/usr/lib/iscan/libesintA1.so.2.0.1` while keeping the original backup untouched at `/usr/lib/iscan/libesintA1_orig.so.2.0.1` (`68c6729c2bc59c4cf4cab80429d8bf7a`).
- **Full-bed 1600 dpi 16-bit Color TIFF benchmark**:
  - `libesintA1_orig.so.2.0.1`: `3m26.04s`, `1,527,552,240` bytes (`13600 × 18720` 16-bit RGB TIFF).
  - `libesint_v600.so`: `3m26.09s` / `3m26.11s`, `1,527,552,240` bytes (exact size match; 100k sampled pixels across 100 bands: orig mean `[58078.6, 58937.2, 59578.5]` vs Rust mean `[58089.0, 58961.8, 59596.3]`, mean abs diff `268.1 / 65535 = 0.409%`, median `215`).
- **Cold-boot firmware upload**: Verified after physical power cycle (`esfwA1.bin` upload via `1B 06` + checksum + `1B 16 0x80` + calibration + `1600 dpi` 16-bit crop in `41.7s`).
- **Sustained multi-mode hardware verification**: Completed **27 consecutive physical scans** without error or USB stall (`dmesg` clean), including:
  - Cold-boot + warm back-to-back `1600 dpi` 16-bit crops
  - Full-bed `1600 dpi` 16-bit TIFF (`3m26.11s`)
  - 10 consecutive full-width (`215.9 × 2 mm`, 81,600 B shading RAM upload) `1600 dpi` 16-bit scans (5 with `ESINT_DEBUG=1`, 5 without)
  - 12-case multi-resolution/mode sweep across `200`, `300`, `400`, `600`, `800`, `1200`, `1600`, `3200`, and `6400 dpi`, Color 8/16-bit, Gray 8/16-bit, and Binary 1-bit — all produced valid, well-exposed TIFFs
  - Post-fix validation on deployed build `f4f1b559fa1376cd90fdf4444963ee03` (`400 dpi` RGB8 in `4.1s` + `1600 dpi` RGB16 in `32.2s`).
- **Diagnostics**: Added `ESINT_DEBUG=1` timestamped USB command tracing (`1B`/`1E` opcodes, `1E 01`/`1E 41`/`1E 84` parameters) and always-on failing-opcode/byte-offset error reporting in `re/esint-v600/src/usb.rs` and `c_api.rs` after observing two earlier `sane_start` bulk timeouts (which did not reproduce across the 27 subsequent scans).

### Exhaustive Differential Harness & Fuzzer (`re/harness/`)
- Added parallel worker execution (`--jobs N`, defaulting to CPU count) over a compact binary scenario codec (`--so-worker-stdin`), raw 14-byte `FS G` header + per-block status byte capture, `epkowa.c`-exact `block_total + 1` block-loop framing, and `final_hw` diffs (`cancel_sent_1e18`, `tpu_home_offset_1e8a`).
- Expanded `VirtualV600` and scenario knobs: `ColorMode::RgbLineSeq` (`0x12`), `scan_speed_mode`, per-channel gamma (`ESC z 'R'/'G'/'B'`), `lamp_scale_pct`, `eeprom_fbf_valid`/`x_off`, `color_spacing_val` (`1E 97`), `max_usb_read_chunk`, `exercise_error_paths` (NAK probes), and `warmup_on_lamp_a2`.
- Added **112 matrix scenarios** (`matrix` / `full` = **133 total scenarios**) covering all FBF/TPU DPIs, asymmetric Y DPIs, all color modes/depths, block-divisibility boundaries, wide multi-chunk scanlines (`13600 px` 16-bit & `20000 px` 6400 dpi), odd widths, all 4 stagger phases × fast-dump `x_start >= 501`, far-corner crops, dim/bright lamp `1E 93` preset fallback, EEPROM/color-spacing variations, NAK probes, legacy `ESC G`, and multi-scan source switching.
- Added seeded randomized differential fuzzer: `v600-harness fuzz <cand.so> --count N --seed 0x...`.

### Bugs Found & Fixed (via Live Hardware + Exhaustive Harness/Fuzzer)
1. **`FS G` final-block header when `y_lines % block_lines == 0`** (`re/esint-v600/src/esci.rs`, found on first full-bed 1600 dpi live scan at 100.0%): `epkowa.c` and `SYMBOL_588` always read `block_total + 1` blocks (`final_block_size > 0`). Fixed `FS G` header to always emit `(host_num_blocks - 1, host_last_block_bytes)`.
2. **Streak filter right-edge loop bound** (`re/esint-v600/src/pipeline.rs`, found by `mx_odd_w133_6400dpi_st4`): `SYMBOL_637` runs `x in 4..=(w - 6)`, not `w - 7`.
3. **TPU Area 2 (`option == 4`) streak thresholds & fiducial alignment** (`re/esint-v600/src/{timing.rs,pipeline.rs,calibrate.rs}`, found by `mx_tpu_area2_800_rgb16` + 12 fuzz cases): wired all 9 `STREAK_THRESH` tables (`626..634`), applied `d_c = 0.5` and 16-bit `div = 1 / thresh << 8` when `option == 3 || 4`, and gated `SYMBOL_861` (`x_offset = 0` & IR zoom) strictly to `ctx.is_ir` (`option == 3`).
4. **`FS W` speed byte & parameter validation** (`re/esint-v600/src/esci.rs`, found by `mx_fbf_*_speed1` & NAK probes): matched `SYMBOL_560` (accept speed `0|1`, always store `0` into `param_block[27]`, making `SYMBOL_496` `1E 68` unreachable via `FS W`/`ESC g`) and `SYMBOL_551`/`492`/`568` validation rules.
5. **Cold-lamp `1E A2` warm-up early return** (`re/esint-v600/src/esci.rs`): return early when `1E A2` triggers warm-up before entering calibration / `1E 47`.
6. **Calibration `1E 41` `motor_num/motor_den` wire parity** (`re/esint-v600/src/calibrate.rs`, found via wire trace diff): use `(ctx.motor_num, ctx.motor_den)` in `sar_ob_offset`, `verify_fbf_cal_preset`, and `run_shading` OB capture so calibration `1E 41` sequences match the original blob across `200`–`6400 dpi`.

### Verification Results
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so full`: **133/133 PASS** (`0` pixel, register, SRAM, or ESC/I diffs).
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness fuzz --max-diff 0`: **1,000/1,000 PASS** across 4 seeds (`0xC0FFEE42` × 300, `0xDEADBEEF` × 200, `0x12345678` × 200, `0x20261230` × 300).
- `cargo test --release` in `re/harness/`: **2/2 PASS**; `cargo check --all-targets` in both crates: **0 warnings**.
- Physical V600 (`epson-v600`): **27/27 consecutive scans PASS** (`f4f1b559fa1376cd90fdf4444963ee03` installed at `/usr/lib/iscan/libesintA1.so.2.0.1`).

### Next Steps
- Live-test TPU (Positive, Negative, Area 2, and IR dust-removal) modes on physical hardware with a film strip loaded.
- Clean up any local untracked scratch scan files (`test-orig-1600-16bit.tiff`, `test-rust-1600-16bit.tiff`, `test-rust.png`) before committing.

---

## 2026-12-30 — Full Binary Audit & Port of All Remaining Non-Dead Paths

### Goal
Audit every remaining symbol, data table, C export, and `0x1B`/`0x1E` opcode in `libesintA1_orig.so.2.0.1` and port every reachable non-dead feature into `re/esint-v600/` with full `--max-diff 0` differential verification in `re/harness/`.

### Complete Binary Audit Findings
- Accounted for all 377 defined symbols, 46 `.rodata` tables, 7 C exports, and all ESC/I & USB opcodes.
- Confirmed truly dead/unusable code (left unported): unused USB wrappers (`1B 20..24`, `1E 04`, `1E 46`, `1E 76`, `SYMBOL_525`, `SYMBOL_884`), `int_power_saving_mode` (jumps to unresolved external `INTPowerSavingMode`), and `SYMBOL_739` (`1E CE`, unreachable because `ESC 0xCE` transitions directly `state 4 -> ACK -> state 0` in `SYMBOL_750`).

### Non-Dead Features Ported (`re/esint-v600/`)
1. **Factory/Service ESC/I Sub-Protocol (`src/service.rs`, `src/esci.rs`, `src/usb.rs`)**:
   - `ESC #` (`SYMBOL_571` 32-byte XOR/rotate unlock challenge against `1E 53` bytes `0..32`, setting `param_block[26] = 1` + `NAK` on mismatch).
   - `ESC 0xB1..0xBB` (`SYMBOL_727` stub returning `int_write` error), `ESC 0xCD` (no-op), `ESC 0xCE` (`ACK`), `ESC 0xDD` (`"World Wide          "`), single-byte `0x0C` (`FF` → `NAK`) and `0x19` (`int_write` error).
   - `ESC 0xC9` (`SYMBOL_531` 24B calibration telemetry) and `ESC 0xCA` (`SYMBOL_532` 12B calibration telemetry) via `1E B0`.
   - `ESC 0xD2` (`SYMBOL_536` 3-plane 256B user gamma SRAM `0x03`) & `ESC 0xD3` (`SYMBOL_537` 3-plane 8192B HW gamma SRAM `0x02`) in `G -> R -> B` (`1 -> 0 -> 2`) plane order.
   - `ESC 0xD4`/`0xD5` (`SYMBOL_538`/`539` `1E D4` two-phase read) and `ESC 0xD6` (`SYMBOL_540` `1E D6` three-phase read with 2-byte `[0x02, 0x00]` write on phase 2).
   - `ESC 0xD7` (`SYMBOL_541` `param_block[0x2b]`): FBF single/dual lamp selection (`0x01`/`0x08`/`0x0A`), `3%`/`58%`/`85%` post-cal lamp PWM scaling (`SYMBOL_650`), and exact `1E 43` `SYMBOL_802` target behavior.
   - `ESC 0xD8`/`0xD9`/`0xDA` (`SYMBOL_542`/`543`/`544`): address-dispatched service memory read/write covering FBF EEPROM (`0x00FFFBF0` → `1E 87 00`), TPU EEPROM + `1E 89` (`0x00FFFBD0`), color line spacing (`0x00FFFBC0` → `1E 97`/`1E 96`), and raw SRAM `0x09` (`1E 83`/`1E 84`).
   - `ESC 0xDE` (`1E DE`), `ESC 0xE1` (`1E E1` 6B raw RTC write), `ESC 0xE2` (`1E E2` 2B selector → 4B counter read).
2. **Factory 3-Plane Shading Strip Capture (`src/service.rs`: `SYMBOL_706`/`SYMBOL_707`)**:
   - `ESC 0xCB` (normal), `ESC 0xD1` (dark/lamp-off), `ESC 0xE5` (lamp 1), `ESC 0xE6` (lamp 2) across FBF, TPU, and TPU IR: full 34-line capture, `SYMBOL_637` streak filter (`pass2 = false`), 4×8-line peak-average reduction (`SYMBOL_845`/`456`/`725`), and planar `[R, G, B]` deinterleave (`SYMBOL_517`).
3. **`SYMBOL_481` Legacy Max-Area Clamping (`src/esci.rs`)**:
   - Recomputes legacy FBF (`8.5 × 11.7"`) / TPU (`2.7 × 9.54"`) max bounds on `ESC e` / `ESC R` and enforces bounds + 8-pixel alignment in `ESC A`.
4. **`SYMBOL_496` Fast Mode (`src/esci.rs`, `src/timing.rs`, `src/usb.rs`)**:
   - When `1E 53` initializes `param_block[27] == 1` for full-width 200/400 dpi FBF (`0x06A4` / `0x0D48`, 8-bit/1-bit): executes `1E 68` toggle, loads `1E 93 00` preset, skips calibration/shading RAM upload (`1E 31`/`1E 42`/`1E 84` type `0x06`), keeps `1E 41` shading enabled, and triggers scan with `1E 48` (`SYMBOL_821`).
5. **C ABI Export Parity (`src/c_api.rs`)**:
   - Matched `function_s_1` (`SYMBOL_522`) signature (`is_color: c_int`) and exact IEEE-754 expression (`cur * (k + k + 1.0) - left * k - right * k + 0.5`).

### Verification & Deployment
- Expanded `re/harness/` (`VirtualV600`, `esci.rs`, `scenarios.rs`, `tests/blob_smoke.rs`) with **8 new differential scenarios** (`mx_service_commands_all`, `mx_factory_strip_{cb_fbf,d1_fbf_dark,e5_lamp1,e6_lamp2,cb_tpu,cb_tpu_ir}`, `mx_fast_mode_1e68_400dpi`) plus `differential_function_s0_and_s1_vs_orig_blob`.
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so full`: **141/141 PASS** (`0` pixel, register, SRAM, or ESC/I diffs).
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness fuzz --max-diff 0 --count 300 --seed 0xABCDEF01 ./re/esint-v600/target/release/libesint_v600.so`: **300/300 PASS** (`1,300/1,300` total across 5 seeds).
- `cargo test --release` in `re/harness/`: **3/3 PASS**; `cargo check --all-targets` in both crates: **0 warnings**.
- Deployed final build (`ceef26d8df517e4cc6b3fee6360ab855`) to `epson-v600:/usr/lib/iscan/libesintA1.so.2.0.1` and verified live hardware sanity scans (`400 dpi` RGB8 `1.2M` in `8.57s`, `1600 dpi` RGB16 `37M` in `45.44s`; `/usr/lib/iscan/libesintA1_orig.so.2.0.1` untouched).

---

## 2026-12-30 — Standalone Single-Binary Rust CLI (`v600`) with Embedded Firmware & Zero SANE/libusb Dependencies

### Goal
Build a self-contained single-binary Rust CLI (`v600`) that embeds `esfwA1.bin`, reuses the verified `esint-v600` driver directly without SANE/`epkowa`/`libusb`, and exposes all hardware capabilities of the Epson Perfection V600 Photo (`GT-X820`, USB `04b8:013a`).

### What Was Built
1. **Direct Rust Driver API & Complete Wire Ops (`re/esint-v600/src/{driver.rs,usb.rs,lib.rs}`)**
   - Added in-memory firmware upload (`ensure_firmware_loaded_bytes`, `upload_firmware_bytes`) plus `1B 20..24` 8/16/32-bit register I/O, `1E 04`/`1E 46` auto-cal helpers, and `1E 76` extended version helper while keeping `libesint_v600.so` ABI and behavior unchanged.
   - Implemented `V600Driver` & streaming `ScanSession` bypassing ESC/I byte-framing: full hardware validation across normal and high-speed (`scan_speed_mode = 1`, group `3..5`) DPI tables (unlocking `533 dpi` FBF `ccd_mode_idx = 4` and `960/4000/5600/8000 dpi` TPU Y), `--fast` (`1E 68`/`1E 48`) validation, warm-up polling (`1B 03` bit `0x01`), manual AFE/PWM/shutter overrides (`ManualExposure` + `--skip-cal`), and clean `1E 18` cancel on drop.

2. **Single-Binary CLI (`re/v600-cli/`)**
   - `src/usbfs.rs`: Pure-Rust Linux `usbdevfs` (`/dev/bus/usb` + `/sys/bus/usb/devices`) bulk transport with descriptor endpoint parsing, `USBDEVFS_DISCONNECT_CLAIM`, 16 KiB-aligned `USBDEVFS_BULK`, `USBDEVFS_CLEAR_HALT`, and `USBDEVFS_RESET` (zero `libusb` / SANE runtime dependency; `ldd` links only `libc`, `libm`, `libgcc_s`).
   - `src/image.rs`: Constant-memory streaming line-by-line encoders for Classic/BigTIFF (auto > 3.5 GiB, DPI tags), PNG (1/8/16-bit with `pHYs` DPI), PNM (`P4`/`P5`/`P6`), and RAW, supporting file output and stdout (`-`).
   - `src/main.rs`: Embeds `re/blobs/esfwA1.bin` via `include_bytes!` (`2.0 MB` stripped release binary) with Ctrl-C safe `1E 18` cancellation and full subcommand suite: `list`, `info`, `capabilities`, `scan`, `lamp`, `carriage`, `button`, `reset`, `firmware`, and `diag` (`presets`, `eeprom`, `telemetry`, `param-block`, `service-d4`, `service-d6`, `shading-strip`, `sram-read/write`, `reg-read/write`, `eeprom-write`, `service-de/ce`, `rtc`, `raw`).

### Verification Results
- `cargo test --manifest-path re/v600-cli/Cargo.toml`: **3/3 PASS** (cold-boot embedded firmware upload, TIFF/PNG/PNM/RAW 1/8/16-bit encoding, `533 dpi` FBF, `960 dpi` TPU Y, manual AFE/PWM + `--skip-cal`, `--fast` validation, and `1E 53`/`1E D4`/`1E D6` against `VirtualV600`).
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so full`: **141/141 PASS** (0 regressions).
- `cargo check --all-targets` across `re/esint-v600`, `re/harness`, and `re/v600-cli`: **0 warnings**.
- **Live physical V600 hardware (`epson-v600`, `04b8:013a`, zero SANE)**:
  - Verified `list`, `firmware status`, `info`, `carriage pos`, `carriage home`, `button`, `lamp off`, and `diag` (`presets`, `eeprom`, `telemetry`, `param-block`, `raw`).
  - Verified live scans across `400 dpi` RGB8 PNG (`4.45s`), `533×400 dpi` high-speed `ccd_mode_idx = 4` PNG (`9.02s`), `400 dpi` locked manual AFE/PWM `--skip-cal` PNG (`7.35s`), `600 dpi` Gray8 TIFF (`8.96s`), `600 dpi` 1-bit Lineart PBM (`5.26s`), `1600 dpi` RGB16 TIFF (`24.37s`), and `1600 dpi` `--high-speed` RGB8 TIFF (`24.32s`).
  - Caught and removed unused `1E 76` from `info()` after real hardware returned USB `EOVERFLOW` on a 46-byte read, and added physical-unit (`mm`/`in`) 8-pixel width alignment for 1-bit lineart scans.

---

## 2026-12-30 — Move RE Spec, Blobs, Driver, CLI, and Differential Harness into `epson-v600-rs`

### What Was Done
- Migrated reverse-engineering specs, blobs, and Rust crates out of `../iscan-epsonv600` into the `epson-v600-rs` Cargo workspace:
  - `re/esint-v600/` → `crates/esint-v600/`
  - `re/v600-cli/` → `crates/v600-cli/`
  - `re/harness/` → `crates/v600-harness/`
  - `doc/spec/` + `docs/LOG.md` → `docs/spec/` + `docs/LOG.md`
  - `re/blobs/` → `blobs/` (`esfwA1.bin` and `libesintA1.so.2.0.1`; dropped identical duplicate `libesintA1_orig.so.2.0.1`)
- Integrated all three crates into the root `Cargo.toml` workspace (Rust 2024 edition, shared workspace dependencies and metadata), updated relative blob/target paths, resolved Rust 2024 and `clippy -D warnings` lints, and documented the expanded layout in `AGENTS.md`.
- Updated `crates/v600-harness/tests/blob_smoke.rs` to reference `blobs/libesintA1.so.2.0.1` and use `DiffPolicy::direct_rewrite(0)` for oracle self-consistency (bit-exact pixels/registers/SRAM/ESC/I without flaking on `libesintA1.so`'s wall-clock `time()` `1E A1`/`1E 65` re-poll across 1-second boundaries).

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test` (22 tests across all crates), and `just machete`: **PASS**.
- `ESINT_NO_SLEEP=1 ./target/release/v600-harness diff-so --max-diff 0 ./target/release/libesint_v600.so full`: **141/141 PASS** (`max_diff=0`, `mae=0.0000`).


---

## 2026-12-30 — Native In-Process Rust Scanner & Pure-Rust ICC/Imaging Pipeline in `epson-v600-server`

### Goal
Eliminate the external `scanservjs-epsonv600-scanimage` Python/`scanimage`/`pyvips`/`cjpegli`/`cjxl`/`tiffset` subprocess chain from `epson-v600-server` by calling `v600-cli` + `esint-v600` natively in-process while keeping `crates/ui` and `crates/epson-v600` wire types unchanged and preserving full ICC color management.

### What Was Done
- **ICC profiles (`blobs/icc/`)**: Copied all 7 scanner & color-space ICC v2 profiles from `epson-v600:/data/icc/` (`color_correction/{Reflective,Transparent,Reflective 3D,Kodachrome}.icc`, `color_space/{Adobe RGB (1998),EPSON sRGB,sRGB IEC61966-2.1}.icc`) and embedded them directly into `epson-v600-server`.
- **Shared `v600-cli` library (`crates/v600-cli/src/{lib.rs,image.rs,main.rs}`)**:
  - Exposed `usbfs`, `image`, and `EMBEDDED_FIRMWARE` as a library target so `epson-v600-server` reuses the exact same `usbdevfs` transport, embedded `esfwA1.bin` firmware, and streaming writers.
  - Added `ImageMetadata` (`Make`, `Model`, `Software`, `DateTime`, TIFF tag `34675` `ICCProfile`, and PNG `iCCP` chunks) to `TiffStreamWriter` and `PngStreamWriter`.
- **Pure-Rust imaging & color management (`crates/server/src/imaging.rs`)**:
  - 16-bit gamma LUT (`1.0`..`2.8`), 16-bit ICC color transforms via pure-Rust `moxcms` (`RelativeColorimetric`), and `Color` / `Gray` / `Binary` + 8/16-bit conversion.
  - Constant-memory vertical linear resampling (handling TPU @ 200 dpi via 200×240 hardware capture) and on-the-fly streaming box-filter downsampling for archive thumbnails (`<= 128 px` JPEG) and `868 × 1195` bed preview JPEGs positioned on the flatbed canvas.
  - Pure-Rust encoders for all 5 formats: streaming TIFF/BigTIFF, PNG, and PPM (`v600-cli`), JPEG (`jpeg-encoder` with embedded ICC `APP2` + DPI), and lossless JPEG XL (`zune-jpegxl` with sRGB / Adobe RGB color encoding).
- **Native USB scanner orchestration (`crates/server/src/{scanner.rs,api.rs,archive.rs,main.rs}`, `config.example.toml`, `AGENTS.md`)**:
  - Removed `crates/server/src/scanimage.rs` and `tokio`'s `process` feature; replaced `[scanimage]` config with `[scanner]` (optional `device` and `firmware` overrides, `timeout_secs`, `preview_resolution`, `preview`).
  - Serialized physical USB access behind a mutex (`409 Conflict` when busy) inside `spawn_blocking`, with timeout cancellation (`1E 18`) and atomic `.staging` file commits.

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test` (27 tests across all workspace crates, including end-to-end `VirtualV600` cold-boot Flatbed/TPU scans, all embedded ICC profile pairs, all 5 output formats, and `config.example.toml` parsing), and `just machete`: **PASS**.


---

## 2026-12-30 — Consolidate Server, Desktop UI, and CLI into Single `epson-v600-rs` Binary

### What Was Done
- Set `workspace.default-members = ["crates/v600-cli"]` in `Cargo.toml` so `cargo build --release` and `just build` build a single executable (`epson-v600-rs`) while excluding `v600-harness` and secondary targets from default builds.
- Converted `crates/server` (`epson-v600-server`) into a library crate exposing `run(config_path)` alongside shared `usbfs`, `image`, and `EMBEDDED_FIRMWARE` modules (keeping crate dependencies strictly acyclic).
- Converted `crates/ui` (`epson-v600-ui`) into a library crate exposing `run_native(appliance)` for the desktop window while preserving `crates/ui/src/main.rs` as the `wasm32` entry point for `trunk` (`just web-build`).
- Renamed `crates/v600-cli`'s binary target to `epson-v600-rs` and added `epson-v600-rs server --config <path>` and `epson-v600-rs ui --appliance <url>` subcommands (skipping the CLI's `ctrlc` override for both so SIGINT behaves normally).
- Updated `justfile` (`just build`, `just server`, `just ui`) and `AGENTS.md`.

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test` (27/27 tests), `just machete`, `just build`, `epson-v600-rs {--help, server --help, ui --help}`, and `just web-build` (`trunk build --release`): **PASS**.


---

## 2026-12-30 — Embed Built Web UI Inside `epson-v600-rs` Binary

### What Was Done
- Added `crates/server/build.rs` to automatically build the `crates/ui` WASM web bundle via `trunk build --release` (using a dedicated `target/web-ui-cargo` target dir so nested Cargo never deadlocks and caches wasm artifacts across debug/release builds, with `EPSON_V600_WEB_UI_DIR` override) and generate `WEB_UI_ASSETS` via `include_bytes!`.
- Replaced `tower_http::services::ServeDir` in `crates/server/src/api.rs` with an in-memory fallback handler serving the embedded assets with `mime_guess` `Content-Type` and `Cache-Control` (`no-cache` for `index.html`, `public, max-age=31536000, immutable` for hashed `.js`/`.wasm` assets), and dropped `tower-http`'s `"fs"` feature.
- Removed `server.ui_dir` from `Config` (`crates/server/src/lib.rs`) and `config.example.toml`, and updated `justfile`, `AGENTS.md`, and `epson-v600-rs --help`.

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test`, `just machete`, and `just build`: **PASS**.


---

## 2026-12-30 — Flags-Only Server, Embedded-Only Firmware, In-Memory 200 DPI Preview

### What Was Done
- Removed the TOML config file (`config.example.toml`, `toml`, and `serde_with` from `crates/server`) in favor of CLI flags on `epson-v600-rs server` (`--host`, `--port`, `--scans`, `--thumbnails`, `--scan-timeout`, `--log-level`, plus global `--device`, `--timeout`, `--debug`).
- Eliminated external firmware overrides (`--firmware` CLI flag and `ScannerConfig::firmware`); the binary always uses the embedded `esfwA1.bin`.
- Replaced on-disk preview storage with an in-memory `tokio::sync::RwLock<Option<Vec<u8>>>` inside `Scanner`, encoding the bed preview JPEG directly into a `Vec<u8>`.
- Fixed preview passes to `Resolution::Dpi200` (non-configurable).

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test`, `just machete`, and `just build`: **PASS**.


---

## 2026-12-30 — Ditch `trunk` and Inline Web UI into Single Self-Contained HTML Document

### What Was Done
- Replaced `trunk` in `crates/server/build.rs` with direct `cargo build --release -p epson-v600-ui --bin epson-v600-ui --target wasm32-unknown-unknown` (`opt-level="z"`, `panic="abort"`, `strip=true`) + in-process `wasm-bindgen-cli-support` + `base64` (matching `../noted`), generating a single inlined JS+WASM module (`epson_v600_ui.module.js`) with zero external JS snippets.
- Replaced multi-asset serving in `crates/server/src/api.rs` with a single `Html(DOCUMENT)` served at `/`, embedding the HTML shell, `<canvas id="canvas">`, JS bindings, and base64-encoded WASM in one HTTP response.
- Removed `crates/ui/index.html`, `just web-build`, and `/dist` from `.gitignore`; pinned `wasm-bindgen = "=0.2.131"` to match `wasm-bindgen-cli-support = "=0.2.131"`.

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test`, `just machete`, and `just build`: **PASS**.


---

## 2026-12-31 — Clean-Room S1C33 PE Core Toolchain, `v600-fw` Firmware & Offline Differential Harness

### What Was Done
- Disassembled and decompiled all 387 functions (16,635 instructions) of `blobs/esfwA1.bin` via Ghidra + `s1c33_sleigh`, confirming the Seiko Epson **S1C33 PE Core** ISA, self-contained 64 KiB SRAM + relocated `0x0000_0700` IRAM ISR layout, and complete GT-X820 SoC/ASIC register map.
- Built **`crates/s1c33`** (zero-dependency pure Rust): full S1C33 PE Core decoder/encoder (100% roundtrip-verified on every code word of `blobs/esfwA1.bin`), deterministic cycle-tracking CPU emulator with stack watermark (`min_sp`), ISR cycle ceiling (`max_isr_cycles`), and SRAM/IRAM coverage bitmaps, relaxing multi-section assembler/linker + `EDLA` container packer, and self-contained Mini-C → S1C33 compiler.
- Built **`crates/v600-fw`**: clean-room S1C33 firmware implementing the complete `0x1B`/`0x1E` USB protocol, zero-wait `0x0000_0700` IRAM ISRs (`vec[16..19]`), 93Cxx Microwire EEPROM bit-bang driver, AFE/TG serial bridge, 3-stage stepper IRQ kinematics, and exact on-device `1E 5A` hardware gamma composition (0-LSB error across all 418 knots of linear & gamma-1.8 curves + 3/5-tap clamp-±`0x80` Bank 1 smoother), compiling to 54,420 / 65,536 bytes (83.0%) with 1,982 bytes in `.iram_isr`.
- Built **`crates/v600-fw-harness`**: firmware-agnostic `VirtualAsic` + `EmulatedV600` (with cold-boot masked Boot ROM `1B 06` + checksum + `1B 16 80` upload emulation) and lockstep differential harness (`diff.rs` + CLI) comparing `v600-fw` against `blobs/esfwA1.bin`, catching and resolving real hardware-level discrepancies (45°/+8-microstep stepper phase table alignment, `0x8000` unity shading gain boot init, `1E E1` selector-11 per-boot write-once latch, boot lamp shutoff, exact `65280 * (x/65535)^(1/g)` gamma knot scaling, and Bank 1 5-tap smoothing).
- Documented the complete S1C33/ASIC architecture and verification methodology in `docs/spec/06-firmware-s1c33-and-asic.md` and updated `AGENTS.md`.

### Verification
- `cargo test -p s1c33` (3/3), `cargo test -p v600-fw` (1/1), `cargo test --release -p v600-fw-harness` (6/6 — including all `0x1B`/`0x1E` wire commands, 64 KiB Gamma RAM Banks 0 & 1, 128-word EEPROM, 17 ASIC register ranges, 48 shared ASIC MMIO access widths, 13 cold-boot FBF/TPU `V600Driver` scan modes byte-for-byte identical, bad-checksum NAK, IRQ preemption fuzzing, PRNG fuzzing, fault injection, and mid-scan `1E 18` cancel), plus `just fmt`, `just clippy`, `just test`, `just machete`, and `just build`: **PASS**.


---

## 2026-12-31 — Full Real-Silicon Firmware Parity (`v600-fw`) & Exhaustive Fault/Real-Time Differential Suites (D, E, F)

### What Was Done
- Optimized `crates/s1c33/src/cc.rs` with compile-time constant folding and direct immediate/leaf register fast paths, cutting compiled `v600-fw` code size from 54.4 KiB to 34.1 KiB before new subsystems (leaving >20 KiB free after adding all real-silicon subsystems: final size **45.5 KiB / 64 KiB**, `.iram_isr` = **1,080 B**, `max_isr_cycles` = **333**).
- Implemented full real-silicon hardware subsystems in `crates/v600-fw` matching `blobs/esfwA1.bin`:
  - Cold-silicon AFE power-up, 16-pulse reset, `0x61=0x8000` SPI loopback self-test (`0x26`), active/standby CCD clock gating (`0x60`/`0x68`/`0x6A`), and `1E 11` per-mode AFE/PLL timing programming + `1E 21` `ASIC_LINE_PERIOD` (`0x37f830`).
  - Mutually-exclusive lamp GPIO drivers (`0x37fd04/06/07`, `0x37f848/5e/5f`) for `1E A2` & `1E 22`.
  - Real optical FBF & TPU homing (`motor_home_fbf`, `motor_home_tpu`, `1E FA`, `1E CE`) with forward step-off, stop-on-home reverse search, phase-table alignment (`FUN_02007564`/`FUN_020074be`), jam faults (`0x15`, `0x16`, `0x18`, `0x19`), physical home-mark SDRAM scan (`0x021E8F80`/`0x021F45C0` → `1E D4`, signed centroid → `1E 87` bank 0), and dead-lamp detection (`0x20`).
  - `vec[17]` scan-buffer-full backtrack stop/rewind/resume (`scan_backtrack_resume`), periodic Timer 0 (`vec[19]`) front-panel button polling (`0x37fd01`/`0x37fd09` → `1E 85`), idle & error status LEDs (`0x37fd00`, `0x37f851`/`0x37f852`), auto-sleep & wake (`0x37f0e8` EuP strapping, `1E E1`/`1E E2` sel `0x10` & `0xFFFF`), and EEPROM lifetime scan/error accounting (`0x1C`, `0x24`, `0x26`, `0x2A`, `0x2E`, `0x30`).
- Expanded `crates/v600-fw-harness` (`VirtualAsic`, `EmulatedV600`, and `diff.rs` Suites D, E, F) to lockstep-verify all 118 shared ASIC MMIO widths, all 21 cold-silicon AFE regs, all 6 boot fault injections, EEPROM scan counters, live front-panel buttons, status LEDs, auto-sleep/wake, and mid-scan `vec[17]` backtrack recovery.

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just machete`, `just test` (all workspace crates including `v600-fw-harness` 9/9 Suites A–F), `just build`, and `cargo run --release -p v600-fw-harness`: **PASS**.



---

## 2026-12-31 — Complete 100% Behavioral Parity (`v600-fw`) Across All 70 Opcodes, Calibration, USB 2.0 EP0 & Kinematics (Suites G, H, I)

### What Was Done
- Added direct conditional-branch emission (`emit_cond_branch`), immediate compound-assignment fast paths, and direct register-argument call lowering in `crates/s1c33/src/cc.rs` plus tighter `.text` placement (`0x0200_1800`) in `crates/s1c33/src/asm.rs`, keeping the complete 100%-parity `v600-fw` at **58,733 / 65,536 B (89.6%)**, `.iram_isr = 794 B`, `min_sp = 0x3E8C`.
- Closed every remaining behavioral gap vs. `blobs/esfwA1.bin` across all 70 wire opcodes (`10 × 0x1B` + `60 × 0x1E` — verified 70/70 1-to-1 against `FUN_02002e3a`):
  - **`1E 11` Bank-1 TG LUT & Clock Trim**: Added all 6 × 64-word Bank-1 CCD Timing Generator waveform tables (`0x0200ed5c`), Bank-2/4 TG reset (`FUN_02008ca8`), and exact EEPROM `0x2C` clock-phase trim (`0x37f080/88/8a/8c/c2/c3`).
  - **`1E 22` Fractional Lamp PWM Engine**: Implemented exact `FUN_0200a2d4` & `FUN_02002bd6` programming `0x37f090..9a`, `0x37f0a0..aa`, `0x37f0c0`, and mutual-exclusion lamp switches (`FUN_02004312`), plus post-page lamp-off and carriage re-home in `1E 47` (`FUN_020045ce`).
  - **Byte-Exact Boot Self-Calibration**: Implemented exact `FUN_02002122`/`21fe`/`2566`/`2872`/`2a52`/`79fc`/`7bd6`/`7e8c`/`7f6c`/`827c`/`837a`/`853e`/`859c`/`8644` so `1E A8` (13 B), `1E 93` (all 4 presets `0, 2, 3, 4` = 64 B with SAR-converged dark offsets), `1E 76` (58 B), `1E D4` sub 0/1/2 (`10 + 0x6C00 + 0x6C00` B), `1E D5` sub 0/1/2 (`6 + 0x2880 + 0x5100` B), SDRAM packed fast-scan shading LUT (`0x02011000..0x02016100`), `0x021FFFF0..FE` metadata, and `1E 48` fast-mode scans match `blobs/esfwA1.bin` byte-for-byte.
  - **All Remaining `0x1E` Opcodes & Lamp-Hour Accounting**: Implemented `1E 03`, `1E 04`, `1E 46`, `1E 48` (with `0x021FFFF8..FC` & AFE mirror restore), `1E 68` (`0 -> 1` fast-shading check/verify), `1E 76`, `1E 77`, `1E 78`, `1E 94`, `1E 99`, `1E 9A`, `1E 9F`, `1E B1`, `1E BA`, `1E CE`, `1E DD`, `1E DE`, and Timer 0 lamp-on hour accumulators flushing to EEPROM `0x1E`/`0x20`/`0x22`/`0x28`.
  - **Complete USB 2.0 EP0 Control Stack & Full-Speed 64-Byte MPS**: Implemented `GET_DESCRIPTOR` (Device, Config, Other-Speed Config, Qualifier, Strings 0/1/2, STALL), `GET_STATUS` (Dev/IF/EP), `GET_CONFIGURATION`, `GET_INTERFACE`, `SET_ADDRESS`, `SET_CONFIGURATION`, `SET_INTERFACE`, `SET_FEATURE`/`CLEAR_FEATURE` (EP HALT & HS `Test_Packet` 53 B), Bus Reset, Suspend/Resume, and Full-Speed 64 B MPS scans.
  - **Physical Kinematics, TPU `0xEB` Debounce & Ring-Buffer Wraparound**: Implemented TPU `0xEB` (235-pulse) optical home-sensor debounce IRQ (`vec[19]` `0x37ff13 & 0x08`) and full `FUN_020098f2`/`FUN_02009b88` lamp-blanking + SDRAM ring-buffer wraparound backtrack.
- Upgraded `VirtualAsic` & `EmulatedV600` (banked AFE/TG registers, OB dark calibration response, EP0 control engine, physical FBF/TPU rail kinematics, TPU `0xEB` pulse generator) and added **Suites G, H, I** in `crates/v600-fw-harness/src/diff.rs` (12/12 tests, **127 shared ASIC MMIO addresses with 0 width mismatches**).

### Verification
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just machete`, `just test`, `just build`, `cargo test --release -p v600-fw-harness` (12/12 Suites A–I), and `cargo run --release -p v600-fw-harness`: **PASS**.


---

## 2026-12-31 — Byte-Exact Symbolic Rust S1C33 Firmware (`v600-fw` == `blobs/esfwA1.bin`, 65,793 / 65,793 Bytes)

### What Was Done
- Extended `crates/s1c33/src/asm.rs` with a complete typed Rust S1C33 DSL (`reg::R0..R15`, delayed branches `br_d`/`jp_d`/`call_d`/`ret_d`, exact width pins for non-minimal `cc33` relocations, `LinkConfig::esfw_a1_exact()`), and fixed a branch-relaxation coordinate drift bug in `link_v600_firmware_with_config` where `off` advanced using the post-growth branch width during the relaxation check pass.
- Replaced `crates/v600-fw`'s Mini-C sources with 100% pure, modular, symbolic Rust compiling bit-for-bit identically to all **65,793 bytes** of `blobs/esfwA1.bin` (`62,572 B` used / `65,536 B`, `.iram_isr = 1,112 B`, upload 8-bit sum `0xD8`, `EDLA` trailer `0xF7`):
  - `src/regs.rs`: complete SoC/ASIC/USB/SDRAM/Gamma/IRAM address map including `BCU_CFG_812D`, `BCU_CTRL`, and all 14 previously-untouched oracle ASIC MMIO registers (`0x37F0BF/0EF/0F8`, `0x37F5D0/5E0/5E2/5F2`, `0x37F84E/84F/87F/890`, `0x37FC02/FCF2/FDC0`).
  - `src/tables.rs`: all 49 `.rodata` tables (`0x0200_D57C..0x0200_F46C`) including all 14 symbolic switch/command jump tables (`JT_1B_CMD`, `JT_1E_CMD`, etc.), all 4 physical stepper homing ramp tables (`HOMING_RAMP_FBF_FWD_512`, `HOMING_RAMP_FBF_REV_256`, `HOMING_RAMP_TPU_FWD_512`, `HOMING_RAMP_TPU_REV_256`), `EEPROM_FACTORY_USB_DESC`, `TG_BANK1_LUT`, `TG_BANK2_INIT`, USB 2.0 descriptors, and both 209-knot gamma curves.
  - `src/boot.rs`, `src/iram_isr.rs`, and `src/text_01_cal_auto.rs` .. `src/text_09_cal_scan_eup.rs`: all 72 symbolic interrupt vectors (including `vec[7]` and `vec[20]`), zero-wait `.iram_isr` handlers, and all 324 function entries / 1,610 symbolic code labels partitioned into 9 contiguous subsystem modules.
- Updated `crates/v600-fw-harness/src/diff.rs` to remove the three old Mini-C-specific workarounds (tightening EEPROM bit-bang clock gap check to the exact 2-cycle `bset`/`bclr` gap of `esfwA1.bin`, running lockstep AFE SPI failure verification on both images, and draining deferred post-boot calibration symmetrically in Suite F).

### Verification
- `cargo test -p v600-fw`: **65,793 / 65,793 bytes identical** to `blobs/esfwA1.bin` (`0` differing bytes).
- `cargo test --release -p v600-fw-harness` (12/12 Suites A–I) and `cargo run --release -p v600-fw-harness` (`oracle_sram_pcs=9073 == cand_sram_pcs=9073`, `cand_min_sp=0x3F48`, `cand_max_isr_cycles=1183`): **PASS**.
- `just fmt`, `just clippy` (native + `wasm32-unknown-unknown`, `-D warnings`), `just test`, and `just machete`: **PASS**.


---

## 2026-12-31 — Self-Hosted Rust Firmware Build, Hardened `s1c33::asm` DSL & Full Symbolification (`v600-fw`)

### What Was Done
- **Build-time firmware generation**: Added `crates/imaging/build.rs` using `v600-fw` (`[build-dependencies]`) to build `esfwA1.bin` directly from Rust into `$OUT_DIR/esfwA1.bin` for both native (`epson-v600-rs`) and `wasm32` WebUSB builds, replacing `include_bytes!("../../../blobs/esfwA1.bin")`. Updated `crates/server/build.rs` to watch `crates/v600-fw` and `crates/s1c33`, pinned the exact SHA-256 (`3fde1787...`) in `v600-fw` tests, and removed the unused 2,347-line Mini-C compiler (`crates/s1c33/src/cc.rs`).
- **Hardened `crates/s1c33/src/asm.rs`**:
  - Added typed `Reg` newtype (`R0..R15`), opaque compile-time-checked local `Label` handles (`Section::local` / `Section::bind`), `Sym` targets, and sparse `JumpTable` builder.
  - Upgraded all 1,216 delayed branches/calls/returns (`br_d`/`jp_d`/`call_d`/`ret_d` and `_dw`/`_reg_d` variants) to explicit delay-slot closures with S1C33 hardware validation (must emit exactly 1 non-branch, non-`ext` 16-bit word).
  - Replaced `Result<_, String>` with structured `LinkError`, added duplicate-symbol rejection (`LinkError::DuplicateSymbol`), and named all `EDLA` container header offsets.
- **Structured tables, boot, ISRs & complete symbolification (`crates/v600-fw`)**:
  - Replaced all 16 positional jump tables in `tables.rs` with sparse `JumpTable` definitions, structured USB descriptors (`usb_string_desc`, `build_eeprom_factory_usb_desc`), typed `CalRoi` entries, and `[[u16; 64]; 6]` `TG_BANK1_LUT`.
  - Deduplicated `boot.rs` (72-entry vector table array, `emit_zero_all_gprs`, `emit_init_iram_and_run_main`) and `iram_isr.rs` (`emit_isr_wrapper`).
  - Named all remaining 158 anonymous `fn_0000xxxx`/`fn_0200xxxx` functions (including `irq_disable`/`irq_enable`, all 20 USB 2.0 EP0 request handlers, all `1E` service commands, and `rt_memcpy`/`rt_udivmod32`/`rt_sdiv32`/`rt_umod32`/`rt_smod32`), replaced 606 raw IRAM address literals and 404 magic `base + disp` offsets with named `regs.rs` constants, renamed all 187 jump-table target labels, and converted all 1,051 function-local `L_*` labels into typed `s.local()`/`s.bind()` handles (zero `fn_0*` or `L_0*` symbols left).
  - Split the 9 `.text` monoliths into 16 cohesive subsystem modules under `crates/v600-fw/src/text/` with zero `#![allow(...)]` lint suppressions.
