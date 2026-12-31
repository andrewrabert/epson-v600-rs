# GT-X820 / Epson V600 Photo S1C33 PE Core Firmware & ASIC Architecture

This specification documents the on-device microcontroller, memory map, ASIC MMIO register interface, interrupt architecture, on-device gamma composition, and offline differential verification methodology for the Epson Perfection V600 Photo (`GT-X820`) scanner firmware (`esfwA1.bin` and its clean-room Rust-compiled reimplementation in `crates/v600-fw`).

---

## 1. Microcontroller & Binary Container (`EDLA`)

| Property | Value |
|---|---|
| CPU core | Seiko Epson **S1C33 PE Core** (32-bit RISC, 16-bit fixed instruction words, little-endian) |
| Key PE Core extensions | Class 1 `op2=3` high shifts (`16..31`), Class 4 `imm4=9` shifts, `psrset`/`psrclr`, 4-bit special registers including `%ttbr = 8` |
| File container | `EDLA` header (256 bytes at `0x0000..0x00FF`) + 65,536-byte SRAM image (`0x0100..0x100FF`) + 1-byte wrapping 8-bit sum checksum (`0x10100`) = **65,793 bytes** |
| Cold-boot upload protocol | `1B 06` → ACK → `0x00010001u32` LE (`65536 + 1`) → 65,536-byte payload + 1-byte checksum → ACK (`0x06`) / NAK (`0x15`) → `1B 16` → ACK → `0x80` → ACK |
| Self-contained execution | No masked Boot ROM helper calls after `1B 16 80`; firmware relocates its own `.iram_isr` section to zero-wait internal SRAM at boot |

### Firmware Section Layout

| Section | VMA | LMA (in 64 KiB image) | Purpose |
|---|---|---|---|
| `.vectors` | `0x0200_0000` | `0x0200_0000` | 72 × 32-bit S1C33 trap & interrupt vectors (`%ttbr = 0x0200_0000`) |
| `.boot` | `0x0200_0400` | `0x0200_0400` | Reset entry (`%sp = 0x4000`), BSS zeroing (`0x0300..0x06FF`), `.iram_isr` copy to `0x0000_0700`, jump to `fw_main` |
| `.iram_isr` | `0x0000_0700` | `0x0200_1000` | Zero-wait internal SRAM ISRs (`vec[16..19]`), USB poll loop, and scan wait loop |
| `.text` | `0x0200_2000` | `0x0200_2000` | Main command dispatchers, hardware drivers, motor kinematics, gamma composer |
| `.rodata` | Follows `.text` | Follows `.text` | Identity string, 64-entry stepper phase table, 209-knot linear & gamma-1.8 curves, homing ramp, AFE gain LUT |

---

## 2. SoC Memory Map

| Address Range | Size | Region |
|---|---|---|
| `0x0000_0000..0x0000_3FFF` | 16 KiB | Zero-wait internal SRAM (`0x0300..0x06FF` globals/scratch, `0x0700..0x0FFF` relocated ISRs & hot loops, stack growing down from `0x4000`) |
| `0x0004_0000..0x0004_8FFF` | 36 KiB | S1C33 internal peripherals: ITC external IRQ factor flags at `+0x260..+0x267` (`+0x261/263/265/267` W1C acked by `vec[16..19]`), BCU |
| `0x0031_0000..0x0031_00FF` | 256 B | Epson USB 2.0 High-Speed / Full-Speed device controller |
| `0x0037_F000..0x0037_FFFF` | 4 KiB | GT-X820 scanner ASIC MMIO (DMA, 93Cxx EEPROM, AFE/TG bridge, shading, gamma control, stepper motor, block packer, timers, IRQ controller) |
| `0x0038_0000..0x0038_FFFF` | 64 KiB | Hardware Gamma LUT RAM (Bank 0 @ `0x0038_0000`: 3 × 256 × `u16` base curves; Bank 1 @ `0x0038_8000`: 3 × 256 × `u16` smoothed user LUTs) |
| `0x0200_0000..0x021F_FFFF` | 2 MiB | External SDRAM (`0x0200_0000` firmware, `0x0201_0000` motor ramp, `0x0201_1000` shading LUT & scan buffer, `0x021F_FC00..0x021F_FEFF` 3 × 256B user gamma LUTs) |

---

## 3. Epson USB 2.0 Device Controller (`0x0031_0000`)

| Offset | Width | Function |
|---|---|---|
| `+0x02` | u8 (W1C) | DMA completion status: bit 0 = Bulk OUT DMA done, bit 1 = Bulk IN DMA done |
| `+0x04` | u8 | DMA/endpoint IRQ clear (`|= 0x04`) |
| `+0x09` | u8 (W1C) | Bulk IN status: bit 5 (`0x20`) = Bulk IN FIFO empty/ready |
| `+0x0A` | u8 (W1C) | Bulk OUT status: bit 4 (`0x10`) = packet received, bit 2 (`0x04`) = ready |
| `+0x12` | u8 | USB DMA IRQ enable (`0x02` enabled, `0x00` polled) |
| `+0x24` | u8 | Link status: bit 7 = VBUS present, bit 6 = `0` High-Speed (512 B MPS) / `1` Full-Speed (64 B MPS) |
| `+0x29` | u8 | Short-packet termination control (bit 2 = `0x04` auto-short-packet on non-MPS-multiple DMA) |
| `+0x51`/`+0x52` | u8 | Bulk IN DMA enable (`+0x51` bit 7) / ForceNAK & short-packet commit (`+0x52` bit 1 / bit 6) |
| `+0x56` | u8 | Bulk IN PIO FIFO write port |
| `+0x59`/`+0x5A` | u8 | Bulk OUT DMA enable (`+0x59` bit 7) / ForceNAK (`+0x5A` bit 1) |
| `+0x5C`:`+0x5D` | u16 BE | Current Bulk OUT packet byte count |
| `+0x5E` | u8 | Bulk OUT PIO FIFO read port |
| `+0x5F` | u8 | Bulk OUT FIFO control: bit 0 = PIO read enable, bit 2 (`0x04`) = auto-clearing FIFO flush strobe |
| `+0x88`, `+0x8A..+0x8C` | u8 / u24 BE | USB DMA GO (`+0x88` bit 0) and 24-bit big-endian transfer length (`+0x8A` MSB .. `+0x8C` LSB) |

---

## 4. GT-X820 Scanner ASIC MMIO Map (`0x0037_F000`)

### 4.1 GPIO, Lamp, EEPROM & AFE/TG Bridge (`0x0037_F080..F0E4`)
- `0xF090` / `0xF0A0` (u32): Lamp PWM on-time registers (`1E 22`).
- `0xF0C0` (u8): Lamp enable switches (`1E A2`), alongside `0xFD04` (FBF main/sub) and `0xF85E` (TPU/IR).
- `0xF0C6` / `0xF0C8` (u16): CCD horizontal crop `x_start` / `x_end` (`1E 41`).
- `0xF0D0` / `0xF0D1` (u8): Bit-banged **93C56/93C66 Microwire serial EEPROM** (`0xF0D0` bit 5 = CS, bit 1 = DI, bit 0 = SK rising-edge clock; `0xF0D1` bit 0 = DO). Stores diagnostic counters (`1E E1`/`1E E2`: selectors `0..6, 10, 11` mapped to words `0x1C..0x30`, with selector `11` first-use timestamp guarded by a per-boot write-once latch) and the 7 × `u32` factory CCD line-spacing table (`1E 96`/`1E 97` at words `0x32..0x3F`).
- `0xF0E0` (u8), `0xF0E1` (u8), `0xF0E2` (u16): AFE/TG serial register bridge (`addr = reg << 1`; `0xF0E1` bit 1 = write strobe, bit 0 = read strobe). AFE per-channel offset & 6-bit PGA gain live in registers `0x78` (R), `0x79` (G), `0x7A` (B) packed as `(offset_u8 << 8) | (gain & 0x3F)`. TG timing tables (`1E 84` type `7`) load via bank selector register `99` (`2` = bank A, `4` = bank B, `0` = normal).

### 4.2 ASIC DMA Engine (`0x0037_F100..F108`)
- `0xF100` (u8): Bits 6..5 = direction (`0x40` = Memory → USB, `0x20` = USB → Memory, `0x60` = Scan → USB); bit 7 (`0x80`) = Gamma RAM select.
- `0xF101` (u8): Bit 0 = DMA GO, bit 7 (`0x80`) = abort/reset DMA.
- `0xF104` (u32): Transfer length in bytes.
- `0xF108` (u32): Base memory address.

### 4.3 Scan Buffer, Shading, Gamma Control & Format (`0x0037_F400..F6F0`)
- `0xF400`/`0xF410`/`0xF4C0`/`0xF4D0` (u32), `0xF4F0` (u8): SDRAM ring buffer write/read/start/end pointers and enable.
- `0xF500` (u32), `0xF510` (u32): Shading RAM base address and `len - 2` (`1E 84` type `6`).
- `0xF600..F60E` (u16): Shading white-minimum / PICE pedestals (`1E 42`).
- `0xF620..F62C` (u16): Shading fixed-point gains (`1E 43`; initialized to unity `0x8000` at boot!).
- `0xF630` (u32): CCD active sample width (`pixels * channels`).
- `0xF640` (u8): Shading mode flags (bit 6 = white shading active).
- `0xF650`/`0xF651` (u8): Hardware gamma enable (bit 7 of `0xF650`), CPU gamma RAM access gate (bit 3 of `0xF650`), and bank/precision selectors (`0xF651`).
- `0xF660` (u8): Scan pixel format (bit 4 = color 3-ch vs mono 1-ch; bits 2..0 = horizontal scale code `0..5` -> divisor `1, 2, 4, 8, 16, 32`).
- `0xF670` (u32): Vertical motor step ratio.
- `0xF680`, `0xF690..F691` (u8): Shading shift & bit-width controls.
- `0xF6F0` (u8): Scan engine GO (bit 0) and bit depth (`bits 7..6`: `0` = 16-bit, `1` = 8-bit, `3` = 1-bit lineart).

### 4.4 Stepper Motor & 3-Stage IRQ Kinematics (`0x0037_F722`, `0x0037_F800..F8FF`)
- `0xF800`/`0xF802` (u16): Accel/decel step counts; `0xF804` (u32): total steps; `0xF808` (u16): lead-in steps.
- `0xF810` (u32) / `0xF814` (u16): SDRAM ramp address (`0x0001_0000` offset) and ramp length.
- `0xF820` (u16): Stepper control — bit 0 = motor GO, **bit 2 (`0x04`) = direction (`1` = forward away from home, `0` = reverse toward home)**, bits 5..3 = microstep mode.
- `0xF822` / `0xF722` (u8): FBF / TPU home sensor status (bit 3 = `1` when at home).
- `0xF824` (u8) / `0xF826` (u16): Current 6-bit phase index and active coil DAC drive word.
- `0xF834` (u32): Remaining scan lines counter.
- `0xF844` (u32): Hardware step position counter.
- `0xF880..0xF8FF` (64 × u16): 16-microstep 4-quadrant bipolar stepper DAC phase LUT, rotated by **+8 microsteps (45°)** at boot so entry 0 aligns with the physical magnetic detent (`0xC386` at `0xF880`).

**3-Stage Stepper Motor IRQ State Machine** (`1E 05` slew and moving `1E 47` scans):
1. Command sets `0x37f826` (phase hold + excitation bit 1), sets status busy bit `0x40`, and arms Timer 1 (`0x37fe10`) → fires `vec[19]` (`0x37ff14` bit 1) → Stage 1 callback updates carriage step counters (`1E 86`), enables `0x37ff02 |= 3`, and pulses `0x37f820 |= 1` (stepper GO).
2. Hardware completes the step profile and fires `vec[18]` (`0x37ff12` bit 0) → Stage 2 ISR applies hold current to `0x37f826` and re-arms Timer 1 for settling delay.
3. Timer 1 fires `vec[19]` → Stage 3 callback releases coil drive (`0x37f826 = 0`) and clears status busy bit `0x40` (device ready on `1B 03`).

### 4.5 Block Streamer, Timers & ASIC IRQ Controller (`0x0037_F990..FF14`)
- `0xF990` (u8), `0xF9A0` (u32), `0xF9B0` (u8), `0xF9C0..F9C4` (u32+u8), `0xF9F0` (u8): Block payload length, 8-byte trailer insertion, total transfer length, and per-block streamer GO (`0xF9F0` bit 0). Completing a block fires `vec[16]` (`0x37ff10` bit 7 + USB `0x02` bit 1), whose IRAM ISR decrements remaining blocks and re-arms `0xF9F0` for the next block (or terminates the scan on the final block).
- `0xFE00`/`0xFE10`/`0xFE14`/`0xFE16` (u16), `0xFE21` (u8): Periodic Timer 0, one-shot Timer 1 (`vec[19]`), and microsecond delay counter.
- `0xFF00..FF06` (u8): ASIC IRQ enable masks; `0xFF10..FF14` (u8, **W0C** — writing 0 clears pending bits): ASIC IRQ status mapped to S1C33 external vectors `vec[16]` (USB/DMA), `vec[17]` (scan buffer backtrack), `vec[18]` (scan/stepper completion), and `vec[19]` (timers/sensors).

---

## 5. On-Device Hardware Gamma Composition (`1E 5A`)

`1E 5A` receives 4 bytes `[mode, code_r, code_g, code_b]` and populates both 24 KiB hardware Gamma RAM banks:

1. **Bank 0 (`0x0038_0000`, 3 × 209 knots @ stride `0x100` `u16`s)**:
   - Piecewise-logarithmic 209-knot input grid:
     - `i ∈ [0, 31]` → `x(i) = i`
     - `i ∈ [32, 207]` → `s = (i >> 4) - 1`, `x(i) = (i - 16s) << s`
     - `i = 208` → `x(208) = 65536` (clamped to `65535` on lookup)
   - Two base curves (verified **0-LSB error across all 418 knots** against `blobs/esfwA1.bin`):
     - Mode 1 (Linear): `floor(65280.0 * (x(i) / 65535.0) + 0.5)` (`0..=65281`)
     - Mode 2 (Gamma 1.8): `floor(65280.0 * (x(i) / 65535.0)^(1 / 1.8) + 0.5)` (`0..=65281`)
   - Per-channel exposure scaling: `code ∈ {0,1,2,3,4}` maps to divisor `d ∈ {10,15,20,25,30}`, evaluating `base(min(65535, (10 * knot_x(i)) / d))` via piecewise-linear interpolation.

2. **Bank 1 (`0x0038_8000`, 3 × 256 `u16`s)**:
   - Expands the 256-entry 8-bit user LUTs in SDRAM (`0x021F_FC00` R, `0x021F_FD00` G, `0x021F_FE00` B) via `v * 0x101`.
   - Applies in-place clamp-±`0x80` smoothing per channel:
     - Index `1`: 3-tap average `(p[0] + p[1] + p[2]) / 3`
     - Indices `2..=253`: 5-tap average `(p[i-2] + p[i-1] + p[i] + p[i+1] + p[i+2]) / 5`
     - Index `254`: 3-tap average `(p[253] + p[254] + p[255]) / 3`
     - Each smoothed value is clamped to `[p[i] - 0x80, p[i] + 0x80]`.

---

## 6. Offline S1C33 Toolchain, Byte-Exact Rust Firmware & Differential Verification

Without physical hardware access, the firmware is developed and verified completely offline across three workspace crates:

1. **`crates/s1c33`**: Zero-dependency S1C33 PE Core decoder/encoder (100% roundtrip-verified on every code word of `blobs/esfwA1.bin`), deterministic cycle-tracking CPU emulator (with stack watermark `min_sp`, ISR cycle ceiling `max_isr_cycles`, and SRAM/IRAM coverage bitmaps), typed Rust S1C33 DSL + relaxing multi-section assembler/linker + `EDLA` container packer (`LinkConfig::esfw_a1_exact()`), and Mini-C → S1C33 compiler.
2. **`crates/v600-fw`**: Byte-exact GT-X820 S1C33 firmware authored in modular symbolic Rust (`regs.rs`, `tables.rs`, `boot.rs`, `iram_isr.rs`, and 9 `.text` subsystem modules `text_01_cal_auto.rs`..`text_09_cal_scan_eup.rs`), compiling to **62,572 / 65,536 bytes (95.5%)** with **1,112 bytes** of zero-wait `.iram_isr` relocated to `0x0000_0700` and a **65,793 / 65,793 byte-identical** `EDLA` image matching `blobs/esfwA1.bin` (`sha256: 3fde1787469c5cc3624743da6be2671ee297d07ba3fa8439d9d9408631cd8bc3`).
3. **`crates/v600-fw-harness`**: Firmware-agnostic `VirtualAsic` + `EmulatedV600` (supporting warm boot, cold-boot masked Boot ROM upload via `1B 06` + checksum + `1B 16 80`, Timer 0 ticking, front-panel button inputs, `vec[17]` scan-buffer backtrack injection, and 6 hardware fault injectors) and lockstep differential harness (`diff.rs` + `v600-fw-harness` CLI) running `blobs/esfwA1.bin` (oracle) and `v600-fw` (candidate) side by side to verify:
   - **Suite A**: Lockstep wire parity for all `0x1B`/`0x1E` commands, bit-exact 64 KiB Gamma RAM (Banks 0 & 1), all 128 Microwire EEPROM words (including `1E E1` selector-11 write-once latch), AFE SPI registers `0x78..0x7A`, all 17 ASIC scan/motor/shading/block register ranges, exact MMIO access widths (`8/16/32-bit`), EEPROM bit-bang cycle floor (`>= 2` cycles), ISR cycle ceiling (`1,183` cycles), IRAM execution from `0x0000_0700`, and stack headroom (`min_sp = 0x3F48`).
   - **Suite B**: Cold-boot `esint-v600::driver::V600Driver` scan matrix across 13 FBF & TPU modes (`200..3200 DPI`, 1/8/16-bit, Color/Gray/Lineart, asymmetric DPI, nonzero crop, custom user gamma, gamma-1.8, TPU Positive/Negative/IR) — **100% byte-for-byte identical output images**.
   - **Suite C**: Corrupted-checksum NAK rejection on `1B 06`, deterministic `vec[16..19]` IRQ preemption fuzzing, 12-iteration seeded PRNG differential command fuzzing, `1E 45`/`1B 03`/`1E 65` fatal error parity, and mid-scan `1E 18` cancel + recovery parity.
   - **Suite D**: Cold-silicon init & auxiliary hardware parity — all 21 post-boot AFE power-up/standby registers (`0x44..0x7F`), 9 ASIC GPIO/timer registers, all 7 `1E 11` CCD optical binning modes × 11 AFE PLL/timing regs, `1E 21` `ASIC_LINE_PERIOD`, all 10 `1E A2` lamp commands × 6 lamp GPIO registers (mutual-exclusion interlock), `1E 04` sensor state, non-EuP & EuP (`0x37f0e8`) `1E E1`/`1E E2` selector `0x10` & `0xFFFF`, bit-exact 10-byte `1E 87` bank 0 home-mark geometry, and `1E D4` sub 0/1/2 captured home-mark SDRAM buffers.
   - **Suite E**: Hardware fault-injection & lifetime EEPROM accounting parity — FBF home stuck (`0x15`), FBF home missing (`0x16`), TPU home stuck (`0x18`), TPU home missing (`0x19`), dead lamp (`0x20`), AFE SPI loopback failure (`0x26`), and post-scan EEPROM FBF/TPU lifetime counters (`0x24`/`0x26`).
   - **Suite F**: Real-time Timer 0 & backtrack parity — live front-panel buttons 1..=4 (`0x37fd01`/`0x37fd09` → `1E 85`), idle & fatal-error status LED GPIO (`0x37fd00`), `vec[17]` scan-buffer-full backtrack stop/rewind/resume mid-scan with byte-exact scan completion, and auto-sleep lamp shutoff + command wake.
   - **Suite G**: Bank-1 TG 6×64-word waveform LUT (`1E 11`) + EEPROM `0x2C` (`1E 99`/`1E 9A`) clock-phase trim (`0x37f080/88/8a/8c/c2/c3`), full `1E 22` fractional PWM waveform generator (`0x37f090..aa`), every remaining `0x1E` opcode (`1E 03`, `1E 04`, `1E 46`, `1E 68`, `1E 77`, `1E 78`, `1E 94`, `1E 99`, `1E 9A`, `1E 9F`, `1E B1`, `1E BA`, `1E CE`, `1E DD`, `1E DE`), and Timer 0 lamp-on hour EEPROM accumulators (`0x1E`, `0x20`, `0x22`, `0x28`).
   - **Suite H**: Byte-exact boot self-calibration parity — `1E A8` (all 13 B), `1E 93` (all 4 presets `0, 2, 3, 4` = 64 B with non-zero SAR-converged dark offsets), `1E 76` (all 58 B), `1E D4` sub 0/1/2 (`10 + 0x6C00 + 0x6C00` B), `1E D5` sub 0/1/2 (`6 + 0x2880 + 0x5100` B), packed fast-scan shading LUT (`0x02011000..0x02016100`), SDRAM dark/OB metadata (`0x021FFFF0..FE`), and `1E 48` fast-mode scan.
   - **Suite I**: Complete USB 2.0 EP0 control stack (`GET_DESCRIPTOR` Device/Config/OtherSpeed/Qualifier/Strings 0..2/STALL, `GET_STATUS` Dev/IF/EP, `GET_CONFIGURATION`, `GET_INTERFACE`, `SET_ADDRESS`, `SET_CONFIGURATION`, `SET_INTERFACE`, `SET_FEATURE`/`CLEAR_FEATURE` EP HALT, `SET_FEATURE` HS `Test_Packet` 53 B, Bus Reset, Suspend/Resume), Full-Speed 64-byte MPS enumeration + multi-packet scan, physical rail kinematics with TPU `0xEB` (235-pulse) optical debounce homing, and SDRAM ring-buffer wraparound backtrack (`FUN_020098f2`/`FUN_02009b88`).
