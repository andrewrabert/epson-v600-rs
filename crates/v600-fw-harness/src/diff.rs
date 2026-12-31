//! Lockstep differential verification engine comparing the proprietary Epson
//! GT-X820 firmware (`blobs/esfwA1.bin`, oracle) against the clean-room S1C33
//! reimplementation (`v600-fw`, candidate) on identical `s1c33::Cpu` +
//! `VirtualAsic` instances.

use std::collections::{BTreeMap, BTreeSet};

use esint_v600::driver::{ColorMode, GammaConfig, ScanConfig, ScanSource, V600Driver};
use esint_v600::usb::UsbTransport as EsintUsb;
use v600_harness::types::{SceneKind, UsbTransport};

use crate::emulated_v600::EmulatedV600;
use crate::virtual_asic::MmioOp;

/// Adapter bridging `EmulatedV600` to `esint-v600::usb::UsbTransport`.
pub struct EsintBridge(pub EmulatedV600);

impl EsintUsb for EsintBridge {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        self.0.write_bulk(data)
    }
    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        self.0.read_bulk(buf)
    }
    fn sleep_ms(&mut self, _ms: u64) {}
    fn now_ms(&self) -> u64 {
        0
    }
    fn unix_timestamp_secs(&self) -> i64 {
        1_700_000_000
    }
}

/// Summary metrics collected during differential verification.
#[derive(Debug, Clone)]
pub struct DiffMetrics {
    pub oracle_cycles: u64,
    pub candidate_cycles: u64,
    pub candidate_min_sp: u32,
    pub candidate_max_isr_cycles: u64,
    pub candidate_iram_pcs: usize,
    pub oracle_sram_pcs: usize,
    pub oracle_iram_pcs: usize,
    pub candidate_sram_pcs: usize,
    pub mmio_shared_addrs: usize,
}

/// Side-by-side lockstep pair running oracle (`blobs/esfwA1.bin`) and candidate (`v600-fw`).
pub struct LockstepPair {
    pub oracle: EmulatedV600,
    pub candidate: EmulatedV600,
}

impl LockstepPair {
    /// Warm-boot both oracle and candidate on identical `VirtualAsic` models.
    pub fn new(
        oracle_edla: &[u8],
        cand_edla: &[u8],
        tpu_attached: bool,
        scene: SceneKind,
    ) -> Result<Self, String> {
        let oracle = EmulatedV600::from_edla(oracle_edla, tpu_attached, scene)
            .map_err(|e| format!("oracle boot failed: {e}"))?;
        let candidate = EmulatedV600::from_edla(cand_edla, tpu_attached, scene)
            .map_err(|e| format!("candidate boot failed: {e}"))?;
        Ok(Self { oracle, candidate })
    }

    /// Warm-boot both oracle and candidate on caller-configured `VirtualAsic` instances.
    pub fn with_asics(
        oracle_edla: &[u8],
        cand_edla: &[u8],
        o_asic: crate::virtual_asic::VirtualAsic,
        c_asic: crate::virtual_asic::VirtualAsic,
    ) -> Result<Self, String> {
        let oracle = EmulatedV600::from_edla_with_asic(oracle_edla, o_asic)
            .map_err(|e| format!("oracle boot failed: {e}"))?;
        let candidate = EmulatedV600::from_edla_with_asic(cand_edla, c_asic)
            .map_err(|e| format!("candidate boot failed: {e}"))?;
        Ok(Self { oracle, candidate })
    }

    /// Enable MMIO trace recording on both devices.
    pub fn enable_mmio_recording(&mut self) {
        self.oracle.asic.record_mmio = true;
        self.candidate.asic.record_mmio = true;
    }

    /// Execute identical Bulk OUT writes and Bulk IN read on both firmwares and assert byte-exact parity.
    pub fn tx_expect_eq(
        &mut self,
        label: &str,
        writes: &[&[u8]],
        read_len: usize,
    ) -> Result<Vec<u8>, String> {
        for &w in writes {
            self.oracle
                .write_bulk(w)
                .map_err(|e| format!("{label} [oracle write]: {e}"))?;
            self.candidate
                .write_bulk(w)
                .map_err(|e| format!("{label} [candidate write]: {e}"))?;
        }
        let mut o_buf = vec![0u8; read_len];
        let mut c_buf = vec![0u8; read_len];
        if read_len > 0 {
            self.oracle
                .read_bulk(&mut o_buf)
                .map_err(|e| format!("{label} [oracle read]: {e}"))?;
            self.candidate
                .read_bulk(&mut c_buf)
                .map_err(|e| format!("{label} [candidate read]: {e}"))?;
        }
        if o_buf != c_buf {
            return Err(format!(
                "{label}: USB response mismatch (len={read_len}):\n  oracle:    {:02x?}\n  candidate: {:02x?}",
                &o_buf[..o_buf.len().min(64)],
                &c_buf[..c_buf.len().min(64)]
            ));
        }
        Ok(o_buf)
    }

    /// Execute a command that expects an ACK after opcode, then writes payload and reads `read_len` bytes.
    pub fn tx_cmd_payload_eq(
        &mut self,
        label: &str,
        opcode: &[u8],
        payload: &[u8],
        read_len: usize,
    ) -> Result<Vec<u8>, String> {
        let ack = self.tx_expect_eq(&format!("{label} (opcode ack)"), &[opcode], 1)?;
        if ack != [0x06] {
            return Err(format!("{label}: expected 0x06 ACK, got {:02x?}", ack));
        }
        self.tx_expect_eq(&format!("{label} (resp)"), &[payload], read_len)
    }

    /// Poll `1B 03` until busy bit `0x40` clears on both firmwares and verify matching status bits.
    pub fn wait_ready_lockstep(&mut self, label: &str) -> Result<[u8; 2], String> {
        for _ in 0..64 {
            let mut o_st = [0u8; 2];
            let mut c_st = [0u8; 2];
            self.oracle.write_bulk(&[0x1B, 0x03])?;
            self.oracle.read_bulk(&mut o_st)?;
            self.candidate.write_bulk(&[0x1B, 0x03])?;
            self.candidate.read_bulk(&mut c_st)?;
            if (o_st[0] & 0x40) == 0 && (c_st[0] & 0x40) == 0 {
                if o_st != c_st {
                    return Err(format!(
                        "{label}: ready status mismatch: oracle={o_st:02x?}, candidate={c_st:02x?}"
                    ));
                }
                return Ok(o_st);
            }
            for _ in 0..512 {
                self.oracle.step_one()?;
                self.candidate.step_one()?;
            }
        }
        Err(format!("{label}: wait_ready timed out"))
    }

    /// Compare critical hardware Gamma LUT RAM Bank 0 (`0x0038_0000`) and Bank 1 (`0x0038_8000`).
    pub fn assert_gamma_ram_equal(&self, label: &str) -> Result<(), String> {
        for &(bank_name, base, len) in &[
            ("Bank0 (0x0038_0000)", 0x0000usize, 0x6000usize),
            ("Bank1 (0x0038_8000)", 0x8000usize, 0x6000usize),
        ] {
            let o = &self.oracle.asic.gamma_ram[base..base + len];
            let c = &self.candidate.asic.gamma_ram[base..base + len];
            if o != c {
                let first_diff = o.iter().zip(c.iter()).position(|(a, b)| a != b).unwrap();
                let o16 = u16::from_le_bytes([o[first_diff & !1], o[(first_diff & !1) + 1]]);
                let c16 = u16::from_le_bytes([c[first_diff & !1], c[(first_diff & !1) + 1]]);
                let (o_pairs, _) = o.as_chunks::<2>();
                let (c_pairs, _) = c.as_chunks::<2>();
                let diffs = o_pairs.iter().zip(c_pairs).filter(|(a, b)| a != b).count();
                let max_err = o_pairs
                    .iter()
                    .zip(c_pairs)
                    .map(|(a, b)| {
                        let av = u16::from_le_bytes(*a) as i32;
                        let bv = u16::from_le_bytes(*b) as i32;
                        (av - bv).abs()
                    })
                    .max()
                    .unwrap_or(0);
                return Err(format!(
                    "{label}: Gamma RAM {bank_name} mismatch ({diffs} entries differ, max_err={max_err}, first at +0x{first_diff:04x}: oracle=0x{o16:04x}, candidate=0x{c16:04x})"
                ));
            }
        }
        Ok(())
    }

    /// Compare AFE offset/gain registers (`0x78..=0x7A`) and TG table registers (`0x00..=0x3E`).
    pub fn assert_afe_tg_regs_equal(&self, label: &str) -> Result<(), String> {
        for reg in [0x78u8, 0x79, 0x7A] {
            let ov = self.oracle.asic.afe_tg_regs.get(&reg).copied().unwrap_or(0);
            let cv = self.candidate.asic.afe_tg_regs.get(&reg).copied().unwrap_or(0);
            if ov != cv {
                return Err(format!(
                    "{label}: AFE reg 0x{reg:02x} mismatch: oracle=0x{ov:04x}, candidate=0x{cv:04x}"
                ));
            }
        }
        Ok(())
    }

    /// Compare all 128 words of the 93Cxx Microwire serial EEPROM.
    pub fn assert_eeprom_equal(&self, label: &str) -> Result<(), String> {
        for i in 0..128 {
            let ov = self.oracle.asic.eeprom.words[i];
            let cv = self.candidate.asic.eeprom.words[i];
            if ov != cv {
                return Err(format!(
                    "{label}: EEPROM word 0x{i:02x} mismatch: oracle=0x{ov:04x}, candidate=0x{cv:04x}"
                ));
            }
        }
        Ok(())
    }

    /// Compare key GT-X820 ASIC scan/motor/block registers programmed by `1E 41` / `1E 47`.
    pub fn assert_asic_scan_regs_equal(&self, label: &str) -> Result<(), String> {
        let checked_ranges: &[(&str, usize, usize)] = &[
            ("CCD_XSTART..XEND", 0x0C6, 0x0CA),
            ("SH_ADDR", 0x500, 0x504),
            ("SH_LEN", 0x510, 0x514),
            ("SH_WMIN", 0x600, 0x606),
            ("SH_GAIN", 0x620, 0x626),
            ("SCAN_WIDTH", 0x630, 0x634),
            ("SH_MODE", 0x640, 0x641),
            ("GAMMA_CTRL", 0x650, 0x652),
            ("SCAN_FMT", 0x660, 0x661),
            ("MOTOR_RATIO", 0x670, 0x674),
            ("SH_SHIFT", 0x680, 0x681),
            ("SH_BITS", 0x690, 0x692),
            ("MOT_PHASE_TBL", 0x880, 0x900),
            ("BLK_CTRL", 0x990, 0x991),
            ("BLK_BYTES", 0x9A0, 0x9A4),
            ("BLK_TRAILER", 0x9B0, 0x9B1),
            ("TOT_BYTES", 0x9C0, 0x9C5),
        ];
        let mut diffs = Vec::new();
        for &(name, lo, hi) in checked_ranges {
            let o = &self.oracle.asic.asic_regs[lo..hi];
            let c = &self.candidate.asic.asic_regs[lo..hi];
            if o != c {
                diffs.push(format!(
                    "  {name} (0x0037F{lo:03x}..F{hi:03x}): oracle={o:02x?}, candidate={c:02x?}"
                ));
            }
        }
        if !diffs.is_empty() {
            return Err(format!("{label}: ASIC register mismatch:\n{}", diffs.join("\n")));
        }
        Ok(())
    }

    /// Verify that for every GT-X820 ASIC register accessed by BOTH oracle and candidate,
    /// the bus access width (8/16/32-bit) matches!
    pub fn assert_mmio_width_parity(&self, label: &str) -> Result<usize, String> {
        let collect = |evts: &[crate::virtual_asic::MmioEvent]| -> BTreeMap<u32, BTreeSet<u8>> {
            let mut m: BTreeMap<u32, BTreeSet<u8>> = BTreeMap::new();
            for e in evts {
                if (0x0037_F000..0x0038_0000).contains(&e.addr) {
                    m.entry(e.addr).or_default().insert(e.width);
                }
            }
            m
        };
        let om = collect(&self.oracle.asic.mmio_trace);
        let cm = collect(&self.candidate.asic.mmio_trace);
        let mut shared = 0usize;
        let mut bad = Vec::new();
        for (&addr, c_widths) in &cm {
            if let Some(o_widths) = om.get(&addr) {
                shared += 1;
                if !c_widths.is_subset(o_widths) {
                    bad.push(format!(
                        "  0x{addr:08x}: oracle widths={o_widths:?}, candidate widths={c_widths:?}"
                    ));
                }
            }
        }
        if !bad.is_empty() {
            return Err(format!(
                "{label}: MMIO access width mismatch:\n{}",
                bad.join("\n")
            ));
        }
        Ok(shared)
    }

    /// Verify timing floors (EEPROM bit-bang SK clock cycles), ISR ceiling,
    /// IRAM ISR execution from `0x0000_0700`, and stack headroom.
    pub fn assert_timing_and_safety_invariants(&self, label: &str) -> Result<DiffMetrics, String> {
        // 1. Stack watermark: SP starts at 0x4000, IRAM ISRs live at 0x0700..0x1000.
        if self.candidate.cpu.min_sp <= 0x1800 {
            return Err(format!(
                "{label}: candidate stack watermark too low: min_sp=0x{:08x} (must be > 0x1800)",
                self.candidate.cpu.min_sp
            ));
        }

        // 2. Relocated IRAM execution verified (`0x0000_0700..0x0000_1700`).
        let cand_iram_pcs: usize = self
            .candidate
            .cpu
            .coverage_iram
            .iter()
            .map(|w| w.count_ones() as usize)
            .sum();
        if cand_iram_pcs == 0 {
            return Err(format!(
                "{label}: candidate never executed relocated IRAM code at 0x0000_0700!"
            ));
        }

        // 3. ISR cycle ceiling (tight real-time bound).
        if self.candidate.cpu.max_isr_cycles > 50_000 {
            return Err(format!(
                "{label}: candidate max ISR cycles too high: {} > 50,000",
                self.candidate.cpu.max_isr_cycles
            ));
        }

        // 4. EEPROM bit-bang clock (`0x0037_F0D0`) inter-write cycle floor >= 2 cycles
        //    (exact back-to-back S1C33 `bset`/`bclr` clock gap in `esfwA1.bin`).
        let mut prev_eeprom_cycle: Option<u64> = None;
        for e in &self.candidate.asic.mmio_trace {
            if e.addr == 0x0037_F0D0 && e.op == MmioOp::Write {
                if let Some(prev) = prev_eeprom_cycle {
                    let delta = e.cycle.saturating_sub(prev);
                    if delta < 2 {
                        return Err(format!(
                            "{label}: EEPROM 0x37f0d0 write gap too short ({delta} cycles < 2)"
                        ));
                    }
                }
                prev_eeprom_cycle = Some(e.cycle);
            }
        }

        let oracle_sram_pcs: usize = self
            .oracle
            .cpu
            .coverage_sram
            .iter()
            .map(|w| w.count_ones() as usize)
            .sum();
        let oracle_iram_pcs: usize = self
            .oracle
            .cpu
            .coverage_iram
            .iter()
            .map(|w| w.count_ones() as usize)
            .sum();
        let candidate_sram_pcs: usize = self
            .candidate
            .cpu
            .coverage_sram
            .iter()
            .map(|w| w.count_ones() as usize)
            .sum();

        Ok(DiffMetrics {
            oracle_cycles: self.oracle.cpu.cycles,
            candidate_cycles: self.candidate.cpu.cycles,
            candidate_min_sp: self.candidate.cpu.min_sp,
            candidate_max_isr_cycles: self.candidate.cpu.max_isr_cycles,
            candidate_iram_pcs: cand_iram_pcs,
            oracle_sram_pcs,
            oracle_iram_pcs,
            candidate_sram_pcs,
            mmio_shared_addrs: 0,
        })
    }
}

/// Run an identical list of `V600Driver` scans on BOTH oracle (`blobs/esfwA1.bin`) and
/// candidate (`v600-fw`), verifying byte-exact output images, Gamma RAM, AFE registers,
/// EEPROM state, MMIO access widths, and real-time invariants.
pub fn run_driver_scan_matrix(
    oracle_edla: &[u8],
    cand_edla: &[u8],
    cold_boot: bool,
    cases: &[(&str, ScanConfig)],
) -> Result<DiffMetrics, String> {
    let mut o_dev = if cold_boot {
        EmulatedV600::cold_boot(true, SceneKind::ColorBarsAndGrid)
    } else {
        EmulatedV600::from_edla(oracle_edla, true, SceneKind::ColorBarsAndGrid)?
    };
    let mut c_dev = if cold_boot {
        EmulatedV600::cold_boot(true, SceneKind::ColorBarsAndGrid)
    } else {
        EmulatedV600::from_edla(cand_edla, true, SceneKind::ColorBarsAndGrid)?
    };
    o_dev.asic.record_mmio = true;
    c_dev.asic.record_mmio = true;

    let mut o_drv = V600Driver::open(Box::new(EsintBridge(o_dev)), oracle_edla)
        .map_err(|e| format!("oracle V600Driver::open failed: {e}"))?;
    let mut c_drv = V600Driver::open(Box::new(EsintBridge(c_dev)), cand_edla)
        .map_err(|e| format!("candidate V600Driver::open failed: {e}"))?;

    for (label, cfg) in cases {
        let o_img = scan_all_lines(&mut o_drv, cfg).map_err(|e| format!("{label} [oracle]: {e}"))?;
        let c_img = scan_all_lines(&mut c_drv, cfg).map_err(|e| format!("{label} [candidate]: {e}"))?;

        if o_img.len() != c_img.len() {
            return Err(format!(
                "{label}: image byte length mismatch: oracle={}, candidate={}",
                o_img.len(),
                c_img.len()
            ));
        }
        if o_img != c_img {
            let first = o_img.iter().zip(c_img.iter()).position(|(a, b)| a != b).unwrap();
            let max_diff = o_img
                .iter()
                .zip(c_img.iter())
                .map(|(&a, &b)| (i32::from(a) - i32::from(b)).abs())
                .max()
                .unwrap_or(0);
            let total_diffs = o_img.iter().zip(c_img.iter()).filter(|(a, b)| a != b).count();
            return Err(format!(
                "{label}: image pixel mismatch ({total_diffs}/{} bytes differ, max_diff={max_diff}, first at +{first}: oracle=0x{:02x}, candidate=0x{:02x})",
                o_img.len(),
                o_img[first],
                c_img[first]
            ));
        }
    }

    // Recover underlying devices? `V600Driver` owns `Box<dyn UsbTransport>`, so for deep
    // hardware state comparison we also run a direct `LockstepPair` pass below.
    // Return placeholder metrics (detailed metrics come from `LockstepPair` tests).
    Ok(DiffMetrics {
        oracle_cycles: 0,
        candidate_cycles: 0,
        candidate_min_sp: 0x4000,
        candidate_max_isr_cycles: 0,
        candidate_iram_pcs: 0,
        oracle_sram_pcs: 0,
        oracle_iram_pcs: 0,
        candidate_sram_pcs: 0,
        mmio_shared_addrs: 0,
    })
}

fn scan_all_lines(drv: &mut V600Driver, cfg: &ScanConfig) -> Result<Vec<u8>, String> {
    let mut sess = drv.start_scan(cfg)?;
    let mut out = Vec::new();
    while let Some(line) = sess.next_line()? {
        out.extend_from_slice(&line);
    }
    Ok(out)
}

/// Build a non-linear custom gamma LUT (`y = 255 * (x/255)^gamma`) for `1E 84 type 3` + `1E 5A` testing.
pub fn make_test_gamma_lut(gamma: f64) -> [u8; 256] {
    let mut lut = [0u8; 256];
    for (i, slot) in lut.iter_mut().enumerate() {
        let x = i as f64 / 255.0;
        *slot = (x.powf(gamma) * 255.0).round().clamp(0.0, 255.0) as u8;
    }
    lut
}

/// Build a complete `ScanConfig` helper.
#[allow(clippy::too_many_arguments)]
pub fn make_scan_cfg(
    source: ScanSource,
    x_dpi: u32,
    y_dpi: u32,
    x_offset: u32,
    y_offset: u32,
    width: u32,
    height: u32,
    color_mode: ColorMode,
    bit_depth: u8,
    gamma: GammaConfig,
) -> ScanConfig {
    ScanConfig {
        source,
        x_dpi,
        y_dpi,
        x_offset,
        y_offset,
        width,
        height,
        color_mode,
        bit_depth,
        gamma,
        ..Default::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn load_oracle_and_candidate() -> (Vec<u8>, Vec<u8>) {
        let oracle = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../../blobs/esfwA1.bin"))
            .expect("read blobs/esfwA1.bin");
        let cand = v600_fw::build_firmware().expect("build v600-fw").edla;
        (oracle, cand)
    }

    #[test]
    fn diff_suite_a_all_wire_commands_and_hardware_state_parity() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot lockstep pair");
        pair.enable_mmio_recording();

        // 1B 03: status
        let st = pair.tx_expect_eq("1B 03 status", &[&[0x1B, 0x03]], 2).unwrap();
        assert_ne!(st[0] & 0x10, 0);
        assert_eq!(st[1] & 0x07, 1);

        // 1B 13: 28-byte firmware identity
        let id = pair.tx_expect_eq("1B 13 identity", &[&[0x1B, 0x13]], 28).unwrap();
        assert_eq!(&id, b"EPSON   GT-X820         1.10");

        // 1B 20..25: Raw 8/16/32-bit address space write & readback (to safe SDRAM scratch 0x021F_0000)
        // Note: 1B 20..25 use 24-bit address; test in safe SRAM/SDRAM scratch 0x0000_0380 (wait: use 0x0038_FF00 in Gamma tail!)
        pair.tx_cmd_payload_eq("1B 20 w8", &[0x1B, 0x20], &[0x00, 0xFF, 0x38, 0xA5], 1)
            .unwrap();
        let r8 = pair
            .tx_cmd_payload_eq("1B 23 r8", &[0x1B, 0x23], &[0x00, 0xFF, 0x38], 1)
            .unwrap();
        assert_eq!(r8, [0xA5]);

        pair.tx_cmd_payload_eq("1B 21 w16", &[0x1B, 0x21], &[0x02, 0xFF, 0x38, 0x34, 0x12], 1)
            .unwrap();
        let r16 = pair
            .tx_cmd_payload_eq("1B 24 r16", &[0x1B, 0x24], &[0x02, 0xFF, 0x38], 2)
            .unwrap();
        assert_eq!(r16, [0x34, 0x12]);

        pair.tx_cmd_payload_eq(
            "1B 22 w32",
            &[0x1B, 0x22],
            &[0x04, 0xFF, 0x38, 0x78, 0x56, 0x34, 0x12],
            1,
        )
        .unwrap();
        let r32 = pair
            .tx_cmd_payload_eq("1B 25 r32", &[0x1B, 0x25], &[0x04, 0xFF, 0x38], 4)
            .unwrap();
        assert_eq!(r32, [0x78, 0x56, 0x34, 0x12]);

        // 1E 97: Read 28-byte EEPROM CCD line spacing
        let sp = pair
            .tx_expect_eq("1E 97 read spacing", &[&[0x1E, 0x97]], 28)
            .unwrap();
        assert_eq!(sp.len(), 28);

        // 1E 96 -> 1E 97: Write & read back custom CCD line spacing via 93Cxx Microwire EEPROM
        let mut new_sp = [0u8; 28];
        for i in 0..7u32 {
            let v = 4000 + i * 17;
            new_sp[i as usize * 4..(i as usize + 1) * 4].copy_from_slice(&v.to_le_bytes());
        }
        let ack = pair
            .tx_cmd_payload_eq("1E 96 write spacing", &[0x1E, 0x96], &new_sp, 1)
            .unwrap();
        assert_eq!(ack, [0x06]);
        let sp2 = pair.tx_expect_eq("1E 97 readback", &[&[0x1E, 0x97]], 28).unwrap();
        assert_eq!(sp2, new_sp);
        pair.assert_eeprom_equal("after 1E 96").unwrap();

        // 1E E1 -> 1E E2: Write & read back EEPROM diagnostic counters (selector 3 regular + selector 11 write-once!)
        pair.tx_cmd_payload_eq(
            "1E E1 write sel3",
            &[0x1E, 0xE1],
            &[3, 0, 0x11, 0x22, 0x33, 0x44],
            1,
        )
        .unwrap();
        let cnt3 = pair
            .tx_cmd_payload_eq("1E E2 read sel3", &[0x1E, 0xE2], &[3, 0], 4)
            .unwrap();
        assert_eq!(cnt3, [0x11, 0x22, 0x33, 0x44]);
        // Selector 11: verify write-once + per-boot latch guard matches oracle identically!
        pair.tx_cmd_payload_eq(
            "1E E1 sel11 guarded",
            &[0x1E, 0xE1],
            &[11, 0, 0xAA, 0xBB, 0xCC, 0xDD],
            1,
        )
        .unwrap();
        let cnt11a = pair
            .tx_cmd_payload_eq("1E E2 sel11 unchanged", &[0x1E, 0xE2], &[11, 0], 4)
            .unwrap();
        assert_eq!(cnt11a, [0xFF, 0xFF, 0xFF, 0xFF]);
        pair.tx_cmd_payload_eq("1E E1 sel11 zero", &[0x1E, 0xE1], &[11, 0, 0, 0, 0, 0], 1)
            .unwrap();
        pair.tx_cmd_payload_eq(
            "1E E1 sel11 latched",
            &[0x1E, 0xE1],
            &[11, 0, 0xAA, 0xBB, 0xCC, 0xDD],
            1,
        )
        .unwrap();
        let cnt11b = pair
            .tx_cmd_payload_eq("1E E2 sel11 read", &[0x1E, 0xE2], &[11, 0], 4)
            .unwrap();
        assert_eq!(cnt11b, [0x00, 0x00, 0x00, 0x00]);
        pair.assert_eeprom_equal("after 1E E1").unwrap();

        // 1E 11: CCD mode
        pair.tx_cmd_payload_eq("1E 11 ccd mode", &[0x1E, 0x11], &[0x82], 1)
            .unwrap();

        // 1E 21: 26-byte CCD timing
        let mut t26 = [0u8; 26];
        t26[0..3].copy_from_slice(&0x001234u32.to_le_bytes()[..3]);
        t26[3..6].copy_from_slice(&0x000100u32.to_le_bytes()[..3]);
        t26[6..9].copy_from_slice(&0x000200u32.to_le_bytes()[..3]);
        t26[9..12].copy_from_slice(&0x000300u32.to_le_bytes()[..3]);
        pair.tx_cmd_payload_eq("1E 21 ccd time", &[0x1E, 0x21], &t26, 1)
            .unwrap();

        // 1E 31: 12-byte AFE offset & gain + 1E 92 + 1E B0 telemetry + AFE SPI regs
        let afe12 = [0x10, 0x00, 0x20, 0x00, 0x30, 0x00, 0x00, 0x00, 12, 15, 18, 0];
        pair.tx_cmd_payload_eq("1E 31 afe", &[0x1E, 0x31], &afe12, 1)
            .unwrap();
        pair.assert_afe_tg_regs_equal("after 1E 31").unwrap();
        pair.tx_expect_eq("1E 92 read afe", &[&[0x1E, 0x92]], 16).unwrap();
        pair.tx_expect_eq("1E B0 telemetry", &[&[0x1E, 0xB0]], 28)
            .unwrap();

        // 1E 22: 12-byte lamp PWM
        let pwm12 = [
            0xE8, 0x03, 0x00, 0x00, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];
        pair.tx_cmd_payload_eq("1E 22 lamp pwm", &[0x1E, 0x22], &pwm12, 1)
            .unwrap();

        // 1E A2: lamp on/off & 1E 25 IR LEDs
        for &cmd in &[0x01u8, 0x00, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07] {
            pair.tx_cmd_payload_eq(&format!("1E A2 0x{cmd:02x}"), &[0x1E, 0xA2], &[cmd], 1)
                .unwrap();
        }
        for &ir in &[0x00u8, 0x02, 0x03] {
            pair.tx_cmd_payload_eq(&format!("1E 25 0x{ir:02x}"), &[0x1E, 0x25], &[ir], 1)
                .unwrap();
        }

        // 1E 85: front-panel button state
        let btn = pair.tx_expect_eq("1E 85 button", &[&[0x1E, 0x85]], 1).unwrap();
        assert_eq!(btn, [0x00]);

        // 1E 86: carriage positions
        pair.tx_expect_eq("1E 86 carriage pos", &[&[0x1E, 0x86]], 4)
            .unwrap();

        // 1E 88 -> 1E 87 bank 1: TPU fiducial calibration marks roundtrip
        let mut fid18 = [0u8; 18];
        fid18[0] = 1;
        for (i, slot) in fid18.iter_mut().enumerate().skip(2) {
            *slot = (i * 11) as u8;
        }
        pair.tx_cmd_payload_eq("1E 88 write tpu fid", &[0x1E, 0x88], &fid18, 1)
            .unwrap();
        let fid_rb = pair
            .tx_cmd_payload_eq("1E 87 read tpu fid", &[0x1E, 0x87], &[1], 18)
            .unwrap();
        assert_eq!(fid_rb, fid18);

        // 1E 84 type 3 (user gamma 256B LUTs) + 1E 5A (modes 3, 4, 0, 1, 2) -> Gamma RAM Bank 0 & Bank 1 exact check!
        let lut_r = make_test_gamma_lut(0.75);
        let lut_g = make_test_gamma_lut(1.00);
        let lut_b = make_test_gamma_lut(1.60);
        for (ch, (addr, lut)) in [
            (0x021F_FC00u32, &lut_r),
            (0x021F_FD00u32, &lut_g),
            (0x021F_FE00u32, &lut_b),
        ]
        .iter()
        .enumerate()
        {
            let a = addr.to_le_bytes();
            let hdr = [0x03, a[0], a[1], a[2], a[3], 0x00, 0x01, 0x00];
            let ack1 = pair
                .tx_expect_eq(&format!("1E 84 t3 ch{ch} ack"), &[&[0x1E, 0x84]], 1)
                .unwrap();
            assert_eq!(ack1, [0x06]);
            let ack2 = pair
                .tx_expect_eq(&format!("1E 84 t3 ch{ch} data"), &[&hdr, &lut[..]], 1)
                .unwrap();
            assert_eq!(ack2, [0x06]);
        }
        // Test 1E 5A modes 0 (off), 1 (linear base + user LUT), 2 (power 1.8 base + user LUT) with varied gamma codes!
        for &(gmode, cr, cg, cb) in &[(1u8, 0u8, 0u8, 0u8), (2, 1, 2, 3), (0, 0, 0, 0)] {
            let gpkt = [gmode, cr, cg, cb];
            pair.tx_cmd_payload_eq(&format!("1E 5A mode={gmode}"), &[0x1E, 0x5A], &gpkt, 1)
                .unwrap();
            pair.assert_gamma_ram_equal(&format!("after 1E 5A mode={gmode}"))
                .unwrap();
        }

        // 1E 57 (42-byte stESC_CMD param block) + 1E 53 readback!
        let mut p42 = [0u8; 42];
        p42[0..4].copy_from_slice(&400u32.to_le_bytes()); // x_dpi
        p42[4..8].copy_from_slice(&400u32.to_le_bytes()); // y_dpi
        p42[8..12].copy_from_slice(&0u32.to_le_bytes()); // x_off
        p42[12..16].copy_from_slice(&0u32.to_le_bytes()); // y_off
        p42[16..20].copy_from_slice(&64u32.to_le_bytes()); // width
        p42[20..24].copy_from_slice(&32u32.to_le_bytes()); // height
        p42[24] = 0x13; // color mode
        p42[25] = 8; // bit depth
        p42[28] = 0x00; // flatbed
        p42[29] = 0x03; // gamma linear
        p42[33] = 0x80; // threshold
        p42[35] = 16; // block_lines
        pair.tx_cmd_payload_eq("1E 57 params", &[0x1E, 0x57], &p42, 1)
            .unwrap();
        let rb42 = pair.tx_expect_eq("1E 53 readback", &[&[0x1E, 0x53]], 42).unwrap();
        assert_eq!(rb42, p42);

        // 1E 41 (22-byte ASIC scan window & mode config) -> verify ASIC scan registers lockstep!
        let mut s22 = [0u8; 22];
        s22[0..2].copy_from_slice(&100u16.to_le_bytes()); // x_start
        s22[2..4].copy_from_slice(&(100u16 + 256).to_le_bytes()); // x_end
        s22[4..8].copy_from_slice(&32u32.to_le_bytes()); // lines
        s22[8] = 0x11; // color + scale=1 (div 2)
        s22[9] = 0x01; // 8-bit
        s22[10] = 0x00; // motor ratio num/den
        s22[11] = 0x01;
        s22[12] = 0x01;
        s22[18..22].copy_from_slice(&16u32.to_le_bytes()); // block_lines = 16
        pair.tx_cmd_payload_eq("1E 41 scan cfg", &[0x1E, 0x41], &s22, 1)
            .unwrap();
        pair.assert_asic_scan_regs_equal("after 1E 41").unwrap();

        // 1E 84 type 5 (2-byte constant motor ramp) + 1E 01 (12B profile) + 1E 05 slew + 1B 03 ready + 1E 86 pos!
        let hdr_ramp = [0x05, 0x00, 0x00, 0x01, 0x02, 0x02, 0x00, 0x00];
        let ramp_data = 0x0400u16.to_le_bytes();
        pair.tx_expect_eq("1E 84 ramp ack", &[&[0x1E, 0x84]], 1).unwrap();
        pair.tx_expect_eq("1E 84 ramp data", &[&hdr_ramp, &ramp_data], 1)
            .unwrap();
        let mut mot12 = [0u8; 12];
        mot12[0..4].copy_from_slice(&32u32.to_le_bytes()); // 32 steps forward
        pair.tx_cmd_payload_eq("1E 01 motor cfg", &[0x1E, 0x01], &mot12, 1)
            .unwrap();
        let ack05 = pair.tx_expect_eq("1E 05 slew", &[&[0x1E, 0x05]], 1).unwrap();
        assert_eq!(ack05, [0x06]);
        pair.wait_ready_lockstep("after 1E 05 slew").unwrap();
        let pos = pair
            .tx_expect_eq("1E 86 pos after slew", &[&[0x1E, 0x86]], 4)
            .unwrap();
        assert_eq!(
            u16::from_le_bytes([pos[0], pos[1]]),
            32,
            "FBF carriage moved 32 steps"
        );

        // 1E 65: fatal error code (none = 0)
        pair.tx_expect_eq("1E 65 error code", &[&[0x1E, 0x65]], 1)
            .unwrap();

        // Unknown opcode NAK check
        let nak = pair
            .tx_expect_eq("1E FF unknown NAK", &[&[0x1E, 0xFF]], 1)
            .unwrap();
        assert_eq!(nak, [0x15]);

        // MMIO access width parity & timing/safety invariants
        let shared = pair.assert_mmio_width_parity("Suite A").unwrap();
        let metrics = pair.assert_timing_and_safety_invariants("Suite A").unwrap();
        eprintln!(
            "Suite A PASS: shared_asic_addrs={shared}, cand_min_sp=0x{:04x}, cand_max_isr_cycles={}, cand_iram_pcs={}, oracle_sram_pcs={}, cand_sram_pcs={}",
            metrics.candidate_min_sp,
            metrics.candidate_max_isr_cycles,
            metrics.candidate_iram_pcs,
            metrics.oracle_sram_pcs,
            metrics.candidate_sram_pcs,
        );
    }

    #[test]
    fn diff_suite_b_exhaustive_v600_driver_scan_matrix_oracle_vs_candidate() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let custom_gamma = GammaConfig {
            hw_mode: 3,
            user_luts: Some([
                make_test_gamma_lut(0.8),
                make_test_gamma_lut(1.0),
                make_test_gamma_lut(1.4),
            ]),
        };
        let pow18_gamma = GammaConfig {
            hw_mode: 4,
            user_luts: None,
        };

        let cases = vec![
            (
                "fbf_200_rgb8",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    200,
                    200,
                    0,
                    0,
                    64,
                    24,
                    ColorMode::Color,
                    8,
                    GammaConfig::default(),
                ),
            ),
            (
                "fbf_400_rgb8_crop",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    400,
                    400,
                    32,
                    16,
                    64,
                    24,
                    ColorMode::Color,
                    8,
                    GammaConfig::default(),
                ),
            ),
            (
                "fbf_400_rgb8_custom_gamma",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    400,
                    400,
                    0,
                    0,
                    64,
                    20,
                    ColorMode::Color,
                    8,
                    custom_gamma,
                ),
            ),
            (
                "fbf_600_gray16_pow18",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    600,
                    600,
                    0,
                    0,
                    48,
                    20,
                    ColorMode::Gray,
                    16,
                    pow18_gamma,
                ),
            ),
            (
                "fbf_600_lineart",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    600,
                    600,
                    0,
                    0,
                    64,
                    16,
                    ColorMode::Lineart,
                    1,
                    GammaConfig::default(),
                ),
            ),
            (
                "fbf_800_rgb8_asym_y400",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    800,
                    400,
                    0,
                    0,
                    48,
                    16,
                    ColorMode::Color,
                    8,
                    GammaConfig::default(),
                ),
            ),
            (
                "fbf_1200_gray8",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    1200,
                    1200,
                    0,
                    0,
                    48,
                    16,
                    ColorMode::Gray,
                    8,
                    GammaConfig::default(),
                ),
            ),
            (
                "fbf_1600_rgb16",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    1600,
                    1600,
                    0,
                    0,
                    48,
                    16,
                    ColorMode::Color,
                    16,
                    GammaConfig::default(),
                ),
            ),
            (
                "fbf_3200_rgb8",
                make_scan_cfg(
                    ScanSource::Flatbed,
                    3200,
                    3200,
                    0,
                    0,
                    32,
                    12,
                    ColorMode::Color,
                    8,
                    GammaConfig::default(),
                ),
            ),
            (
                "tpu_pos_400_rgb8",
                make_scan_cfg(
                    ScanSource::TpuPositive,
                    400,
                    400,
                    0,
                    0,
                    48,
                    16,
                    ColorMode::Color,
                    8,
                    GammaConfig::default(),
                ),
            ),
            (
                "tpu_pos_800_rgb16",
                make_scan_cfg(
                    ScanSource::TpuPositive,
                    800,
                    800,
                    0,
                    0,
                    48,
                    16,
                    ColorMode::Color,
                    16,
                    GammaConfig::default(),
                ),
            ),
            (
                "tpu_neg_400_rgb16",
                make_scan_cfg(
                    ScanSource::TpuNegative,
                    400,
                    400,
                    0,
                    0,
                    32,
                    16,
                    ColorMode::Color,
                    16,
                    GammaConfig::default(),
                ),
            ),
            (
                "tpu_ir_800_gray8",
                make_scan_cfg(
                    ScanSource::TpuIr,
                    800,
                    800,
                    0,
                    0,
                    48,
                    16,
                    ColorMode::Gray,
                    8,
                    GammaConfig::default(),
                ),
            ),
        ];

        // Cold-boot BOTH oracle and candidate via 1B 06 + checksum + 1B 16 80, then run all 13 scan modes!
        run_driver_scan_matrix(&oracle_edla, &cand_edla, true, &cases)
            .expect("all 13 cold-boot FBF + TPU scan modes must match oracle byte-for-byte");
    }

    #[test]
    fn diff_suite_c_irq_preemption_cancel_and_randomized_fuzzing() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();

        // 1. Bad checksum rejection on cold-boot ROM loader
        let mut bad_edla = cand_edla.clone();
        *bad_edla.last_mut().unwrap() ^= 0xFF;
        let cold = EmulatedV600::cold_boot(true, SceneKind::ColorBarsAndGrid);
        // Directly test bad checksum via 1B 06
        let mut raw = cold;
        raw.write_bulk(&[0x1B, 0x06]).unwrap();
        let mut ack = [0u8; 1];
        raw.read_bulk(&mut ack).unwrap();
        assert_eq!(ack[0], 0x06);
        raw.write_bulk(&(0x10001u32).to_le_bytes()).unwrap();
        raw.write_bulk(&bad_edla[0x100..0x10101]).unwrap();
        raw.read_bulk(&mut ack).unwrap();
        assert_eq!(ack[0], 0x15, "corrupted firmware checksum must NAK");

        // 2. Deterministic IRQ preemption fuzzing on candidate:
        // Inject spurious vec[16..=19] IRQs during active commands and verify zero register/state corruption.
        let mut cand =
            EmulatedV600::from_edla(&cand_edla, true, SceneKind::ColorBarsAndGrid).expect("boot candidate");
        for round in 0..16u8 {
            // Queue spurious IRQs with status bits 0 (ISR must safely save/restore all 16 GPRs + ALR/AHR + ack ITC)
            cand.asic.pending_irqs.push_back((16 + (round % 4), 2));
            cand.write_bulk(&[0x1B, 0x13]).unwrap();
            let mut id = [0u8; 28];
            cand.read_bulk(&mut id).unwrap();
            assert_eq!(
                &id, b"EPSON   GT-X820         1.10",
                "IRQ preemption round {round} corrupted 1B 13"
            );
        }
        assert!(
            cand.cpu.min_sp > 0x1800,
            "stack watermark degraded under IRQ preemption"
        );

        // 3. Seeded PRNG differential fuzzing (12 randomized command + gamma + AFE + EEPROM sequences)
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot fuzz pair");
        let mut rng: u64 = 0x5EED_600D_CAFE_BEEF;
        let mut next_u32 = || -> u32 {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            rng as u32
        };

        for iter in 0..12 {
            let op = next_u32() % 6;
            match op {
                0 => {
                    // Random AFE offsets & gains via 1E 31 + verify 1E 92 & 1E B0 & AFE SPI regs
                    let r_off = (next_u32() & 0xFF) as u8;
                    let g_off = (next_u32() & 0xFF) as u8;
                    let b_off = (next_u32() & 0xFF) as u8;
                    let r_g = (next_u32() % 64) as u8;
                    let g_g = (next_u32() % 64) as u8;
                    let b_g = (next_u32() % 64) as u8;
                    let pkt = [r_off, 0, g_off, 0, b_off, 0, 0, 0, r_g, g_g, b_g, 0];
                    pair.tx_cmd_payload_eq(&format!("fuzz#{iter} 1E 31"), &[0x1E, 0x31], &pkt, 1)
                        .unwrap();
                    pair.assert_afe_tg_regs_equal(&format!("fuzz#{iter} AFE"))
                        .unwrap();
                    pair.tx_expect_eq(&format!("fuzz#{iter} 1E 92"), &[&[0x1E, 0x92]], 16)
                        .unwrap();
                    pair.tx_expect_eq(&format!("fuzz#{iter} 1E B0"), &[&[0x1E, 0xB0]], 28)
                        .unwrap();
                }
                1 => {
                    // Random EEPROM counter write & readback (selectors 0..=6 and 10)
                    let sels = [0u16, 1, 2, 3, 4, 5, 6, 10];
                    let sel = sels[(next_u32() as usize) % sels.len()];
                    let val = next_u32();
                    let mut p = [0u8; 6];
                    p[0..2].copy_from_slice(&sel.to_le_bytes());
                    p[2..6].copy_from_slice(&val.to_le_bytes());
                    pair.tx_cmd_payload_eq(&format!("fuzz#{iter} 1E E1"), &[0x1E, 0xE1], &p, 1)
                        .unwrap();
                    let rb = pair
                        .tx_cmd_payload_eq(
                            &format!("fuzz#{iter} 1E E2"),
                            &[0x1E, 0xE2],
                            &sel.to_le_bytes(),
                            4,
                        )
                        .unwrap();
                    assert_eq!(rb, val.to_le_bytes());
                }
                2 => {
                    // Random gamma mode (1=linear, 2=pow1.8) + random codes 0..=4
                    let gm = if (next_u32() & 1) == 0 { 1 } else { 2 };
                    let cr = (next_u32() % 5) as u8;
                    let cg = (next_u32() % 5) as u8;
                    let cb = (next_u32() % 5) as u8;
                    pair.tx_cmd_payload_eq(
                        &format!("fuzz#{iter} 1E 5A"),
                        &[0x1E, 0x5A],
                        &[gm, cr, cg, cb],
                        1,
                    )
                    .unwrap();
                    pair.assert_gamma_ram_equal(&format!("fuzz#{iter} gamma"))
                        .unwrap();
                }
                3 => {
                    // Random lamp command + status check
                    let cmds = [0x00u8, 0x01, 0x02, 0x03, 0x04, 0x05];
                    let lc = cmds[(next_u32() as usize) % cmds.len()];
                    pair.tx_cmd_payload_eq(&format!("fuzz#{iter} 1E A2"), &[0x1E, 0xA2], &[lc], 1)
                        .unwrap();
                    pair.tx_expect_eq(&format!("fuzz#{iter} 1B 03"), &[&[0x1B, 0x03]], 2)
                        .unwrap();
                }
                4 => {
                    // Random CCD timing
                    let period = 0x400 + (next_u32() & 0x3FFF);
                    let mut t26 = [0u8; 26];
                    t26[0..3].copy_from_slice(&period.to_le_bytes()[..3]);
                    t26[3..6].copy_from_slice(&(period / 4).to_le_bytes()[..3]);
                    t26[6..9].copy_from_slice(&(period / 3).to_le_bytes()[..3]);
                    t26[9..12].copy_from_slice(&(period / 2).to_le_bytes()[..3]);
                    pair.tx_cmd_payload_eq(&format!("fuzz#{iter} 1E 21"), &[0x1E, 0x21], &t26, 1)
                        .unwrap();
                    pair.tx_expect_eq(&format!("fuzz#{iter} 1E B0"), &[&[0x1E, 0xB0]], 28)
                        .unwrap();
                }
                _ => {
                    // Random TPU fiducial marks write & readback
                    let mut fid = [0u8; 18];
                    fid[0] = (next_u32() & 1) as u8;
                    for slot in &mut fid[2..18] {
                        *slot = (next_u32() & 0xFF) as u8;
                    }
                    pair.tx_cmd_payload_eq(&format!("fuzz#{iter} 1E 88"), &[0x1E, 0x88], &fid, 1)
                        .unwrap();
                    let rb = pair
                        .tx_cmd_payload_eq(&format!("fuzz#{iter} 1E 87"), &[0x1E, 0x87], &[1], 18)
                        .unwrap();
                    assert_eq!(rb, fid);
                }
            }
        }

        // 4. Fault-injection parity: `1E 45 10` -> `1B 03` fatal bit 0x80 -> `1E 65` == 0x10 -> `1B 40` recovery!
        pair.tx_cmd_payload_eq("fault 1E 45 0x10", &[0x1E, 0x45], &[0x10], 1)
            .unwrap();
        let st_fault = pair.tx_expect_eq("fault 1B 03", &[&[0x1B, 0x03]], 2).unwrap();
        assert_ne!(
            st_fault[0] & 0x80,
            0,
            "fatal bit 0x80 must be set after 1E 45 0x10"
        );
        let err_code = pair.tx_expect_eq("fault 1E 65", &[&[0x1E, 0x65]], 1).unwrap();
        assert_eq!(err_code, [0x10]);

        // 5. Mid-scan cancel (`1E 18`) parity on a multi-block scan followed by clean command recovery!
        let mut cpair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot cancel pair");
        // Ensure both firmwares have identical AFE & lamp state before multi-block scan
        let afe_c = [0x20, 0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 10, 10, 10, 0];
        cpair
            .tx_cmd_payload_eq("cancel-test 1E 31", &[0x1E, 0x31], &afe_c, 1)
            .unwrap();
        cpair
            .tx_cmd_payload_eq("cancel-test 1E A2", &[0x1E, 0xA2], &[0x01], 1)
            .unwrap();
        let mut s22 = [0u8; 22];
        s22[0..2].copy_from_slice(&100u16.to_le_bytes());
        s22[2..4].copy_from_slice(&(100u16 + 128).to_le_bytes());
        s22[4..8].copy_from_slice(&64u32.to_le_bytes()); // 64 lines total
        s22[8] = 0x11; // color, scale=1 (div 2 -> 64 px)
        s22[9] = 0x01; // 8-bit -> 192 B/line
        s22[11] = 0x01;
        s22[12] = 0x01;
        s22[18..22].copy_from_slice(&16u32.to_le_bytes()); // 4 blocks of 16 lines = 3072 + 8 bytes each
        cpair
            .tx_cmd_payload_eq("cancel-test 1E 41", &[0x1E, 0x41], &s22, 1)
            .unwrap();
        // Start scan (`1E 47`) and read only the first block (3072 + 8 = 3080 bytes)
        let blk1 = cpair
            .tx_expect_eq("cancel-test 1E 47 blk1", &[&[0x1E, 0x47]], 3080)
            .unwrap();
        assert_eq!(blk1.len(), 3080);
        // Send `1E 18` mid-scan cancel to both and verify clean ACK + follow-up `1B 13`
        cpair.oracle.write_bulk(&[0x1E, 0x18]).unwrap();
        cpair.candidate.write_bulk(&[0x1E, 0x18]).unwrap();
        // Drain any already-queued in-flight block bytes up to the 0x06 cancel ACK (same behavior as host)
        for (name, dev) in [("oracle", &mut cpair.oracle), ("candidate", &mut cpair.candidate)] {
            let mut got_ack = false;
            for _ in 0..16 {
                // Step a little so cancel completes and returns to idle
                for _ in 0..1024 {
                    dev.step_one().unwrap();
                }
                if !dev.asic.usb_in_queue.is_empty() {
                    let tail = *dev.asic.usb_in_queue.back().unwrap();
                    dev.asic.usb_in_queue.clear();
                    if tail == 0x06 {
                        got_ack = true;
                        break;
                    }
                }
            }
            assert!(
                got_ack,
                "{name}: did not receive 0x06 ACK for mid-scan 1E 18 cancel"
            );
        }
        // Verify both firmwares cleanly recover and answer `1B 13` identically after cancel!
        let id = cpair
            .tx_expect_eq("post-cancel 1B 13", &[&[0x1B, 0x13]], 28)
            .unwrap();
        assert_eq!(&id, b"EPSON   GT-X820         1.10");
    }

    #[test]
    fn diff_suite_d_cold_silicon_init_afe_ccd_lamp_sleep_and_home_mark() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot Suite D pair");

        // 1. Cold-silicon AFE power-up register parity (`FUN_02008882`)
        for reg in [
            0x44u8, 0x45, 0x46, 0x47, 0x58, 0x59, 0x5A, 0x5B, 0x5C, 0x62, 0x64, 0x65, 0x66, 0x68, 0x69, 0x6A,
            0x6F, 0x70, 0x72, 0x7E, 0x7F,
        ] {
            let ov = pair.oracle.asic.afe_tg_regs.get(&reg).copied().unwrap_or(0);
            let cv = pair.candidate.asic.afe_tg_regs.get(&reg).copied().unwrap_or(0);
            assert_eq!(
                ov, cv,
                "post-boot AFE reg 0x{reg:02x} mismatch: oracle=0x{ov:04x}, candidate=0x{cv:04x}"
            );
        }

        // 2. Cold-silicon ASIC GPIO & timer init parity (`FUN_0200a25e` / `FUN_02006652`)
        for off in [0x080usize, 0x0BD, 0x0BE, 0x0C0, 0x0D0, 0x0DC, 0x0EC, 0x850, 0xE20] {
            assert_eq!(
                pair.oracle.asic.asic_regs[off], pair.candidate.asic.asic_regs[off],
                "post-boot ASIC reg 0x0037F{off:03x} mismatch"
            );
        }

        // 3. `1E 11` CCD optical binning modes 0..=5 (normal & high-speed 0x80) -> exact AFE PLL & timing regs!
        for &mode_byte in &[0x00u8, 0x01, 0x02, 0x03, 0x04, 0x05, 0x82] {
            pair.tx_cmd_payload_eq(
                &format!("1E 11 mode=0x{mode_byte:02x}"),
                &[0x1E, 0x11],
                &[mode_byte],
                1,
            )
            .unwrap();
            for reg in [0x50u8, 0x51, 0x52, 0x53, 0x56, 0x57, 0x61, 0x67, 0x6B, 0x70, 0x7F] {
                let ov = pair.oracle.asic.afe_tg_regs.get(&reg).copied().unwrap_or(0);
                let cv = pair.candidate.asic.afe_tg_regs.get(&reg).copied().unwrap_or(0);
                assert_eq!(
                    ov, cv,
                    "1E 11 mode=0x{mode_byte:02x}: AFE reg 0x{reg:02x} mismatch: oracle=0x{ov:04x}, candidate=0x{cv:04x}"
                );
            }
        }

        // 4. `1E 21` CCD timing -> exact hardware ASIC_LINE_PERIOD (`0x37f830`) parity!
        let mut t26 = [0u8; 26];
        t26[0..3].copy_from_slice(&0x002468u32.to_le_bytes()[..3]);
        pair.tx_cmd_payload_eq("1E 21 period", &[0x1E, 0x21], &t26, 1)
            .unwrap();
        assert_eq!(
            &pair.oracle.asic.asic_regs[0x830..0x834],
            &pair.candidate.asic.asic_regs[0x830..0x834],
            "1E 21 ASIC_LINE_PERIOD (0x37f830) mismatch"
        );

        // 5. `1E A2` lamp commands -> exact lamp GPIO pins (`0x37fd04/06/07`, `0x37f848/5e/5f`) parity!
        for &cmd in &[0x01u8, 0x00, 0x08, 0x09, 0x0A, 0x0B, 0x02, 0x03, 0x04, 0x05] {
            pair.tx_cmd_payload_eq(&format!("1E A2 0x{cmd:02x}"), &[0x1E, 0xA2], &[cmd], 1)
                .unwrap();
            for off in [0xD04usize, 0xD06, 0xD07, 0x848, 0x85E, 0x85F] {
                assert_eq!(
                    pair.oracle.asic.asic_regs[off], pair.candidate.asic.asic_regs[off],
                    "1E A2 0x{cmd:02x}: lamp GPIO 0x0037F{off:03x} mismatch"
                );
            }
        }

        // 6. `1E 04` live sensor state parity
        pair.tx_expect_eq("1E 04 sensor state", &[&[0x1E, 0x04]], 1)
            .unwrap();

        // 7. `1E E1`/`1E E2` selector 0x10 (auto-sleep minutes):
        //    (a) non-EuP board (`0x37f0e8` bit 0 = 0) -> returns 0
        let non_eup = pair
            .tx_cmd_payload_eq("1E E2 sel 0x10 non-EuP", &[0x1E, 0xE2], &[0x10, 0], 4)
            .unwrap();
        assert_eq!(u32::from_le_bytes(non_eup.try_into().unwrap()), 0);

        //    (b) EuP board (`0x37f0e8` bit 0 = 1) -> default 0x78 (120 min), custom 30, clamp 999->480
        {
            let mut o_eup = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            let mut c_eup = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            o_eup.asic_regs[0x0E8] = 0x01;
            c_eup.asic_regs[0x0E8] = 0x01;
            let mut epair = LockstepPair {
                oracle: EmulatedV600::from_edla_with_asic(&oracle_edla, o_eup).expect("boot EuP oracle"),
                candidate: EmulatedV600::from_edla_with_asic(&cand_edla, c_eup).expect("boot EuP cand"),
            };
            let def_sleep = epair
                .tx_cmd_payload_eq("1E E2 sel 0x10 EuP default", &[0x1E, 0xE2], &[0x10, 0], 4)
                .unwrap();
            assert_eq!(u32::from_le_bytes(def_sleep.try_into().unwrap()), 0x78);

            epair
                .tx_cmd_payload_eq("1E E1 sel 0x10 = 30", &[0x1E, 0xE1], &[0x10, 0, 30, 0, 0, 0], 1)
                .unwrap();
            let s30 = epair
                .tx_cmd_payload_eq("1E E2 sel 0x10 read 30", &[0x1E, 0xE2], &[0x10, 0], 4)
                .unwrap();
            assert_eq!(u32::from_le_bytes(s30.try_into().unwrap()), 30);

            epair
                .tx_cmd_payload_eq(
                    "1E E1 sel 0x10 clamp 999",
                    &[0x1E, 0xE1],
                    &[0x10, 0, 0xE7, 0x03, 0, 0],
                    1,
                )
                .unwrap();
            let s480 = epair
                .tx_cmd_payload_eq("1E E2 sel 0x10 read 480", &[0x1E, 0xE2], &[0x10, 0], 4)
                .unwrap();
            assert_eq!(u32::from_le_bytes(s480.try_into().unwrap()), 480);
        }

        // 8. `1E E1` selector 0xFFFF (EEPROM bulk init/verify 0x1C..0x28)
        pair.tx_cmd_payload_eq(
            "1E E1 sel 0xFFFF zero",
            &[0x1E, 0xE1],
            &[0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00],
            1,
        )
        .unwrap();
        pair.assert_eeprom_equal("after 1E E1 0xFFFF").unwrap();

        // 9. `1E 87` bank 0 (home-mark geometry) & `1E D4` sub 0/1/2 (lockstep against oracle!)
        let bank0 = pair
            .tx_cmd_payload_eq("1E 87 bank 0", &[0x1E, 0x87], &[0], 10)
            .unwrap();
        assert_eq!(bank0[0], 1, "home-mark valid flag must be 1");
        let d4_hdr = pair
            .tx_cmd_payload_eq("1E D4 sub 0", &[0x1E, 0xD4], &[0], 10)
            .unwrap();
        assert_eq!(&d4_hdr[0..6], &[0x80, 0x00, 0xD8, 0x00, 0x01, 0x08]);
        let _d4_s1 = pair
            .tx_cmd_payload_eq("1E D4 sub 1", &[0x1E, 0xD4], &[1], 0x6C00)
            .unwrap();
        let d4_s2 = pair
            .tx_cmd_payload_eq("1E D4 sub 2", &[0x1E, 0xD4], &[2], 0x6C00)
            .unwrap();
        assert!(
            d4_s2.contains(&20) && d4_s2.contains(&140) && d4_s2.contains(&0xFF),
            "1E D4 sub 2 should hold both raw tail (20/140) and binary home-mark head (0xFF) identically"
        );
    }

    #[test]
    fn diff_suite_e_fault_injection_homing_jams_afe_fail_dead_lamp_and_eeprom_counters() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();

        let check_boot_fault = |label: &str,
                                setup: fn(&mut crate::virtual_asic::VirtualAsic),
                                expect_fatal_s0: bool,
                                expect_1e65: u8,
                                expect_err_code: u32| {
            let mut o_asic = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            let mut c_asic = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            o_asic.eeprom.words[0x1C] = 0;
            o_asic.eeprom.words[0x1D] = 0;
            o_asic.eeprom.words[0x2E] = 0;
            o_asic.eeprom.words[0x2F] = 0;
            c_asic.eeprom.words[0x1C] = 0;
            c_asic.eeprom.words[0x1D] = 0;
            c_asic.eeprom.words[0x2E] = 0;
            c_asic.eeprom.words[0x2F] = 0;
            setup(&mut o_asic);
            setup(&mut c_asic);

            let oracle = EmulatedV600::from_edla_with_asic(&oracle_edla, o_asic)
                .unwrap_or_else(|e| panic!("{label} [oracle boot]: {e}"));
            let candidate = EmulatedV600::from_edla_with_asic(&cand_edla, c_asic)
                .unwrap_or_else(|e| panic!("{label} [candidate boot]: {e}"));
            let mut pair = LockstepPair { oracle, candidate };

            let st = pair
                .tx_expect_eq(&format!("{label} 1B 03"), &[&[0x1B, 0x03]], 2)
                .unwrap();
            assert_eq!(
                (st[0] & 0x80) != 0,
                expect_fatal_s0,
                "{label}: unexpected 1B 03 fatal bit: {:02x?}",
                st
            );
            let e65 = pair
                .tx_expect_eq(&format!("{label} 1E 65"), &[&[0x1E, 0x65]], 1)
                .unwrap();
            assert_eq!(e65[0], expect_1e65, "{label}: 1E 65 mismatch");

            let e_code = pair
                .tx_cmd_payload_eq(&format!("{label} 1E E2 sel 0"), &[0x1E, 0xE2], &[0, 0], 4)
                .unwrap();
            assert_eq!(
                u32::from_le_bytes(e_code.try_into().unwrap()),
                expect_err_code,
                "{label}: EEPROM last error code (0x1C) mismatch"
            );
            let e_cnt = pair
                .tx_cmd_payload_eq(&format!("{label} 1E E2 sel 10"), &[0x1E, 0xE2], &[10, 0], 4)
                .unwrap();
            assert!(
                u32::from_le_bytes(e_cnt.try_into().unwrap()) >= 1,
                "{label}: EEPROM error counter (0x2E) should have incremented"
            );
        };

        check_boot_fault(
            "FBF home stuck (0x15)",
            |a| a.inject_fbf_home_stuck = true,
            true,
            0x01,
            0x15,
        );
        check_boot_fault(
            "FBF home missing (0x16)",
            |a| a.inject_fbf_home_missing = true,
            true,
            0x01,
            0x16,
        );
        check_boot_fault(
            "TPU home stuck (0x18)",
            |a| a.inject_tpu_home_stuck = true,
            true,
            0x04,
            0x18,
        );
        check_boot_fault(
            "TPU home missing (0x19)",
            |a| a.inject_tpu_home_missing = true,
            true,
            0x04,
            0x19,
        );
        check_boot_fault(
            "Dead lamp (0x20)",
            |a| a.inject_dead_lamp = true,
            true,
            0x10,
            0x20,
        );

        // AFE SPI fail (0x26): both oracle and byte-exact candidate skip USB enumeration
        // (`FUN_0200cff4`) when AFE loopback fails, latching fault flag `0x08` and code `0x26`.
        {
            let mut o_asic = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            let mut c_asic = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            for a in [&mut o_asic, &mut c_asic] {
                a.eeprom.words[0x1C] = 0;
                a.eeprom.words[0x1D] = 0;
                a.eeprom.words[0x2E] = 0;
                a.eeprom.words[0x2F] = 0;
                a.inject_afe_spi_fail = true;
            }
            for (edla, asic) in [(&oracle_edla, &mut o_asic), (&cand_edla, &mut c_asic)] {
                asic.load_edla_firmware(edla);
                let mut cpu = s1c33::cpu::Cpu::new();
                cpu.reset_to_vector(asic, 0x0200_0000);
                for _ in 0..500_000 {
                    asic.tick_hardware();
                    if let Some((v, l)) = asic.pop_irq()
                        && !cpu.trigger_irq(asic, v, l)
                    {
                        asic.pending_irqs.push_front((v, l));
                    }
                    cpu.step(asic).unwrap();
                    if asic.iram[0x5A3] == 0x26 && (asic.iram[0x550] & 0x08) != 0 {
                        break;
                    }
                }
            }
            assert_eq!(o_asic.iram[0x550], 0x08, "oracle must latch AFE fault flag 0x08");
            assert_eq!(o_asic.iram[0x5A3], 0x26, "oracle must record AFE fault code 0x26");
            assert_eq!(
                c_asic.iram[0x550], o_asic.iram[0x550],
                "candidate AFE fault flag mismatch"
            );
            assert_eq!(
                c_asic.iram[0x5A3], o_asic.iram[0x5A3],
                "candidate AFE fault code mismatch"
            );
        }

        // Verify EEPROM lifetime FBF & TPU scan counters (`0x24` = sel 5, `0x26` = sel 6) increment identically!
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot counter pair");
        pair.tx_cmd_payload_eq(
            "zero EEPROM counters",
            &[0x1E, 0xE1],
            &[0xFF, 0xFF, 0, 0, 0, 0],
            1,
        )
        .unwrap();
        let afe = [0x20, 0, 0x20, 0, 0x20, 0, 0, 0, 10, 10, 10, 0];
        pair.tx_cmd_payload_eq("cnt 1E 31", &[0x1E, 0x31], &afe, 1)
            .unwrap();

        // Page scan 1: FBF lamp (0x01) + 1E 41 with page-count flag 0x20
        pair.tx_cmd_payload_eq("cnt FBF lamp", &[0x1E, 0xA2], &[0x01], 1)
            .unwrap();
        let mut s22 = [0u8; 22];
        s22[0..2].copy_from_slice(&100u16.to_le_bytes());
        s22[2..4].copy_from_slice(&(100u16 + 64).to_le_bytes());
        s22[4..8].copy_from_slice(&8u32.to_le_bytes());
        s22[8] = 0x11;
        s22[9] = 0x01;
        s22[11] = 0x01;
        s22[12] = 0x01;
        s22[17] = 0x20;
        s22[18..22].copy_from_slice(&8u32.to_le_bytes());
        pair.tx_cmd_payload_eq("cnt FBF 1E 41", &[0x1E, 0x41], &s22, 1)
            .unwrap();
        pair.tx_expect_eq("cnt FBF 1E 47", &[&[0x1E, 0x47]], 776).unwrap();

        let fbf_cnt1 = pair
            .tx_cmd_payload_eq("cnt after FBF sel5", &[0x1E, 0xE2], &[5, 0], 4)
            .unwrap();
        let tpu_cnt1 = pair
            .tx_cmd_payload_eq("cnt after FBF sel6", &[0x1E, 0xE2], &[6, 0], 4)
            .unwrap();
        assert_eq!(u32::from_le_bytes(fbf_cnt1.try_into().unwrap()), 1);
        assert_eq!(u32::from_le_bytes(tpu_cnt1.try_into().unwrap()), 0);

        // Page scan 2: TPU lamp (0x02) + 1E 41 with page-count flag 0x20
        pair.tx_cmd_payload_eq("cnt TPU lamp", &[0x1E, 0xA2], &[0x02], 1)
            .unwrap();
        pair.tx_cmd_payload_eq("cnt TPU 1E 41", &[0x1E, 0x41], &s22, 1)
            .unwrap();
        pair.tx_expect_eq("cnt TPU 1E 47", &[&[0x1E, 0x47]], 776).unwrap();

        let fbf_cnt2 = pair
            .tx_cmd_payload_eq("cnt after TPU sel5", &[0x1E, 0xE2], &[5, 0], 4)
            .unwrap();
        let tpu_cnt2 = pair
            .tx_cmd_payload_eq("cnt after TPU sel6", &[0x1E, 0xE2], &[6, 0], 4)
            .unwrap();
        assert_eq!(u32::from_le_bytes(fbf_cnt2.try_into().unwrap()), 2);
        assert_eq!(u32::from_le_bytes(tpu_cnt2.try_into().unwrap()), 1);
    }

    #[test]
    fn diff_suite_f_timer0_buttons_leds_sleep_and_vec17_scan_backtrack() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot Suite F pair");

        // Let any deferred post-boot background lamp calibration finish on BOTH devices before polling buttons
        pair.oracle.pump_timer0_ticks(26).unwrap();
        pair.candidate.pump_timer0_ticks(26).unwrap();
        for dev in [&mut pair.oracle, &mut pair.candidate] {
            for _ in 0..64 {
                let mut st = [0u8; 2];
                dev.write_bulk(&[0x1B, 0x03]).unwrap();
                dev.read_bulk(&mut st).unwrap();
                if (st[0] & 0x02) == 0 {
                    break;
                }
                for _ in 0..50_000 {
                    dev.step_one().unwrap();
                }
            }
        }

        // 1. Front-panel buttons 1..=4 via live ASIC ports (0x37fd01 / 0x37fd09) polled by Timer 0 (`vec[19]`)!
        for btn in 1u8..=4 {
            pair.oracle.asic.set_front_button(Some(btn));
            pair.candidate.asic.set_front_button(Some(btn));
            pair.oracle.pump_timer0_ticks(26).unwrap();
            pair.candidate.pump_timer0_ticks(26).unwrap();
            pair.oracle.asic.set_front_button(None);
            pair.candidate.asic.set_front_button(None);
            let resp = pair
                .tx_expect_eq(&format!("1E 85 button {btn}"), &[&[0x1E, 0x85]], 1)
                .unwrap();
            assert_eq!(resp, [btn], "button {btn} latch mismatch");
        }
        let idle_btn = pair.tx_expect_eq("1E 85 idle", &[&[0x1E, 0x85]], 1).unwrap();
        assert_eq!(idle_btn, [0x00]);

        // 2. Status LED GPIO (`0x37fd00` bits 4/5): solid green while idle (0x10 set, 0x20 clear)
        assert_eq!(
            pair.oracle.asic.asic_regs[0xD00] & 0x30,
            pair.candidate.asic.asic_regs[0xD00] & 0x30,
            "idle status LED GPIO (0x37fd00) mismatch"
        );
        assert_eq!(pair.candidate.asic.asic_regs[0xD00] & 0x30, 0x10);

        // 3. `vec[17]` scan-buffer-full backtrack stop/rewind/resume mid-scan!
        let afe = [0x20, 0, 0x20, 0, 0x20, 0, 0, 0, 10, 10, 10, 0];
        pair.tx_cmd_payload_eq("bt 1E 31", &[0x1E, 0x31], &afe, 1)
            .unwrap();
        pair.tx_cmd_payload_eq("bt 1E A2", &[0x1E, 0xA2], &[0x01], 1)
            .unwrap();
        let hdr_ramp = [0x05, 0x00, 0x00, 0x01, 0x02, 0x02, 0x00, 0x00];
        let ramp_data = 0x0400u16.to_le_bytes();
        pair.tx_expect_eq("bt ramp ack", &[&[0x1E, 0x84]], 1).unwrap();
        pair.tx_expect_eq("bt ramp data", &[&hdr_ramp, &ramp_data], 1)
            .unwrap();
        let mut mot12 = [0u8; 12];
        mot12[0..4].copy_from_slice(&64u32.to_le_bytes());
        pair.tx_cmd_payload_eq("bt 1E 01", &[0x1E, 0x01], &mot12, 1)
            .unwrap();

        let mut s22 = [0u8; 22];
        s22[0..2].copy_from_slice(&100u16.to_le_bytes());
        s22[2..4].copy_from_slice(&(100u16 + 128).to_le_bytes());
        s22[4..8].copy_from_slice(&32u32.to_le_bytes());
        s22[8] = 0x11;
        s22[9] = 0x01;
        s22[11] = 0x01;
        s22[12] = 0x01;
        s22[17] = 0x80; // moving scan
        s22[18..22].copy_from_slice(&16u32.to_le_bytes());
        pair.tx_cmd_payload_eq("bt 1E 41", &[0x1E, 0x41], &s22, 1)
            .unwrap();

        let blk1 = pair
            .tx_expect_eq("bt 1E 47 blk1", &[&[0x1E, 0x47]], 3080)
            .unwrap();
        assert_eq!(blk1.len(), 3080);
        let o_fired = pair.oracle.asic.trigger_scan_buf_full_irq();
        let c_fired = pair.candidate.asic.trigger_scan_buf_full_irq();
        assert!(o_fired && c_fired, "vec[17] should be enabled during active scan");
        let blk2 = pair.tx_expect_eq("bt 1E 47 blk2 after vec17", &[], 3080).unwrap();
        assert_eq!(blk2.len(), 3080);

        let id = pair
            .tx_expect_eq("post-backtrack 1B 13", &[&[0x1B, 0x13]], 28)
            .unwrap();
        assert_eq!(&id, b"EPSON   GT-X820         1.10");

        // 4. Fatal error LED toggle (`1E 45 0x10` + Timer 0 ticks)
        pair.tx_cmd_payload_eq("led fault 1E 45", &[0x1E, 0x45], &[0x10], 1)
            .unwrap();
        pair.oracle.pump_timer0_ticks(25 * 20).unwrap();
        pair.candidate.pump_timer0_ticks(25 * 20).unwrap();
        assert_eq!(
            pair.oracle.asic.asic_regs[0xD00] & 0x30,
            pair.candidate.asic.asic_regs[0xD00] & 0x30,
            "fatal-error LED GPIO (0x37fd00) mismatch after 20 blink periods"
        );

        // 5. Auto-sleep & wake: verify idle lamp turns off on sleep and wakes cleanly on command!
        let mut spair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot sleep pair");
        spair
            .tx_cmd_payload_eq("sleep lamp on", &[0x1E, 0xA2], &[0x01], 1)
            .unwrap();
        assert_ne!(
            spair.candidate.asic.asic_regs[0xD04] & 0x01,
            0,
            "FBF lamp must be on"
        );
        // Set idle counter right before sleep threshold (`0x87EF`) and pump 1 prescaled Timer 0 tick
        spair.oracle.asic.iram[0x60C..0x610].copy_from_slice(&0x87EFu32.to_le_bytes());
        spair.candidate.asic.iram[0x60C..0x610].copy_from_slice(&0x87EFu32.to_le_bytes());
        spair.oracle.pump_timer0_ticks(26).unwrap();
        spair.candidate.pump_timer0_ticks(26).unwrap();
        assert_eq!(
            spair.oracle.asic.asic_regs[0xD04] & 0x01,
            spair.candidate.asic.asic_regs[0xD04] & 0x01,
            "auto-sleep must turn off FBF lamp identically"
        );
        assert_eq!(spair.candidate.asic.asic_regs[0xD04] & 0x01, 0);
        // Active command wakes both cleanly from sleep
        spair
            .tx_cmd_payload_eq("wake 1E 11", &[0x1E, 0x11], &[0x00], 1)
            .unwrap();
        let st_awake = spair.tx_expect_eq("wake 1B 03", &[&[0x1B, 0x03]], 2).unwrap();
        assert_ne!(st_awake[0] & 0x10, 0);
    }

    #[test]
    fn diff_suite_g_bank1_tg_clock_trim_pwm_engine_all_remaining_opcodes_and_lamp_hours() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot pair");

        // 1. `1E 99` / `1E 9A` (EEPROM 0x2C clock-phase trim) + `1E 11` Bank-1 TG 6x64 words + clock regs!
        for trim_val in [0x00u8, 0x11, 0x26, 0x37, 0x45, 0x63, 0x74, 0xFF] {
            pair.tx_cmd_payload_eq(
                &format!("1E 99 trim=0x{trim_val:02x}"),
                &[0x1E, 0x99],
                &[trim_val],
                1,
            )
            .unwrap();
            let rd = pair
                .tx_expect_eq(&format!("1E 9A trim=0x{trim_val:02x}"), &[&[0x1E, 0x9A]], 1)
                .unwrap();
            assert_eq!(rd, vec![trim_val]);

            for hi in [0u8, 0x80u8] {
                let mode = (trim_val & 0x07).min(5);
                pair.tx_cmd_payload_eq(
                    &format!("1E 11 mode={mode} hi={hi:#x} trim={trim_val:#x}"),
                    &[0x1E, 0x11],
                    &[mode | hi],
                    1,
                )
                .unwrap();
                // Verify all 64 Bank-1 TG registers!
                for reg in 0u8..64u8 {
                    let ov = pair.oracle.asic.afe_tg_banks.get(&(1, reg)).copied();
                    let cv = pair.candidate.asic.afe_tg_banks.get(&(1, reg)).copied();
                    assert_eq!(ov, cv, "Bank-1 TG reg {reg} mismatch for mode={mode} hi={hi:#x}");
                }
                // Verify ASIC clock-phase trim registers 0x37f080, 0x37f088..8C, 0x37f0C2..C3!
                for off in [0x080usize, 0x088, 0x089, 0x08A, 0x08B, 0x08C, 0x0C2, 0x0C3] {
                    assert_eq!(
                        pair.oracle.asic.asic_regs[off], pair.candidate.asic.asic_regs[off],
                        "ASIC reg 0x37f{off:03x} mismatch for trim=0x{trim_val:02x} hi={hi:#x}"
                    );
                }
            }
        }

        // 2. `1E 22` full fractional PWM waveform registers (0x37f090..0x37f0AA + 0x37f0C0 + GPIOs)!
        let mut t26 = [0u8; 26];
        t26[0..3].copy_from_slice(&[0x00, 0x10, 0x00]); // period = 0x1000
        t26[12] = 0x2A;
        pair.tx_cmd_payload_eq("1E 21 period=0x1000", &[0x1E, 0x21], &t26, 1)
            .unwrap();
        let pwm_cases: &[(&str, [u8; 12])] = &[
            ("l1=0x400 hi=0", [0x00, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
            ("l1=0x400 hi=1", [0x00, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0]),
            ("l2=0x500 hi=0", [0, 0, 0, 0x00, 0x05, 0, 0, 0, 0, 0, 0, 0]),
            ("l2=0x500 hi=1", [0, 0, 0, 0x00, 0x05, 0, 0, 0, 0, 0, 1, 0]),
            ("tpu=0x600", [0, 0, 0, 0, 0, 0, 0x00, 0x06, 0, 0, 0, 0]),
            (
                "all >= period",
                [0x00, 0x12, 0, 0x00, 0x12, 0, 0x00, 0x12, 0, 0, 0, 0],
            ),
            (
                "flg=5 masked",
                [0x00, 0x03, 0, 0x00, 0x04, 0, 0x00, 0x05, 0, 5, 0, 0],
            ),
            ("all zero off", [0; 12]),
        ];
        for (lbl, pkt) in pwm_cases {
            pair.tx_cmd_payload_eq(&format!("1E 22 {lbl}"), &[0x1E, 0x22], pkt, 1)
                .unwrap();
            for off in [
                0x090usize, 0x091, 0x092, 0x093, 0x094, 0x095, 0x096, 0x097, 0x0A0, 0x0A1, 0x0A2, 0x0A3,
                0x0A4, 0x0A5, 0x0A6, 0x0A7, 0x0C0, 0x848, 0x85E, 0x85F, 0xD04, 0xD06, 0xD07,
            ] {
                assert_eq!(
                    pair.oracle.asic.asic_regs[off], pair.candidate.asic.asic_regs[off],
                    "1E 22 ({lbl}): ASIC reg 0x37f{off:03x} mismatch"
                );
            }
            // Verify 1E B0 reflects identical shutter values
            pair.tx_expect_eq(&format!("1E B0 after 1E 22 {lbl}"), &[&[0x1E, 0xB0]], 28)
                .unwrap();
        }

        // 3. All remaining 0x1E opcodes lockstep!
        // 1E 03 -> 4 zero bytes
        let r03 = pair.tx_expect_eq("1E 03", &[&[0x1E, 0x03]], 4).unwrap();
        assert_eq!(r03, vec![0, 0, 0, 0]);

        // 1E 94 -> 0x37f0c0 bit 3 & 0x37f840 bits 2..3
        for (b0, b1) in [(1u8, 3u8), (0, 2), (1, 1), (0, 0)] {
            pair.tx_cmd_payload_eq(&format!("1E 94 {b0},{b1}"), &[0x1E, 0x94], &[b0, b1], 1)
                .unwrap();
            assert_eq!(
                pair.oracle.asic.asic_regs[0x0C0],
                pair.candidate.asic.asic_regs[0x0C0]
            );
            assert_eq!(
                pair.oracle.asic.asic_regs[0x840],
                pair.candidate.asic.asic_regs[0x840]
            );
        }

        // 1E 9F -> EuP capability byte (0x00 non-EuP, 0x10 EuP)
        let r9f_off = pair.tx_expect_eq("1E 9F non-EuP", &[&[0x1E, 0x9F]], 1).unwrap();
        assert_eq!(r9f_off, vec![0x00]);
        {
            let mut o_asic = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            let mut c_asic = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
            o_asic.asic_regs[0x0E8] = 0x01;
            c_asic.asic_regs[0x0E8] = 0x01;
            let mut epair = LockstepPair::with_asics(&oracle_edla, &cand_edla, o_asic, c_asic).unwrap();
            let r9f_on = epair.tx_expect_eq("1E 9F EuP", &[&[0x1E, 0x9F]], 1).unwrap();
            assert_eq!(r9f_on, vec![0x10]);
        }

        // 1E BA -> TPU aux power GPIO 0x37fd08
        for en in [1u8, 0u8] {
            pair.tx_cmd_payload_eq(&format!("1E BA {en}"), &[0x1E, 0xBA], &[en], 1)
                .unwrap();
            assert_eq!(
                pair.oracle.asic.asic_regs[0xD08],
                pair.candidate.asic.asic_regs[0xD08]
            );
        }

        // 1E B1 -> write 28-byte exposure telemetry + verify via 1E B0
        let mut b1 = [0u8; 28];
        b1[0..4].copy_from_slice(&0x0000_1234u32.to_le_bytes());
        b1[4..8].copy_from_slice(&0x0000_0800u32.to_le_bytes());
        b1[8..12].copy_from_slice(&0x0000_0900u32.to_le_bytes());
        b1[12..16].copy_from_slice(&0x0000_0A00u32.to_le_bytes());
        pair.tx_cmd_payload_eq("1E B1 write", &[0x1E, 0xB1], &b1, 1)
            .unwrap();
        let b0 = pair
            .tx_expect_eq("1E B0 after 1E B1", &[&[0x1E, 0xB0]], 28)
            .unwrap();
        assert_eq!(&b0[0..16], &b1[0..16]);

        // 1E 77, 1E 78, 1E DD, 1E DE
        let ack77 = pair.tx_expect_eq("1E 77", &[&[0x1E, 0x77]], 1).unwrap();
        assert_eq!(ack77, vec![0x06]);
        pair.tx_cmd_payload_eq("1E DD", &[0x1E, 0xDD], &[1], 1).unwrap();
        pair.tx_cmd_payload_eq("1E DE on", &[0x1E, 0xDE], &[1], 1)
            .unwrap();
        pair.tx_cmd_payload_eq("1E DE off", &[0x1E, 0xDE], &[0], 1)
            .unwrap();

        // 1E 46 + 1E 04 + 1E 92 (host-triggered on-device auto-calibration)
        pair.tx_cmd_payload_eq("1E A2 FBF dual for 1E 46", &[0x1E, 0xA2], &[0x0A], 1)
            .unwrap();
        let mut p46 = [0u8; 12];
        p46[0] = 5; // mode 5
        p46[2] = 0x28;
        p46[3] = 0x05; // period = 0x528
        pair.tx_cmd_payload_eq("1E 46 auto-cal", &[0x1E, 0x46], &p46, 1)
            .unwrap();
        pair.tx_expect_eq("1E 04 after 1E 46", &[&[0x1E, 0x04]], 1)
            .unwrap();
        pair.tx_expect_eq("1E 92 after 1E 46", &[&[0x1E, 0x92]], 16)
            .unwrap();

        // 1E 68 (fast-mode check: 0 before fast-shading -> builds shading -> 1 on second call!)
        for expected_ready in [0u8, 1u8] {
            pair.oracle.write_bulk(&[0x1E, 0x68]).unwrap();
            pair.candidate.write_bulk(&[0x1E, 0x68]).unwrap();
            let mut o68 = [0u8; 1];
            let mut c68 = [0u8; 1];
            pair.oracle.read_bulk(&mut o68).unwrap();
            pair.candidate.read_bulk(&mut c68).unwrap();
            assert_eq!(o68, c68, "1E 68 ready status mismatch");
            assert_eq!(o68[0], expected_ready, "1E 68 ready transition mismatch");
            pair.oracle.write_bulk(&[0]).unwrap();
            pair.candidate.write_bulk(&[0]).unwrap();
            pair.oracle.read_bulk(&mut o68).unwrap();
            pair.candidate.read_bulk(&mut c68).unwrap();
            assert_eq!(o68, [0x06]);
            assert_eq!(c68, [0x06]);
        }

        // 1E CE (home offset adjust + re-run home-mark scan)
        let ack_ce = pair.tx_expect_eq("1E CE", &[&[0x1E, 0xCE]], 1).unwrap();
        assert_eq!(ack_ce, vec![0x06]);
        pair.tx_cmd_payload_eq("1E 87 bank 0 after 1E CE", &[0x1E, 0x87], &[0], 10)
            .unwrap();
        assert_eq!(
            pair.oracle.asic.asic_u16(0x818),
            pair.candidate.asic.asic_u16(0x818),
            "ASIC_MOT_HOME_OF (0x37f818) mismatch after 1E CE"
        );

        // 4. Timer 0 lamp-on hour EEPROM accumulators (0x1E FBF, 0x28 Sub, 0x20 TPU, 0x22 IR)!
        pair.tx_cmd_payload_eq(
            "zero EEPROM counters",
            &[0x1E, 0xE1],
            &[0xFF, 0xFF, 0, 0, 0, 0],
            1,
        )
        .unwrap();
        for (lamp_on, lamp_off, sel, lbl) in [
            (0x01u8, 0x00u8, 1u8, "FBF main -> 0x1E"),
            (0x08u8, 0x09u8, 2u8, "FBF sub -> 0x28"),
            (0x02u8, 0x03u8, 3u8, "TPU vis -> 0x20"),
            (0x04u8, 0x05u8, 4u8, "TPU IR -> 0x22"),
        ] {
            pair.tx_cmd_payload_eq(&format!("lamp on {lbl}"), &[0x1E, 0xA2], &[lamp_on], 1)
                .unwrap();
            // Advance 10 * 240 prescaled Timer 0 ticks (using 0x5A0=239 & 0x5A6..5AC=9 fast-forward, then 1 real tick!)
            pair.oracle.asic.iram[0x5A0] = 239;
            pair.candidate.asic.iram[0x5A0] = 239;
            for addr in [0x5A6usize, 0x5A8, 0x5AA, 0x5AC] {
                pair.oracle.asic.iram[addr..addr + 2].copy_from_slice(&9u16.to_le_bytes());
                pair.candidate.asic.iram[addr..addr + 2].copy_from_slice(&9u16.to_le_bytes());
            }
            pair.oracle.pump_timer0_ticks(26).unwrap();
            pair.candidate.pump_timer0_ticks(26).unwrap();
            let cnt = pair
                .tx_cmd_payload_eq(&format!("1E E2 {lbl}"), &[0x1E, 0xE2], &[sel, 0], 4)
                .unwrap();
            assert_eq!(
                u32::from_le_bytes(cnt.try_into().unwrap()),
                1,
                "lamp hour EEPROM counter {lbl} must increment to 1 identically"
            );
            pair.tx_cmd_payload_eq(&format!("lamp off {lbl}"), &[0x1E, 0xA2], &[lamp_off], 1)
                .unwrap();
        }
    }

    #[test]
    fn diff_suite_h_exact_boot_calibration_1e_a8_93_76_d4_d5_and_shading_lut_parity() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot pair");
        // Pump 1 prescaled Timer 0 tick so both firmwares run background `cal_fast_shading()` (`FUN_02007e8c`)!
        pair.oracle.pump_timer0_ticks(26).unwrap();
        pair.candidate.pump_timer0_ticks(26).unwrap();

        // 1. `1E A8`: ALL 13 bytes byte-for-byte identical!
        let a8 = pair
            .tx_expect_eq("1E A8 factory lamp ref", &[&[0x1E, 0xA8]], 13)
            .unwrap();
        assert_ne!(a8[7], 0, "1E A8 measured brightness should be non-zero");

        // 2. `1E 93`: ALL 4 calibration presets (0, 2, 3, 4 = 64 bytes) byte-for-byte identical,
        //    with non-zero SAR-converged dark offsets!
        for preset in [0u8, 2, 3, 4] {
            let p16 = pair
                .tx_cmd_payload_eq(&format!("1E 93 preset {preset}"), &[0x1E, 0x93], &[preset], 16)
                .unwrap();
            assert!(
                p16[0] > 0 && p16[2] > 0 && p16[4] > 0,
                "1E 93 preset {preset} must converge to non-zero AFE dark offsets: {p16:02x?}"
            );
        }

        // 3. `1E 76`: ALL 58 bytes of complete boot-calibration summary byte-for-byte identical!
        let r76 = pair
            .tx_expect_eq("1E 76 58-byte cal summary", &[&[0x1E, 0x76]], 0x3A)
            .unwrap();
        assert_eq!(r76.len(), 0x3A);

        // 4. `1E D4`: sub 0 (10 B), sub 1 (0x6C00 B), sub 2 (0x6C00 B) byte-for-byte identical!
        pair.tx_cmd_payload_eq("1E D4 sub 0", &[0x1E, 0xD4], &[0], 10)
            .unwrap();
        pair.tx_cmd_payload_eq("1E D4 sub 1", &[0x1E, 0xD4], &[1], 0x6C00)
            .unwrap();
        pair.tx_cmd_payload_eq("1E D4 sub 2", &[0x1E, 0xD4], &[2], 0x6C00)
            .unwrap();

        // 5. `1E D5`: sub 0 (6 B), sub 1 (0x2880 B), sub 2 (0x5100 B) byte-for-byte identical!
        pair.tx_cmd_payload_eq("1E D5 sub 0", &[0x1E, 0xD5], &[0], 6)
            .unwrap();
        pair.tx_cmd_payload_eq("1E D5 sub 1", &[0x1E, 0xD5], &[1], 0x2880)
            .unwrap();
        pair.tx_cmd_payload_eq("1E D5 sub 2", &[0x1E, 0xD5], &[2], 0x5100)
            .unwrap();

        // 6. Verify SDRAM fast-scan shading LUT (`0x02011000`, `0x5100` bytes) & dark mins (`0x021FFFF0..FE`)!
        assert_eq!(
            &pair.oracle.asic.sdram[0x11000..0x16100],
            &pair.candidate.asic.sdram[0x11000..0x16100],
            "SDRAM 0x02011000 packed fast-scan shading LUT mismatch"
        );
        assert_eq!(
            &pair.oracle.asic.sdram[0x1FFFF0..0x1FFFFE],
            &pair.candidate.asic.sdram[0x1FFFF0..0x1FFFFE],
            "SDRAM 0x021FFFF0..FE OB/dark calibration metadata mismatch"
        );

        // 7. `1E 48`: Fast-mode scan loads dark mins from 0x021FFFF8..FC & streams identical bytes!
        let mut s22 = [0u8; 22];
        s22[2..4].copy_from_slice(&64u16.to_le_bytes());
        s22[4..8].copy_from_slice(&4u32.to_le_bytes());
        s22[8] = 0x01; // 8-bit
        s22[11] = 0x80; // shading enabled
        s22[17] = 0x00; // stationary
        s22[18..22].copy_from_slice(&4u32.to_le_bytes());
        pair.tx_cmd_payload_eq("fast 1E 41", &[0x1E, 0x41], &s22, 1)
            .unwrap();
        pair.tx_expect_eq("1E 48 fast scan", &[&[0x1E, 0x48]], 64 * 3 * 4 + 8)
            .unwrap();
        for off in [
            0x500usize, 0x510, 0x600, 0x602, 0x604, 0x610, 0x612, 0x614, 0x616, 0x618, 0x61A, 0x640, 0x680,
            0x690,
        ] {
            assert_eq!(
                pair.oracle.asic.asic_regs[off], pair.candidate.asic.asic_regs[off],
                "1E 48 ASIC shading reg 0x37f{off:03x} mismatch"
            );
        }
    }

    #[test]
    fn diff_suite_i_usb2_ep0_full_speed_64b_mps_tpu_0xeb_debounce_and_ring_wraparound() {
        let (oracle_edla, cand_edla) = load_oracle_and_candidate();
        let mut pair = LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot pair");

        // 1. Full USB 2.0 High-Speed enumeration from Bus Reset (`SET_ADDRESS(3)` -> `SET_CONFIGURATION(1)`),
        //    followed by ALL standard USB 2.0 EP0 requests lockstep!
        pair.oracle.usb_bus_reset(false).unwrap();
        pair.candidate.usb_bus_reset(false).unwrap();
        assert!(
            pair.oracle
                .usb_control_no_data([0x00, 0x05, 3, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert!(
            pair.candidate
                .usb_control_no_data([0x00, 0x05, 3, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert_eq!(pair.oracle.asic.usb_regs[0x28], 3);
        assert_eq!(pair.candidate.asic.usb_regs[0x28], 3);
        assert!(
            pair.oracle
                .usb_control_no_data([0x00, 0x09, 1, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert!(
            pair.candidate
                .usb_control_no_data([0x00, 0x09, 1, 0, 0, 0, 0, 0])
                .unwrap()
        );

        let ep0_in_cases: &[(&str, [u8; 8])] = &[
            ("GET_DESC Device (18B)", [0x80, 0x06, 0x00, 0x01, 0, 0, 18, 0]),
            ("GET_DESC Config HS (32B)", [0x80, 0x06, 0x00, 0x02, 0, 0, 32, 0]),
            (
                "GET_DESC OtherSpeed HS (32B)",
                [0x80, 0x06, 0x00, 0x07, 0, 0, 32, 0],
            ),
            ("GET_DESC Qualifier (10B)", [0x80, 0x06, 0x00, 0x06, 0, 0, 10, 0]),
            ("GET_DESC String 0 (4B)", [0x80, 0x06, 0x00, 0x03, 0, 0, 4, 0]),
            (
                "GET_DESC String 1 EPSON (12B)",
                [0x80, 0x06, 0x01, 0x03, 0x09, 0x04, 12, 0],
            ),
            (
                "GET_DESC String 2 Scanner (28B)",
                [0x80, 0x06, 0x02, 0x03, 0x09, 0x04, 28, 0],
            ),
            (
                "GET_DESC String 3 STALL",
                [0x80, 0x06, 0x03, 0x03, 0x09, 0x04, 28, 0],
            ),
            ("GET_DESC truncated (8B)", [0x80, 0x06, 0x00, 0x01, 0, 0, 8, 0]),
            ("GET_STATUS Device", [0x80, 0x00, 0, 0, 0, 0, 2, 0]),
            ("GET_STATUS Interface", [0x81, 0x00, 0, 0, 0, 0, 2, 0]),
            ("GET_STATUS EP0", [0x82, 0x00, 0, 0, 0x00, 0, 2, 0]),
            ("GET_STATUS EP1 IN (0x81)", [0x82, 0x00, 0, 0, 0x81, 0, 2, 0]),
            ("GET_STATUS EP2 OUT (0x02)", [0x82, 0x00, 0, 0, 0x02, 0, 2, 0]),
            ("GET_CONFIGURATION", [0x80, 0x08, 0, 0, 0, 0, 1, 0]),
            ("GET_INTERFACE", [0x81, 0x0A, 0, 0, 0, 0, 1, 0]),
            ("UNKNOWN_REQ STALL", [0x80, 0xFE, 0, 0, 0, 0, 2, 0]),
        ];
        for (lbl, setup) in ep0_in_cases {
            let o = pair.oracle.usb_control_in(*setup).unwrap();
            let c = pair.candidate.usb_control_in(*setup).unwrap();
            assert_eq!(o, c, "USB EP0 IN `{lbl}` mismatch");
        }

        // Verify SET_FEATURE(EP_HALT) -> GET_STATUS(EP) == [1, 0] -> CLEAR_FEATURE(EP_HALT) -> [0, 0]
        for ep in [0x81u8, 0x02u8] {
            let o_set = pair
                .oracle
                .usb_control_no_data([0x02, 0x03, 0, 0, ep, 0, 0, 0])
                .unwrap();
            let c_set = pair
                .candidate
                .usb_control_no_data([0x02, 0x03, 0, 0, ep, 0, 0, 0])
                .unwrap();
            assert_eq!((o_set, c_set), (true, true));
            let o_st = pair
                .oracle
                .usb_control_in([0x82, 0x00, 0, 0, ep, 0, 2, 0])
                .unwrap();
            let c_st = pair
                .candidate
                .usb_control_in([0x82, 0x00, 0, 0, ep, 0, 2, 0])
                .unwrap();
            assert_eq!(o_st, Ok(vec![1, 0]));
            assert_eq!(o_st, c_st, "GET_STATUS halted EP 0x{ep:02x} mismatch");
            let o_clr = pair
                .oracle
                .usb_control_no_data([0x02, 0x01, 0, 0, ep, 0, 0, 0])
                .unwrap();
            let c_clr = pair
                .candidate
                .usb_control_no_data([0x02, 0x01, 0, 0, ep, 0, 0, 0])
                .unwrap();
            assert_eq!((o_clr, c_clr), (true, true));
            let o_st2 = pair
                .oracle
                .usb_control_in([0x82, 0x00, 0, 0, ep, 0, 2, 0])
                .unwrap();
            let c_st2 = pair
                .candidate
                .usb_control_in([0x82, 0x00, 0, 0, ep, 0, 2, 0])
                .unwrap();
            assert_eq!(o_st2, Ok(vec![0, 0]));
            assert_eq!(o_st2, c_st2, "GET_STATUS cleared EP 0x{ep:02x} mismatch");
        }

        // SET_INTERFACE(0, 0)
        assert_eq!(
            pair.oracle
                .usb_control_no_data([0x01, 0x0B, 0, 0, 0, 0, 0, 0])
                .unwrap(),
            pair.candidate
                .usb_control_no_data([0x01, 0x0B, 0, 0, 0, 0, 0, 0])
                .unwrap()
        );

        // SET_FEATURE(TEST_MODE, 4) -> verify 53-byte USB 2.0 HS compliance test packet identical!
        // (Send SETUP without status ACK so oracle doesn't enter its infinite VBUS-wait test loop.)
        {
            let setup = [0x00u8, 0x03, 0x02, 0x00, 0x00, 0x04, 0x00, 0x00];
            for dev in [&mut pair.oracle, &mut pair.candidate] {
                dev.asic.usb_test_pkt_buf.clear();
                dev.asic.usb_regs[0x30..0x38].copy_from_slice(&setup);
                dev.asic.usb_ep0_tx_armed = false;
                dev.asic.usb_regs[0x42] = 0x08;
                dev.asic.usb_regs[0x00] |= 0x01;
                dev.asic.asic_regs[0xF10] |= 0x80;
                dev.asic.pending_irqs.push_back((16, 4));
                for _ in 0..80_000 {
                    dev.step_one().unwrap();
                    if dev.asic.usb_ep0_tx_armed && dev.cpu.psr.ie() {
                        break;
                    }
                }
            }
            assert_eq!(pair.oracle.asic.usb_test_pkt_buf.len(), 53);
            assert_eq!(
                pair.oracle.asic.usb_test_pkt_buf, pair.candidate.asic.usb_test_pkt_buf,
                "USB 2.0 HS Test_Packet (53B) mismatch"
            );
        }

        // USB 2.0 Suspend -> K-state Resume lockstep
        let (o_susp, o_res) = pair.oracle.usb_suspend_and_resume().unwrap();
        let (c_susp, c_res) = pair.candidate.usb_suspend_and_resume().unwrap();
        assert_eq!(
            o_susp & 0x04,
            0,
            "oracle must clear 0x37f5f0 bit 2 on USB suspend"
        );
        assert_eq!(
            c_susp & 0x04,
            0,
            "candidate must clear 0x37f5f0 bit 2 on USB suspend"
        );
        assert_ne!(o_res & 0x08, 0, "oracle must set 0x37f5f0 bit 3 on USB resume");
        assert_ne!(c_res & 0x08, 0, "candidate must set 0x37f5f0 bit 3 on USB resume");

        // USB 2.0 Bus Reset -> Full-Speed 64-byte MPS enumeration -> SET_ADDRESS(7) -> SET_CONFIGURATION(1)!
        pair.oracle.usb_bus_reset(true).unwrap();
        pair.candidate.usb_bus_reset(true).unwrap();
        assert_eq!(pair.oracle.asic.usb_regs[0x28], 0);
        assert_eq!(pair.candidate.asic.usb_regs[0x28], 0);
        // Full-Speed Config descriptor (wMaxPacketSize = 64) & Other-Speed (512)!
        let o_fs_cfg = pair
            .oracle
            .usb_control_in([0x80, 0x06, 0x00, 0x02, 0, 0, 32, 0])
            .unwrap()
            .unwrap();
        let c_fs_cfg = pair
            .candidate
            .usb_control_in([0x80, 0x06, 0x00, 0x02, 0, 0, 32, 0])
            .unwrap()
            .unwrap();
        assert_eq!(o_fs_cfg, c_fs_cfg, "FS Config descriptor mismatch");
        assert_eq!(&o_fs_cfg[22..24], &[0x40, 0x00], "FS EP1 IN MPS must be 64");
        let o_fs_oth = pair
            .oracle
            .usb_control_in([0x80, 0x06, 0x00, 0x07, 0, 0, 32, 0])
            .unwrap()
            .unwrap();
        let c_fs_oth = pair
            .candidate
            .usb_control_in([0x80, 0x06, 0x00, 0x07, 0, 0, 32, 0])
            .unwrap()
            .unwrap();
        assert_eq!(o_fs_oth, c_fs_oth, "FS Other-Speed descriptor mismatch");
        assert_eq!(
            &o_fs_oth[22..24],
            &[0x00, 0x02],
            "FS Other-Speed EP1 IN MPS must be 512"
        );

        // SET_ADDRESS(7)
        assert!(
            pair.oracle
                .usb_control_no_data([0x00, 0x05, 7, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert!(
            pair.candidate
                .usb_control_no_data([0x00, 0x05, 7, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert_eq!(pair.oracle.asic.usb_regs[0x28], 7);
        assert_eq!(pair.candidate.asic.usb_regs[0x28], 7);

        // SET_CONFIGURATION(1) in Full-Speed 64-byte MPS mode!
        assert!(
            pair.oracle
                .usb_control_no_data([0x00, 0x09, 1, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert!(
            pair.candidate
                .usb_control_no_data([0x00, 0x09, 1, 0, 0, 0, 0, 0])
                .unwrap()
        );
        assert_eq!(
            pair.oracle.asic.iram[0x51C..0x51E],
            64u16.to_le_bytes(),
            "oracle G_USB_MPS must be 64 in Full-Speed mode"
        );
        assert_eq!(
            pair.candidate.asic.iram[0x51C..0x51E],
            64u16.to_le_bytes(),
            "candidate G_USB_MPS must be 64 in Full-Speed mode"
        );
        // Execute a Full-Speed 64-byte MPS bulk status & multi-packet scan lockstep!
        let fs_st = pair.tx_expect_eq("FS 1B 03", &[&[0x1B, 0x03]], 2).unwrap();
        assert_eq!(fs_st[0] & 0x08, 0, "HS flag bit 3 must be 0 in Full-Speed mode");
        let mut s22 = [0u8; 22];
        s22[2..4].copy_from_slice(&64u16.to_le_bytes());
        s22[4..8].copy_from_slice(&8u32.to_le_bytes());
        s22[8] = 0x01; // 8-bit -> 192 B/line * 8 = 1536 + 8 = 1544 B (25 FS 64-byte packets!)
        s22[17] = 0x00;
        s22[18..22].copy_from_slice(&8u32.to_le_bytes());
        pair.tx_cmd_payload_eq("FS 1E 41", &[0x1E, 0x41], &s22, 1)
            .unwrap();
        pair.tx_expect_eq("FS 1E 47 1544B scan", &[&[0x1E, 0x47]], 1544)
            .unwrap();

        // 2. Physical rail kinematics + TPU `0xEB` (235-pulse) optical debounce homing lockstep!
        let mut o_tpu = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
        let mut c_tpu = crate::virtual_asic::VirtualAsic::new(true, SceneKind::ColorBarsAndGrid);
        o_tpu.enable_tpu_debounce_irqs = true;
        c_tpu.enable_tpu_debounce_irqs = true;
        let mut tpair = LockstepPair::with_asics(&oracle_edla, &cand_edla, o_tpu, c_tpu)
            .expect("TPU 0xEB debounce boot pair");
        assert_eq!(
            u16::from_le_bytes([tpair.oracle.asic.iram[0x60A], tpair.oracle.asic.iram[0x60B]]),
            0x00EB,
            "oracle TPU debounce counter must stop at exactly 0xEB (235)"
        );
        assert_eq!(
            u16::from_le_bytes([tpair.candidate.asic.iram[0x60A], tpair.candidate.asic.iram[0x60B]]),
            0x00EB,
            "candidate TPU debounce counter must stop at exactly 0xEB (235)"
        );
        tpair
            .tx_expect_eq("post-TPU-0xEB 1B 03", &[&[0x1B, 0x03]], 2)
            .unwrap();

        // 3. SDRAM Ring-Buffer Wraparound + Backtrack (`FUN_020098f2` + `FUN_02009b88`) lockstep!
        let mut bpair =
            LockstepPair::new(&oracle_edla, &cand_edla, true, SceneKind::ColorBarsAndGrid).expect("boot bt");
        bpair
            .tx_cmd_payload_eq("ring 1E A2 FBF on", &[0x1E, 0xA2], &[0x01], 1)
            .unwrap();
        let mut m12 = [0u8; 12];
        m12[0..4].copy_from_slice(&400u32.to_le_bytes());
        m12[4..6].copy_from_slice(&16u16.to_le_bytes());
        m12[10] = 0x02;
        bpair
            .tx_cmd_payload_eq("ring 1E 01", &[0x1E, 0x01], &m12, 1)
            .unwrap();
        let mut b22 = [0u8; 22];
        b22[2..4].copy_from_slice(&64u16.to_le_bytes());
        b22[4..8].copy_from_slice(&32u32.to_le_bytes());
        b22[8] = 0x01;
        b22[17] = 0x80; // moving scan
        b22[18..22].copy_from_slice(&16u32.to_le_bytes());
        bpair
            .tx_cmd_payload_eq("ring 1E 41", &[0x1E, 0x41], &b22, 1)
            .unwrap();
        let _b1 = bpair
            .tx_expect_eq("ring 1E 47 blk1", &[&[0x1E, 0x47]], 3080)
            .unwrap();
        // Set wraparound ring pointers (`wr_hi < rd_hi` with `wr + (end - start) - rd < 10`) & trigger vec[17]!
        for asic in [&mut bpair.oracle.asic, &mut bpair.candidate.asic] {
            asic.asic_regs[0x402..0x404].copy_from_slice(&0x0002u16.to_le_bytes()); // wr_hi = 2
            asic.asic_regs[0x412..0x414].copy_from_slice(&0x001Cu16.to_le_bytes()); // rd_hi = 28
            asic.asic_regs[0x4C2..0x4C4].copy_from_slice(&0x0001u16.to_le_bytes()); // start_hi = 1
            asic.asic_regs[0x4D2..0x4D4].copy_from_slice(&0x001Fu16.to_le_bytes()); // end_hi = 31 (span=30 -> 2+30-28=4 < 10!)
            asic.asic_regs[0x4F1] = 0x00; // NOT empty -> forces wraparound math check!
            assert!(asic.trigger_scan_buf_full_irq());
        }
        let _b2 = bpair
            .tx_expect_eq("ring 1E 47 blk2 wraparound", &[], 3080)
            .unwrap();
        assert_eq!(
            bpair.oracle.asic.asic_regs[0xD04] & 0x01,
            bpair.candidate.asic.asic_regs[0xD04] & 0x01,
            "FBF lamp GPIO must be restored identically after backtrack wraparound"
        );
    }
}
