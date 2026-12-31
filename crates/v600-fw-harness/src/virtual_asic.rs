//! Cycle-aware virtual GT-X820 (Epson Perfection V600 Photo) SoC and ASIC bus
//! model implementing the S1C33 PE Core memory map:
//!
//! - `0x0000_0000..0x0000_3FFF`: 16 KiB Internal SRAM (globals, relocated ISRs @ `0x700`, stack)
//! - `0x0004_0000..0x0004_8FFF`: S1C33 Internal Peripherals (ITC `+0x260..0x267`, BCU)
//! - `0x0031_0000..0x0031_00FF`: Epson USB 2.0 Device Controller (Bulk IN/OUT PIO & DMA)
//! - `0x0037_F000..0x0037_FFFF`: GT-X820 Scanner ASIC MMIO (DMA, 93Cxx EEPROM, AFE/TG, Motor,
//!   Lamp/PWM, Scan/Shading engine, Timers, ASIC IRQ controller)
//! - `0x0038_0000..0x0038_FFFF`: 64 KiB Hardware Gamma LUT RAM (Bank 0 & Bank 1)
//! - `0x0200_0000..0x021F_FFFF`: 2 MiB External SDRAM (firmware @ `0x0200_0000`, motor ramp
//!   @ `0x0201_0000`, shading LUT @ `0x0201_1000`, user gamma @ `0x021F_FC00`)

use std::collections::{BTreeMap, VecDeque};

use s1c33::cpu::Bus;
use v600_harness::types::SceneKind;

/// Direction of an observed MMIO bus transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MmioOp {
    Read,
    Write,
}

/// Recorded hardware MMIO transaction for strict differential verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MmioEvent {
    pub cycle: u64,
    pub pc: u32,
    pub op: MmioOp,
    pub width: u8, // 1, 2, or 4
    pub addr: u32,
    pub val: u32,
}

/// Bit-banged 93C56/93C66 Microwire serial EEPROM connected to `0x0037_F0D0..F0D1`.
///
/// Pinout verified in `esfwA1.bin` (`0x02005f3e` read, `0x02005fbc` write):
/// - `0x0037_F0D0`: bit 5 = CS, bit 1 = DI, bit 0 = SK (rising-edge clock)
/// - `0x0037_F0D1`: bit 0 = DO (data out to MCU)
#[derive(Debug, Clone)]
pub struct MicrowireEeprom {
    pub words: [u16; 128],
    prev_cs: bool,
    prev_sk: bool,
    rx_bits: u32,
    rx_count: u8,
    tx_shift: u16,
    tx_bits_left: u8,
    write_addr: Option<u8>,
    do_pin: bool,
}

impl Default for MicrowireEeprom {
    fn default() -> Self {
        Self::new_default_v600()
    }
}

impl MicrowireEeprom {
    pub fn new_default_v600() -> Self {
        let mut words = [0xFFFFu16; 128];
        // Words 0x32..=0x3F: 7 x u32 LE factory CCD color line-spacing table (`1E 97`), nominal 4000.
        for i in 0..7usize {
            let base = 0x32 + i * 2;
            words[base] = 4000u16;
            words[base + 1] = 0u16;
        }
        Self {
            words,
            prev_cs: false,
            prev_sk: false,
            rx_bits: 0,
            rx_count: 0,
            tx_shift: 0,
            tx_bits_left: 0,
            write_addr: None,
            do_pin: true,
        }
    }

    pub fn write_ctrl(&mut self, val: u8) {
        let cs = (val & 0x20) != 0;
        let di = (val & 0x02) != 0;
        let sk = (val & 0x01) != 0;

        if !cs {
            self.prev_cs = false;
            self.prev_sk = sk;
            self.rx_bits = 0;
            self.rx_count = 0;
            self.tx_bits_left = 0;
            self.write_addr = None;
            self.do_pin = true;
            return;
        }

        let rising_edge = sk && !self.prev_sk;
        self.prev_cs = cs;
        self.prev_sk = sk;

        if !rising_edge {
            return;
        }

        if self.tx_bits_left > 0 {
            self.do_pin = (self.tx_shift & 0x8000) != 0;
            self.tx_shift <<= 1;
            self.tx_bits_left -= 1;
            return;
        }

        if let Some(addr) = self.write_addr {
            self.rx_bits = (self.rx_bits << 1) | u32::from(di);
            self.rx_count += 1;
            if self.rx_count == 16 {
                self.words[usize::from(addr & 0x7F)] = self.rx_bits as u16;
                self.write_addr = None;
                self.rx_bits = 0;
                self.rx_count = 0;
                self.do_pin = true;
            }
            return;
        }

        // Wait for start bit (1), then opcode (2 bits) + address (6 bits) = 9 bits total.
        if self.rx_count == 0 && !di {
            return;
        }
        self.rx_bits = (self.rx_bits << 1) | u32::from(di);
        self.rx_count += 1;

        if self.rx_count == 9 {
            let op = (self.rx_bits >> 6) & 0x3;
            let addr = (self.rx_bits & 0x3F) as u8;
            self.rx_bits = 0;
            self.rx_count = 0;
            match op {
                0b10 => {
                    // READ: shift out 16 bits MSB-first on subsequent SK rising edges.
                    self.tx_shift = self.words[usize::from(addr)];
                    self.tx_bits_left = 16;
                    self.do_pin = false; // dummy 0 bit before D15
                }
                0b01 => {
                    // WRITE: collect next 16 bits.
                    self.write_addr = Some(addr);
                }
                _ => {}
            }
        }
    }

    pub fn read_status(&self) -> u8 {
        u8::from(self.do_pin)
    }
}

/// Pending hardware DMA / scan transfer tracked by `VirtualAsic`.
#[derive(Debug, Clone)]
pub struct PendingScanDma {
    pub total_bytes_left: u32,
    pub block_payload_bytes: u32,
    pub line_idx: u32,
}

/// Cycle-aware virtual GT-X820 SoC bus & ASIC peripheral model.
pub struct VirtualAsic {
    pub iram: Vec<u8>,       // 16 KiB @ 0x0000_0000
    pub s1c33_io: Vec<u8>,   // 36 KiB @ 0x0004_0000 (covers +0x260 ITC and +0x8134 BCU)
    pub usb_regs: [u8; 256], // 256 B  @ 0x0031_0000
    pub asic_regs: Vec<u8>,  // 4 KiB  @ 0x0037_F000
    pub gamma_ram: Vec<u8>,  // 64 KiB @ 0x0038_0000
    pub sdram: Vec<u8>,      // 2 MiB  @ 0x0200_0000

    // Internal peripheral sub-models
    pub eeprom: MicrowireEeprom,
    pub afe_tg_regs: BTreeMap<u8, u16>,
    pub afe_bank: u8,
    pub afe_tg_banks: BTreeMap<(u8, u8), u16>,
    pub scene: SceneKind,
    pub tpu_attached: bool,
    pub lamp_scale_pct: u16,

    // USB host <-> device bulk & EP0 control queues
    pub usb_out_queue: VecDeque<u8>, // Host -> Device (Bulk OUT)
    pub usb_in_queue: VecDeque<u8>,  // Device -> Host (Bulk IN)
    pub usb_out_pkt_left: usize,
    pub usb_ep0_in_buf: Vec<u8>,
    pub usb_ep0_tx_armed: bool,
    pub usb_ep0_tx_short: bool,
    pub usb_ep0_stalled: bool,
    pub usb_test_pkt_buf: Vec<u8>,

    // Motor, physical rail kinematics & scan engine simulation state
    pub fbf_at_home: bool,
    pub tpu_at_home: bool,
    pub fbf_rail_pos: i32,
    pub tpu_rail_pos: i32,
    pub enable_tpu_debounce_irqs: bool,
    pub tpu_debounce_pulses_left: u16,
    pub motor_busy_ticks: u32,
    pub timer1_ticks: u32,
    pub scan_dma_active: bool,
    pub scan_block_delay: u32,
    pub scan_line_counter: u32,
    pub scan_lines_emitted: usize,
    pub pending_out_dma: Option<(u32, usize, bool)>,
    pub delay_timer: u16,
    pub pending_irqs: VecDeque<(u8, u8)>, // (vec_no, level)

    // Instrumentation & differential trace recording
    pub record_mmio: bool,
    pub mmio_trace: Vec<MmioEvent>,
    /// Incremented whenever firmware polls USB Bulk OUT status (`0x0031_000A`)
    /// with no packet pending and hardware quiescent (firmware-agnostic idle detector).
    pub usb_idle_polls: u64,
    /// Incremented on every read of `USB_BASE + 0x0A` when no packet is pending.
    pub usb_out_status_reads: u64,
    /// Total count of writes to ASIC MMIO (`0x0037_F000..0x0038_0000`).
    pub total_asic_writes: u64,
    /// Optional fault injection & physical input flags for exhaustive firmware branch testing.
    pub inject_fbf_home_stuck: bool,
    pub inject_fbf_home_missing: bool,
    pub inject_tpu_home_stuck: bool,
    pub inject_tpu_home_missing: bool,
    pub inject_afe_spi_fail: bool,
    pub inject_dead_lamp: bool,
    /// Active-low 4-bit front-panel button mask (`0x0F` = no button pressed).
    /// Bit 3 = button 1 (`0x37fd09` bit 1), bits 2..0 = buttons 2..4 (`0x37fd01` bits 2..0).
    pub front_buttons: u8,
}

impl VirtualAsic {
    pub fn new(tpu_attached: bool, scene: SceneKind) -> Self {
        let mut asic = Self {
            iram: vec![0u8; 0x4000],
            s1c33_io: vec![0u8; 0x9000],
            usb_regs: [0u8; 256],
            asic_regs: vec![0u8; 0x1000],
            gamma_ram: vec![0u8; 0x1_0000],
            sdram: vec![0xFFu8; 0x20_0000],
            eeprom: MicrowireEeprom::new_default_v600(),
            afe_tg_regs: BTreeMap::new(),
            afe_bank: 0,
            afe_tg_banks: BTreeMap::new(),
            scene,
            tpu_attached,
            lamp_scale_pct: 100,
            usb_out_queue: VecDeque::new(),
            usb_in_queue: VecDeque::new(),
            usb_out_pkt_left: 0,
            usb_ep0_in_buf: Vec::new(),
            usb_ep0_tx_armed: false,
            usb_ep0_tx_short: false,
            usb_ep0_stalled: false,
            usb_test_pkt_buf: Vec::new(),
            fbf_at_home: true,
            tpu_at_home: true,
            fbf_rail_pos: 0,
            tpu_rail_pos: 0,
            enable_tpu_debounce_irqs: false,
            tpu_debounce_pulses_left: 0,
            motor_busy_ticks: 0,
            timer1_ticks: 0,
            scan_dma_active: false,
            scan_block_delay: 0,
            scan_line_counter: 0,
            scan_lines_emitted: 0,
            pending_out_dma: None,
            delay_timer: 0,
            pending_irqs: VecDeque::new(),
            record_mmio: false,
            mmio_trace: Vec::new(),
            usb_idle_polls: 0,
            usb_out_status_reads: 0,
            total_asic_writes: 0,
            inject_fbf_home_stuck: false,
            inject_fbf_home_missing: false,
            inject_tpu_home_stuck: false,
            inject_tpu_home_missing: false,
            inject_afe_spi_fail: false,
            inject_dead_lamp: false,
            front_buttons: 0x0F,
        };

        // USB 2.0 High-Speed connected state (as left by on-chip Boot ROM):
        // +0x23 bit 0 = USB link active (1)
        // +0x24 bit 7 = VBUS present (1), bit 6 = 0 (High-Speed 512B MPS)
        // +0x09 bit 5 (0x20) = Bulk IN FIFO ready/empty
        // +0x28 = USB device address = 1, +0x50 = EP1 IN (0x81), +0x58 = EP2 OUT (0x02)
        asic.usb_regs[0x23] = 0x01;
        asic.usb_regs[0x24] = 0x80;
        asic.usb_regs[0x09] = 0x20;
        asic.usb_regs[0x28] = 0x01;
        asic.usb_regs[0x50] = 0x81;
        asic.usb_regs[0x58] = 0x02;
        // Home sensors active at boot:
        // 0x0037_F822 bit 3 = FBF home sensor (1 = at home)
        // 0x0037_F722 bit 3 = TPU home sensor (1 = at home)
        asic.asic_regs[0x822] = 0x08;
        asic.asic_regs[0x722] = 0x08;
        // 0x0037_FD01 / FD09 = front-panel buttons idle (0x0F = no button pressed)
        asic.asic_regs[0xD01] = 0x0F;
        asic.asic_regs[0xD09] = 0x0F;
        // 0x0037_F4F1 bit 0 = scan buffer empty/ready
        asic.asic_regs[0x4F1] = 0x01;

        asic
    }

    /// Switch USB 2.0 speed between High-Speed (512B MPS) and Full-Speed (64B MPS).
    pub fn set_usb_full_speed(&mut self, full_speed: bool) {
        if full_speed {
            self.usb_regs[0x24] |= 0x40;
        } else {
            self.usb_regs[0x24] &= !0x40;
        }
    }

    /// Load a raw 64 KiB S1C33 firmware payload at `0x0200_0000`.
    pub fn load_firmware_sram(&mut self, payload_64k: &[u8]) {
        assert!(
            payload_64k.len() <= 0x10000,
            "firmware exceeds 64 KiB SRAM window"
        );
        self.sdram[..0x10000].fill(0xFF);
        self.sdram[..payload_64k.len()].copy_from_slice(payload_64k);
    }

    /// Load an `EDLA`-wrapped `esfwA1.bin` file (skipping the 256-byte header).
    pub fn load_edla_firmware(&mut self, edla_bytes: &[u8]) {
        assert!(edla_bytes.len() >= 0x10100, "EDLA firmware too short");
        assert_eq!(&edla_bytes[0..4], b"EDLA", "missing EDLA header");
        self.load_firmware_sram(&edla_bytes[0x100..0x10100]);
    }

    /// Enqueue host Bulk OUT bytes for the firmware to receive.
    pub fn host_push_usb_out(&mut self, data: &[u8]) {
        self.usb_out_queue.extend(data);
        self.refresh_usb_out_packet();
    }

    /// Drain bytes sent by the firmware over USB Bulk IN.
    pub fn host_drain_usb_in(&mut self, dst: &mut [u8]) -> usize {
        let n = dst.len().min(self.usb_in_queue.len());
        for slot in dst.iter_mut().take(n) {
            *slot = self.usb_in_queue.pop_front().unwrap();
        }
        n
    }

    fn refresh_usb_out_packet(&mut self) {
        if self.usb_out_pkt_left == 0 && !self.usb_out_queue.is_empty() {
            let mps = if (self.usb_regs[0x24] & 0x40) == 0 {
                512
            } else {
                64
            };
            let pkt = self.usb_out_queue.len().min(mps);
            self.usb_out_pkt_left = pkt;
            self.usb_regs[0x5C] = (pkt >> 8) as u8;
            self.usb_regs[0x5D] = (pkt & 0xFF) as u8;
            // Set +0x0A bit 4 (packet received) and bit 2 (ready)
            self.usb_regs[0x0A] |= 0x14;
        }
    }

    fn record(&mut self, cycle: u64, pc: u32, op: MmioOp, width: u8, addr: u32, val: u32) {
        if self.record_mmio {
            self.mmio_trace.push(MmioEvent {
                cycle,
                pc,
                op,
                width,
                addr,
                val,
            });
        }
    }

    /// Advance hardware state machines (motor completion, scan DMA block delivery, timers).
    pub fn tick_hardware(&mut self) {
        self.refresh_usb_out_packet();

        // Advance Timer 1 (`0x37fe10` -> vec 19 `0x37ff14 |= 2`)
        if self.timer1_ticks > 0 {
            self.timer1_ticks -= 1;
            if self.timer1_ticks == 0 {
                self.asic_regs[0xF14] |= 0x02;
                self.pending_irqs.push_back((19, 2));
            }
        }

        // Fire TPU optical home-sensor debounce IRQ pulses (`vec[19]`, `0x37ff13 |= 0x08`)
        // one pulse per acknowledged ISR when firmware arms `0x37ff04 |= 0xC0` during reverse TPU homing.
        if self.tpu_debounce_pulses_left > 0 && (self.asic_regs[0xF04] & 0xC0) != 0 {
            if (self.asic_regs[0x820] & 0x01) == 0 {
                // Firmware already stopped motor at 0xEB debounce threshold!
                self.tpu_debounce_pulses_left = 0;
            } else {
                // Hold motor running until firmware clears bit 0 at pulse 0xEB (or pulses exhaust)
                if self.motor_busy_ticks < 2 {
                    self.motor_busy_ticks = 4;
                }
                if (self.asic_regs[0xF13] & 0x08) == 0 && self.pending_irqs.is_empty() {
                    self.tpu_at_home = true;
                    self.tpu_rail_pos = 0;
                    self.asic_regs[0xF13] |= 0x08;
                    self.pending_irqs.push_back((19, 2));
                    self.tpu_debounce_pulses_left -= 1;
                }
            }
        }

        // Advance stepper motor move completion (`0x37f820 |= 1` -> vec 18 `0x37ff12 |= 1`)
        if self.motor_busy_ticks > 0 {
            self.motor_busy_ticks -= 1;
            if self.motor_busy_ticks == 0 {
                let steps = self.asic_u32(0x804);
                // Bit 2 (0x04) of 0x37f820: 1 = forward (away from home), 0 = reverse (toward home)
                let dir_rev = (self.asic_regs[0x820] & 0x04) == 0;
                let sel_reg = self.asic_regs[0x841];
                let sel_fbf = (sel_reg & 0x02) != 0;
                let sel_tpu = (sel_reg & 0x04) != 0;
                let cur_pos = self.asic_u32(0x844);
                let new_pos = if dir_rev {
                    cur_pos.saturating_sub(steps)
                } else {
                    cur_pos.wrapping_add(steps)
                };
                self.asic_regs[0x844..0x848].copy_from_slice(&new_pos.to_le_bytes());
                // Physical rail kinematics: track signed step position for FBF & TPU independently
                if steps > 0 {
                    let s = steps.min(i32::MAX as u32) as i32;
                    if sel_fbf || !sel_tpu {
                        if dir_rev {
                            self.fbf_rail_pos = (self.fbf_rail_pos - s).max(0);
                        } else {
                            self.fbf_rail_pos = self.fbf_rail_pos.saturating_add(s);
                        }
                        self.fbf_at_home = self.fbf_rail_pos <= 16;
                    }
                    if sel_tpu || !sel_fbf {
                        if dir_rev {
                            self.tpu_rail_pos = (self.tpu_rail_pos - s).max(0);
                        } else {
                            self.tpu_rail_pos = self.tpu_rail_pos.saturating_add(s);
                        }
                        self.tpu_at_home = self.tpu_rail_pos <= 16;
                    }
                }
                self.asic_regs[0x834..0x838].copy_from_slice(&0u32.to_le_bytes());
                self.asic_regs[0x820] &= !0x01;
                if (self.asic_regs[0xF02] & 0x03) != 0 {
                    // Stage 2: fire motor-complete IRQ (vec 18 -> FUN_02008faa -> FUN_02008fbe -> Timer 1 -> 0x0200900c)
                    self.asic_regs[0xF12] |= 0x01;
                    self.pending_irqs.push_back((18, 3));
                } else {
                    // Direct non-IRQ move (e.g., scan or sync)
                    self.asic_regs[0x826] = 0;
                    self.asic_regs[0x827] = 0;
                }
            }
        }

        // Complete pending Bulk OUT -> Memory DMA as soon as host supplies the payload bytes
        if let Some((base_addr, len, gamma_sel)) = self.pending_out_dma
            && self.usb_out_queue.len() >= len
        {
            self.pending_out_dma = None;
            self.complete_out_dma(base_addr, len, gamma_sel);
        }

        // Deliver pending scan DMA block after a short realistic delay so the previous
        // block's ISR (`FUN_0200ced0` -> `reti`) always completes first.
        if self.scan_block_delay > 0 {
            self.scan_block_delay -= 1;
            if self.scan_block_delay == 0 {
                self.emit_scan_block_dma();
            }
        }
    }

    /// Set or release a front-panel push button (`Some(1..=4)` pressed, `None` idle).
    pub fn set_front_button(&mut self, btn: Option<u8>) {
        self.front_buttons = match btn {
            Some(1) => 0x07, // bit 3 low
            Some(2) => 0x0B, // bit 2 low
            Some(3) => 0x0D, // bit 1 low
            Some(4) => 0x0E, // bit 0 low
            _ => 0x0F,
        };
    }

    /// Fire one periodic Timer 0 interrupt (`vec[19]`, `0x37ff14 |= 0x01`) if Timer 0 is enabled.
    pub fn trigger_timer0_tick(&mut self) -> bool {
        if (self.asic_regs[0xE21] & 0x01) != 0 && (self.asic_regs[0xF06] & 0x03) != 0 {
            self.asic_regs[0xF14] |= 0x01;
            self.pending_irqs.push_back((19, 2));
            true
        } else {
            false
        }
    }

    /// Fire one scan-buffer-full backtrack interrupt (`vec[17]`, `0x37ff11 |= 0x01`) if enabled.
    pub fn trigger_scan_buf_full_irq(&mut self) -> bool {
        if (self.asic_regs[0xF01] & 0x01) != 0 {
            self.asic_regs[0xF11] |= 0x01;
            self.pending_irqs.push_back((17, 3));
            true
        } else {
            false
        }
    }

    /// Pop next pending hardware interrupt if any.
    pub fn pop_irq(&mut self) -> Option<(u8, u8)> {
        self.pending_irqs.pop_front()
    }

    pub fn asic_u16(&self, off: usize) -> u16 {
        u16::from_le_bytes([self.asic_regs[off], self.asic_regs[off + 1]])
    }

    fn asic_u32(&self, off: usize) -> u32 {
        u32::from_le_bytes([
            self.asic_regs[off],
            self.asic_regs[off + 1],
            self.asic_regs[off + 2],
            self.asic_regs[off + 3],
        ])
    }

    fn read_mem_addr_byte(&self, addr: u32, gamma_sel: bool) -> u8 {
        if gamma_sel || (0x0038_0000..0x0039_0000).contains(&addr) {
            let off = (addr & 0xFFFF) as usize;
            self.gamma_ram[off]
        } else if (0x0200_0000..0x0220_0000).contains(&addr) {
            self.sdram[(addr - 0x0200_0000) as usize]
        } else if (0x0000_0000..0x0000_4000).contains(&addr) {
            self.iram[addr as usize]
        } else {
            0
        }
    }

    fn write_mem_addr_byte(&mut self, addr: u32, val: u8, gamma_sel: bool) {
        if gamma_sel || (0x0038_0000..0x0039_0000).contains(&addr) {
            let off = (addr & 0xFFFF) as usize;
            self.gamma_ram[off] = val;
        } else if (0x0200_0000..0x0220_0000).contains(&addr) {
            self.sdram[(addr - 0x0200_0000) as usize] = val;
        } else if (0x0000_0000..0x0000_4000).contains(&addr) {
            self.iram[addr as usize] = val;
        }
    }

    fn trigger_asic_dma(&mut self) {
        let ctrl = self.asic_regs[0x100];
        let dir = ctrl & 0x60;
        let gamma_sel = (ctrl & 0x80) != 0;
        let len = self.asic_u32(0x104) as usize;
        let base_addr = self.asic_u32(0x108);

        match dir {
            0x40 => {
                // Memory -> USB Bulk IN DMA (`FUN_0200c748`)
                for i in 0..len {
                    let b = self.read_mem_addr_byte(base_addr.wrapping_add(i as u32), gamma_sel);
                    self.usb_in_queue.push_back(b);
                }
                self.usb_regs[0x02] |= 0x02; // Bulk IN DMA complete
                self.asic_regs[0x101] &= !0x03;
            }
            0x20 => {
                // USB Bulk OUT -> Memory DMA (`FUN_0200c818`)
                if self.usb_out_queue.len() >= len {
                    self.complete_out_dma(base_addr, len, gamma_sel);
                } else {
                    self.pending_out_dma = Some((base_addr, len, gamma_sel));
                }
            }
            0x60 => {
                // Scan Engine -> USB Bulk IN DMA (`FUN_0200c93c` / `FUN_0200ced0`):
                // Armed here; each block actually transfers when firmware pulses `0x37f9f0 |= 1`.
                if !self.scan_dma_active {
                    self.scan_lines_emitted = 0;
                }
                self.scan_dma_active = true;
            }
            _ => {
                self.asic_regs[0x101] &= !0x03;
            }
        }
    }

    fn complete_out_dma(&mut self, base_addr: u32, len: usize, gamma_sel: bool) {
        for i in 0..len {
            let b = self.usb_out_queue.pop_front().unwrap();
            self.write_mem_addr_byte(base_addr.wrapping_add(i as u32), b, gamma_sel);
        }
        if self.usb_out_pkt_left <= len {
            self.usb_out_pkt_left = 0;
            self.usb_regs[0x5C] = 0;
            self.usb_regs[0x5D] = 0;
            self.usb_regs[0x0A] &= !0x10;
            self.refresh_usb_out_packet();
        } else {
            self.usb_out_pkt_left -= len;
            self.usb_regs[0x5C] = (self.usb_out_pkt_left >> 8) as u8;
            self.usb_regs[0x5D] = (self.usb_out_pkt_left & 0xFF) as u8;
        }
        self.usb_regs[0x02] |= 0x01; // Bulk OUT DMA complete
        self.asic_regs[0x101] &= !0x03;
    }

    fn read_afe_offsets_and_gains(&self) -> ([f64; 3], [f64; 3]) {
        use v600_harness::virtual_v600::AFE_GAIN_LUT;
        let r_reg = self.afe_tg_regs.get(&0x78).copied().unwrap_or(0);
        let g_reg = self.afe_tg_regs.get(&0x79).copied().unwrap_or(0);
        let b_reg = self.afe_tg_regs.get(&0x7A).copied().unwrap_or(0);
        let off = [
            f64::from(r_reg >> 8),
            f64::from(g_reg >> 8),
            f64::from(b_reg >> 8),
        ];
        let gain = [
            f64::from(AFE_GAIN_LUT[(r_reg & 0x3F) as usize]) / 1000.0,
            f64::from(AFE_GAIN_LUT[(g_reg & 0x3F) as usize]) / 1000.0,
            f64::from(AFE_GAIN_LUT[(b_reg & 0x3F) as usize]) / 1000.0,
        ];
        (off, gain)
    }

    fn emit_scan_to_sdram(&mut self) {
        let dst_off = (self.asic_u32(0x400) & 0x1F_FFFF) as usize;
        let width_ch = self.asic_u32(0x630) as usize;
        let lines = (self.asic_u32(0x834) as usize).clamp(1, 512);
        let reg_6f0 = self.asic_regs[0x6F0];
        let bpp: usize = match (reg_6f0 >> 6) & 0x03 {
            0 => 16,
            1 => 8,
            _ => 8,
        };
        let bytes_per_sample = bpp / 8;
        let total_bytes = width_ch.saturating_mul(lines).saturating_mul(bytes_per_sample);
        if dst_off + total_bytes > self.sdram.len() {
            return;
        }
        let (off, gain) = self.read_afe_offsets_and_gains();
        let base_resp = [125.0, 140.0, 118.0];
        let base_dark = [160.0, 210.0, 120.0];
        let is_home_mark_scan = width_ch == 128 * 3 && lines == 0xD8 && bpp == 8;
        let is_ob_cal = bpp == 16 && width_ch <= 0xC0 * 3 && lines == 4;
        for y in 0..lines {
            for xch in 0..width_ch {
                let c = xch % 3;
                let px = xch / 3;
                let idx = y * width_ch + xch;
                if is_ob_cal {
                    let v16 = (base_dark[c] + off[c] * 24.0).clamp(0.0, 65535.0) as u16;
                    self.sdram[dst_off + idx * 2..dst_off + idx * 2 + 2].copy_from_slice(&v16.to_le_bytes());
                    continue;
                }
                let v8 = if self.inject_dead_lamp {
                    5u8
                } else if is_home_mark_scan {
                    if (52..76).contains(&px) && (96..120).contains(&y) {
                        20u8
                    } else {
                        140u8
                    }
                } else {
                    (base_resp[c] * gain[c]).clamp(1.0, 250.0) as u8
                };
                if bpp == 16 {
                    let v16 = (u16::from(v8) << 8) | u16::from(v8);
                    self.sdram[dst_off + idx * 2..dst_off + idx * 2 + 2].copy_from_slice(&v16.to_le_bytes());
                } else {
                    self.sdram[dst_off + idx] = v8;
                }
            }
        }
    }

    fn emit_scan_block_dma(&mut self) {
        let block_bytes = self.asic_u32(0x9A0) as usize;
        let reg_660 = self.asic_regs[0x660];
        let reg_6f0 = self.asic_regs[0x6F0];
        let reg_640 = self.asic_regs[0x640];
        let reg_650 = self.asic_regs[0x650];
        let channels: usize = if (reg_660 & 0x10) != 0 { 3 } else { 1 };
        let bpp: usize = match (reg_6f0 >> 6) & 0x03 {
            0 => 16,
            1 => 8,
            3 => 1,
            _ => 8,
        };
        let scale_code = reg_660 & 0x07;
        let ccd_width = (self.asic_u32(0x630) as usize) / channels.max(1);
        let div = match scale_code {
            0 => 1,
            1 => 2,
            2 => 4,
            3 => 8,
            4 => 16,
            5 => 32,
            _ => 1,
        };
        let mut out_px = (ccd_width / div).max(1);
        let mut line_bytes = ((out_px * channels * bpp) / 8).max(1);
        if block_bytes > 0
            && !block_bytes.is_multiple_of(line_bytes)
            && let Some(alt_px) = [(ccd_width * 3) / 4, (ccd_width * 3) / 8]
                .into_iter()
                .find(|&p| p > 0 && block_bytes.is_multiple_of(((p * channels * bpp) / 8).max(1)))
        {
            out_px = alt_px;
            line_bytes = ((out_px * channels * bpp) / 8).max(1);
        }
        let block_lines = block_bytes.checked_div(line_bytes).unwrap_or(0);
        let total_lines = (self.asic_u32(0x834) as usize).max(self.scan_lines_emitted + block_lines);

        let (off_rgb, gain_rgb) = self.read_afe_offsets_and_gains();
        // Check lamp state directly from ASIC lamp/PWM control registers (0x37f0c0 / 0x37fd04 / 0x37f85e)
        let lamp_on = (self.asic_regs[0x0C0] & 0x03) != 0
            || (self.asic_regs[0xD04] & 0x81) != 0
            || (self.asic_regs[0x85E] & 0x03) != 0;
        let motor_sel = (self.asic_regs[0x820] >> 4) & 0x03;
        let is_main_scan = (reg_650 & 0x80) != 0;
        let is_tpu_edge = !is_main_scan && total_lines == 150 && out_px == 384 && bpp == 8;
        let is_tpu_lamp_check = !is_main_scan && total_lines == 4 && out_px == 1616 && bpp == 16;
        let is_tpu_fiducial = !is_main_scan && total_lines >= 484 && out_px == 0x2480 && bpp == 8;
        let is_white_sh = !is_main_scan && (reg_640 & 0x40) != 0;
        let is_ob_or_dark = !is_main_scan
            && !is_tpu_edge
            && !is_tpu_lamp_check
            && !is_tpu_fiducial
            && !is_white_sh
            && (!lamp_on || (bpp == 16 && out_px <= 256));
        let _ = motor_sel;

        let mut buf = vec![0u8; block_bytes];
        let base_dark = [160.0, 210.0, 120.0];

        for ly in 0..block_lines {
            let y = self.scan_lines_emitted + ly;
            let row = &mut buf[ly * line_bytes..(ly + 1) * line_bytes];
            if is_tpu_edge {
                row.fill(if y < 50 { 200u8 } else { 10u8 });
            } else if is_tpu_lamp_check {
                for x in 0..out_px {
                    let v: u16 = 38_000 + ((x * 7 + y * 13) % 500) as u16;
                    for c in 0..3 {
                        write_sample(row, x, c, 3, 16, v);
                    }
                }
            } else if is_tpu_fiducial {
                let right_px = 0x616E / 3;
                for x in 0..out_px {
                    let in_y = (200..260).contains(&y);
                    let in_left = (300..380).contains(&x);
                    let in_right = (right_px + 300..right_px + 380).contains(&x);
                    let v = if in_y && (in_left || in_right) {
                        220u8
                    } else {
                        20u8
                    };
                    row[x * 3] = v;
                    row[x * 3 + 1] = v;
                    row[x * 3 + 2] = v;
                }
            } else if is_ob_or_dark {
                for x in 0..out_px {
                    let tap = if (x & 1) == 1 { 8.0 } else { 0.0 };
                    let ripple = ((x % 17) as f64) * 1.5;
                    for c in 0..channels {
                        let ch_idx = if channels == 3 { c } else { 1 };
                        let v16 = (base_dark[ch_idx] + off_rgb[ch_idx] * 16.0 + tap + ripple)
                            .clamp(0.0, 65535.0) as u16;
                        write_sample(row, x, c, channels, bpp, v16);
                    }
                }
            } else if !is_main_scan {
                let lamp_mult = (self.lamp_scale_pct.max(10) as f64) / 100.0;
                let base_resp = [125.0 * lamp_mult, 140.0 * lamp_mult, 118.0 * lamp_mult];
                for x in 0..out_px {
                    let nx = if out_px > 1 {
                        (x as f64 / (out_px - 1) as f64) * 2.0 - 1.0
                    } else {
                        0.0
                    };
                    let vignette = 1.0 - 0.06 * nx * nx;
                    for c in 0..channels {
                        let ch_idx = if channels == 3 { c } else { 1 };
                        let v8 = (base_resp[ch_idx] * gain_rgb[ch_idx] * vignette
                            + (off_rgb[ch_idx] * 16.0) / 256.0)
                            .clamp(0.0, 255.0);
                        let v16 = (v8 * 257.0).clamp(0.0, 65535.0) as u16;
                        write_sample(row, x, c, channels, bpp, v16);
                    }
                }
            } else {
                for x in 0..out_px {
                    let (mut r, mut g, mut b) = synth_scene_rgb(self.scene, x, y, out_px, total_lines.max(1));
                    let apply_hw_gamma = |v: u16, bank_off: usize| -> u16 {
                        let idx = ((v >> 4) as usize).min(4095);
                        let pos = bank_off + idx * 2;
                        let g12 = u16::from_le_bytes([self.gamma_ram[pos], self.gamma_ram[pos + 1]]);
                        if g12 == 0 && self.gamma_ram[bank_off + 4095 * 2] == 0 {
                            v
                        } else {
                            (g12 << 4) | (g12 >> 8)
                        }
                    };
                    r = apply_hw_gamma(r, 0x0000);
                    g = apply_hw_gamma(g, 0x2000);
                    b = apply_hw_gamma(b, 0x4000);
                    if channels == 3 {
                        write_sample(row, x, 0, 3, bpp, b);
                        write_sample(row, x, 1, 3, bpp, g);
                        write_sample(row, x, 2, 3, bpp, r);
                    } else {
                        let lum = ((r as u32 * 20 + g as u32 * 60 + b as u32 * 20) / 100) as u16;
                        write_sample(row, x, 0, 1, bpp, lum);
                    }
                }
            }
        }

        self.scan_lines_emitted += block_lines;
        self.usb_in_queue.extend(buf);
        self.usb_in_queue.extend([0u8; 8]);
        self.scan_line_counter = self.scan_line_counter.wrapping_add(1);

        // Clear DMA/packer busy bits and fire USB DMA completion IRQ (vec 16 -> FUN_020063e0 -> FUN_0200cc52 -> FUN_0200ced0)
        self.asic_regs[0x9F0] &= !0x03;
        self.asic_regs[0x101] &= !0x03;
        self.usb_regs[0x02] |= 0x02;
        self.asic_regs[0xFF10 - 0xF000] |= 0x80;
        self.pending_irqs.push_back((16, 4));
    }

    fn read_usb_reg(&mut self, off: usize, cycle: u64, pc: u32) -> u8 {
        self.refresh_usb_out_packet();
        let val = match off {
            0x5E => {
                // Bulk OUT PIO FIFO pop
                let b = self.usb_out_queue.pop_front().unwrap_or(0);
                if self.usb_out_pkt_left > 0 {
                    self.usb_out_pkt_left -= 1;
                    self.usb_regs[0x5C] = (self.usb_out_pkt_left >> 8) as u8;
                    self.usb_regs[0x5D] = (self.usb_out_pkt_left & 0xFF) as u8;
                    if self.usb_out_pkt_left == 0 {
                        self.usb_regs[0x0A] &= !0x10;
                    }
                }
                b
            }
            0x09 => {
                // Always report Bulk IN FIFO ready (bit 5 = 0x20)
                self.usb_regs[0x09] | 0x20
            }
            0x0A => {
                let v = self.usb_regs[0x0A];
                if (v & 0x10) == 0 {
                    self.usb_out_status_reads += 1;
                    if !self.scan_dma_active
                        && self.scan_block_delay == 0
                        && self.motor_busy_ticks == 0
                        && self.timer1_ticks == 0
                        && self.pending_irqs.is_empty()
                        && self.pending_out_dma.is_none()
                    {
                        self.usb_idle_polls += 1;
                    }
                }
                v
            }
            _ => self.usb_regs[off],
        };
        self.record(
            cycle,
            pc,
            MmioOp::Read,
            1,
            0x0031_0000 + off as u32,
            u32::from(val),
        );
        val
    }

    fn write_usb_reg(&mut self, off: usize, val: u8, cycle: u64, pc: u32) {
        self.record(
            cycle,
            pc,
            MmioOp::Write,
            1,
            0x0031_0000 + off as u32,
            u32::from(val),
        );
        match off {
            0x00 | 0x01 | 0x08 => {
                // W1C USB status/IRQ flags
                self.usb_regs[off] &= !val;
            }
            0x02 => {
                // W1C DMA interrupt flags
                self.usb_regs[0x02] &= !val;
            }
            0x22 => {
                // Power/clock control: clear busy bit 7 immediately
                self.usb_regs[off] = val & 0x7F;
            }
            0x42 => {
                // EP0 control: bits 0/2 = STALL, bit 3 (0->armed IN TX), bit 6 = short packet
                let prev = self.usb_regs[off];
                self.usb_regs[off] = val;
                if (val & 0x05) != 0 {
                    self.usb_ep0_stalled = true;
                }
                if (val & 0x08) == 0 && (prev & 0x08) != 0 {
                    self.usb_ep0_tx_armed = true;
                    self.usb_ep0_tx_short = (val & 0x40) != 0;
                }
            }
            0x46 => {
                // EP0 IN PIO FIFO push
                self.usb_ep0_in_buf.push(val);
            }
            0x56 => {
                // Bulk IN PIO FIFO push
                self.usb_in_queue.push_back(val);
            }
            0x66 => {
                // USB 2.0 Test-Mode packet FIFO push
                self.usb_test_pkt_buf.push(val);
            }
            0x0A => {
                // W1C Bulk OUT status flags (refresh packet immediately if more bytes queued)
                self.usb_regs[0x0A] &= !val;
                if self.usb_out_pkt_left > 0 {
                    self.usb_regs[0x0A] |= 0x14;
                } else {
                    self.refresh_usb_out_packet();
                }
            }
            0x09 => {
                // W1C Bulk IN status flags (keep bit 5 ready)
                self.usb_regs[0x09] = (self.usb_regs[0x09] & !val) | 0x20;
            }
            0x5F => {
                // Bit 2 (0x04) = flush remaining bytes in current Bulk OUT packet
                if (val & 0x04) != 0 && self.usb_out_pkt_left > 0 {
                    for _ in 0..self.usb_out_pkt_left {
                        self.usb_out_queue.pop_front();
                    }
                    self.usb_out_pkt_left = 0;
                    self.usb_regs[0x5C] = 0;
                    self.usb_regs[0x5D] = 0;
                    self.usb_regs[0x0A] &= !0x10;
                    self.refresh_usb_out_packet();
                }
                self.usb_regs[off] = val & !0x04;
            }
            _ => {
                self.usb_regs[off] = val;
            }
        }
    }

    fn read_asic_u8(&mut self, off: usize, cycle: u64, pc: u32) -> u8 {
        let val = match off {
            0x0D1 => self.eeprom.read_status(),
            0x0E1 => 0x00, // AFE/TG serial bus never busy
            0x822 => {
                let home = if self.inject_fbf_home_stuck {
                    true
                } else if self.inject_fbf_home_missing {
                    false
                } else {
                    self.fbf_at_home
                };
                (self.asic_regs[off] & !0x08) | if home { 0x08 } else { 0x00 }
            }
            0x722 => {
                let home = if self.inject_tpu_home_stuck {
                    true
                } else if self.inject_tpu_home_missing {
                    false
                } else {
                    self.tpu_at_home
                };
                (self.asic_regs[off] & !0x08) | if home { 0x08 } else { 0x00 }
            }
            0xD01 => (self.asic_regs[off] & !0x07) | (self.front_buttons & 0x07),
            0xD09 => (self.asic_regs[off] & !0x02) | (((self.front_buttons >> 3) & 0x01) << 1),
            0xE16 => {
                // Delay timer low byte countdown
                if self.delay_timer > 0 {
                    self.delay_timer = self.delay_timer.saturating_sub(1);
                }
                (self.delay_timer & 0xFF) as u8
            }
            0xE17 => (self.delay_timer >> 8) as u8,
            _ => self.asic_regs[off],
        };
        self.record(
            cycle,
            pc,
            MmioOp::Read,
            1,
            0x0037_F000 + off as u32,
            u32::from(val),
        );
        val
    }

    fn write_asic_u8(&mut self, off: usize, val: u8, cycle: u64, pc: u32) {
        self.total_asic_writes += 1;
        self.record(
            cycle,
            pc,
            MmioOp::Write,
            1,
            0x0037_F000 + off as u32,
            u32::from(val),
        );
        match off {
            0x0D0 => {
                self.asic_regs[off] = val;
                self.eeprom.write_ctrl(val);
            }
            0x0E1 => {
                // AFE/TG serial register bridge (`0x37f0e0` = reg<<1, `0x37f0e2` = u16 data)
                // Reg 99 (0x63) selects the active TG bank:
                // - Bank 1: 64-word CCD TG waveform LUT (`1E 11`)
                // - Bank 2: 32x32-bit TG timing table (`1E 83`/`1E 84` type 7 first half)
                // - Bank 0 & Bank 4: shared main/shadow register bank (`1E 84` type 7 writes bank 4
                //   then switches reg 99 = 0 to readback-verify!).
                let reg = self.asic_regs[0x0E0] >> 1;
                let banked = (self.afe_bank == 1 || self.afe_bank == 2) && reg < 0x40;
                if (val & 0x02) != 0 {
                    let data = self.asic_u16(0x0E2);
                    if reg == 99 {
                        self.afe_bank = (data & 0xFF) as u8;
                        self.afe_tg_regs.insert(reg, data);
                    } else if banked {
                        self.afe_tg_banks.insert((self.afe_bank, reg), data);
                    } else {
                        self.afe_tg_regs.insert(reg, data);
                    }
                }
                if (val & 0x01) != 0 {
                    let data = if self.inject_afe_spi_fail && reg == 0x61 {
                        0x0000
                    } else if banked {
                        self.afe_tg_banks.get(&(self.afe_bank, reg)).copied().unwrap_or(0)
                    } else {
                        self.afe_tg_regs.get(&reg).copied().unwrap_or(0)
                    };
                    self.asic_regs[0x0E2..0x0E4].copy_from_slice(&data.to_le_bytes());
                }
                self.asic_regs[off] = val & !0x03;
            }
            0x101 => {
                self.asic_regs[off] = val;
                if (val & 0x01) != 0 {
                    self.trigger_asic_dma();
                }
                if (val & 0x80) != 0 {
                    // Abort/reset DMA
                    self.scan_dma_active = false;
                    self.scan_block_delay = 0;
                }
            }
            0x6F0 => {
                self.asic_regs[off] = val;
                if (val & 0x01) == 0 && self.scan_block_delay == 0 {
                    self.scan_dma_active = false;
                }
            }
            0x820 => {
                let prev = self.asic_regs[off];
                self.asic_regs[off] = val;
                if (val & 0x01) != 0 && (prev & 0x01) == 0 {
                    // Stepper motor GO bit set (`02008fa6: bset [0x37f820], 0`)
                    if self.enable_tpu_debounce_irqs
                        && (self.asic_regs[0xF04] & 0xC0) != 0
                        && (val & 0x04) == 0
                    {
                        self.tpu_debounce_pulses_left = 0x00F0; // 240 > 0xEB (235)
                        self.motor_busy_ticks = 300;
                    } else {
                        self.motor_busy_ticks = 8;
                    }
                }
            }
            0x840 => {
                self.asic_regs[off] = val;
                if (val & 0x02) != 0 {
                    // Start synchronized scan motor. If scan-to-SDRAM (no USB DMA active),
                    // populate the SDRAM ring buffer (`0x0200_0000 + Ram0037f400`) with synthetic
                    // calibration strip pixels so firmware on-device calibration (`FUN_02002566`) works!
                    if !self.scan_dma_active && (self.asic_regs[0x6F0] & 0x01) != 0 {
                        self.emit_scan_to_sdram();
                    }
                    self.motor_busy_ticks = 2;
                }
            }
            0x9F0 => {
                let prev = self.asic_regs[off];
                self.asic_regs[off] = val;
                if (val & 0x01) != 0 && (prev & 0x01) == 0 && self.scan_dma_active {
                    self.scan_block_delay = 64;
                } else if (val & 0x01) == 0 {
                    self.scan_dma_active = false;
                    self.scan_block_delay = 0;
                }
            }
            0xF10..=0xF14 => {
                // W0C ASIC interrupt status registers: writing 0 clears bits
                self.asic_regs[off] &= val;
            }
            _ => {
                self.asic_regs[off] = val;
            }
        }
    }
}

impl Bus for VirtualAsic {
    fn fetch16(&mut self, addr: u32) -> u16 {
        if (0x0200_0000..0x0220_0000).contains(&addr) {
            let off = (addr - 0x0200_0000) as usize;
            u16::from_le_bytes([self.sdram[off], self.sdram[off + 1]])
        } else if (0x0000_0000..0x0000_4000).contains(&addr) {
            let off = addr as usize;
            u16::from_le_bytes([self.iram[off], self.iram[off + 1]])
        } else {
            0xFFFF
        }
    }

    fn read8(&mut self, addr: u32, cycle: u64, pc: u32) -> u8 {
        if (0x0000_0000..0x0000_4000).contains(&addr) {
            self.iram[addr as usize]
        } else if (0x0200_0000..0x0220_0000).contains(&addr) {
            self.sdram[(addr - 0x0200_0000) as usize]
        } else if (0x0004_0000..0x0004_9000).contains(&addr) {
            self.s1c33_io[(addr - 0x0004_0000) as usize]
        } else if (0x0031_0000..0x0031_0100).contains(&addr) {
            self.read_usb_reg((addr - 0x0031_0000) as usize, cycle, pc)
        } else if (0x0037_F000..0x0038_0000).contains(&addr) {
            self.read_asic_u8((addr - 0x0037_F000) as usize, cycle, pc)
        } else if (0x0038_0000..0x0039_0000).contains(&addr) {
            self.gamma_ram[(addr - 0x0038_0000) as usize]
        } else {
            0
        }
    }

    fn read16(&mut self, addr: u32, cycle: u64, pc: u32) -> u16 {
        if (0x0000_0000..0x0000_3FFF).contains(&addr) {
            let off = addr as usize;
            u16::from_le_bytes([self.iram[off], self.iram[off + 1]])
        } else if (0x0200_0000..0x021F_FFFF).contains(&addr) {
            let off = (addr - 0x0200_0000) as usize;
            u16::from_le_bytes([self.sdram[off], self.sdram[off + 1]])
        } else if (0x0037_F000..0x0037_FFFF).contains(&addr) {
            let off = (addr - 0x0037_F000) as usize;
            let val = if off == 0xE16 {
                if self.delay_timer > 0 {
                    self.delay_timer = 0;
                }
                0
            } else {
                self.asic_u16(off)
            };
            self.record(cycle, pc, MmioOp::Read, 2, addr, u32::from(val));
            val
        } else if (0x0038_0000..0x0038_FFFF).contains(&addr) {
            let off = (addr - 0x0038_0000) as usize;
            u16::from_le_bytes([self.gamma_ram[off], self.gamma_ram[off + 1]])
        } else {
            let lo = self.read8(addr, cycle, pc);
            let hi = self.read8(addr.wrapping_add(1), cycle, pc);
            u16::from_le_bytes([lo, hi])
        }
    }

    fn read32(&mut self, addr: u32, cycle: u64, pc: u32) -> u32 {
        if (0x0000_0000..0x0000_3FFD).contains(&addr) {
            let off = addr as usize;
            u32::from_le_bytes([
                self.iram[off],
                self.iram[off + 1],
                self.iram[off + 2],
                self.iram[off + 3],
            ])
        } else if (0x0200_0000..0x021F_FFFD).contains(&addr) {
            let off = (addr - 0x0200_0000) as usize;
            u32::from_le_bytes([
                self.sdram[off],
                self.sdram[off + 1],
                self.sdram[off + 2],
                self.sdram[off + 3],
            ])
        } else if (0x0037_F000..0x0037_FFFD).contains(&addr) {
            let off = (addr - 0x0037_F000) as usize;
            let val = self.asic_u32(off);
            self.record(cycle, pc, MmioOp::Read, 4, addr, val);
            val
        } else if (0x0038_0000..0x0038_FFFD).contains(&addr) {
            let off = (addr - 0x0038_0000) as usize;
            u32::from_le_bytes([
                self.gamma_ram[off],
                self.gamma_ram[off + 1],
                self.gamma_ram[off + 2],
                self.gamma_ram[off + 3],
            ])
        } else {
            let lo = self.read16(addr, cycle, pc);
            let hi = self.read16(addr.wrapping_add(2), cycle, pc);
            u32::from(lo) | (u32::from(hi) << 16)
        }
    }

    fn write8(&mut self, addr: u32, val: u8, cycle: u64, pc: u32) {
        if (0x0000_0000..0x0000_4000).contains(&addr) {
            self.iram[addr as usize] = val;
        } else if (0x0200_0000..0x0220_0000).contains(&addr) {
            self.sdram[(addr - 0x0200_0000) as usize] = val;
        } else if (0x0004_0000..0x0004_9000).contains(&addr) {
            self.s1c33_io[(addr - 0x0004_0000) as usize] = val;
        } else if (0x0031_0000..0x0031_0100).contains(&addr) {
            self.write_usb_reg((addr - 0x0031_0000) as usize, val, cycle, pc);
        } else if (0x0037_F000..0x0038_0000).contains(&addr) {
            self.write_asic_u8((addr - 0x0037_F000) as usize, val, cycle, pc);
        } else if (0x0038_0000..0x0039_0000).contains(&addr) {
            self.gamma_ram[(addr - 0x0038_0000) as usize] = val;
        }
    }

    fn write16(&mut self, addr: u32, val: u16, cycle: u64, pc: u32) {
        let bytes = val.to_le_bytes();
        if (0x0000_0000..0x0000_3FFF).contains(&addr) {
            let off = addr as usize;
            self.iram[off..off + 2].copy_from_slice(&bytes);
        } else if (0x0200_0000..0x021F_FFFF).contains(&addr) {
            let off = (addr - 0x0200_0000) as usize;
            self.sdram[off..off + 2].copy_from_slice(&bytes);
        } else if (0x0037_F000..0x0037_FFFF).contains(&addr) {
            let off = (addr - 0x0037_F000) as usize;
            self.total_asic_writes += 1;
            self.record(cycle, pc, MmioOp::Write, 2, addr, u32::from(val));
            self.asic_regs[off..off + 2].copy_from_slice(&bytes);
            if off == 0xE10 && val != 0 {
                self.timer1_ticks = 8;
            } else if off == 0xE14 {
                self.delay_timer = 1;
            }
        } else if (0x0038_0000..0x0038_FFFF).contains(&addr) {
            let off = (addr - 0x0038_0000) as usize;
            self.gamma_ram[off..off + 2].copy_from_slice(&bytes);
        } else {
            self.write8(addr, bytes[0], cycle, pc);
            self.write8(addr.wrapping_add(1), bytes[1], cycle, pc);
        }
    }

    fn write32(&mut self, addr: u32, val: u32, cycle: u64, pc: u32) {
        let bytes = val.to_le_bytes();
        if (0x0000_0000..0x0000_3FFD).contains(&addr) {
            let off = addr as usize;
            self.iram[off..off + 4].copy_from_slice(&bytes);
        } else if (0x0200_0000..0x021F_FFFD).contains(&addr) {
            let off = (addr - 0x0200_0000) as usize;
            self.sdram[off..off + 4].copy_from_slice(&bytes);
        } else if (0x0004_0000..0x0004_8FFD).contains(&addr) {
            let off = (addr - 0x0004_0000) as usize;
            self.s1c33_io[off..off + 4].copy_from_slice(&bytes);
        } else if (0x0037_F000..0x0037_FFFD).contains(&addr) {
            let off = (addr - 0x0037_F000) as usize;
            self.total_asic_writes += 1;
            self.record(cycle, pc, MmioOp::Write, 4, addr, val);
            self.asic_regs[off..off + 4].copy_from_slice(&bytes);
        } else if (0x0038_0000..0x0038_FFFD).contains(&addr) {
            let off = (addr - 0x0038_0000) as usize;
            self.gamma_ram[off..off + 4].copy_from_slice(&bytes);
        } else {
            self.write16(addr, val as u16, cycle, pc);
            self.write16(addr.wrapping_add(2), (val >> 16) as u16, cycle, pc);
        }
    }
}

fn write_sample(row: &mut [u8], x: usize, c: usize, channels: usize, bpp: usize, v16: u16) {
    match bpp {
        16 => {
            let off = (x * channels + c) * 2;
            let le = v16.to_le_bytes();
            row[off] = le[0];
            row[off + 1] = le[1];
        }
        8 => {
            row[x * channels + c] = (v16 >> 8) as u8;
        }
        1 => {
            let bit_idx = x * channels + c;
            if (v16 >> 8) >= 0x80 {
                row[bit_idx / 8] |= 0x80 >> (bit_idx % 8);
            }
        }
        _ => {}
    }
}

fn synth_scene_rgb(scene: SceneKind, x: usize, y: usize, w: usize, h: usize) -> (u16, u16, u16) {
    match scene {
        SceneKind::FlatMidGray => (32768, 32768, 32768),
        SceneKind::ColorBarsAndGrid | SceneKind::WithDefects => {
            let nx = ((x * 65535) / w.max(1)) as u16;
            let ny = ((y * 65535) / h.max(1)) as u16;
            let mut r = nx;
            let mut g = ny;
            let mut b = ((nx as u32 + 65535 - ny as u32) / 2) as u16;
            if x % 16 == 0 || y % 16 == 0 {
                r = 60000;
                g = 60000;
                b = 60000;
            }
            if scene == SceneKind::WithDefects {
                if x == (w / 3).max(8) {
                    r = 65000;
                }
                if x == (w * 2 / 3).max(12) && y == (h / 2).max(4) {
                    g = 65000;
                }
            }
            (r, g, b)
        }
    }
}
