//! `EmulatedV600`: runs any S1C33 firmware binary (`blobs/esfwA1.bin` or the
//! clean-room `v600-fw` reimplementation) inside `s1c33::Cpu` + `VirtualAsic`,
//! exposing `v600_harness::types::UsbTransport` so host drivers and test
//! suites talk directly to emulated S1C33 firmware.
//!
//! Supports both direct warm-boot (`EmulatedV600::from_edla`) and full
//! cold-boot on-chip Boot ROM emulation (`EmulatedV600::cold_boot`), where
//! the host uploads firmware via `1B 06` + length + 64 KiB + checksum and
//! starts execution via `1B 16 80`.

use std::collections::VecDeque;

use s1c33::cpu::Cpu;
use v600_harness::types::{SceneKind, UsbTransport};

use crate::virtual_asic::VirtualAsic;

/// Maximum S1C33 instructions allowed per host USB transaction before declaring a hang.
const MAX_STEPS_PER_TX: usize = 30_000_000;
const BOOT_STEPS: usize = 40_000_000;

/// Minimal model of the GT-X820 on-chip masked Boot ROM (before `1B 06` + `1B 16 80`).
#[derive(Debug, Default)]
enum BootRomState {
    #[default]
    Idle,
    AwaitFwLen,
    AwaitFwData {
        expected_len: usize,
        buf: Vec<u8>,
    },
    AwaitStartMode,
}

/// Emulated GT-X820 USB scanner executing real S1C33 firmware instructions.
pub struct EmulatedV600 {
    pub cpu: Cpu,
    pub asic: VirtualAsic,
    pub booted: bool,
    rom_state: BootRomState,
    rom_in_queue: VecDeque<u8>,
    rom_uploaded_sram: Option<Vec<u8>>,
}

impl EmulatedV600 {
    /// Construct and immediately boot an emulated V600 running an `EDLA`-wrapped firmware image.
    pub fn from_edla(edla_bytes: &[u8], tpu_attached: bool, scene: SceneKind) -> Result<Self, String> {
        let asic = VirtualAsic::new(tpu_attached, scene);
        Self::from_edla_with_asic(edla_bytes, asic)
    }

    /// Construct and boot an emulated V600 using a pre-configured `VirtualAsic`
    /// (e.g. with fault-injection flags enabled prior to cold boot).
    pub fn from_edla_with_asic(edla_bytes: &[u8], mut asic: VirtualAsic) -> Result<Self, String> {
        asic.load_edla_firmware(edla_bytes);
        let mut cpu = Cpu::new();
        cpu.reset_to_vector(&mut asic, 0x0200_0000);
        cpu.enable_coverage();
        let mut dev = Self {
            cpu,
            asic,
            booted: false,
            rom_state: BootRomState::Idle,
            rom_in_queue: VecDeque::new(),
            rom_uploaded_sram: None,
        };
        dev.boot()?;
        Ok(dev)
    }

    /// Deliver `ticks` periodic Timer 0 interrupts (`vec[19]` bit 0) and let the
    /// firmware process both the ISR and its main-loop background tasks between ticks.
    pub fn pump_timer0_ticks(&mut self, ticks: usize) -> Result<(), String> {
        for _ in 0..ticks {
            self.asic.trigger_timer0_tick();
            // Drain ISR and main-loop background handlers until idle again
            let start_polls = self.asic.usb_idle_polls;
            for _ in 0..4_000_000 {
                self.step_one()?;
                if self.asic.pending_irqs.is_empty()
                    && self.asic.motor_busy_ticks == 0
                    && self.asic.timer1_ticks == 0
                    && self.asic.usb_idle_polls >= start_polls + 2
                {
                    break;
                }
            }
        }
        Ok(())
    }

    /// Construct a cold-booted V600 sitting in the masked Boot ROM (`1B 03` -> `[0x00, 0x00]`),
    /// ready for `V600Driver::open()` to upload `EDLA` firmware via `1B 06` and start it via `1B 16 80`.
    pub fn cold_boot(tpu_attached: bool, scene: SceneKind) -> Self {
        let asic = VirtualAsic::new(tpu_attached, scene);
        let cpu = Cpu::new();
        Self {
            cpu,
            asic,
            booted: false,
            rom_state: BootRomState::Idle,
            rom_in_queue: VecDeque::new(),
            rom_uploaded_sram: None,
        }
    }

    /// Run S1C33 boot initialization until firmware has enabled IRQs, completed
    /// hardware setup/self-calibration, and settled into the idle USB poll loop.
    ///
    /// Completely firmware-layout-independent: detects quiescence via consecutive
    /// idle polls of `USB_BASE + 0x0A` with zero intervening ASIC register writes.
    pub fn boot(&mut self) -> Result<(), String> {
        let mut quiet_polls = 0u64;
        let mut last_polls = self.asic.usb_idle_polls;
        let mut last_asic_writes = self.asic.total_asic_writes;

        for _ in 0..BOOT_STEPS {
            self.step_one()?;
            if self.asic.total_asic_writes != last_asic_writes {
                last_asic_writes = self.asic.total_asic_writes;
                quiet_polls = 0;
                last_polls = self.asic.usb_idle_polls;
                continue;
            }
            if self.asic.usb_idle_polls > last_polls {
                quiet_polls += self.asic.usb_idle_polls - last_polls;
                last_polls = self.asic.usb_idle_polls;
                if quiet_polls >= 16 {
                    self.booted = true;
                    return Ok(());
                }
            }
        }
        Err(format!(
            "firmware failed to reach idle loop within {BOOT_STEPS} steps (pc=0x{:08x}, sp=0x{:08x}, ie={}, idle_polls={}, asic_writes={})",
            self.cpu.pc,
            self.cpu.sp,
            self.cpu.psr.ie(),
            self.asic.usb_idle_polls,
            self.asic.total_asic_writes
        ))
    }

    #[inline]
    pub fn step_one(&mut self) -> Result<(), String> {
        self.asic.tick_hardware();
        if let Some((vec_no, level)) = self.asic.pop_irq()
            && !self.cpu.trigger_irq(&mut self.asic, vec_no, level)
        {
            // Re-queue if CPU currently has IRQs masked
            self.asic.pending_irqs.push_front((vec_no, level));
        }
        self.cpu.step(&mut self.asic).map_err(|f| {
            format!(
                "S1C33 CPU fault: {f:?} (pc=0x{:08x}, sp=0x{:08x})",
                self.cpu.pc, self.cpu.sp
            )
        })
    }

    /// Run S1C33 CPU until at least `need` Bulk IN bytes are available or step budget expires.
    fn pump_until_in_bytes(&mut self, need: usize) -> Result<(), String> {
        for _ in 0..MAX_STEPS_PER_TX {
            if self.asic.usb_in_queue.len() >= need {
                // Drain any pending completion IRQs (e.g., scan block DMA done) and let
                // post-scan epilogue settle before returning the final chunk of a transfer.
                for _ in 0..512 {
                    if self.asic.pending_irqs.is_empty() && self.asic.scan_block_delay == 0 {
                        break;
                    }
                    self.step_one()?;
                }
                if self.asic.usb_in_queue.len() == need {
                    let start_polls = self.asic.usb_idle_polls;
                    for _ in 0..80_000 {
                        if self.asic.usb_in_queue.len() > need {
                            break;
                        }
                        if !self.asic.scan_dma_active
                            && self.asic.scan_block_delay == 0
                            && self.asic.pending_irqs.is_empty()
                            && self.asic.usb_idle_polls > start_polls
                        {
                            break;
                        }
                        self.step_one()?;
                    }
                }
                return Ok(());
            }
            self.step_one()?;
        }
        Err(format!(
            "timeout waiting for {need} USB Bulk IN bytes (have {}, out_q={}, pkt_left={}, usb0a=0x{:02x}, usb5a=0x{:02x}, pc=0x{:08x}, sp=0x{:08x})",
            self.asic.usb_in_queue.len(),
            self.asic.usb_out_queue.len(),
            self.asic.usb_out_pkt_left,
            self.asic.usb_regs[0x0A],
            self.asic.usb_regs[0x5A],
            self.cpu.pc,
            self.cpu.sp,
        ))
    }

    /// Run S1C33 CPU until Bulk OUT bytes have been consumed by firmware and
    /// firmware reaches its next host-synchronization point (response queued,
    /// Bulk OUT DMA armed, or polling `0x0A` for the next packet).
    fn pump_until_out_consumed(&mut self) -> Result<(), String> {
        for _ in 0..MAX_STEPS_PER_TX {
            if self.asic.usb_out_queue.is_empty() && self.asic.usb_out_pkt_left == 0 {
                let start_reads = self.asic.usb_out_status_reads;
                let start_in = self.asic.usb_in_queue.len();
                for _ in 0..16_384 {
                    if self.asic.pending_out_dma.is_some()
                        || self.asic.usb_in_queue.len() > start_in
                        || self.asic.usb_out_status_reads > start_reads
                    {
                        break;
                    }
                    self.step_one()?;
                }
                return Ok(());
            }
            self.step_one()?;
        }
        Err(format!(
            "timeout waiting for firmware to consume {} Bulk OUT bytes (pc=0x{:08x})",
            self.asic.usb_out_queue.len(),
            self.cpu.pc
        ))
    }

    /// Handle USB Bulk OUT while sitting in the on-chip Boot ROM (before `1B 16 80`).
    /// Execute a USB 2.0 EP0 Control IN transfer (e.g. `GET_DESCRIPTOR`, `GET_STATUS`,
    /// `GET_CONFIGURATION`, `GET_INTERFACE`). Returns `Ok(Ok(bytes))` on data ACK or
    /// `Ok(Err(()))` if the device stalled EP0.
    pub fn usb_control_in(&mut self, setup: [u8; 8]) -> Result<Result<Vec<u8>, ()>, String> {
        self.asic.usb_regs[0x30..0x38].copy_from_slice(&setup);
        self.asic.usb_ep0_in_buf.clear();
        self.asic.usb_ep0_stalled = false;
        self.asic.usb_ep0_tx_armed = false;
        self.asic.usb_ep0_tx_short = false;
        // Pre-set bit 3 (0x08 = NAK) so firmware clearing bit 3 arms the IN packet cleanly
        self.asic.usb_regs[0x42] = 0x08;
        self.asic.usb_regs[0x00] |= 0x01;
        self.asic.asic_regs[0xF10] |= 0x80;
        self.asic.pending_irqs.push_back((16, 4));

        let mut out = Vec::new();
        for _pkt in 0..8 {
            let mut got_resp = false;
            for _ in 0..80_000 {
                self.step_one()?;
                if self.asic.usb_ep0_stalled && self.cpu.psr.ie() {
                    return Ok(Err(()));
                }
                if self.asic.usb_ep0_tx_armed && self.cpu.psr.ie() {
                    got_resp = true;
                    break;
                }
            }
            if !got_resp {
                return Err(format!(
                    "EP0 IN timeout for setup {setup:02x?} (stalled={}, armed={}, ie={}, pc=0x{:08x})",
                    self.asic.usb_ep0_stalled,
                    self.asic.usb_ep0_tx_armed,
                    self.cpu.psr.ie(),
                    self.cpu.pc
                ));
            }
            out.extend_from_slice(&self.asic.usb_ep0_in_buf);
            self.asic.usb_ep0_in_buf.clear();
            let short = self.asic.usb_ep0_tx_short;
            self.asic.usb_ep0_tx_armed = false;
            self.asic.usb_ep0_tx_short = false;
            // Host ACKs the EP0 IN packet (`USB_BASE+0x08 |= 0x20` + `vec[16]`)
            self.asic.usb_regs[0x42] |= 0x08;
            self.asic.usb_regs[0x08] |= 0x20;
            self.asic.asic_regs[0xF10] |= 0x80;
            self.asic.pending_irqs.push_back((16, 4));
            for _ in 0..8000 {
                self.step_one()?;
                if self.asic.pending_irqs.is_empty()
                    && (self.asic.usb_regs[0x08] & 0x20) == 0
                    && self.cpu.psr.ie()
                {
                    break;
                }
            }
            if short {
                break;
            }
        }
        // Host completes Status OUT ZLP (`USB_BASE+0x08 |= 0x10`, `USB_BASE+0x47 |= 0x80`)
        self.asic.usb_regs[0x47] |= 0x80;
        self.asic.usb_regs[0x08] |= 0x10;
        self.asic.asic_regs[0xF10] |= 0x80;
        self.asic.pending_irqs.push_back((16, 4));
        for _ in 0..8000 {
            self.step_one()?;
            if self.asic.pending_irqs.is_empty()
                && (self.asic.usb_regs[0x08] & 0x10) == 0
                && self.cpu.psr.ie()
            {
                break;
            }
        }
        Ok(Ok(out))
    }

    /// Execute a USB 2.0 EP0 No-Data Control transfer (`SET_ADDRESS`, `SET_CONFIGURATION`,
    /// `SET_INTERFACE`, `CLEAR_FEATURE`, `SET_FEATURE`). Returns `Ok(true)` on ACK, `Ok(false)` on STALL.
    pub fn usb_control_no_data(&mut self, setup: [u8; 8]) -> Result<bool, String> {
        self.asic.usb_regs[0x30..0x38].copy_from_slice(&setup);
        self.asic.usb_ep0_in_buf.clear();
        self.asic.usb_ep0_stalled = false;
        self.asic.usb_ep0_tx_armed = false;
        self.asic.usb_ep0_tx_short = false;
        self.asic.usb_regs[0x42] = 0x08;
        self.asic.usb_regs[0x00] |= 0x01;
        self.asic.asic_regs[0xF10] |= 0x80;
        self.asic.pending_irqs.push_back((16, 4));

        let mut armed = false;
        for _ in 0..80_000 {
            self.step_one()?;
            if self.asic.usb_ep0_stalled && self.cpu.psr.ie() {
                return Ok(false);
            }
            if self.asic.usb_ep0_tx_armed && self.cpu.psr.ie() {
                armed = true;
                break;
            }
        }
        if !armed {
            return Err(format!(
                "EP0 no-data timeout for setup {setup:02x?} (stalled={}, armed={}, ie={}, pc=0x{:08x}, u0=0x{:02x}, u23=0x{:02x}, u42=0x{:02x}, st4d1={}, st4d2={}, irq_en0=0x{:02x}, irq_st0=0x{:02x})",
                self.asic.usb_ep0_stalled,
                self.asic.usb_ep0_tx_armed,
                self.cpu.psr.ie(),
                self.cpu.pc,
                self.asic.usb_regs[0x00],
                self.asic.usb_regs[0x23],
                self.asic.usb_regs[0x42],
                self.asic.iram[0x4D1],
                self.asic.iram[0x4D2],
                self.asic.asic_regs[0xF00],
                self.asic.asic_regs[0xF10],
            ));
        }
        self.asic.usb_ep0_tx_armed = false;
        // Host ACKs Status IN ZLP (`USB_BASE+0x08 |= 0x20` + `vec[16]`) -> latches SET_ADDRESS!
        self.asic.usb_regs[0x08] |= 0x20;
        self.asic.asic_regs[0xF10] |= 0x80;
        self.asic.pending_irqs.push_back((16, 4));
        for _ in 0..8000 {
            self.step_one()?;
            if self.asic.pending_irqs.is_empty()
                && (self.asic.usb_regs[0x08] & 0x20) == 0
                && self.cpu.psr.ie()
            {
                break;
            }
        }
        Ok(true)
    }

    /// Trigger a USB 2.0 Bus Reset + Speed Negotiate IRQ (`USB_BASE+0x01 |= 0x24`).
    pub fn usb_bus_reset(&mut self, full_speed: bool) -> Result<(), String> {
        self.asic.set_usb_full_speed(full_speed);
        // Set K/J valid line state bits (0x01) so Full-Speed loop in `FUN_0200cc52` (`FUN_0200cc08`) exits cleanly
        self.asic.usb_regs[0x24] = (self.asic.usb_regs[0x24] & !0x03) | 0x01;
        self.asic.usb_regs[0x01] |= 0x24;
        self.asic.asic_regs[0xF10] |= 0x80;
        self.asic.pending_irqs.push_back((16, 4));
        for _ in 0..80_000 {
            self.step_one()?;
            if self.asic.pending_irqs.is_empty()
                && (self.asic.usb_regs[0x01] & 0x24) == 0
                && (self.asic.usb_regs[0x18] == 0x3C)
                && self.cpu.psr.ie()
            {
                break;
            }
        }
        // Drain remaining ISR epilogue (`reti`) cleanly back to main loop
        for _ in 0..512 {
            self.step_one()?;
        }
        Ok(())
    }

    /// Trigger USB 2.0 Bus Suspend (`USB_BASE+0x01 |= 0x10`) followed by K-state Resume (`0x24 |= 0x02`).
    /// Returns `(asic_5f0_while_suspended, asic_5f0_after_resume)`.
    pub fn usb_suspend_and_resume(&mut self) -> Result<(u8, u8), String> {
        // Ensure bit 2 (0x04) is initially set so suspend clearing it is observable
        self.asic.asic_regs[0x5F0] |= 0x04;
        self.asic.usb_regs[0x01] |= 0x10;
        for _ in 0..20_000 {
            self.step_one()?;
            if (self.asic.asic_regs[0x5F0] & 0x04) == 0 {
                break;
            }
        }
        let susp_5f0 = self.asic.asic_regs[0x5F0];

        // Clear bit 3 (0x08) and trigger K-state resume (`usb_regs[0x24] & 3 == 2`)
        self.asic.asic_regs[0x5F0] &= !0x08;
        self.asic.usb_regs[0x24] = (self.asic.usb_regs[0x24] & !0x03) | 0x02;
        self.asic.usb_regs[0x01] |= 0x40;
        for _ in 0..20_000 {
            self.step_one()?;
            if (self.asic.asic_regs[0x5F0] & 0x08) != 0 {
                break;
            }
        }
        let res_5f0 = self.asic.asic_regs[0x5F0];
        Ok((susp_5f0, res_5f0))
    }

    fn handle_boot_rom_write(&mut self, data: &[u8]) -> Result<(), String> {
        match &mut self.rom_state {
            BootRomState::Idle => match data {
                [0x1B, 0x03] => {
                    self.rom_in_queue.extend([0x00, 0x00]); // bit 0x10 clear => FW not active
                }
                [0x1B, 0x13] => {
                    self.rom_in_queue.extend(*b"EPSON   GT-X820         0.00");
                }
                [0x1B, 0x06] => {
                    self.rom_in_queue.push_back(0x06);
                    self.rom_state = BootRomState::AwaitFwLen;
                }
                [0x1B, 0x16] => {
                    self.rom_in_queue.push_back(0x06);
                    self.rom_state = BootRomState::AwaitStartMode;
                }
                _ => {
                    self.rom_in_queue.push_back(0x15);
                }
            },
            BootRomState::AwaitFwLen => {
                if data.len() == 4 {
                    let len = u32::from_le_bytes([data[0], data[1], data[2], data[3]]) as usize;
                    if len == 0x10001 {
                        self.rom_state = BootRomState::AwaitFwData {
                            expected_len: len, // 64 KiB payload + 1-byte checksum
                            buf: Vec::with_capacity(len),
                        };
                    } else {
                        self.rom_in_queue.push_back(0x15);
                        self.rom_state = BootRomState::Idle;
                    }
                } else {
                    self.rom_in_queue.push_back(0x15);
                    self.rom_state = BootRomState::Idle;
                }
            }
            BootRomState::AwaitFwData { expected_len, buf } => {
                buf.extend_from_slice(data);
                if buf.len() >= *expected_len {
                    let payload = &buf[..0x10000];
                    let expected_cksum = buf[0x10000];
                    let actual_cksum = payload.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
                    if actual_cksum == expected_cksum {
                        self.rom_uploaded_sram = Some(payload.to_vec());
                        self.rom_in_queue.push_back(0x06);
                    } else {
                        self.rom_in_queue.push_back(0x15);
                    }
                    self.rom_state = BootRomState::Idle;
                }
            }
            BootRomState::AwaitStartMode => {
                self.rom_state = BootRomState::Idle;
                if let Some(sram) = self.rom_uploaded_sram.take() {
                    self.rom_in_queue.push_back(0x06);
                    self.asic.load_firmware_sram(&sram);
                    self.cpu = Cpu::new();
                    self.cpu.reset_to_vector(&mut self.asic, 0x0200_0000);
                    self.cpu.enable_coverage();
                    self.boot()?;
                } else {
                    self.rom_in_queue.push_back(0x15);
                }
            }
        }
        Ok(())
    }
}

impl UsbTransport for EmulatedV600 {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        if !self.booted {
            self.handle_boot_rom_write(data)?;
            return Ok(data.len());
        }
        self.asic.host_push_usb_out(data);
        self.pump_until_out_consumed()?;
        Ok(data.len())
    }

    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        if !self.rom_in_queue.is_empty() {
            let n = buf.len().min(self.rom_in_queue.len());
            for slot in buf.iter_mut().take(n) {
                *slot = self.rom_in_queue.pop_front().unwrap();
            }
            return Ok(n);
        }
        if !self.booted {
            return Err("Boot ROM has no Bulk IN bytes queued".into());
        }
        self.pump_until_in_bytes(buf.len())?;
        Ok(self.asic.host_drain_usb_in(buf))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use esint_v600::driver::{ColorMode, ScanConfig, ScanSource, V600Driver};
    use esint_v600::usb::UsbTransport as EsintUsb;

    struct EsintBridge(EmulatedV600);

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

    #[test]
    fn oracle_esfw_a1_boots_and_answers_status_and_identity() {
        let edla = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../../blobs/esfwA1.bin"))
            .expect("read blobs/esfwA1.bin");
        let mut dev = EmulatedV600::from_edla(&edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot oracle esfwA1.bin");

        // 1B 03 -> status [s0, s1] with bit 0x10 (firmware active)
        dev.write_bulk(&[0x1B, 0x03]).expect("write 1B 03");
        let mut st = [0u8; 2];
        dev.read_bulk(&mut st).expect("read 1B 03");
        assert_ne!(st[0] & 0x10, 0, "expected FW active bit in s0=0x{:02x}", st[0]);
        assert_eq!(st[1] & 0x07, 1, "expected TPU attached in s1=0x{:02x}", st[1]);

        // 1B 13 -> 28-byte firmware identity string
        dev.write_bulk(&[0x1B, 0x13]).expect("write 1B 13");
        let mut id = [0u8; 28];
        dev.read_bulk(&mut id).expect("read 1B 13");
        assert_eq!(&id, b"EPSON   GT-X820         1.10");

        // 1E A8 -> 13-byte factory lamp record populated by firmware boot self-cal
        dev.write_bulk(&[0x1E, 0xA8]).expect("write 1E A8");
        let mut a8 = [0u8; 13];
        dev.read_bulk(&mut a8).expect("read 1E A8");
        eprintln!("Oracle 1E A8 = {:02x?}", a8);
    }

    #[test]
    fn candidate_v600_fw_cold_boots_and_answers_status_and_identity() {
        let img = v600_fw::build_firmware().expect("build v600-fw");
        let dev = EmulatedV600::cold_boot(true, SceneKind::ColorBarsAndGrid);
        // Opening via V600Driver uploads the 65,536-byte image + checksum via 1B 06 and starts it via 1B 16 80!
        let mut driver = V600Driver::open(Box::new(EsintBridge(dev)), &img.edla)
            .expect("cold-boot V600Driver against clean-room v600-fw");

        let cfg = ScanConfig {
            source: ScanSource::Flatbed,
            x_dpi: 400,
            y_dpi: 400,
            width: 64,
            height: 16,
            color_mode: ColorMode::Color,
            bit_depth: 8,
            ..Default::default()
        };

        let mut sess = driver
            .start_scan(&cfg)
            .expect("start FBF 400dpi scan on clean-room v600-fw");
        let mut out = Vec::new();
        while let Some(line) = sess.next_line().expect("read line from clean-room v600-fw") {
            out.extend_from_slice(&line);
        }
        assert_eq!(out.len(), 64 * 16 * 3);
        assert!(
            out.iter().any(|&b| b > 20),
            "clean-room firmware should return image data"
        );
    }

    #[test]
    fn oracle_esfw_a1_completes_full_esint_v600_fbf_and_tpu_scans() {
        let edla = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../../blobs/esfwA1.bin"))
            .expect("read blobs/esfwA1.bin");
        let dev = EmulatedV600::from_edla(&edla, true, SceneKind::ColorBarsAndGrid)
            .expect("boot oracle esfwA1.bin");
        let mut driver = V600Driver::open(Box::new(EsintBridge(dev)), &edla)
            .expect("open V600Driver against real esfwA1.bin");

        type ScanCase = (&'static str, ScanSource, u32, u32, u32, u32, ColorMode, u8);
        let cases: &[ScanCase] = &[
            (
                "fbf_400_rgb8",
                ScanSource::Flatbed,
                400,
                400,
                64,
                32,
                ColorMode::Color,
                8,
            ),
            (
                "fbf_600_gray16",
                ScanSource::Flatbed,
                600,
                600,
                48,
                20,
                ColorMode::Gray,
                16,
            ),
            (
                "fbf_600_lineart",
                ScanSource::Flatbed,
                600,
                600,
                64,
                16,
                ColorMode::Lineart,
                1,
            ),
            (
                "fbf_1600_rgb16",
                ScanSource::Flatbed,
                1600,
                1600,
                48,
                16,
                ColorMode::Color,
                16,
            ),
            (
                "tpu_pos_800_rgb8",
                ScanSource::TpuPositive,
                800,
                800,
                48,
                16,
                ColorMode::Color,
                8,
            ),
            (
                "tpu_neg_400_rgb16",
                ScanSource::TpuNegative,
                400,
                400,
                32,
                16,
                ColorMode::Color,
                16,
            ),
            (
                "tpu_ir_800_gray8",
                ScanSource::TpuIr,
                800,
                800,
                48,
                16,
                ColorMode::Gray,
                8,
            ),
        ];
        for &(label, source, x_dpi, y_dpi, width, height, color_mode, bit_depth) in cases {
            let c = ScanConfig {
                source,
                x_dpi,
                y_dpi,
                width,
                height,
                color_mode,
                bit_depth,
                ..Default::default()
            };
            let mut sess = driver
                .start_scan(&c)
                .unwrap_or_else(|e| panic!("{label}: start_scan failed: {e}"));
            let mut out = Vec::new();
            while let Some(line) = sess
                .next_line()
                .unwrap_or_else(|e| panic!("{label}: next_line failed: {e}"))
            {
                out.extend_from_slice(&line);
            }
            let expected_row = match bit_depth {
                1 => (width as usize).div_ceil(8),
                8 => width as usize * usize::from(color_mode.channels()),
                16 => width as usize * usize::from(color_mode.channels()) * 2,
                _ => unreachable!(),
            };
            assert_eq!(
                out.len(),
                expected_row * height as usize,
                "{label}: exact output size"
            );
        }
    }
}
