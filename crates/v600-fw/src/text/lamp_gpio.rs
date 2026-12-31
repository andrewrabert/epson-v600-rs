//! Mid-scan handler, lamp switching/PWM, power/GPIO control, AFE SPI, buttons/LEDs & sleep/wake I/O.

use s1c33::asm::reg::*;
use s1c33::asm::{Addr8, BitAddr, FnSym, Section};
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Emit mid-scan command handler, lamp/PWM switching, GPIO/power, AFE SPI, LED/button, and sleep/wake I/O routines.
pub fn emit_lamp_gpio(s: &mut Section) {
    scan_handle_mid_cmd(s);
    lamp_turn_off_current(s);
    lamp_fbf_main_on(s);
    lamp_fbf_sub_on(s);
    lamp_fbf_dual_on(s);
    lamp_fbf_main_off(s);
    lamp_fbf_sub_off(s);
    lamp_fbf_dual_off(s);
    lamp_fbf_main_set(s);
    lamp_fbf_sub_set(s);
    lamp_tpu_vis_on(s);
    lamp_tpu_vis_off(s);
    lamp_tpu_vis_set(s);
    lamp_tpu_ir_on(s);
    lamp_tpu_ir_off(s);
    hw_tpu_aux_power_on(s);
    hw_tpu_aux_power_off(s);
    motor_wait_idle(s);
    motor_boot_nudge_tpu(s);
    hw_init_gpio_defaults(s);
    hw_write_ccd_clk_regs(s);
    lamp_pwm_set(s);
    lamp_fbf_main_gpio(s);
    lamp_fbf_sub_gpio(s);
    lamp_tpu_vis_gpio(s);
    lamp_tpu_ir_gpio(s);
    hw_write_gpio_c2(s);
    hw_write_gpio_c3(s);
    hw_write_ccd_xwindow(s);
    hw_init_power_pins(s);
    hw_set_pwr_fd08_bit4(s);
    hw_set_gpio_be_bit3(s);
    hw_set_pwr_fd08_bit7_inv(s);
    hw_set_pwr_fd0c_bit0(s);
    hw_set_pwr_fd08_bit5(s);
    hw_set_pwr_fd08_bit6_inv(s);
    afe_spi_read16(s);
    afe_spi_write16(s);
    hw_init_led_and_lamp_ports(s);
    hw_set_status_led(s);
    hw_read_buttons(s);
    hw_set_breathe_led(s);
    hw_motor_and_io_wake_cfg(s);
    hw_motor_and_io_sleep_cfg(s);
}

/// Service mid-scan host commands (`1E 18` cancel, `1E 85` button, `1B 03` status) and scan aborts.
///
/// Checks `G_SCAN_STATE` bits 1/2 or reads a 2-byte command; on abort, clears lamp sync, stops
/// motor lines, flushes the scan/packer/DMA/USB EP1 FIFO pipeline, clears `G_REM_BLOCKS`, and
/// re-enables ASIC and USB interrupts.
fn scan_handle_mid_cmd(s: &mut Section) {
    let mark_abort = s.local();
    let handle_btn_cmd = s.local();
    let check_1b_cmd = s.local();
    let check_abort = s.local();
    let set_abort_flags = s.local();
    let stop_motor = s.local();
    let wait_motor_stop_loop = s.local();
    let flush_scan_pipeline = s.local();
    let wait_flush_lines_loop = s.local();
    let drain_dma_start = s.local();
    let drain_dma_loop = s.local();
    let check_usb_fifo_drain = s.local();
    let drain_usb_fifo_loop = s.local();
    let restore_irqs_and_ctrl = s.local();
    let exit = s.local();
    s.label(sym::SCAN_HANDLE_MID_CMD);
    s.pushn(R1);
    s.sub_sp(1);
    s.load_u32_via(R1, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 0);
    s.load_u8_via(R4, R5, G_SCAN_STATE);
    s.and_i(R4, 2);
    s.cmp(R4, R0);
    s.br(Cond::Ne, mark_abort);
    s.ld_ub(R4, R5);
    s.and_i(R4, 4);
    s.cmp(R4, R0);
    s.br_d(Cond::Ne, mark_abort, |s| s.ld_imm(R4, 0));
    s.st_sp_b(R4, 0);
    s.st_sp_b(R4, 1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 2));
    s.ld_sp_ub(R4, 0);
    s.cmp_i(R4, cmd::PREFIX_1E);
    s.br_d(Cond::Ne, check_1b_cmd, |s| s.cmp_i(R4, cmd::PREFIX_1B));
    s.ld_sp_ub(R4, 1);
    s.cmp_i(R4, 24);
    s.br(Cond::Eq, mark_abort);
    s.cmp_i(R4, 0x85);
    s.br(Cond::Eq, handle_btn_cmd);
    s.jp(check_abort);
    s.bind(mark_abort);
    s.jp_d(check_abort, |s| s.ld_imm(R0, 1));
    s.bind(handle_btn_cmd);
    s.call(sym::CMD_1E_85_BUTTON);
    s.jp(check_abort);
    s.bind(check_1b_cmd);
    s.br(Cond::Ne, check_abort);
    s.ld_sp_ub(R4, 1);
    s.cmp_i(R4, 3);
    s.br(Cond::Ne, check_abort);
    s.call(sym::CMD_1B_03_STATUS);
    s.bind(check_abort);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, exit);
    s.load_u8_via(R4, R6, ASIC_MOT_SYNC);
    s.and_i(R4, 12);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, set_abort_flags);
    s.ld_addr(R4, ASIC_LAMP_CTRL);
    s.bclr(R4, 0, 3);
    s.ld_ub(R4, R6);
    s.and_i8(R4, !0x0C);
    s.st_b(R6, R4);
    s.bind(set_abort_flags);
    s.load_u8_via(R4, R5, G_VENDOR_FLAGS);
    s.or_i(R4, 12);
    s.st_b(R5, R4);
    s.load_u8(R4, G_SCAN_FLAGS);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, stop_motor, |s| s.ld_imm(R5, 1));
    s.load_u32(R4, G_REM_BLOCKS);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, stop_motor);
    s.ld_addr(R5, G_SCAN_STATE);
    s.bset(R5, 0, 3);
    s.jp(exit);
    s.bind(stop_motor);
    s.store_u32(R4, ASIC_MOT_LINES, R5);
    s.ld_addr(R5, ASIC_MOT_CTRL);
    s.ld_addr(R6, G_SYS_STATUS);
    s.bind(wait_motor_stop_loop);
    s.ld_ub(R4, R5);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_motor_stop_loop);
    s.ld_ub(R4, R6);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, flush_scan_pipeline);
    s.load_u8(R4, G_SCAN_FLAGS);
    s.and_i(R4, 64);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_motor_stop_loop);
    s.bind(flush_scan_pipeline);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bclr(R5, 0x29, 2);
    s.ld_addr(R5, G_SCAN_STATE);
    s.bset(R5, 0, 3);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_imm(R6, 0);
    s.st_f8(R5, R6, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R6, ASIC_IRQ_EN2.from_base(ASIC_IRQ_EN0));
    s.ld_ub(R4, R5);
    s.and_i8(R4, !0x0C);
    s.st_b(R5, R4);
    s.ld_imm(R4, 2);
    s.st_b_d(R1, R4, 2);
    s.st_b_d(R1, R6, 0x12);
    s.sub_i(R5, 0xB00);
    s.load_u32(R4, G_SCAN_BUF_ADDR);
    s.st_w(R5, R4);
    s.st_w_d(R5, R4, 0x10);
    s.add_i(R5, 0xF0);
    s.bclr(R5, 0, 0);
    s.bset(R5, 0, 0);
    s.add_i(R5, 0x100);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 7);
    s.ld_addr(R7, ASIC_PACK_GO);
    s.bclr(R7, 0, 0);
    s.bset(R7, 0, 7);
    s.ld_addr(R6, ASIC_BLK_TRAILER);
    s.ld_imm(R8, 1);
    s.st_w(R6, R8);
    s.ld_imm(R5, 0x10);
    s.ld_addr(R4, ASIC_BLK_CTRL);
    s.st_f32(R4, R5, ASIC_BLK_BYTES.from_base(ASIC_BLK_CTRL));
    s.st_w(R6, R8);
    s.ld_addr(R5, ASIC_DMA_CTRL);
    s.bclr_flag(R5, asic_bit::DMA_GO.from_base(ASIC_DMA_CTRL));
    s.bset_f(R5, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL), 7);
    s.bset(R1, 0x57, 2);
    s.ld_f8(R4, R5, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL));
    s.or(R4, R8);
    s.st_f8(R5, R4, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL));
    s.ld_ub(R4, R7);
    s.or(R4, R8);
    s.st_b(R7, R4);
    s.store_u32(R4, ASIC_MOT_LINES, R8);
    s.add_i(R5, 0x740);
    s.bset(R5, 0, 1);
    s.sub_i(R5, 0x20);
    s.bset(R5, 0, 2);
    s.add_i(R5, 1);
    s.bset(R5, 0, 3);
    s.add_i(R5, 0x13);
    s.bind(wait_flush_lines_loop);
    s.ld_w(R4, R5);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_flush_lines_loop);
    s.load_u8(R4, ASIC_PACK_GO);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, drain_dma_start, |s| s.mov(R5, R1));
    s.ld_addr(R4, ASIC_DMA_CTRL);
    s.ld_f8(R4, R4, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL));
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_usb_fifo_drain);
    s.bind(drain_dma_start);
    s.add_i(R5, 0x57);
    s.ld_addr(R6, ASIC_PACK_GO);
    s.bind(drain_dma_loop);
    s.bset(R5, 0, 2);
    s.ld_ub(R4, R6);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, drain_dma_loop);
    s.ld_addr(R4, ASIC_DMA_CTRL);
    s.ld_f8(R4, R4, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL));
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, drain_dma_loop);
    s.bind(check_usb_fifo_drain);
    s.ld_imm(R4, 0x29);
    s.mov(R6, R4);
    s.mov(R5, R1);
    s.add(R5, R4);
    s.mov(R4, R5);
    s.ld_i8(R5, 0x80);
    s.ext_ub(R7, R5);
    s.ld_ub(R4, R4);
    s.and(R4, R5);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, restore_irqs_and_ctrl, |s| s.mov(R5, R1));
    s.add_i(R5, 0x57);
    s.mov(R4, R1);
    s.add(R4, R6);
    s.mov(R6, R4);
    s.bind(drain_usb_fifo_loop);
    s.bset(R5, 0, 2);
    s.ld_ub(R4, R6);
    s.and(R4, R7);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, drain_usb_fifo_loop);
    s.bind(restore_irqs_and_ctrl);
    s.bclr(R1, 0x52, 6);
    s.bclr(R1, 0x51, 7);
    s.ld_addr(R5, ASIC_MOT_CTRL1);
    s.bclr(R5, 0, 3);
    s.add_i(R5, 0x1F);
    s.bclr(R5, 0, 1);
    s.sub_i(R5, 0x150);
    s.bclr(R5, 0, 0);
    s.ld_imm(R5, 0);
    s.store_u32(R4, G_REM_BLOCKS, R5);
    s.load_u8_via(R4, R5, ASIC_IRQ_EN0);
    s.or_i(R4, 12);
    s.st_b(R5, R4);
    s.ld_imm(R4, 2);
    s.st_b_d(R1, R4, 0x12);
    s.ld_f8(R4, R5, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.or_i(R4, 3);
    s.st_f8(R5, R4, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.bind(exit);
    s.add_sp(1);
    s.popn(R1);
    s.ret();
}

/// Turn off whichever lamp is currently active in `G_LAMP_STATE & 0x0F` (`1`/`2`/`4`/`8`/`10`).
fn lamp_turn_off_current(s: &mut Section) {
    let check_tpu_vis = s.local();
    let check_tpu_ir = s.local();
    let check_fbf_sub = s.local();
    let check_fbf_dual = s.local();
    let exit = s.local();
    s.label(sym::LAMP_TURN_OFF_CURRENT);
    s.load_u16(R4, G_LAMP_STATE);
    s.mov(R6, R4);
    s.and_i(R6, 15);
    s.cmp_i(R6, 1);
    s.br(Cond::Ne, check_tpu_vis);
    s.call(sym::LAMP_FBF_MAIN_OFF);
    s.jp(exit);
    s.bind(check_tpu_vis);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 2);
    s.br(Cond::Ne, check_tpu_ir);
    s.call(sym::LAMP_TPU_VIS_OFF);
    s.jp(exit);
    s.bind(check_tpu_ir);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 4);
    s.br(Cond::Ne, check_fbf_sub);
    s.call_d(sym::LAMP_TPU_IR_OFF, |s| s.ld_imm(R6, 1));
    s.jp(exit);
    s.bind(check_fbf_sub);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 8);
    s.br(Cond::Ne, check_fbf_dual);
    s.call_dw(2, sym::LAMP_FBF_SUB_OFF, |s| s.ld_imm(R6, 1));
    s.jp(exit);
    s.bind(check_fbf_dual);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 10);
    s.br(Cond::Ne, exit);
    s.call_d(sym::LAMP_FBF_DUAL_OFF, |s| s.ld_imm(R6, 1));
    s.bind(exit);
    s.ret();
}

/// Turn on FBF main lamp (and off FBF sub), setting `G_LAMP_STATE` nibble to `1`.
///
/// `R6` (`u8`): if `1`, resets `G_SLEEP_MODE` and `G_IDLE_TICKS` to `0`.
fn lamp_fbf_main_on(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_FBF_MAIN_ON);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.call_d(sym::LAMP_FBF_MAIN_SET, |s| s.ld_imm(R6, 1));
    s.call_d(sym::LAMP_FBF_SUB_SET, |s| s.ld_imm(R6, 0));
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 1);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ld_imm(R5, 0));
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Turn on FBF sub lamp (and off FBF main), setting `G_LAMP_STATE` nibble to `8`.
///
/// `R6` (`u8`): if `1`, resets `G_SLEEP_MODE` and `G_IDLE_TICKS` to `0`.
fn lamp_fbf_sub_on(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_FBF_SUB_ON);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.call_dw(2, sym::LAMP_FBF_SUB_SET, |s| s.ld_imm(R6, 1));
    s.call_dw(2, sym::LAMP_FBF_MAIN_SET, |s| s.ld_imm(R6, 0));
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 8);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ld_imm(R5, 0));
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Turn on both FBF main and sub lamps, setting `G_LAMP_STATE` nibble to `10`.
///
/// `R6` (`u8`): if `1`, resets `G_SLEEP_MODE` and `G_IDLE_TICKS` to `0`.
fn lamp_fbf_dual_on(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_FBF_DUAL_ON);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.call_d(sym::LAMP_FBF_SUB_SET, |s| s.ld_imm(R6, 1));
    s.call_d(sym::LAMP_FBF_MAIN_SET, |s| s.ld_imm(R6, 1));
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 10);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ld_imm(R5, 0));
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Turn off FBF main lamp and clear `G_LAMP_STATE` nibble to `0`.
///
/// `R6` (`u8`): if `1`, resets `G_IDLE_TICKS` to `0`.
fn lamp_fbf_main_off(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_FBF_MAIN_OFF);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.call_d(sym::LAMP_FBF_MAIN_SET, |s| s.ld_imm(R6, 0));
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ld_imm(R5, 0));
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Turn off FBF sub lamp and set `G_LAMP_STATE` nibble to `9`.
///
/// `R6` (`u8`): if `1`, resets `G_IDLE_TICKS` to `0`.
fn lamp_fbf_sub_off(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_FBF_SUB_OFF);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.call_d(sym::LAMP_FBF_SUB_SET, |s| s.ld_imm(R6, 0));
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 9);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ld_imm(R5, 0));
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Turn off both FBF sub and main lamps and set `G_LAMP_STATE` nibble to `11`.
///
/// `R6` (`u8`): if `1`, resets `G_IDLE_TICKS` to `0`.
fn lamp_fbf_dual_off(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_FBF_DUAL_OFF);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.call_d(sym::LAMP_FBF_SUB_SET, |s| s.ld_imm(R6, 0));
    s.call_d(sym::LAMP_FBF_MAIN_SET, |s| s.ld_imm(R6, 0));
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 11);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ld_imm(R5, 0));
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Drive FBF main lamp GPIO (`R6` = `u8` on/off) via `LAMP_FBF_MAIN_GPIO`.
fn lamp_fbf_main_set(s: &mut Section) {
    s.label(sym::LAMP_FBF_MAIN_SET);
    s.call_d(sym::LAMP_FBF_MAIN_GPIO, |s| s.ext_ub(R6, R6));
    s.ret();
}

/// Drive FBF sub lamp GPIO (`R6` = `u8` on/off) via `LAMP_FBF_SUB_GPIO`.
fn lamp_fbf_sub_set(s: &mut Section) {
    s.label(sym::LAMP_FBF_SUB_SET);
    s.call_d(sym::LAMP_FBF_SUB_GPIO, |s| s.ext_ub(R6, R6));
    s.ret();
}

/// Turn on TPU visible lamp, set `G_LAMP_STATE` nibble to `2`, and clear `G_SLEEP_MODE`/`G_IDLE_TICKS`.
fn lamp_tpu_vis_on(s: &mut Section) {
    s.label(sym::LAMP_TPU_VIS_ON);
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 2);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.call_d(sym::LAMP_TPU_VIS_SET, |s| s.ld_imm(R6, 1));
    s.ret();
}

/// Turn off TPU visible and IR lamps, set `G_LAMP_STATE` nibble to `3`, and reset `G_IDLE_TICKS`.
fn lamp_tpu_vis_off(s: &mut Section) {
    s.label(sym::LAMP_TPU_VIS_OFF);
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 3);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.call_d(sym::LAMP_TPU_VIS_SET, |s| s.ld_imm(R6, 0));
    s.ld_imm(R6, 0);
    s.call(sym::LAMP_TPU_IR_GPIO);
    s.ret();
}

/// Drive TPU visible lamp GPIO (`R6` = `u8` on/off) via `LAMP_TPU_VIS_GPIO`.
fn lamp_tpu_vis_set(s: &mut Section) {
    s.label(sym::LAMP_TPU_VIS_SET);
    s.call_d(sym::LAMP_TPU_VIS_GPIO, |s| s.ext_ub(R6, R6));
    s.ret();
}

/// Turn on TPU IR lamp, set `G_LAMP_STATE` nibble to `4` (`+2 = 0xA020`), and clear `G_SLEEP_MODE`/`G_IDLE_TICKS`.
fn lamp_tpu_ir_on(s: &mut Section) {
    s.label(sym::LAMP_TPU_IR_ON);
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 4);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFFA020);
    s.st_h_d(R5, R4, 2);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.call_d(sym::LAMP_TPU_IR_GPIO, |s| s.ld_imm(R6, 1));
    s.ret();
}

/// Turn off TPU IR lamp, set `G_LAMP_STATE` nibble to `5`, and reset `G_IDLE_TICKS`.
///
/// `R6` (`u8`): if `1`, also disables the TPU aux power rail via `HW_TPU_AUX_POWER_OFF`.
fn lamp_tpu_ir_off(s: &mut Section) {
    let exit = s.local();
    s.label(sym::LAMP_TPU_IR_OFF);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 5);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFFFF8020);
    s.st_h_d(R5, R4, 2);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.ld_imm(R6, 0);
    s.call(sym::LAMP_TPU_IR_GPIO);
    s.cmp_i(R1, 1);
    s.br(Cond::Ne, exit);
    s.call(sym::HW_TPU_AUX_POWER_OFF);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Sequence TPU auxiliary power rail on (`ASIC_PWR_FD08` bit 5 pre-charge + bit 6 active-low enable).
fn hw_tpu_aux_power_on(s: &mut Section) {
    s.label(sym::HW_TPU_AUX_POWER_ON);
    s.pushn(R2);
    s.ld_sym(R2, sym::HW_SET_PWR_FD08_BIT5, 0);
    s.call_reg_d(R2, |s| s.ld_imm(R6, 1));
    s.ld_sym(R1, sym::HW_DELAY_TIMER, 0);
    s.ld_imm(R6, 0x4650);
    s.call_reg(R1);
    s.call_d(sym::HW_SET_PWR_FD08_BIT6_INV, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0x7D0);
    s.call_reg(R1);
    s.ld_imm(R6, 0);
    s.call_reg(R2);
    s.popn(R2);
    s.ret();
}

/// Disable TPU auxiliary power rail (`HW_SET_PWR_FD08_BIT6_INV(0)`).
fn hw_tpu_aux_power_off(s: &mut Section) {
    s.label(sym::HW_TPU_AUX_POWER_OFF);
    s.ld_imm(R6, 0);
    s.call(sym::HW_SET_PWR_FD08_BIT6_INV);
    s.ret();
}

/// Query stepper motor busy status, clearing `G_SYS_STATUS` bit 6 if `ASIC_MOT_DRIVE == 0`.
///
/// Returns `1` in `R4` if busy (`G_SYS_STATUS` bit 6 set), `0` if idle.
fn motor_wait_idle(s: &mut Section) {
    let read_busy_flag = s.local();
    s.label(sym::MOTOR_WAIT_IDLE);
    s.load_u16(R4, ASIC_MOT_DRIVE);
    s.ext_uh(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, read_busy_flag);
    s.clr_bit(R5, sys_status::BUSY);
    s.bind(read_busy_flag);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 64);
    s.not(R5, R4);
    s.add_i(R5, 1);
    s.or(R5, R4);
    s.srl_i(R5, 31);
    s.mov(R4, R5);
    s.ret();
}

/// Select TPU motor (if needed) and perform a blocking 8-step boot nudge using `HOMING_RAMP_TPU_TAIL`.
fn motor_boot_nudge_tpu(s: &mut Section) {
    let setup_nudge = s.local();
    let wait_nudge_idle_loop = s.local();
    s.label(sym::MOTOR_BOOT_NUDGE_TPU);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 3);
    s.br(Cond::Eq, setup_nudge);
    s.call_d(sym::MOTOR_SELECT_AND_ENABLE, |s| s.ld_imm(R6, 3));
    s.bind(setup_nudge);
    s.ld_addr(R5, ASIC_MOT_ACCEL);
    s.ld_imm(R4, 8);
    s.st_f32(R5, R4, ASIC_MOT_STEPS.from_base(ASIC_MOT_ACCEL));
    s.ld_imm(R7, 0);
    s.st_f16(R5, R7, ASIC_MOT_LEAD.from_base(ASIC_MOT_ACCEL));
    s.st_h(R5, R7);
    s.st_f16(R5, R7, ASIC_MOT_DECEL.from_base(ASIC_MOT_ACCEL));
    s.ld_imm(R6, 0x1C);
    s.store_u8(R4, G_MOT_FLAGS_SAVE, R6);
    s.ld_sym(R4, sym::HOMING_RAMP_TPU_TAIL, 0);
    s.ld_uh(R6, R4);
    s.store_u16(R4, SDRAM_RAMP_BASE.half_at(0), R6);
    s.ld_imm(R4, 0x10000);
    s.st_f32(R5, R4, ASIC_MOT_RAMP.from_base(ASIC_MOT_ACCEL));
    s.st_f16(R5, R7, ASIC_MOT_RLEN.from_base(ASIC_MOT_ACCEL));
    s.load_u8(R4, ASIC_MOT_PHASE_I);
    s.and_i(R4, 63);
    s.sll_i(R4, 1);
    s.add(R4, R5);
    s.ld_uh_d(R6, R4, 0x80);
    s.add_i(R5, 0x26);
    s.st_h(R5, R6);
    s.ld_uh_d(R6, R4, 0x80);
    s.call_d(sym::MOTOR_ALIGN_PHASE, |s| s.ext_uh(R6, R6));
    s.ld_imm(R5, 0x124);
    s.store_u16(R4, ASIC_MOT_CTRL, R5);
    s.clr_bit(R5, asic_bit::MOT_SYNC_SCAN);
    s.set_bit(R5, sys_status::BUSY);
    s.ld_sym(R6, sym::MOTOR_TIMER1_STAGE1, 0);
    s.ld_imm(R7, 0x2710);
    s.call(sym::HW_ARM_TIMER1);
    s.bind(wait_nudge_idle_loop);
    s.call(sym::MOTOR_WAIT_IDLE);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_nudge_idle_loop);
    s.ret();
}

/// Initialize default ASIC GPIO/pinmux registers (`ASIC_GPIO_80..ASIC_GPIO_F8`) and enable breathe LED.
fn hw_init_gpio_defaults(s: &mut Section) {
    s.label(sym::HW_INIT_GPIO_DEFAULTS);
    s.ld_imm(R5, 0x30);
    s.store_u8(R4, ASIC_GPIO_80, R5);
    s.ld_imm(R5, 0);
    s.add_i(R4, 0x3D);
    s.st_b(R4, R5);
    s.ld_imm(R6, 8);
    s.add_i(R4, 1);
    s.st_b(R4, R6);
    s.add_i(R4, 2);
    s.st_b(R4, R5);
    s.add_i(R4, 1);
    s.st_b(R4, R5);
    s.add_i(R4, 3);
    s.st_b(R4, R5);
    s.add_i(R4, 8);
    s.st_b(R4, R5);
    s.add_i(R4, 1);
    s.st_b(R4, R5);
    s.sub_i(R4, 8);
    s.st_b(R4, R5);
    s.add_i(R4, 11);
    s.st_b(R4, R6);
    s.add_i(R4, 5);
    s.st_b(R4, R5);
    s.sub_i(R4, 1);
    s.st_b(R4, R5);
    s.add_i(R4, 9);
    s.st_b(R4, R5);
    s.ld_i8(R6, 0x90);
    s.sub_i(R4, 1);
    s.st_b(R4, R6);
    s.add_i(R4, 0x10);
    s.st_b(R4, R5);
    s.ld_imm(R6, 0xFF);
    s.call(sym::HW_SET_BREATHE_LED);
    s.ld_addr(R5, ASIC_BREATHE_EN);
    s.bset(R5, 0, 0);
    s.ret();
}

/// Write CCD clock timing registers (`ASIC_CLK_88 = R6`, `ASIC_CLK_8A = R7`, `ASIC_CLK_8C = R8`).
fn hw_write_ccd_clk_regs(s: &mut Section) {
    s.label(sym::HW_WRITE_CCD_CLK_REGS);
    s.ext_uh(R6, R6);
    s.ext_uh(R7, R7);
    s.ext_ub(R8, R8);
    s.store_u16(R4, ASIC_CLK_88, R6);
    s.add_i(R4, 2);
    s.st_h(R4, R7);
    s.add_i(R4, 2);
    s.st_b(R4, R8);
    s.ret();
}

/// Configure hardware lamp PWM channels (`ASIC_LAMP_PWM0`/`PWM1`) in direct or modulated mode.
///
/// `R6` (`u8`): lamp channel (`0..=3`); `R7` (`u8`): `0` = direct window, `1` = modulated PWM;
/// `R8` (`u32`): PWM start; `R9` (`u32`): PWM end/duty; stack `[sp+0x14]` (`u8`): alt 10/3 scale flag.
/// Followed by a trailing 4-instruction unused stub writing `R6` to `ASIC_GPIO_BF`.
fn lamp_pwm_set(s: &mut Section) {
    let direct_chk_ch2_3 = s.local();
    let direct_ch0 = s.local();
    let direct_ch1 = s.local();
    let direct_ch2 = s.local();
    let direct_pwm1_enable = s.local();
    let check_mod_mode = s.local();
    let mod_chk_ch2_3 = s.local();
    let mod_ch0 = s.local();
    let mod_ch0_scale_alt = s.local();
    let mod_ch0_store_duty = s.local();
    let mod_ch1 = s.local();
    let mod_ch1_scale_alt = s.local();
    let mod_ch1_store_duty = s.local();
    let mod_write_lamp_ctrl = s.local();
    let mod_ch2 = s.local();
    let ch3_direct_pwm0 = s.local();
    let direct_pwm0_enable = s.local();
    let direct_store_window = s.local();
    let exit = s.local();
    s.label(sym::LAMP_PWM_SET);
    s.pushn(R3);
    s.mov(R0, R9);
    s.ext_ub(R6, R6);
    s.ext_ub(R7, R7);
    s.ld_sp_ub(R9, 0x14);
    s.cmp_i(R7, 0);
    s.br_d(Cond::Ne, check_mod_mode, |s| s.ld_imm(R3, 10));
    s.cmp_i(R6, 1);
    s.br_d(Cond::Eq, direct_ch1, |s| s.cmp_i(R6, 1));
    s.br_d(Cond::Gt, direct_chk_ch2_3, |s| s.cmp_i(R6, 2));
    s.cmp_i(R6, 0);
    s.br(Cond::Eq, direct_ch0);
    s.jp(exit);
    s.bind(direct_chk_ch2_3);
    s.br_d(Cond::Eq, direct_ch2, |s| s.cmp_i(R6, 3));
    s.br(Cond::Eq, ch3_direct_pwm0);
    s.jp(exit);
    s.bind(direct_ch0);
    s.ld_addr(R5, ASIC_LAMP_AUX48);
    s.bclr(R5, 0, 4);
    s.add_i(R5, 0x17);
    s.bset(R5, 0, 4);
    s.bclr(R5, 0, 0);
    s.sub_i(R5, 1);
    s.bclr(R5, 0, 0);
    s.add_i(R5, 0x4A2);
    s.bset(R5, 7, 0);
    s.jp(direct_pwm0_enable);
    s.bind(direct_ch1);
    s.ld_addr(R5, ASIC_LAMP_AUX48);
    s.bclr(R5, 0, 5);
    s.add_i(R5, 0x17);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 1);
    s.sub_i(R5, 1);
    s.bclr(R5, 0, 1);
    s.add_i(R5, 0x4A2);
    s.bset(R5, 7, 1);
    s.jp(direct_pwm1_enable);
    s.bind(direct_ch2);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_LAMP_FD07.from_base(ASIC_LED_PORT), 1);
    s.bset_f(R5, ASIC_LAMP_FD06.from_base(ASIC_LED_PORT), 7);
    s.bclr_f(R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT), 7);
    s.sub_i(R5, 0x4B8);
    s.bset(R5, 0, 5);
    s.bind(direct_pwm1_enable);
    s.ld_addr(R5, ASIC_LAMP_CTRL);
    s.bset(R5, 0, 1);
    s.bclr(R5, 0, 5);
    s.ld_addr(R4, ASIC_LAMP_PWM1);
    s.jp(direct_store_window);
    s.bind(check_mod_mode);
    s.cmp_i(R7, 1);
    s.br_d(Cond::Ne, exit, |s| s.cmp_i(R6, 1));
    s.br_d(Cond::Eq, mod_ch1, |s| s.cmp_i(R6, 1));
    s.br_d(Cond::Gt, mod_chk_ch2_3, |s| s.cmp_i(R6, 2));
    s.cmp_i(R6, 0);
    s.br(Cond::Eq, mod_ch0);
    s.jp(exit);
    s.bind(mod_chk_ch2_3);
    s.br_d(Cond::Eq, mod_ch2, |s| s.cmp_i(R6, 3));
    s.br(Cond::Eq, ch3_direct_pwm0);
    s.jp(exit);
    s.bind(mod_ch0);
    s.ld_addr(R5, ASIC_LAMP_AUX48);
    s.bclr(R5, 0, 4);
    s.add_i(R5, 0x17);
    s.bset(R5, 0, 4);
    s.bclr(R5, 0, 0);
    s.sub_i(R5, 1);
    s.bclr(R5, 0, 0);
    s.add_i(R5, 0x4A2);
    s.bset(R5, 7, 0);
    s.sub_i(R5, 0xC40);
    s.bset(R5, 0, 4);
    s.store_u32(R4, ASIC_LAMP_PWM0, R8);
    s.cmp_i(R9, 0);
    s.br(Cond::Ne, mod_ch0_scale_alt);
    s.add_i(R4, 0x7A0);
    s.ld_w(R1, R4);
    s.sll_i(R1, 1);
    s.ld_w(R6, R4);
    s.sll_i(R6, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.sub(R1, R4);
    s.add_i(R1, 5);
    s.store_u32(R4, ASIC_LAMP_PWM0_END, R1);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 4);
    s.sub(R6, R4);
    s.and_i(R6, 0x3FFFFFFF);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM0_PER, R4);
    s.mov(R6, R0);
    s.sll_i(R6, 4);
    s.sub(R6, R0);
    s.sll_i(R6, 1);
    s.jp_d(mod_ch0_store_duty, |s| s.srl_i(R6, 2));
    s.bind(mod_ch0_scale_alt);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 2);
    s.add(R6, R4);
    s.sll_i(R6, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 3));
    s.mov(R1, R4);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 2);
    s.add(R6, R4);
    s.sll_i(R6, 1);
    s.mov(R7, R3);
    s.sll_i(R7, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.add(R7, R3));
    s.sub(R1, R4);
    s.add_i(R1, 5);
    s.store_u32(R4, ASIC_LAMP_PWM0_END, R1);
    s.add_i(R4, 0x79C);
    s.ld_w(R6, R4);
    s.ld_imm(R4, 0x5A);
    s.mlt_w(R6, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 3));
    s.mov(R6, R4);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM0_PER, R4);
    s.mov(R6, R0);
    s.sll_i(R6, 3);
    s.add(R6, R0);
    s.bind(mod_ch0_store_duty);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM0_DUTY, R4);
    s.load_u8_via(R4, R5, ASIC_LAMP_CTRL);
    s.jp_dw(2, mod_write_lamp_ctrl, |s| s.or_i(R4, 1));
    s.bind(mod_ch1);
    s.ld_addr(R5, ASIC_LAMP_AUX48);
    s.bclr(R5, 0, 5);
    s.add_i(R5, 0x17);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 1);
    s.sub_i(R5, 1);
    s.bclr(R5, 0, 1);
    s.add_i(R5, 0x4A2);
    s.bset(R5, 7, 1);
    s.sub_i(R5, 0xC40);
    s.bset(R5, 0, 5);
    s.store_u32(R4, ASIC_LAMP_PWM1, R8);
    s.cmp_i(R9, 0);
    s.br(Cond::Ne, mod_ch1_scale_alt);
    s.add_i(R5, 0x770);
    s.ld_w(R1, R5);
    s.sll_i(R1, 1);
    s.ld_w(R6, R5);
    s.sll_i(R6, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.sub(R1, R4);
    s.add_i(R1, 5);
    s.store_u32(R4, ASIC_LAMP_PWM1_END, R1);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 4);
    s.sub(R6, R4);
    s.and_i(R6, 0x3FFFFFFF);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM1_PER, R4);
    s.mov(R6, R0);
    s.sll_i(R6, 4);
    s.sub(R6, R0);
    s.sll_i(R6, 1);
    s.jp_d(mod_ch1_store_duty, |s| s.srl_i(R6, 2));
    s.bind(mod_ch1_scale_alt);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 2);
    s.add(R6, R4);
    s.sll_i(R6, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 3));
    s.mov(R1, R4);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 2);
    s.add(R6, R4);
    s.sll_i(R6, 1);
    s.mov(R7, R3);
    s.sll_i(R7, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.add(R7, R3));
    s.sub(R1, R4);
    s.add_i(R1, 5);
    s.store_u32(R4, ASIC_LAMP_PWM1_END, R1);
    s.add_i(R4, 0x78C);
    s.ld_w(R6, R4);
    s.ld_imm(R4, 0x5A);
    s.mlt_w(R6, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 3));
    s.mov(R6, R4);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM1_PER, R4);
    s.mov(R6, R0);
    s.sll_i(R6, 3);
    s.add(R6, R0);
    s.bind(mod_ch1_store_duty);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM1_DUTY, R4);
    s.load_u8_via(R4, R5, ASIC_LAMP_CTRL);
    s.or_i(R4, 2);
    s.bind(mod_write_lamp_ctrl);
    s.st_b(R5, R4);
    s.jp(exit);
    s.bind(mod_ch2);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_LAMP_FD07.from_base(ASIC_LED_PORT), 1);
    s.bset_f(R5, ASIC_LAMP_FD06.from_base(ASIC_LED_PORT), 7);
    s.bclr_f(R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT), 7);
    s.sub_i(R5, 0x4B8);
    s.bset(R5, 0, 5);
    s.sub_i(R5, 0x788);
    s.bset(R5, 0, 1);
    s.bset(R5, 0, 5);
    s.store_u32(R4, ASIC_LAMP_PWM1, R8);
    s.add_i(R5, 0x770);
    s.ld_w(R1, R5);
    s.sll_i(R1, 1);
    s.ld_w(R6, R5);
    s.sll_i(R6, 1);
    s.ld_sym(R2, sym::RT_UDIVMOD32, 0);
    s.call_reg_d(R2, |s| s.mov(R7, R3));
    s.sub(R1, R4);
    s.add_i(R1, 5);
    s.store_u32(R4, ASIC_LAMP_PWM1_END, R1);
    s.load_u32_via(R4, R5, ASIC_LINE_PERIOD);
    s.mov(R6, R4);
    s.sll_i(R6, 4);
    s.sub(R6, R4);
    s.and_i(R6, 0x3FFFFFFF);
    s.call_reg_d(R2, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM1_PER, R4);
    s.mov(R6, R0);
    s.sll_i(R6, 4);
    s.sub(R6, R0);
    s.sll_i(R6, 1);
    s.srl_i(R6, 2);
    s.call_reg_d(R2, |s| s.mov(R7, R3));
    s.store_u16(R5, ASIC_LAMP_PWM1_DUTY, R4);
    s.jp(exit);
    s.bind(ch3_direct_pwm0);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_LAMP_FD07.from_base(ASIC_LED_PORT), 0);
    s.bset_f(R5, ASIC_LAMP_FD06.from_base(ASIC_LED_PORT), 0);
    s.bclr_f(R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT), 0);
    s.sub_i(R5, 0x4B8);
    s.bset(R5, 0, 4);
    s.bind(direct_pwm0_enable);
    s.ld_addr(R5, ASIC_LAMP_CTRL);
    s.bset(R5, 0, 0);
    s.bclr(R5, 0, 4);
    s.ld_addr(R4, ASIC_LAMP_PWM0);
    s.bind(direct_store_window);
    s.st_w(R4, R8);
    s.add_i(R4, 4);
    s.st_w(R4, R0);
    s.bind(exit);
    s.popn(R3);
    s.ret();
    s.ext_ub(R6, R6);
    s.store_u8(R4, ASIC_GPIO_BF, R6);
    s.ret();
}

/// Drive FBF main lamp GPIO (`ASIC_LAMP_FD04` bit 0): `R6 == 1` sets high, otherwise clears.
fn lamp_fbf_main_gpio(s: &mut Section) {
    let clear_bit = s.local();
    let write_port = s.local();
    s.label(sym::LAMP_FBF_MAIN_GPIO);
    s.ext_ub(R6, R6);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_LAMP_FD07.from_base(ASIC_LED_PORT), 0);
    s.bset_f(R5, ASIC_LAMP_FD06.from_base(ASIC_LED_PORT), 0);
    s.cmp_i(R6, 1);
    s.br(Cond::Ne, clear_bit);
    s.ld_f8(R4, R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT));
    s.jp_d(write_port, |s| s.or_i(R4, 1));
    s.bind(clear_bit);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.ld_f8(R4, R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT));
    s.and_i8(R4, !0x01);
    s.bind(write_port);
    s.st_b_d(R5, R4, 4);
    s.ret();
}

/// Drive FBF sub lamp GPIO (`ASIC_LAMP_FD04` bit 7): `R6 == 1` sets high, otherwise clears.
fn lamp_fbf_sub_gpio(s: &mut Section) {
    let clear_bit = s.local();
    let write_port = s.local();
    s.label(sym::LAMP_FBF_SUB_GPIO);
    s.ext_ub(R6, R6);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_LAMP_FD07.from_base(ASIC_LED_PORT), 1);
    s.bset_f(R5, ASIC_LAMP_FD06.from_base(ASIC_LED_PORT), 7);
    s.cmp_i(R6, 1);
    s.br(Cond::Ne, clear_bit);
    s.ld_f8(R4, R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT));
    s.or_i8(R4, 0x80);
    s.jp(write_port);
    s.bind(clear_bit);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.ld_f8(R4, R5, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT));
    s.and_i(R4, 127);
    s.bind(write_port);
    s.st_b_d(R5, R4, 4);
    s.ret();
}

/// Drive TPU visible lamp GPIO (`ASIC_LAMP_AUX5E` bit 1): `R6 == 1` sets high, otherwise clears.
fn lamp_tpu_vis_gpio(s: &mut Section) {
    let clear_bit = s.local();
    let write_port = s.local();
    s.label(sym::LAMP_TPU_VIS_GPIO);
    s.ext_ub(R6, R6);
    s.ld_addr(R5, ASIC_LAMP_AUX48);
    s.bclr(R5, 0, 5);
    s.add_i(R5, 0x17);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 1);
    s.cmp_i(R6, 1);
    s.br_d(Cond::Ne, clear_bit, |s| s.sub_i(R5, 1));
    s.ld_ub(R4, R5);
    s.jp_d(write_port, |s| s.or_i(R4, 2));
    s.bind(clear_bit);
    s.load_u8_via(R4, R5, ASIC_LAMP_AUX5E);
    s.and_i8(R4, !0x02);
    s.bind(write_port);
    s.st_b(R5, R4);
    s.ret();
}

/// Drive TPU IR lamp GPIO (`ASIC_LAMP_AUX5E` bit 0): `R6 == 1` sets high, otherwise clears.
fn lamp_tpu_ir_gpio(s: &mut Section) {
    let clear_bit = s.local();
    let write_port = s.local();
    s.label(sym::LAMP_TPU_IR_GPIO);
    s.ext_ub(R6, R6);
    s.ld_addr(R5, ASIC_LAMP_AUX48);
    s.bclr(R5, 0, 4);
    s.add_i(R5, 0x17);
    s.bset(R5, 0, 4);
    s.bclr(R5, 0, 0);
    s.cmp_i(R6, 1);
    s.br_d(Cond::Ne, clear_bit, |s| s.sub_i(R5, 1));
    s.ld_ub(R4, R5);
    s.jp_d(write_port, |s| s.or_i(R4, 1));
    s.bind(clear_bit);
    s.load_u8_via(R4, R5, ASIC_LAMP_AUX5E);
    s.and_i8(R4, !0x01);
    s.bind(write_port);
    s.st_b(R5, R4);
    s.ret();
}

/// Write `R6` (`u8`) to `ASIC_GPIO_C2`.
fn hw_write_gpio_c2(s: &mut Section) {
    s.label(sym::HW_WRITE_GPIO_C2);
    s.ext_ub(R6, R6);
    s.store_u8(R4, ASIC_GPIO_C2, R6);
    s.ret();
}

/// Write `R6` (`u8`) to `ASIC_GPIO_C3`.
fn hw_write_gpio_c3(s: &mut Section) {
    s.label(sym::HW_WRITE_GPIO_C3);
    s.ext_ub(R6, R6);
    s.store_u8(R4, ASIC_GPIO_C3, R6);
    s.ret();
}

/// Write CCD horizontal capture window (`ASIC_CCD_XSTART = R6`, `ASIC_CCD_XEND = R7`).
///
/// Followed by two trailing unused stubs writing `ASIC_GPIO_EF` (`u8`) and `ASIC_GPIO_F8` (`u32`).
fn hw_write_ccd_xwindow(s: &mut Section) {
    s.label(sym::HW_WRITE_CCD_XWINDOW);
    s.ext_uh(R6, R6);
    s.ext_uh(R7, R7);
    s.store_u16(R4, ASIC_CCD_XSTART, R6);
    s.add_i(R4, 2);
    s.st_h(R4, R7);
    s.ret();
    s.ext_ub(R6, R6);
    s.store_u8(R4, ASIC_GPIO_EF, R6);
    s.ret();
    s.store_u32(R4, ASIC_GPIO_F8, R6);
    s.ret();
}

/// Update upper nibble `[7:4]` of `ASIC_GPIO_80` from `R6` (`u8`), preserving lower nibble `[3:0]`.
fn hw_init_power_pins(s: &mut Section) {
    s.label(sym::HW_INIT_POWER_PINS);
    s.ext_ub(R6, R6);
    s.ld_addr(R5, ASIC_GPIO_80);
    s.sll_i(R6, 4);
    s.ld_ub(R4, R5);
    s.and_i(R4, 15);
    s.or(R4, R6);
    s.st_b(R5, R4);
    s.ret();
}

/// Emit a single-bit GPIO toggle function (`R6 == 1` sets/clears `target`, `R6 == 0` does the opposite).
fn emit_gpio_bit_setter(
    s: &mut Section,
    name: FnSym,
    base_reg: Addr8,
    target: BitAddr,
    invert: bool,
    trailing_ret_pad: bool,
) {
    let chk_zero = s.local();
    let write_back = s.local();
    let exit = s.local();
    let field = target.reg.from_base(base_reg);
    let mask = target.mask();
    let emit_rmw = |s: &mut Section, set_bit: bool, delayed_jump: bool| {
        if set_bit {
            if delayed_jump && mask <= 31 {
                s.jp_d(write_back, |s| s.or_i(R4, i32::from(mask)));
            } else {
                if mask >= 0x80 {
                    s.or_i8(R4, mask);
                } else {
                    s.or_i(R4, i32::from(mask));
                }
                if delayed_jump {
                    s.jp(write_back);
                }
            }
        } else {
            if mask == 0x80 {
                s.and_i(R4, 0x7F);
            } else {
                s.and_i8(R4, !mask);
            }
            if delayed_jump {
                s.jp(write_back);
            }
        }
    };

    s.label(name);
    s.ext_ub(R6, R6);
    s.cmp_i(R6, 1);
    s.br_d(Cond::Ne, chk_zero, |s| s.cmp_i(R6, 0));
    s.ld_addr(R5, base_reg);
    if field.disp() == 0 {
        s.ld_ub(R4, R5);
    } else {
        s.ld_f8(R4, R5, field);
    }
    emit_rmw(s, !invert, true);
    s.bind(chk_zero);
    s.br(Cond::Ne, exit);
    s.ld_addr(R5, base_reg);
    if field.disp() == 0 {
        s.ld_ub(R4, R5);
    } else {
        s.ld_f8(R4, R5, field);
    }
    emit_rmw(s, invert, false);
    s.bind(write_back);
    if field.disp() == 0 {
        s.st_b(R5, R4);
    } else {
        s.st_f8(R5, R4, field);
    }
    s.bind(exit);
    s.ret();
    if trailing_ret_pad {
        s.ret();
    }
}

/// Set or clear bit 4 of `ASIC_PWR_FD08` (`R6 = 1|0`). `0x0200A750..0x0200A77C` (44 bytes)
fn hw_set_pwr_fd08_bit4(s: &mut Section) {
    emit_gpio_bit_setter(
        s,
        sym::HW_SET_PWR_FD08_BIT4,
        ASIC_LED_PORT,
        ASIC_PWR_FD08.bit(4),
        false,
        true,
    );
}

/// Set or clear bit 3 of `ASIC_GPIO_BE` (`R6 = 1|0`). `0x0200A77C..0x0200A7A0` (36 bytes)
fn hw_set_gpio_be_bit3(s: &mut Section) {
    emit_gpio_bit_setter(
        s,
        sym::HW_SET_GPIO_BE_BIT3,
        ASIC_GPIO_BE,
        ASIC_GPIO_BE.bit(3),
        false,
        false,
    );
}

/// Drive active-low bit 7 of `ASIC_PWR_FD08` (`R6 = 1` clears, `R6 = 0` sets). `0x0200A7A0..0x0200A7CE` (46 bytes)
fn hw_set_pwr_fd08_bit7_inv(s: &mut Section) {
    emit_gpio_bit_setter(
        s,
        sym::HW_SET_PWR_FD08_BIT7_INV,
        ASIC_LED_PORT,
        ASIC_PWR_FD08.bit(7),
        true,
        false,
    );
}

/// Set or clear bit 0 of `ASIC_PWR_FD0C` (`R6 = 1|0`). `0x0200A7CE..0x0200A7F8` (42 bytes)
fn hw_set_pwr_fd0c_bit0(s: &mut Section) {
    emit_gpio_bit_setter(
        s,
        sym::HW_SET_PWR_FD0C_BIT0,
        ASIC_LED_PORT,
        ASIC_PWR_FD0C.bit(0),
        false,
        false,
    );
}

/// Set or clear bit 5 of `ASIC_PWR_FD08` (`R6 = 1|0`). `0x0200A7F8..0x0200A826` (46 bytes)
fn hw_set_pwr_fd08_bit5(s: &mut Section) {
    emit_gpio_bit_setter(
        s,
        sym::HW_SET_PWR_FD08_BIT5,
        ASIC_LED_PORT,
        ASIC_PWR_FD08.bit(5),
        false,
        false,
    );
}

/// Drive active-low bit 6 of `ASIC_PWR_FD08` (`R6 = 1` clears, `R6 = 0` sets). `0x0200A826..0x0200A854` (46 bytes)
fn hw_set_pwr_fd08_bit6_inv(s: &mut Section) {
    emit_gpio_bit_setter(
        s,
        sym::HW_SET_PWR_FD08_BIT6_INV,
        ASIC_LED_PORT,
        ASIC_PWR_FD08.bit(6),
        true,
        false,
    );
}

/// Read 16-bit AFE register at index `R6` (`u8`) over SPI (`ASIC_AFE_ADDR`/`CTRL`/`DATA`); returns `u16` in `R4`.
fn afe_spi_read16(s: &mut Section) {
    let wait_spi_read_loop = s.local();
    s.label(sym::AFE_SPI_READ16);
    s.ext_ub(R6, R6);
    s.sll_i(R6, 1);
    s.store_u8(R4, ASIC_AFE_ADDR, R6);
    s.ld_addr(R5, ASIC_AFE_CTRL);
    s.bset(R5, 0, 0);
    s.bind(wait_spi_read_loop);
    s.ld_ub(R4, R5);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_spi_read_loop);
    s.load_u16(R4, ASIC_AFE_DATA);
    s.ext_uh(R4, R4);
    s.ret();
}

/// Write 16-bit value `R7` (`u16`) to AFE register index `R6` (`u8`) over SPI (`ASIC_AFE_*`).
fn afe_spi_write16(s: &mut Section) {
    let wait_spi_write_loop = s.local();
    s.label(sym::AFE_SPI_WRITE16);
    s.ext_ub(R6, R6);
    s.ext_uh(R7, R7);
    s.sll_i(R6, 1);
    s.store_u8(R4, ASIC_AFE_ADDR, R6);
    s.add_i(R4, 2);
    s.st_h(R4, R7);
    s.ld_addr(R5, ASIC_AFE_CTRL);
    s.bset(R5, 0, 1);
    s.bind(wait_spi_write_loop);
    s.ld_ub(R4, R5);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_spi_write_loop);
    s.ret();
}

/// Initialize LED, lamp, and power GPIO port defaults across `ASIC_LED_PORT..ASIC_PWR_FD0E` and `ASIC_AUX_FDC0`.
fn hw_init_led_and_lamp_ports(s: &mut Section) {
    s.label(sym::HW_INIT_LED_AND_LAMP_PORTS);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.ld_imm(R6, 0);
    s.st_f8(R5, R6, ASIC_LAMP_FD07.from_base(ASIC_LED_PORT));
    s.ld_i8(R4, 0xB0);
    s.st_b_d(R5, R4, 2);
    s.ld_imm(R4, 0x30);
    s.st_b(R5, R4);
    s.st_b_d(R5, R6, 3);
    s.ld_i8(R4, 0x81);
    s.st_f8(R5, R4, ASIC_LAMP_FD06.from_base(ASIC_LED_PORT));
    s.st_f8(R5, R6, ASIC_LAMP_FD04.from_base(ASIC_LED_PORT));
    s.store_u8(R4, ASIC_AUX_FDC0, R6);
    s.ld_i8(R4, 0xF5);
    s.st_b_d(R5, R4, 10);
    s.ld_imm(R4, 0x54);
    s.st_f8(R5, R4, ASIC_PWR_FD08.from_base(ASIC_LED_PORT));
    s.st_b_d(R5, R6, 15);
    s.ld_imm(R4, 1);
    s.st_f8(R5, R4, ASIC_PWR_FD0E.from_base(ASIC_LED_PORT));
    s.st_f8(R5, R6, ASIC_PWR_FD0C.from_base(ASIC_LED_PORT));
    s.ret();
}

/// Set front-panel dual-color status LED bits `[5:4]` in `ASIC_LED_PORT` by mode `R6` (`0..=3`).
fn hw_set_status_led(s: &mut Section) {
    let check_mode_2_3 = s.local();
    let mode_0 = s.local();
    let mode_1 = s.local();
    let mode_2 = s.local();
    let clear_bit5 = s.local();
    let mode_3 = s.local();
    let set_bit5 = s.local();
    let write_led_port = s.local();
    let exit = s.local();
    s.label(sym::HW_SET_STATUS_LED);
    s.ext_ub(R6, R6);
    s.cmp_i(R6, 1);
    s.br_d(Cond::Eq, mode_1, |s| s.cmp_i(R6, 1));
    s.br_d(Cond::Gt, check_mode_2_3, |s| s.cmp_i(R6, 2));
    s.cmp_i(R6, 0);
    s.br(Cond::Eq, mode_0);
    s.jp(exit);
    s.bind(check_mode_2_3);
    s.br_d(Cond::Eq, mode_2, |s| s.cmp_i(R6, 3));
    s.br(Cond::Eq, mode_3);
    s.jp(exit);
    s.bind(mode_0);
    s.load_u8_via(R5, R4, ASIC_LED_PORT);
    s.jp_d(clear_bit5, |s| s.or_i(R5, 16));
    s.bind(mode_1);
    s.load_u8_via(R5, R4, ASIC_LED_PORT);
    s.jp_d(set_bit5, |s| s.or_i(R5, 16));
    s.bind(mode_2);
    s.load_u8_via(R5, R4, ASIC_LED_PORT);
    s.and_i8(R5, !0x10);
    s.bind(clear_bit5);
    s.st_b(R4, R5);
    s.ld_ub(R5, R4);
    s.and_i8(R5, !0x20);
    s.jp(write_led_port);
    s.bind(mode_3);
    s.load_u8_via(R5, R4, ASIC_LED_PORT);
    s.and_i8(R5, !0x10);
    s.bind(set_bit5);
    s.st_b(R4, R5);
    s.ld_ub(R5, R4);
    s.or_i(R5, 32);
    s.bind(write_led_port);
    s.st_b(R4, R5);
    s.bind(exit);
    s.ret();
}

/// Read the 4-bit active-low front-panel button state from `ASIC_BTN_PORT`/`ASIC_BTN_PORT9`; returns `u8` in `R4`.
fn hw_read_buttons(s: &mut Section) {
    s.label(sym::HW_READ_BUTTONS);
    s.ld_addr(R5, ASIC_LED_PORT);
    s.ld_f8(R4, R5, ASIC_BTN_PORT.from_base(ASIC_LED_PORT));
    s.and_i(R4, 7);
    s.ld_f8(R5, R5, ASIC_BTN_PORT9.from_base(ASIC_LED_PORT));
    s.sll_i(R5, 2);
    s.and_i(R5, 8);
    s.or(R4, R5);
    s.ret();
}

/// Set breathing LED PWM duty (`ASIC_BREATHE_PWM = R6 as u8`) and max period (`ASIC_BREATHE_MAX = 0xFF`).
fn hw_set_breathe_led(s: &mut Section) {
    s.label(sym::HW_SET_BREATHE_LED);
    s.ext_ub(R6, R6);
    s.store_u8(R4, ASIC_BREATHE_PWM, R6);
    s.ld_i8(R5, 0xFF);
    s.add_i(R4, 1);
    s.st_b(R4, R5);
    s.ret();
}

/// Bit-bang wake configuration frames into the external motor/IO shift register (`ASIC_MOT_AUX_84E` & `ASIC_PWR_FD08` bit 0).
fn hw_motor_and_io_wake_cfg(s: &mut Section) {
    let shift_frame1_zero_loop = s.local();
    let shift_frame2_zero_loop = s.local();
    s.label(sym::HW_MOTOR_AND_IO_WAKE_CFG);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bclr(R5, 0, 1);
    s.add_i(R5, 14);
    s.ld_ub(R4, R5);
    s.and_i(R4, 31);
    s.st_b(R5, R4);
    s.add_i(R5, 0x4B1);
    s.bset(R5, 8, 0);
    s.sub_i(R5, 0x4B2);
    s.bclr(R5, 0, 5);
    s.ld_imm(R6, 0);
    s.ld_imm(R9, 0x7F);
    s.ld_imm(R8, 0x40);
    s.ld_i8(R7, !0x40);
    s.bind(shift_frame1_zero_loop);
    s.ld_ub(R4, R5);
    s.and(R4, R9);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.or(R4, R8);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and(R4, R7);
    s.st_b(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 15);
    s.br(Cond::Ule, shift_frame1_zero_loop);
    s.ld_addr(R6, ASIC_LED_PORT);
    s.bclr_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 5);
    s.bset_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.ld_imm(R6, 0);
    s.ld_imm(R9, 0x7F);
    s.ld_imm(R8, 0x40);
    s.ld_i8(R7, !0x40);
    s.bind(shift_frame2_zero_loop);
    s.ld_ub(R4, R5);
    s.and(R4, R9);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.or(R4, R8);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and(R4, R7);
    s.st_b(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 10);
    s.br(Cond::Ule, shift_frame2_zero_loop);
    s.ld_addr(R6, ASIC_LED_PORT);
    s.bclr_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 5);
    s.bset_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.ret();
}

/// Bit-bang sleep configuration frames into the external motor/IO shift register (`ASIC_MOT_AUX_84E` & `ASIC_PWR_FD08` bit 0).
fn hw_motor_and_io_sleep_cfg(s: &mut Section) {
    let shift_frame1_hi_zero_loop = s.local();
    let shift_frame1_lo_zero_loop = s.local();
    let shift_frame2_zero_loop = s.local();
    s.label(sym::HW_MOTOR_AND_IO_SLEEP_CFG);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bclr(R5, 0, 1);
    s.add_i(R5, 14);
    s.ld_ub(R4, R5);
    s.and_i(R4, 31);
    s.st_b(R5, R4);
    s.add_i(R5, 0x4B1);
    s.bset(R5, 8, 0);
    s.sub_i(R5, 0x4B2);
    s.bclr(R5, 0, 5);
    s.ld_imm(R6, 0);
    s.ld_imm(R9, 0x7F);
    s.ld_imm(R8, 0x40);
    s.ld_i8(R7, !0x40);
    s.bind(shift_frame1_hi_zero_loop);
    s.ld_ub(R4, R5);
    s.and(R4, R9);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.or(R4, R8);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and(R4, R7);
    s.st_b(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 6);
    s.br(Cond::Ule, shift_frame1_hi_zero_loop);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.ld_imm(R6, 8);
    s.ld_imm(R9, 0x7F);
    s.ld_imm(R8, 0x40);
    s.ld_i8(R7, !0x40);
    s.bind(shift_frame1_lo_zero_loop);
    s.ld_ub(R4, R5);
    s.and(R4, R9);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.or(R4, R8);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and(R4, R7);
    s.st_b(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 15);
    s.br(Cond::Ule, shift_frame1_lo_zero_loop);
    s.ld_addr(R6, ASIC_LED_PORT);
    s.bclr_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 5);
    s.bset_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 6);
    s.bclr(R5, 0, 6);
    s.ld_imm(R6, 0);
    s.ld_imm(R9, 0x7F);
    s.ld_imm(R8, 0x40);
    s.ld_i8(R7, !0x40);
    s.bind(shift_frame2_zero_loop);
    s.ld_ub(R4, R5);
    s.and(R4, R9);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.or(R4, R8);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and(R4, R7);
    s.st_b(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 10);
    s.br(Cond::Ule, shift_frame2_zero_loop);
    s.ld_addr(R6, ASIC_LED_PORT);
    s.bclr_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bset(R5, 0, 7);
    s.bset(R5, 0, 5);
    s.bclr(R5, 0, 5);
    s.bset_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.bclr_f(R6, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 0);
    s.ret();
}
