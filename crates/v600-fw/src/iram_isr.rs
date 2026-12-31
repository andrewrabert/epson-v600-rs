//! Zero-wait internal SRAM ISRs and hot poll loops
//! (LMA `0x0200_1000`, VMA `0x0000_0700..0x0000_0B58`).

use s1c33::asm::reg::*;
use s1c33::asm::{FnSym, Section};
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// S1C33 Processor Status Register (`PSR`) Interrupt Enable bit index (`IE = bit 4`).
const PSR_IE_BIT: u8 = 0x04;

/// Emit all relocated zero-wait IRAM ISRs and hot polling loops.
pub fn emit_iram_isr(s: &mut Section) {
    emit_isr_wrapper(s, sym::ISR_VEC16_USB, sym::IRQ_VEC16_USB_HANDLER);
    emit_isr_wrapper(s, sym::ISR_VEC17_BUF, sym::IRQ_VEC17_BUF_HANDLER);
    emit_isr_wrapper(s, sym::ISR_VEC18_SCAN, sym::IRQ_VEC18_SCAN_HANDLER);
    emit_isr_wrapper(s, sym::ISR_VEC19_TIMER, sym::IRQ_VEC19_TIMER_HANDLER);
    irq_disable(s);
    irq_enable(s);
    irq_vec19_timer_handler(s);
    scan_wait_loop(s);
    usb_poll_rx(s);
    usb_ep_out_arm_if_ready(s);
    usb_poll_vbus_state(s);
    usb_read_vbus_debounced(s);
    usb_check_suspend_resume(s);
}

/// Emit a standard S1C33 ISR trampoline saving `%r0..%r15`, `AHR`, and `ALR`,
/// calling `handler`, restoring all registers, and returning with `reti`.
fn emit_isr_wrapper(s: &mut Section, name: FnSym, handler: FnSym) {
    s.label(name);
    s.pushn(R15);
    s.ld_from_sreg(R0, SpecialReg::Ahr);
    s.ld_from_sreg(R1, SpecialReg::Alr);
    s.pushn(R1);
    s.call(handler);
    s.popn(R1);
    s.ld_to_sreg(SpecialReg::Ahr, R0);
    s.ld_to_sreg(SpecialReg::Alr, R1);
    s.popn(R15);
    s.reti();
}

/// Disable maskable S1C33 interrupts (`psr_clr IE`, `0x0000_075C..0x0000_0760`).
fn irq_disable(s: &mut Section) {
    s.label(sym::IRQ_DISABLE);
    s.psr_clr(PSR_IE_BIT);
    s.ret();
}

/// Enable maskable S1C33 interrupts (`psr_set IE`, `0x0000_0760..0x0000_0764`).
fn irq_enable(s: &mut Section) {
    s.label(sym::IRQ_ENABLE);
    s.psr_set(PSR_IE_BIT);
    s.ret();
}

/// Vector 19 ASIC timer & motor-event interrupt dispatcher (`0x0000_0764..0x0000_08B6`, 338 bytes).
///
/// Inspects `ASIC_IRQ_ST4` (`ASIC_IRQ_EN0 + 0x14`) for Timer 0/1/2 ticks and
/// `ASIC_IRQ_ST3` (`ASIC_IRQ_EN0 + 0x13`) for motor/TPU-home events, clearing
/// each latched status bit and dispatching `timer0_tick_handler`,
/// `timer1_dispatch_cb`, and `tpu_home_debounce`.
fn irq_vec19_timer_handler(s: &mut Section) {
    let chk_tmr1 = s.local();
    let chk_tmr2 = s.local();
    let chk_st3 = s.local();
    let chk_st3_b5 = s.local();
    let chk_st3_b4 = s.local();
    let chk_st3_b3 = s.local();
    let chk_st3_b2 = s.local();
    let chk_st3_b1 = s.local();
    let chk_st3_b0 = s.local();
    let done = s.local();

    s.label(sym::IRQ_VEC19_TIMER_HANDLER);
    s.pushn(R0);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_f8(R4, R5, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0));
    s.ext_ub(R0, R4);
    s.mov(R4, R0);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_tmr1, |s| s.mov(R4, R0));
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0));
    s.call(sym::TIMER0_TICK_HANDLER);
    s.mov(R4, R0);

    s.bind(chk_tmr1);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_tmr2, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x02);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0));
    s.call(sym::TIMER1_DISPATCH_CB);
    s.mov(R4, R0);

    s.bind(chk_tmr2);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_st3, |s| s.ld_i8(R5, !0x04));
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0));

    s.bind(chk_st3);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.ext_ub(R0, R4);
    s.ext_b(R4, R0);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ge, chk_st3_b5, |s| s.mov(R4, R0));
    s.ld_imm(R4, 0x7F);
    s.st_f8(R5, R4, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 2);
    s.br_d(Cond::Eq, chk_st3_b5, |s| s.mov(R4, R0));
    s.call(sym::IRQ_MOTOR_AUX_NOOP);
    s.mov(R4, R0);

    s.bind(chk_st3_b5);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_st3_b4, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x20);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R0);

    s.bind(chk_st3_b4);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_st3_b3, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x10);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R0);

    s.bind(chk_st3_b3);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_st3_b2, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x08);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.call(sym::TPU_HOME_DEBOUNCE);
    s.mov(R4, R0);

    s.bind(chk_st3_b2);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_st3_b1, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x04);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R0);

    s.bind(chk_st3_b1);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_st3_b0, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x02);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R0);

    s.bind(chk_st3_b0);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, done, |s| s.ld_i8(R5, !0x01));
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));

    s.bind(done);
    // Clear ITC interrupt pending flag (`ITC_BASE + 0x267` bit 0).
    s.load_u32_via(R5, R4, G_ITC_BASE_PTR);
    s.bset_flag(R5, itc::VEC19_CLR);
    s.popn(R0);
    s.ret();

    // Unreachable diagnostic/power-pulse tail stubs preserved verbatim in IRAM (`0x0000_087A..0x0000_08B6`).
    s.ld_addr(R5, ASIC_SH_CTRL2);
    s.bclr(R5, 0, 2);
    s.bset(R5, 0, 4);
    s.bset(R5, 0, 6);
    s.add_i(R5, 0x704);
    s.bset(R5, 0, 0);
    s.ld_imm(R6, 0x1F4);
    s.call(sym::CPU_SPIN_DELAY);
    s.clr_bit(R5, asic_bit::AUX_FCF2_RST);
    s.ret();

    s.set_bit(R5, asic_bit::AUX_FCF2_RST);
    s.add_i(R5, 2);
    s.bclr(R5, 0, 0);
    s.ret();
}

/// Active-scan main poll loop (`0x0000_08B6..0x0000_09B6`, 256 bytes).
///
/// Polls USB RX for mid-scan commands (e.g. `1E 18` cancel), triggers SDRAM
/// ring-buffer backtrack stops when `G_SCAN_FLAGS & 0x40` fires, and exits
/// once all motor lines and USB scan blocks have drained.
fn scan_wait_loop(s: &mut Section) {
    let enter_loop = s.local();
    let poll_loop = s.local();
    let chk_state = s.local();
    let handle_abort = s.local();
    let chk_bus_reset = s.local();
    let handle_bus_reset = s.local();
    let mark_aborted = s.local();
    let chk_cancel_done = s.local();
    let drain_cancel = s.local();
    let chk_motor_done = s.local();
    let chk_continue = s.local();
    let exit = s.local();

    s.label(sym::SCAN_WAIT_LOOP);
    s.pushn(R1);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, enter_loop);
    s.load_u8(R4, G_SCAN_FLAGS);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, enter_loop);
    s.load_u32(R4, G_REM_BLOCKS);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, exit);

    s.bind(enter_loop);
    s.ld_addr(R1, G_SYS_STATUS);

    s.bind(poll_loop);
    s.call(sym::USB_POLL_RX);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, chk_state);
    s.call(sym::SCAN_HANDLE_MID_CMD);
    s.load_u8(R4, G_SCAN_STATE);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, drain_cancel);

    s.bind(chk_state);
    s.load_u8_via(R4, R0, G_SCAN_STATE);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, handle_abort);
    s.ld_ub(R4, R0);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, handle_bus_reset);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, chk_continue);
    s.load_u8(R4, G_SCAN_FLAGS);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, chk_motor_done);
    s.ld_ub(R4, R1);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, chk_motor_done);
    s.call(sym::SCAN_BACKTRACK_STOP_DRAIN);
    s.ld_ub(R4, R0);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, chk_bus_reset);

    s.bind(handle_abort);
    s.call(sym::SCAN_HANDLE_MID_CMD);
    s.jp(mark_aborted);

    s.bind(chk_bus_reset);
    s.ld_ub(R4, R0);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, chk_cancel_done);

    s.bind(handle_bus_reset);
    s.call(sym::SCAN_HANDLE_MID_CMD);
    s.call_d(sym::USB_BUS_RESET, |s| s.ld_imm(R6, 0));

    s.bind(mark_aborted);
    s.bset(R0, 0, 3);
    s.jp(exit);

    s.bind(chk_cancel_done);
    s.load_u8(R4, G_SCAN_STATE);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, chk_continue);

    s.bind(drain_cancel);
    s.call(sym::USB_SEND_ACK);
    s.jp(exit);

    s.bind(chk_motor_done);
    s.load_u32(R4, ASIC_MOT_LINES);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, chk_continue);
    s.load_u16(R4, ASIC_MOT_DRIVE);
    s.ext_uh(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, chk_continue);
    s.bclr(R1, 0, 6);

    s.bind(chk_continue);
    s.ld_ub(R4, R1);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, poll_loop);
    s.load_u8(R4, G_SCAN_FLAGS);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, poll_loop);
    s.load_u32(R4, G_REM_BLOCKS);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, poll_loop);

    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Poll USB VBUS, suspend/resume, and Bulk OUT FIFO readiness (`0x0000_09B6..0x0000_0A04`, 78 bytes).
///
/// Returns `R4 = 1` when at least one host command byte is ready in EP2 OUT, else `0`.
fn usb_poll_rx(s: &mut Section) {
    let has_data = s.local();
    let done = s.local();

    s.label(sym::USB_POLL_RX);
    s.pushn(R1);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.call_d(sym::USB_POLL_VBUS_STATE, |s| s.ld_imm(R1, 0));
    s.call(sym::USB_CHECK_SUSPEND_RESUME);
    s.cmp(R4, R1);
    s.br_d(Cond::Ne, done, |s| s.mov(R4, R1));
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, done, |s| s.mov(R4, R1));
    s.call(sym::USB_EP_OUT_ARM_IF_READY);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP2_OUT);
    s.and_i(R4, 16);
    s.cmp(R4, R1);
    s.br_d(Cond::Eq, done, |s| s.mov(R4, R1));
    s.ld_f8(R4, R0, usb_reg::EP2_RX_CNT_HI);
    s.ext_ub(R4, R4);
    s.cmp(R4, R1);
    s.br(Cond::Ne, has_data);
    s.ld_f8(R4, R0, usb_reg::EP2_RX_CNT_LO);
    s.ext_ub(R4, R4);
    s.cmp(R4, R1);
    s.br_d(Cond::Eq, done, |s| s.mov(R4, R1));

    s.bind(has_data);
    s.ld_imm(R1, 1);
    s.mov(R4, R1);

    s.bind(done);
    s.popn(R1);
    s.ret();
}

/// Arm Bulk OUT endpoint transfer if FIFO ready (`0x0000_0A04..0x0000_0A28`, 36 bytes).
fn usb_ep_out_arm_if_ready(s: &mut Section) {
    let done = s.local();
    s.label(sym::USB_EP_OUT_ARM_IF_READY);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R5, usb_reg::EP2_CTRL);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, done);
    s.ld_f8(R4, R5, usb_reg::INT_STAT_EP2_OUT);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, done);
    s.bset_f(R5, usb_reg::INT_STAT_EP2_OUT, 4);
    s.bclr_flag(R5, usb_bit::EP2_CTRL_STALL);
    s.bind(done);
    s.ret();
}

/// Poll debounced USB VBUS attach/detach state and trigger init or warm restart
/// (`0x0000_0A28..0x0000_0AC8`, 160 bytes).
fn usb_poll_vbus_state(s: &mut Section) {
    let check_vbus = s.local();
    let vbus_detached = s.local();
    let do_disconnect = s.local();
    let wait_phy = s.local();
    let done = s.local();

    s.label(sym::USB_POLL_VBUS_STATE);
    s.pushn(R0);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, check_vbus);
    s.call(sym::USB_POLL_VBUS_ATTACH);
    s.jp(done);

    s.bind(check_vbus);
    s.call(sym::USB_READ_VBUS_DEBOUNCED);
    s.ext_ub(R5, R4);
    s.load_u8_via(R4, R6, G_USB_VBUS_STATE);
    s.cmp(R4, R5);
    s.br(Cond::Eq, done);
    s.st_b(R6, R5);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Eq, vbus_detached, |s| s.ld_imm(R5, 1));
    s.store_u8(R4, G_USB_ENUM_PENDING, R5);
    s.call(sym::USB_INIT_ENDPOINTS);
    s.call(sym::USB_INIT_IRQS);
    s.jp(done);

    s.bind(vbus_detached);
    s.load_u8_via(R4, R5, G_SCAN_STATE);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, do_disconnect);
    s.bset(R5, 0, 1);
    s.jp(done);

    s.bind(do_disconnect);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_USB_CONN_ACTIVE, R5);
    s.bclr_f(R0, usb_reg::CLK_CTRL_22, 0);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.mov(R5, R4);
    s.add_i(R5, 0x22);
    s.ld_i8(R6, 0x80);
    s.bind(wait_phy);
    s.ld_ub(R4, R5);
    s.and(R4, R6);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_phy);
    s.call(sym::HW_PHY_RESET_AND_SDRAM_TEST);
    s.ld_imm(R4, 0x41);
    s.st_f8(R0, R4, usb_reg::TEST_CTRL_25);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 0);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 2);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 1);
    s.call(sym::IRQ_DISABLE);
    s.call(sym::WARM_RESTART_ENTRY);

    s.bind(done);
    s.popn(R0);
    s.ret();
}

/// Read USB VBUS sense bit (`USB_BASE + 0x24` bit 7) with 5-sample debounce
/// (`0x0000_0AC8..0x0000_0B00`, 56 bytes). Returns `R4 = 0 | 1`.
fn usb_read_vbus_debounced(s: &mut Section) {
    let sample_loop = s.local();
    let count_stable = s.local();

    s.label(sym::USB_READ_VBUS_DEBOUNCED);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R5, usb_reg::LINK_STAT);
    s.ext_ub(R4, R4);
    s.mov(R6, R4);
    s.srl_i(R6, 7);
    s.ld_imm(R7, 0);
    s.add_i(R5, 0x24);

    s.bind(sample_loop);
    s.ld_ub(R4, R5);
    s.ext_ub(R4, R4);
    s.srl_i(R4, 7);
    s.cmp(R6, R4);
    s.br_d(Cond::Eq, count_stable, |s| s.mov(R4, R7));
    s.ld_ub(R4, R5);
    s.ext_ub(R4, R4);
    s.mov(R6, R4);
    s.srl_i(R6, 7);
    s.ld_imm(R7, 0);
    s.mov(R4, R7);

    s.bind(count_stable);
    s.add_i(R4, 1);
    s.ext_ub(R7, R4);
    s.cmp_i(R7, 4);
    s.br_d(Cond::Ule, sample_loop, |s| s.mov(R4, R6));
    s.ret();
}

/// Check for USB suspend condition or poll resume while suspended (`0x0000_0B00..0x0000_0B58`, 88 bytes).
///
/// Returns `R4 = 1` if suspended or aborting an active scan on suspend, else `0`.
fn usb_check_suspend_resume(s: &mut Section) {
    let check_new_suspend = s.local();
    let enter_suspend = s.local();
    let ret_r5 = s.local();
    let ret_r4 = s.local();

    s.label(sym::USB_CHECK_SUSPEND_RESUME);
    s.load_u8(R4, G_USB_SUSPEND);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, check_new_suspend);
    s.call(sym::USB_CHECK_SUSPEND_POLL);
    s.jp_d(ret_r5, |s| s.mov(R5, R4));

    s.bind(check_new_suspend);
    s.ld_imm(R5, 0);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R4, usb_reg::INT_STAT_BUS);
    s.and_i(R4, 16);
    s.cmp(R4, R5);
    s.br_d(Cond::Eq, ret_r4, |s| s.mov(R4, R5));
    s.load_u8_via(R4, R5, G_SCAN_STATE);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, enter_suspend);
    s.bset(R5, 0, 1);
    s.jp_d(ret_r4, |s| s.ld_imm(R4, 1));

    s.bind(enter_suspend);
    s.call(sym::IRQ_DISABLE);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bset_f(R5, usb_reg::INT_STAT_BUS, 4);
    s.call(sym::IRQ_ENABLE);
    s.call(sym::USB_ENTER_SUSPEND);
    s.ld_imm(R5, 1);

    s.bind(ret_r5);
    s.mov(R4, R5);
    s.bind(ret_r4);
    s.ret();
}
