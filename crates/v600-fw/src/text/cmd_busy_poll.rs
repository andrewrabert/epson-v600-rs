//! Busy/calibration USB command polling, position/spacing/diag commands (`1E 77/86/89/8A/96/97/99/9A/9F/A8`) & ROM handoff.

use s1c33::asm::reg::*;
use s1c33::asm::{CaseSym, FnSym, Label, Section};
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Emit busy/calibration USB command pollers, position/EEPROM/diag handlers, and ROM handoff routines.
pub fn emit_cmd_busy_poll(s: &mut Section) {
    cal_poll_and_service_usb_cmd(s);
    busy_poll_and_service_usb_cmd(s);
    cmd_1e_77_warmup_trigger(s);
    cmd_1e_86_read_pos(s);
    cmd_1e_8a_write_tpu_home(s);
    cmd_1e_89_read_tpu_home(s);
    cmd_1e_78_noop(s);
    cmd_1e_a8_lamp_ref(s);
    cmd_1e_96_write_spacing(s);
    cmd_1e_97_read_spacing(s);
    cmd_1e_99_eeprom_write(s);
    cmd_1e_9a_eeprom_read(s);
    cmd_1e_9f_service_diag(s);
    cmd_1b_16_start(s);
    hw_clear_sh_aux_5d0(s);
    hw_check_sh_aux_5d0_eq(s);
    hw_init_sh_aux_5e0_5e2(s);
    hw_reset_sh_aux_and_bcu_init(s);
    boot_jump_rom_bootloader(s);
}

/// Emit a busy-poll jump-table trampoline (`label; call(handler); jp(exit)`).
fn emit_busy_case(s: &mut Section, case_sym: CaseSym, handler_sym: FnSym, exit: Label) {
    s.label(case_sym);
    s.call(handler_sym);
    s.jp(exit);
}

/// Emit a 2-word width-pinned busy-poll trampoline matching `cc33` relaxation hysteresis.
fn emit_busy_case_w2(s: &mut Section, case_sym: CaseSym, handler_sym: FnSym, exit: Label) {
    s.label(case_sym);
    s.call(handler_sym);
    s.jp_w(2, exit);
}

/// Poll USB RX during calibration and service safe query/service commands immediately;
/// any other command sets `G_CMD_DEFERRED_FLAG = 1` for the main loop.
///
/// `0x0200575A..0x02005830` (214 bytes)
fn cal_poll_and_service_usb_cmd(s: &mut Section) {
    let do_1b_03 = s.local();
    let do_1b_13 = s.local();
    let chk_1e = s.local();
    let chk_1e_85 = s.local();
    let chk_1e_hi = s.local();
    let chk_1e_9a_9f = s.local();
    let do_1e_85 = s.local();
    let do_1e_53 = s.local();
    let do_1e_04 = s.local();
    let do_1e_96 = s.local();
    let do_1e_97 = s.local();
    let do_1e_99 = s.local();
    let do_1e_9a = s.local();
    let do_1e_9f = s.local();
    let defer_cmd = s.local();
    let exit = s.local();
    s.label(sym::CAL_POLL_AND_SERVICE_USB_CMD);
    s.pushn(R1);
    s.load_u8_via(R0, R4, G_CMD_DEFERRED_FLAG);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, exit);
    s.call(sym::USB_POLL_RX);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, exit);
    s.store_u8(R1, G_CMD_RX_HDR.byte_at(0), R0);
    s.st_b_d(R1, R0, 1);
    s.mov(R6, R1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 2));
    s.ld_ub(R4, R1);
    s.cmp_i(R4, cmd::PREFIX_1B);
    s.br(Cond::Ne, chk_1e);
    s.ld_ub_d(R6, R1, 1);
    s.cmp_i(R6, cmd::OP_1B_STATUS);
    s.br_d(Cond::Eq, do_1b_03, |s| s.cmp_i(R6, cmd::OP_1B_IDENTITY));
    s.br_d(Cond::Eq, do_1b_13, |s| s.ld_imm(R5, 1));
    s.jp(defer_cmd);
    s.bind(do_1b_03);
    s.call(sym::CMD_1B_03_STATUS);
    s.jp(exit);
    s.bind(do_1b_13);
    s.call(sym::CMD_1B_13_IDENTITY);
    s.jp(exit);
    s.bind(chk_1e);
    s.load_u8_via(R4, R5, G_CMD_RX_HDR.byte_at(0));
    s.cmp_i(R4, cmd::PREFIX_1E);
    s.br(Cond::Ne, exit);
    s.ld_ub_d(R4, R5, 1);
    s.cmp_i(R4, 0x96);
    s.br(Cond::Eq, do_1e_96);
    s.br(Cond::Gt, chk_1e_hi);
    s.cmp_i(R4, cmd::OP_1E_READ_PARAM_BLK);
    s.br(Cond::Eq, do_1e_53);
    s.br_d(Cond::Gt, chk_1e_85, |s| s.cmp_i(R4, 0x04));
    s.br_d(Cond::Eq, do_1e_04, |s| s.ld_imm(R5, 1));
    s.jp(defer_cmd);
    s.bind(chk_1e_85);
    s.cmp_i(R4, cmd::OP_1E_BUTTON);
    s.br_d(Cond::Eq, do_1e_85, |s| s.ld_imm(R5, 1));
    s.jp(defer_cmd);
    s.bind(chk_1e_hi);
    s.cmp_i(R4, 0x99);
    s.br(Cond::Eq, do_1e_99);
    s.br(Cond::Gt, chk_1e_9a_9f);
    s.cmp_i(R4, 0x97);
    s.br_d(Cond::Eq, do_1e_97, |s| s.ld_imm(R5, 1));
    s.jp(defer_cmd);
    s.bind(chk_1e_9a_9f);
    s.cmp_i(R4, 0x9A);
    s.br(Cond::Eq, do_1e_9a);
    s.cmp_i(R4, 0x9F);
    s.br_d(Cond::Eq, do_1e_9f, |s| s.ld_imm(R5, 1));
    s.jp(defer_cmd);
    for (lbl, handler_sym) in [
        (do_1e_85, sym::CMD_1E_85_BUTTON),
        (do_1e_53, sym::CMD_1E_53_READ_PARAM_BLK),
        (do_1e_04, sym::CMD_1E_04_CAL_STATUS),
        (do_1e_96, sym::CMD_1E_96_WRITE_SPACING),
        (do_1e_97, sym::CMD_1E_97_READ_SPACING),
        (do_1e_99, sym::CMD_1E_99_EEPROM_WRITE),
        (do_1e_9a, sym::CMD_1E_9A_EEPROM_READ),
        (do_1e_9f, sym::CMD_1E_9F_SERVICE_DIAG),
    ] {
        s.bind(lbl);
        s.call(handler_sym);
        s.jp(exit);
    }
    s.bind(defer_cmd);
    s.store_u8(R4, G_CMD_DEFERRED_FLAG, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Poll USB RX during motor moves/busy waits and dispatch allowed commands via
/// `JT_1B_BUSY_CMD` / `JT_1E_BUSY_CMD`, deferring all others via `G_CMD_DEFERRED_FLAG`.
///
/// `0x02005830..0x02005998` (360 bytes)
fn busy_poll_and_service_usb_cmd(s: &mut Section) {
    let chk_1e = s.local();
    let defer_cmd = s.local();
    let exit = s.local();
    s.label(sym::BUSY_POLL_AND_SERVICE_USB_CMD);
    s.pushn(R1);
    s.load_u8_via(R0, R4, G_CMD_DEFERRED_FLAG);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, exit);
    s.call(sym::USB_POLL_RX);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, exit);
    s.store_u8(R1, G_CMD_RX_HDR.byte_at(0), R0);
    s.st_b_d(R1, R0, 1);
    s.mov(R6, R1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 2));
    s.ld_ub(R4, R1);
    s.cmp_i(R4, cmd::PREFIX_1B);
    s.br(Cond::Ne, chk_1e);
    s.ld_ub_d(R4, R1, 1);
    s.sub_i(R4, cmd::OP_1B_STATUS as u32);
    s.cmp_i(R4, 0x22);
    s.br_d(Cond::Ugt, defer_cmd, |s| s.ld_imm(R5, 1));
    s.sll_i(R4, 2);
    s.ld_sym(R5, sym::JT_1B_BUSY_CMD, 0);
    s.add(R4, R5);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    emit_busy_case(s, sym::BUSY_1B_03, sym::CMD_1B_03_STATUS, exit);
    emit_busy_case(s, sym::BUSY_1B_13, sym::CMD_1B_13_IDENTITY, exit);
    for (case_sym, handler_sym) in [
        (sym::BUSY_1B_20, sym::CMD_1B_20_WRITE8),
        (sym::BUSY_1B_21, sym::CMD_1B_21_WRITE16),
        (sym::BUSY_1B_22, sym::CMD_1B_22_WRITE32),
        (sym::BUSY_1B_23, sym::CMD_1B_23_READ8),
        (sym::BUSY_1B_24, sym::CMD_1B_24_READ16),
        (sym::BUSY_1B_25, sym::CMD_1B_25_READ32),
    ] {
        emit_busy_case_w2(s, case_sym, handler_sym, exit);
    }
    s.bind(chk_1e);
    s.load_u8_via(R4, R5, G_CMD_RX_HDR.byte_at(0));
    s.cmp_i(R4, cmd::PREFIX_1E);
    s.br_w(2, Cond::Ne, exit);
    s.ld_ub_d(R4, R5, 1);
    s.cmp_i(R4, 0xB0);
    s.br_d(Cond::Ugt, defer_cmd, |s| s.ld_imm(R5, 1));
    s.sll_i(R4, 2);
    s.ld_sym(R5, sym::JT_1E_BUSY_CMD, 0);
    s.add(R4, R5);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    for (case_sym, handler_sym) in [
        (sym::BUSY_1E_85, sym::CMD_1E_85_BUTTON),
        (sym::BUSY_1E_53, sym::CMD_1E_53_READ_PARAM_BLK),
        (sym::BUSY_1E_83, sym::CMD_1E_83_SRAM_READ),
        (sym::BUSY_1E_84, sym::CMD_1E_84_SRAM_WRITE),
        (sym::BUSY_1E_86, sym::CMD_1E_86_READ_POS),
        (sym::BUSY_1E_01, sym::CMD_1E_01_MOTOR_CTRL),
        (sym::BUSY_1E_11, sym::CMD_1E_11_CCD_MODE),
        (sym::BUSY_1E_41, sym::CMD_1E_41_SCAN_CFG),
        (sym::BUSY_1E_42, sym::CMD_1E_42_SHADING_PEDESTALS),
        (sym::BUSY_1E_43, sym::CMD_1E_43_SHADING_TARGETS),
        (sym::BUSY_1E_5A, sym::CMD_1E_5A_GAMMA),
        (sym::BUSY_1E_92, sym::CMD_1E_92_READ_AFE),
    ] {
        emit_busy_case(s, case_sym, handler_sym, exit);
    }
    s.label(sym::BUSY_1E_45);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_LED_BLINK_DIV, R5);
    for (case_sym, handler_sym) in [
        (sym::BUSY_1E_18, sym::USB_SEND_ACK),
        (sym::BUSY_1E_57, sym::CMD_1E_57_WRITE_PARAM_BLK),
        (sym::BUSY_1E_87, sym::CMD_1E_87_EEPROM_READ),
        (sym::BUSY_1E_88, sym::CMD_1E_88_TPU_FID_WRITE),
        (sym::BUSY_1E_A1, sym::CMD_1E_A1_LAMP_STATUS),
        (sym::BUSY_1E_B0, sym::CMD_1E_B0_TELEMETRY),
        (sym::BUSY_1E_04, sym::CMD_1E_04_CAL_STATUS),
        (sym::BUSY_1E_77, sym::CMD_1E_77_WARMUP_TRIGGER),
        (sym::BUSY_1E_96, sym::CMD_1E_96_WRITE_SPACING),
        (sym::BUSY_1E_97, sym::CMD_1E_97_READ_SPACING),
        (sym::BUSY_1E_65, sym::CMD_1E_65_ERROR_FLAGS),
        (sym::BUSY_1E_99, sym::CMD_1E_99_EEPROM_WRITE),
        (sym::BUSY_1E_9A, sym::CMD_1E_9A_EEPROM_READ),
        (sym::BUSY_1E_9F, sym::CMD_1E_9F_SERVICE_DIAG),
    ] {
        emit_busy_case(s, case_sym, handler_sym, exit);
    }
    s.label(sym::BUSY_CMD_IGNORE);
    s.ld_imm(R5, 1);
    s.bind(defer_cmd);
    s.store_u8(R4, G_CMD_DEFERRED_FLAG, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Handle `1E 77` warmup trigger: sends ACK, clears `G_LAMP_STATE` bit 6, and sets
/// bit 6 back if `G_FBF_CAL_VALID != 0xFF`.
///
/// `0x02005998..0x020059C0` (40 bytes)
fn cmd_1e_77_warmup_trigger(s: &mut Section) {
    let exit = s.local();
    s.label(sym::CMD_1E_77_WARMUP_TRIGGER);
    s.call(sym::USB_SEND_ACK);
    s.load_u16_via(R4, R6, G_LAMP_STATE);
    s.mov(R5, R4);
    s.and_i8(R5, !0x40);
    s.st_h(R6, R5);
    s.load_u8(R4, G_FBF_CAL_VALID);
    s.cmp_i(R4, 0xFF);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R5));
    s.or_i(R4, 64);
    s.st_h(R6, R4);
    s.bind(exit);
    s.ret();
}

/// Handle `1E 86` position read: transmits 4 bytes `[G_FBF_POS (u16 LE), G_TPU_POS (u16 LE)]`
/// via `USB_BULK_WRITE`.
///
/// `0x020059C0..0x020059EE` (46 bytes)
fn cmd_1e_86_read_pos(s: &mut Section) {
    s.label(sym::CMD_1E_86_READ_POS);
    s.sub_sp(1);
    s.ld_addr(R5, G_MOTOR_HOLD_STATE);
    s.ld_f8(R4, R5, G_FBF_POS.lo_byte().from_base(G_MOTOR_HOLD_STATE));
    s.st_sp_b(R4, 0);
    s.ld_f16(R4, R5, G_FBF_POS.from_base(G_MOTOR_HOLD_STATE));
    s.srl_i(R4, 8);
    s.st_sp_b(R4, 1);
    s.ld_f8(R4, R5, G_TPU_POS.lo_byte().from_base(G_MOTOR_HOLD_STATE));
    s.st_sp_b(R4, 2);
    s.ld_f16(R4, R5, G_TPU_POS.from_base(G_MOTOR_HOLD_STATE));
    s.srl_i(R4, 8);
    s.st_sp_b(R4, 3);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 4));
    s.add_sp(1);
    s.ret();
}

/// Handle `1E 8A` TPU home offset write: ACK, read 4 bytes, store first LE `u16`
/// into `G_TPU_HOME_OFF`, and ACK.
///
/// `0x020059EE..0x02005A18` (42 bytes)
fn cmd_1e_8a_write_tpu_home(s: &mut Section) {
    s.label(sym::CMD_1E_8A_WRITE_TPU_HOME);
    s.pushn(R1);
    s.sub_sp(1);
    s.ld_sym(R1, sym::USB_SEND_ACK, 0);
    s.call_reg(R1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 4));
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.ld_sp_ub(R5, 0);
    s.or(R5, R4);
    s.store_u16(R4, G_TPU_HOME_OFF, R5);
    s.call_reg(R1);
    s.add_sp(1);
    s.popn(R1);
    s.ret();
}

/// Handle `1E 89` TPU home offset read: transmits 4 bytes `[G_TPU_HOME_OFF (u16 LE), 0, 0]`
/// via `USB_BULK_WRITE`.
///
/// `0x02005A18..0x02005A3A` (34 bytes)
fn cmd_1e_89_read_tpu_home(s: &mut Section) {
    s.label(sym::CMD_1E_89_READ_TPU_HOME);
    s.sub_sp(1);
    s.load_u8_via(R4, R5, G_TPU_HOME_OFF.lo_byte());
    s.st_sp_b(R4, 0);
    s.ld_uh(R4, R5);
    s.srl_i(R4, 8);
    s.st_sp_b(R4, 1);
    s.ld_imm(R4, 0);
    s.st_sp_b(R4, 2);
    s.st_sp_b(R4, 3);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 4));
    s.add_sp(1);
    s.ret();
}

/// Handle `1E 78` no-op command (returns immediately).
///
/// `0x02005A3A..0x02005A3C` (2 bytes)
fn cmd_1e_78_noop(s: &mut Section) {
    s.label(sym::CMD_1E_78_NOOP);
    s.ret();
}

/// Handle `1E A8` lamp-reference telemetry: packs 13 bytes from `G_A8_GAIN_R` and
/// transmits them via `USB_BULK_WRITE`.
///
/// `0x02005A3C..0x02005A9C` (96 bytes)
fn cmd_1e_a8_lamp_ref(s: &mut Section) {
    s.label(sym::CMD_1E_A8_LAMP_REF);
    s.sub_sp(4);
    s.load_u8_via(R4, R5, G_A8_GAIN_R);
    s.st_sp_b(R4, 0);
    s.ld_ub_d(R4, R5, 1);
    s.st_sp_b(R4, 1);
    s.ld_ub_d(R4, R5, 2);
    s.st_sp_b(R4, 2);
    s.ld_ub_d(R4, R5, 12);
    s.st_sp_b(R4, 3);
    s.ld_uh_d(R4, R5, 12);
    s.srl_i(R4, 8);
    s.st_sp_b(R4, 4);
    s.ld_ub_d(R4, R5, 3);
    s.st_sp_b(R4, 5);
    s.ld_ub_d(R4, R5, 4);
    s.st_sp_b(R4, 6);
    s.ld_ub_d(R4, R5, 6);
    s.st_sp_b(R4, 7);
    s.ld_ub_d(R4, R5, 7);
    s.st_sp_b(R4, 8);
    s.ld_ub_d(R4, R5, 8);
    s.st_sp_b(R4, 9);
    s.ld_ub_d(R4, R5, 5);
    s.st_sp_b(R4, 10);
    s.ld_ub_d(R4, R5, 10);
    s.st_sp_b(R4, 11);
    s.ld_ub_d(R4, R5, 9);
    s.st_sp_b(R4, 12);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 13));
    s.add_sp(4);
    s.ret();
}

/// Handle `1E 96` write spacing/calibration block: ACK, read 28 bytes into `G_USB_IO_BUF`,
/// store 7 LE `u32` words to EEPROM slots `0x32..=0x3E` via `EEPROM_WRITE32`, and ACK.
///
/// `0x02005A9C..0x02005BD2` (310 bytes)
fn cmd_1e_96_write_spacing(s: &mut Section) {
    s.label(sym::CMD_1E_96_WRITE_SPACING);
    s.pushn(R3);
    s.sub_sp(3);
    s.call(sym::USB_SEND_ACK);
    s.ld_addr(R1, G_USB_IO_BUF);
    s.mov(R6, R1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 0x1C));
    s.ld_ub_d(R7, R1, 3);
    s.mov(R5, R7);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 2);
    s.sll_i(R4, 16);
    s.mov(R7, R5);
    s.or(R7, R4);
    s.ld_ub_d(R4, R1, 1);
    s.sll_i(R4, 8);
    s.or(R7, R4);
    s.ld_ub(R4, R1);
    s.or(R7, R4);
    s.ld_ub_d(R4, R1, 7);
    s.mov(R5, R4);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 6);
    s.sll_i(R4, 16);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 5);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 4);
    s.or(R5, R4);
    s.st_sp_w(R5, 0);
    s.ld_ub_d(R5, R1, 11);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 10);
    s.sll_i(R4, 16);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 9);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 8);
    s.or(R5, R4);
    s.st_sp_w(R5, 4);
    s.ld_ub_d(R4, R1, 15);
    s.mov(R5, R4);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 14);
    s.sll_i(R4, 16);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 13);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 12);
    s.or(R5, R4);
    s.st_sp_w(R5, 8);
    s.ld_ub_d(R2, R1, 0x13);
    s.mov(R5, R2);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 0x12);
    s.sll_i(R4, 16);
    s.mov(R2, R5);
    s.or(R2, R4);
    s.ld_ub_d(R4, R1, 0x11);
    s.sll_i(R4, 8);
    s.or(R2, R4);
    s.ld_ub_d(R4, R1, 0x10);
    s.or(R2, R4);
    s.ld_ub_d(R3, R1, 0x17);
    s.mov(R5, R3);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 0x16);
    s.sll_i(R4, 16);
    s.mov(R3, R5);
    s.or(R3, R4);
    s.ld_ub_d(R4, R1, 0x15);
    s.sll_i(R4, 8);
    s.or(R3, R4);
    s.ld_ub_d(R4, R1, 0x14);
    s.or(R3, R4);
    s.ld_ub_d(R0, R1, 0x1B);
    s.mov(R5, R0);
    s.sll_i(R5, 24);
    s.ld_ub_d(R4, R1, 0x1A);
    s.sll_i(R4, 16);
    s.mov(R0, R5);
    s.or(R0, R4);
    s.ld_ub_d(R4, R1, 0x19);
    s.sll_i(R4, 8);
    s.or(R0, R4);
    s.ld_ub_d(R4, R1, 0x18);
    s.ld_sym(R1, sym::EEPROM_WRITE32, 0);
    s.ld_imm(R6, 0x32);
    s.call_reg_d(R1, |s| s.or(R0, R4));
    s.ld_imm(R6, 0x34);
    s.ld_sp_w(R7, 0);
    s.call_reg(R1);
    s.ld_imm(R6, 0x36);
    s.ld_sp_w(R7, 4);
    s.call_reg(R1);
    s.ld_imm(R6, 0x38);
    s.ld_sp_w(R7, 8);
    s.call_reg(R1);
    s.ld_imm(R6, 0x3A);
    s.call_reg_d(R1, |s| s.mov(R7, R2));
    s.ld_imm(R6, 0x3C);
    s.call_reg_d(R1, |s| s.mov(R7, R3));
    s.ld_imm(R6, 0x3E);
    s.call_reg_d(R1, |s| s.mov(R7, R0));
    s.call(sym::USB_SEND_ACK);
    s.add_sp(3);
    s.popn(R3);
    s.ret();
}

/// Handle `1E 97` read spacing/calibration block: reads 7 `u32` words from EEPROM slots
/// `0x32..=0x3E` via `EEPROM_READ32`, packs 28 LE bytes into `G_USB_IO_BUF`, and sends via `USB_BULK_WRITE`.
///
/// `0x02005BD2..0x02005CD0` (254 bytes)
fn cmd_1e_97_read_spacing(s: &mut Section) {
    s.label(sym::CMD_1E_97_READ_SPACING);
    s.pushn(R3);
    s.sub_sp(3);
    s.ld_sym(R1, sym::EEPROM_READ32, 0);
    s.ld_imm(R6, 0x32);
    s.call_reg(R1);
    s.ld_imm(R6, 0x34);
    s.call_reg_d(R1, |s| s.mov(R2, R4));
    s.ld_imm(R6, 0x36);
    s.call_reg_d(R1, |s| s.mov(R3, R4));
    s.ld_imm(R6, 0x38);
    s.call_reg_d(R1, |s| s.mov(R0, R4));
    s.st_sp_w(R4, 0);
    s.ld_imm(R6, 0x3A);
    s.call_reg(R1);
    s.st_sp_w(R4, 4);
    s.ld_imm(R6, 0x3C);
    s.call_reg(R1);
    s.st_sp_w(R4, 8);
    s.ld_imm(R6, 0x3E);
    s.call_reg(R1);
    s.store_u8(R6, G_USB_IO_BUF.byte_at(0), R2);
    s.mov(R5, R2);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 1);
    s.srl_i(R2, 16);
    s.st_b_d(R6, R2, 2);
    s.srl_i(R2, 8);
    s.st_b_d(R6, R2, 3);
    s.st_b_d(R6, R3, 4);
    s.mov(R5, R3);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 5);
    s.srl_i(R3, 16);
    s.st_b_d(R6, R3, 6);
    s.srl_i(R3, 8);
    s.st_b_d(R6, R3, 7);
    s.st_b_d(R6, R0, 8);
    s.mov(R5, R0);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 9);
    s.mov(R5, R0);
    s.srl_i(R5, 16);
    s.st_b_d(R6, R5, 10);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 11);
    s.ld_sp_w(R5, 0);
    s.st_b_d(R6, R5, 12);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 13);
    s.ld_sp_w(R5, 0);
    s.srl_i(R5, 16);
    s.st_b_d(R6, R5, 14);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 15);
    s.ld_sp_w(R5, 4);
    s.st_b_d(R6, R5, 0x10);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 0x11);
    s.ld_sp_w(R5, 4);
    s.srl_i(R5, 16);
    s.st_b_d(R6, R5, 0x12);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 0x13);
    s.ld_sp_w(R5, 8);
    s.st_f8(R6, R5, G_HM_MARK_SCRATCH.byte_at(0).from_base(G_USB_IO_BUF));
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 0x15);
    s.ld_sp_w(R5, 8);
    s.srl_i(R5, 16);
    s.st_b_d(R6, R5, 0x16);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 0x17);
    s.st_b_d(R6, R4, 0x18);
    s.mov(R5, R4);
    s.srl_i(R5, 8);
    s.st_b_d(R6, R5, 0x19);
    s.srl_i(R4, 16);
    s.st_b_d(R6, R4, 0x1A);
    s.srl_i(R4, 8);
    s.st_b_d(R6, R4, 0x1B);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 0x1C));
    s.add_sp(3);
    s.popn(R3);
    s.ret();
}

/// Handle `1E 99` EEPROM write: ACK, read 1 byte into `G_USB_IO_BUF`, write it to
/// EEPROM slot `0x2C` via `EEPROM_WRITE32`, and ACK.
///
/// `0x02005CD0..0x02005CF6` (38 bytes)
fn cmd_1e_99_eeprom_write(s: &mut Section) {
    s.label(sym::CMD_1E_99_EEPROM_WRITE);
    s.pushn(R2);
    s.ld_sym(R2, sym::USB_SEND_ACK, 0);
    s.call_reg(R2);
    s.ld_addr(R1, G_USB_IO_BUF);
    s.mov(R6, R1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 1));
    s.ld_ub(R7, R1);
    s.ld_imm(R6, 0x2C);
    s.call(sym::EEPROM_WRITE32);
    s.call_reg(R2);
    s.popn(R2);
    s.ret();
}

/// Handle `1E 9A` EEPROM read: reads EEPROM slot `0x2C` via `EEPROM_READ32` and
/// transmits its low byte via `USB_BULK_WRITE`.
///
/// `0x02005CF6..0x02005D0C` (22 bytes)
fn cmd_1e_9a_eeprom_read(s: &mut Section) {
    s.label(sym::CMD_1E_9A_EEPROM_READ);
    s.ld_imm(R6, 0x2C);
    s.call(sym::EEPROM_READ32);
    s.store_u8(R6, G_USB_IO_BUF.byte_at(0), R4);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 1));
    s.ret();
}

/// Handle `1E 9F` service/EuP strap query (`0x10` if strapped, else `0x00`), followed
/// by an unlabelled DMA-OUT checksum diagnostic handler updating `G_DIAG_9F_STATE`
/// (and setting `G_SYS_STATUS` bit 7 on failure).
///
/// `0x02005D0C..0x02005DE6` (218 bytes)
fn cmd_1e_9f_service_diag(s: &mut Section) {
    let send_strap_byte = s.local();
    let chk_rx_status = s.local();
    let diag_send_nak = s.local();
    let diag_record_result = s.local();
    let diag_mark_fail = s.local();
    let exit = s.local();
    s.label(sym::CMD_1E_9F_SERVICE_DIAG);
    s.sub_sp(1);
    s.call(sym::EUP_SLEEP_GET_STRAP_FLAG);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Eq, send_strap_byte, |s| s.ld_imm(R4, 0x10));
    s.ld_imm(R4, 0);
    s.bind(send_strap_byte);
    s.st_sp_b(R4, 0);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 1));
    s.add_sp(1);
    s.ret();
    s.ret();
    s.pushn(R2);
    s.sub_sp(1);
    s.ld_imm(R1, 0);
    s.call(sym::USB_SEND_ACK);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, diag_record_result);
    s.st_sp_b(R1, 3);
    s.st_sp_b(R1, 2);
    s.st_sp_b(R1, 1);
    s.st_sp_b(R1, 0);
    s.ld_sym(R2, sym::USB_BULK_READ, 0);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_reg_d(R2, |s| s.ld_imm(R7, 4));
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, diag_record_result);
    s.ld_sp_ub(R0, 3);
    s.mov(R5, R0);
    s.sll_i(R5, 24);
    s.ld_sp_ub(R4, 2);
    s.sll_i(R4, 16);
    s.mov(R0, R5);
    s.or(R0, R4);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.or(R0, R4);
    s.ld_sp_ub(R4, 0);
    s.call_dw(2, sym::HW_CLEAR_SH_AUX_5D0, |s| s.or(R0, R4));
    s.mov(R7, R0);
    s.sub_i(R7, 1);
    s.call_d(sym::USB_DMA_OUT, |s| s.mov(R6, R1));
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, diag_record_result);
    s.load_u8(R4, ASIC_SH_AUX_5D0);
    s.not(R4, R4);
    s.st_sp_b(R4, 0);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call(sym::USB_BULK_TRY_READ_BYTE);
    s.ext_ub(R4, R4);
    s.cmp(R4, R1);
    s.br(Cond::Ne, chk_rx_status);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_reg_d(R2, |s| s.mov(R7, R0));
    s.ext_ub(R0, R4);
    s.bind(chk_rx_status);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, diag_record_result);
    s.ld_sp_ub(R6, 0);
    s.call(sym::HW_CHECK_SH_AUX_5D0_EQ);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, diag_send_nak);
    s.call(sym::USB_SEND_ACK);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, diag_record_result);
    s.jp_d(diag_record_result, |s| s.mov(R1, R0));
    s.bind(diag_send_nak);
    s.call(sym::USB_SEND_NAK);
    s.bind(diag_record_result);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, diag_mark_fail, |s| s.ld_imm(R6, 0));
    s.store_u8(R4, G_DIAG_9F_STATE, R1);
    s.jp(exit);
    s.bind(diag_mark_fail);
    s.store_u8(R4, G_DIAG_9F_STATE, R6);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.store_u8(R4, G_LED_BLINK_DIV, R6);
    s.bind(exit);
    s.add_sp(1);
    s.popn(R2);
    s.ret();
}

/// Handle `1B 16` bootloader/firmware-start command: ACK, read 1 subcommand byte;
/// ACKs if bit 7 set (with `G_SYS_STATUS` bit 7 clear), hands off to ROM bootloader
/// via `BOOT_JUMP_ROM_BOOTLOADER` if `0` (and `G_SYS_STATUS` bit 7 clear), else NAKs.
///
/// `0x02005DE6..0x02005E4A` (100 bytes)
fn cmd_1b_16_start(s: &mut Section) {
    let chk_rom_handoff = s.local();
    let send_nak = s.local();
    let exit = s.local();
    s.label(sym::CMD_1B_16_START);
    s.pushn(R0);
    s.sub_sp(1);
    s.ld_sym(R0, sym::USB_SEND_ACK, 0);
    s.call_reg(R0);
    s.ext_ub(R7, R4);
    s.cmp_i(R7, 1);
    s.br(Cond::Ne, exit);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call(sym::USB_BULK_READ);
    s.ext_ub(R7, R4);
    s.cmp_i(R7, 1);
    s.br(Cond::Ne, exit);
    s.ld_sp_b(R4, 0);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, chk_rom_handoff);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, chk_rom_handoff);
    s.call_reg(R0);
    s.jp(exit);
    s.bind(chk_rom_handoff);
    s.ld_sp_ub(R4, 0);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, send_nak);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, send_nak);
    s.call(sym::USB_SEND_ACK);
    s.ext_ub(R7, R4);
    s.cmp_i(R7, 1);
    s.br(Cond::Ne, exit);
    s.call(sym::HW_RESET_SH_AUX_AND_BCU_INIT);
    s.call(sym::BOOT_JUMP_ROM_BOOTLOADER);
    s.jp(exit);
    s.bind(send_nak);
    s.call(sym::USB_SEND_NAK);
    s.bind(exit);
    s.add_sp(1);
    s.popn(R0);
    s.ret();
}

/// Clear `ASIC_SH_AUX_5D0` to `0`.
///
/// `0x02005E4A..0x02005E56` (12 bytes)
fn hw_clear_sh_aux_5d0(s: &mut Section) {
    s.label(sym::HW_CLEAR_SH_AUX_5D0);
    s.ld_imm(R5, 0);
    s.store_u8(R4, ASIC_SH_AUX_5D0, R5);
    s.ret();
}

/// Compare low byte of `R6` with `ASIC_SH_AUX_5D0` and return `R4 = 1` if equal, else `0`.
///
/// `0x02005E56..0x02005E72` (28 bytes)
fn hw_check_sh_aux_5d0_eq(s: &mut Section) {
    s.label(sym::HW_CHECK_SH_AUX_5D0_EQ);
    s.load_u8(R4, ASIC_SH_AUX_5D0);
    s.xor(R6, R4);
    s.ext_ub(R6, R6);
    s.not(R4, R6);
    s.add_i(R4, 1);
    s.or(R4, R6);
    s.mov(R6, R4);
    s.srl_i(R6, 31);
    s.ld_imm(R4, 1);
    s.sub(R4, R6);
    s.ret();
}

/// Program `ASIC_SH_AUX_5E2` with `min(R6 >> 16, 0xFF)` and `ASIC_SH_AUX_5E0` with
/// `BIT_PREFIX_MASK_LUT[min((R7 << 6) >> 19, 8)]`.
///
/// `0x02005E72..0x02005EC0` (78 bytes)
fn hw_init_sh_aux_5e0_5e2(s: &mut Section) {
    let store_aux_5e2 = s.local();
    let lookup_prefix_mask = s.local();
    s.label(sym::HW_INIT_SH_AUX_5E0_5E2);
    s.pushn(R1);
    s.sub_sp(3);
    s.mov(R1, R6);
    s.mov(R0, R7);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.ld_sym(R7, sym::BIT_PREFIX_MASK_LUT, 0);
    s.call_d(sym::RT_MEMCPY, |s| s.ld_imm(R8, 9));
    s.srl_i(R1, 16);
    s.cmp_i(R1, 0xFF);
    s.br_d(Cond::Ule, store_aux_5e2, |s| s.ext_ub(R5, R1));
    s.ld_imm(R1, 0xFF);
    s.ext_ub(R5, R1);
    s.bind(store_aux_5e2);
    s.ld_addr(R4, ASIC_SH_AUX_5E2);
    s.st_h(R4, R5);
    s.mov(R1, R0);
    s.sll_i(R1, 6);
    s.srl_i(R1, 19);
    s.cmp_i(R1, 8);
    s.br(Cond::Ule, lookup_prefix_mask);
    s.ld_imm(R1, 8);
    s.bind(lookup_prefix_mask);
    s.ld_from_sreg(R4, SpecialReg::Sp);
    s.add(R4, R1);
    s.ld_ub(R5, R4);
    s.store_u8(R4, ASIC_SH_AUX_5E0, R5);
    s.add_sp(3);
    s.popn(R1);
    s.ret();
}

/// Clear `ASIC_SH_AUX_5E2` and `ASIC_SH_AUX_5E0` to `0`, followed by an unlabelled
/// BCU-reinit and warm-boot jump sequence (`IRQ_DISABLE`, `BCU_CFG_812D`/`BCU_CTRL`).
///
/// `0x02005EC0..0x02005F20` (96 bytes)
fn hw_reset_sh_aux_and_bcu_init(s: &mut Section) {
    s.label(sym::HW_RESET_SH_AUX_AND_BCU_INIT);
    s.ld_imm(R4, 0);
    s.ld_addr(R5, ASIC_SH_AUX_5E2);
    s.st_h(R5, R4);
    s.sub_i(R5, 2);
    s.st_b(R5, R4);
    s.ret();
    s.call(sym::IRQ_DISABLE);
    s.ld_sym(R10, sym::BCU_INIT_PTR_CFG, 0);
    s.ld_w(R10, R10);
    s.ld_sym(R11, sym::BCU_INIT_VAL_59, 0);
    s.ld_b(R11, R11);
    s.st_b(R10, R11);
    s.ld_sym(R10, sym::BCU_INIT_PTR_CTRL, 0);
    s.ld_w(R10, R10);
    s.ld_sym(R11, sym::SDRAM_TEST_ADDRS_A, 0);
    s.ld_w(R11, R11);
    s.st_w(R10, R11);
    s.ld_sym(R10, sym::BCU_INIT_PTR_CFG, 0);
    s.ld_w(R10, R10);
    s.ld_sym(R11, sym::BCU_INIT_VAL_59, 1);
    s.ld_b(R11, R11);
    s.st_b(R10, R11);
    s.ld_sym(R10, sym::SDRAM_TEST_ADDRS_B, 0);
    s.ld_w(R10, R10);
    s.ld_w_d(R11, R10, 0x2000050);
    s.jp_reg(R11);
    s.ret();
    s.ret();
}

/// Restore `TTBR` from `SDRAM_TEST_ADDRS_C` and jump to the ROM bootloader vector
/// at `[SDRAM_TEST_ADDRS_B + 0xC00050]`.
///
/// `0x02005F20..0x02005F3E` (30 bytes)
fn boot_jump_rom_bootloader(s: &mut Section) {
    s.label(sym::BOOT_JUMP_ROM_BOOTLOADER);
    s.ld_sym(R10, sym::SDRAM_TEST_ADDRS_C, 0);
    s.ld_w(R10, R10);
    s.ld_to_sreg(SpecialReg::Ttbr, R10);
    s.ld_sym(R10, sym::SDRAM_TEST_ADDRS_B, 0);
    s.ld_w(R10, R10);
    s.ld_w_d(R11, R10, 0xC00050);
    s.jp_reg(R11);
    s.ret();
    s.ret();
}
