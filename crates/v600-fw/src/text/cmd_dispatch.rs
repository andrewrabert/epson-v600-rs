//! Master `0x1B`/`0x1E` wire command dispatcher & `0x1B` register/reset commands.

use s1c33::asm::reg::*;
use s1c33::asm::{CaseSym, FnSym, Section};
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Emit the master `0x1B`/`0x1E` command dispatcher and `0x1B` register/reset handlers.
pub fn emit_cmd_dispatch(s: &mut Section) {
    dispatch_command(s);
    cmd_1b_20_write8(s);
    cmd_1b_21_write16(s);
    cmd_1b_22_write32(s);
    cmd_1b_23_read8(s);
    cmd_1b_24_read16(s);
    cmd_1b_25_read32(s);
    cmd_1b_40_reset(s);
}

/// Emit a standard command jump-table trampoline (`label; call(handler); jp(DISPATCH_1E_DONE)`).
fn emit_dispatch_case(s: &mut Section, case_sym: CaseSym, handler_sym: FnSym) {
    s.label(case_sym);
    s.call(handler_sym);
    s.jp(sym::DISPATCH_1E_DONE);
}

/// Master `0x1B`/`0x1E` wire command dispatcher (`G_CMD_RX_HDR = [prefix, opcode]`).
///
/// Resets idle/EuP sleep counters on active commands (excluding status/poll
/// queries) and dispatches via `JT_1B_CMD` or `JT_1E_CMD`.
///
/// `0x02002E3A..0x020031FC` (962 bytes)
fn dispatch_command(s: &mut Section) {
    let chk_1b_reset = s.local();
    let wake_1b = s.local();
    let reset_idle_1b = s.local();
    let switch_1b = s.local();
    let chk_1e_prefix = s.local();
    let chk_1e_hi_exempt = s.local();
    let wake_1e = s.local();
    let reset_idle_1e = s.local();
    let switch_1e = s.local();
    let fa_no_tpu = s.local();
    let fa_home_fbf = s.local();
    let ce_clamp_done = s.local();
    let ce_pos_mark = s.local();
    let ce_store_off = s.local();
    let ce_wrap_done = s.local();
    s.label(sym::DISPATCH_COMMAND);
    s.ld_imm(R4, 0);
    s.store_u8(R5, G_CMD_DEFERRED_FLAG, R4);
    s.load_u8_via(R4, R5, G_CMD_RX_HDR.byte_at(0));
    s.cmp_i(R4, cmd::PREFIX_1B);
    s.br_d(Cond::Ne, chk_1e_prefix, |s| s.cmp_i(R4, cmd::PREFIX_1E));
    s.ld_ub_d(R4, R5, 1);
    s.cmp_i(R4, cmd::OP_1B_IDENTITY);
    s.br_d(Cond::Eq, switch_1b, |s| s.cmp_i(R4, cmd::OP_1B_IDENTITY));
    s.br_d(Cond::Gt, chk_1b_reset, |s| s.cmp_i(R4, cmd::OP_1B_STATUS));
    s.br(Cond::Eq, switch_1b);
    s.jp(wake_1b);
    s.bind(chk_1b_reset);
    s.cmp_i(R4, cmd::OP_1B_RESET);
    s.br(Cond::Eq, switch_1b);
    s.bind(wake_1b);
    s.call(sym::EUP_SLEEP_RESET_ELAPSED);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Ne, reset_idle_1b, |s| s.ld_imm(R5, 0));
    s.call(sym::HW_WAKE_FROM_SLEEP);
    s.jp(switch_1b);
    s.bind(reset_idle_1b);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(switch_1b);
    s.ld_addr(R4, G_CMD_RX_HDR);
    s.ld_ub_d(R4, R4, 1);
    s.sub_i(R4, cmd::OP_1B_STATUS as u32);
    s.cmp_i(R4, 0x3D);
    s.br_d(Cond::Ugt, sym::DISPATCH_INVALID, |s| s.sll_i(R4, 2));
    s.ld_sym(R5, sym::JT_1B_CMD, 0);
    s.add(R4, R5);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    for (case_sym, handler_sym) in [
        (sym::DISPATCH_1B_20, sym::CMD_1B_20_WRITE8),
        (sym::DISPATCH_1B_21, sym::CMD_1B_21_WRITE16),
        (sym::DISPATCH_1B_22, sym::CMD_1B_22_WRITE32),
        (sym::DISPATCH_1B_23, sym::CMD_1B_23_READ8),
        (sym::DISPATCH_1B_24, sym::CMD_1B_24_READ16),
        (sym::DISPATCH_1B_25, sym::CMD_1B_25_READ32),
        (sym::DISPATCH_1B_03, sym::CMD_1B_03_STATUS),
        (sym::DISPATCH_1B_13, sym::CMD_1B_13_IDENTITY),
        (sym::DISPATCH_1B_16, sym::CMD_1B_16_START),
        (sym::DISPATCH_1B_40, sym::CMD_1B_40_RESET),
    ] {
        emit_dispatch_case(s, case_sym, handler_sym);
    }
    s.bind(chk_1e_prefix);
    s.br(Cond::Ne, sym::DISPATCH_1E_DONE);
    s.ld_ub_d(R4, R5, 1);
    s.cmp_i(R4, cmd::OP_1E_READ_PARAM_BLK);
    s.br(Cond::Eq, switch_1e);
    s.br(Cond::Gt, chk_1e_hi_exempt);
    s.cmp_i(R4, cmd::OP_1E_HOME);
    s.br(Cond::Eq, switch_1e);
    s.jp(wake_1e);
    s.bind(chk_1e_hi_exempt);
    s.cmp_i(R4, cmd::OP_1E_ERR_FLAGS);
    s.br(Cond::Eq, switch_1e);
    s.cmp_i(R4, cmd::OP_1E_BUTTON);
    s.br(Cond::Eq, switch_1e);
    s.bind(wake_1e);
    s.call(sym::EUP_SLEEP_RESET_ELAPSED);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Ne, reset_idle_1e, |s| s.ld_imm(R5, 0));
    s.call(sym::HW_WAKE_FROM_SLEEP);
    s.jp(switch_1e);
    s.bind(reset_idle_1e);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(switch_1e);
    s.ld_addr(R4, G_CMD_RX_HDR);
    s.ld_ub_d(R4, R4, 1);
    s.cmp_i(R4, 0xFA);
    s.br_d(Cond::Ugt, sym::DISPATCH_INVALID, |s| s.sll_i(R4, 2));
    s.ld_sym(R5, sym::JT_1E_CMD, 0);
    s.add(R4, R5);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    for (case_sym, handler_sym) in [
        (sym::DISPATCH_1E_83, sym::CMD_1E_83_SRAM_READ),
        (sym::DISPATCH_1E_84, sym::CMD_1E_84_SRAM_WRITE),
        (sym::DISPATCH_1E_86, sym::CMD_1E_86_READ_POS),
        (sym::DISPATCH_1E_01, sym::CMD_1E_01_MOTOR_CTRL),
        (sym::DISPATCH_1E_11, sym::CMD_1E_11_CCD_MODE),
        (sym::DISPATCH_1E_21, sym::CMD_1E_21_CCD_TIME),
        (sym::DISPATCH_1E_22, sym::CMD_1E_22_LAMP_PWM),
        (sym::DISPATCH_1E_31, sym::CMD_1E_31_AFE),
        (sym::DISPATCH_1E_41, sym::CMD_1E_41_SCAN_CFG),
        (sym::DISPATCH_1E_42, sym::CMD_1E_42_SHADING_PEDESTALS),
        (sym::DISPATCH_1E_43, sym::CMD_1E_43_SHADING_TARGETS),
        (sym::DISPATCH_1E_5A, sym::CMD_1E_5A_GAMMA),
        (sym::DISPATCH_1E_DE, sym::CMD_1E_DE_VENDOR_FLAGS),
        (sym::DISPATCH_1E_DD, sym::CMD_1E_DD_ACK_1BYTE),
        (sym::DISPATCH_1E_92, sym::CMD_1E_92_READ_AFE),
        (sym::DISPATCH_1E_93, sym::CMD_1E_93_PRESET),
        (sym::DISPATCH_1E_94, sym::CMD_1E_94_LAMP_CTRL_RAW),
        (sym::DISPATCH_1E_05, sym::CMD_1E_05_MOTOR_SLEW),
    ] {
        emit_dispatch_case(s, case_sym, handler_sym);
    }
    s.label(sym::DISPATCH_1E_47);
    s.ld_imm(R5, 0x0F);
    s.store_u8(R4, G_BTN_LATCH, R5);
    s.call(sym::CMD_1E_47_START_SCAN);
    s.jp(sym::DISPATCH_1E_DONE);
    s.label(sym::DISPATCH_1E_48);
    s.ld_imm(R5, 0x0F);
    s.store_u8(R4, G_BTN_LATCH, R5);
    s.call(sym::CMD_1E_48_FAST_SCAN);
    s.jp(sym::DISPATCH_1E_DONE);
    for (case_sym, handler_sym) in [
        (sym::DISPATCH_1E_68, sym::CMD_1E_68_FAST_MODE),
        (sym::DISPATCH_1E_25, sym::CMD_1E_25_MOTOR_MOVE),
        (sym::DISPATCH_1E_45, sym::CMD_1E_45_HOME_CARRIAGE),
        (sym::DISPATCH_1E_65, sym::CMD_1E_65_ERROR_FLAGS),
        (sym::DISPATCH_1E_76, sym::CMD_1E_76_CAL_SUMMARY),
        (sym::DISPATCH_1E_78, sym::CMD_1E_78_NOOP),
        (sym::DISPATCH_1E_53, sym::CMD_1E_53_READ_PARAM_BLK),
        (sym::DISPATCH_1E_57, sym::CMD_1E_57_WRITE_PARAM_BLK),
        (sym::DISPATCH_1E_77, sym::CMD_1E_77_WARMUP_TRIGGER),
        (sym::DISPATCH_1E_85, sym::CMD_1E_85_BUTTON),
        (sym::DISPATCH_1E_87, sym::CMD_1E_87_EEPROM_READ),
        (sym::DISPATCH_1E_88, sym::CMD_1E_88_TPU_FID_WRITE),
        (sym::DISPATCH_1E_89, sym::CMD_1E_89_READ_TPU_HOME),
        (sym::DISPATCH_1E_8A, sym::CMD_1E_8A_WRITE_TPU_HOME),
        (sym::DISPATCH_1E_96, sym::CMD_1E_96_WRITE_SPACING),
        (sym::DISPATCH_1E_97, sym::CMD_1E_97_READ_SPACING),
        (sym::DISPATCH_1E_99, sym::CMD_1E_99_EEPROM_WRITE),
        (sym::DISPATCH_1E_9A, sym::CMD_1E_9A_EEPROM_READ),
        (sym::DISPATCH_1E_9F, sym::CMD_1E_9F_SERVICE_DIAG),
        (sym::DISPATCH_1E_A1, sym::CMD_1E_A1_LAMP_STATUS),
        (sym::DISPATCH_1E_A2, sym::CMD_1E_A2_LAMP_CTRL),
        (sym::DISPATCH_1E_03, sym::CMD_1E_03_NOOP_ACK),
        (sym::DISPATCH_1E_B0, sym::CMD_1E_B0_TELEMETRY),
        (sym::DISPATCH_1E_B1, sym::CMD_1E_B1_WRITE_TELEMETRY),
        (sym::DISPATCH_1E_BA, sym::CMD_1E_BA_TPU_AUX_POWER),
        (sym::DISPATCH_1E_D4, sym::CMD_1E_D4_HOME_MARK_READ),
        (sym::DISPATCH_1E_D5, sym::CMD_1E_D5_FAST_CAL_READ),
        (sym::DISPATCH_1E_E1, sym::CMD_1E_E1_RTC_WRITE),
        (sym::DISPATCH_1E_E2, sym::CMD_1E_E2_COUNTER_READ),
    ] {
        emit_dispatch_case(s, case_sym, handler_sym);
    }
    s.label(sym::DISPATCH_1E_FA);
    s.load_u8(R4, G_OPT_STATUS);
    s.mov(R6, R4);
    s.and_i(R6, 7);
    s.cmp_i(R6, 1);
    s.br(Cond::Ne, fa_no_tpu);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, fa_home_fbf);
    s.call_d(sym::MOTOR_HOME_TPU, |s| s.ld_imm(R7, 0));
    s.jp(fa_home_fbf);
    s.bind(fa_no_tpu);
    s.clr_bit(R5, err_flags::TPU_ERR);
    s.bind(fa_home_fbf);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R7, R4);
    s.and_i(R7, 4);
    s.cmp_i(R7, 0);
    s.br(Cond::Ne, sym::DISPATCH_1E_18);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.ld_imm(R6, 1));
    s.jp(sym::DISPATCH_1E_18);
    s.label(sym::DISPATCH_1E_35);
    s.clr_bit(R5, sys_status::FATAL_ERR);
    s.jp(sym::DISPATCH_1E_18);
    for (case_sym, handler_sym) in [
        (sym::DISPATCH_1E_46, sym::CMD_1E_46_AUTO_CAL),
        (sym::DISPATCH_1E_04, sym::CMD_1E_04_CAL_STATUS),
        (sym::DISPATCH_1E_A8, sym::CMD_1E_A8_LAMP_REF),
    ] {
        emit_dispatch_case(s, case_sym, handler_sym);
    }
    s.label(sym::DISPATCH_1E_CE);
    s.ld_addr(R8, G_HOME_OFF_STEP);
    s.ld_addr(R4, ASIC_MOT_ACCEL);
    s.ld_f16(R7, R4, ASIC_MOT_HOME_OF.from_base(ASIC_MOT_ACCEL));
    s.st_h(R8, R7);
    s.load_i16_via(R4, R6, G_FBF_HOME_MARK_A);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, ce_pos_mark);
    s.ld_uh(R4, R6);
    s.and_i(R4, 0x7FFF);
    s.ext_h(R5, R4);
    s.ld_imm(R4, 0x8000);
    s.sub(R4, R5);
    s.mov(R5, R4);
    s.srl_i(R5, 31);
    s.add(R4, R5);
    s.sra_i(R4, 1);
    s.st_h(R6, R4);
    s.ext_h(R5, R4);
    s.ext_uh(R4, R7);
    s.cmp(R5, R4);
    s.br(Cond::Le, ce_clamp_done);
    s.mov(R4, R7);
    s.sub_i(R4, 1);
    s.st_h(R6, R4);
    s.bind(ce_clamp_done);
    s.load_u16_via(R4, R6, G_HOME_OFF_STEP);
    s.load_u16(R5, G_FBF_HOME_MARK_A);
    s.jp_d(ce_store_off, |s| s.sub(R4, R5));
    s.bind(ce_pos_mark);
    s.ld_addr(R6, G_HOME_OFF_STEP);
    s.load_i16_via(R5, R4, G_FBF_HOME_MARK_A);
    s.mov(R4, R5);
    s.srl_i(R4, 31);
    s.add(R5, R4);
    s.sra_i(R5, 1);
    s.ld_uh(R4, R6);
    s.add(R4, R5);
    s.bind(ce_store_off);
    s.st_h(R6, R4);
    s.load_u16_via(R4, R5, G_HOME_OFF_STEP);
    s.cmp_i(R4, 48);
    s.br(Cond::Ule, ce_wrap_done);
    s.ld_uh(R4, R5);
    s.sub_i(R4, 0x30);
    s.st_h(R5, R4);
    s.bind(ce_wrap_done);
    s.load_u16_via(R5, R4, G_HOME_OFF_STEP);
    s.ld_addr(R4, ASIC_MOT_ACCEL);
    s.st_f16(R4, R5, ASIC_MOT_HOME_OF.from_base(ASIC_MOT_ACCEL));
    s.ld_imm(R6, 1);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R6));
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_FBF_HOME_MARK_C, R5);
    s.store_u16(R4, G_FBF_HOME_MARK_B, R5);
    s.store_u16(R4, G_FBF_HOME_MARK_A, R5);
    s.store_u16(R4, G_FBF_HOME_OFF, R5);
    s.call(sym::CAL_HOME_MARK_AND_REF);
    s.label(sym::DISPATCH_1E_18);
    s.call(sym::USB_SEND_ACK);
    s.jp(sym::DISPATCH_1E_DONE);
    s.label(sym::DISPATCH_INVALID);
    s.call(sym::USB_SEND_NAK);
    s.label(sym::DISPATCH_1E_DONE);
    s.ret();
}

/// Handle `1B 20` (8-bit memory/MMIO write): ACK, read 4 bytes `[addr0..2, val]`,
/// write `u8` to the 24-bit address, and ACK.
///
/// `0x020031FC..0x0200322A` (46 bytes)
fn cmd_1b_20_write8(s: &mut Section) {
    s.label(sym::CMD_1B_20_WRITE8);
    s.pushn(R1);
    s.sub_sp(1);
    s.ld_sym(R1, sym::USB_SEND_ACK, 0);
    s.call_reg(R1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 4));
    s.ld_sp_ub(R5, 2);
    s.sll_i(R5, 16);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 0);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 3);
    s.st_b(R5, R4);
    s.call_reg(R1);
    s.add_sp(1);
    s.popn(R1);
    s.ret();
}

/// Handle `1B 21` (16-bit memory/MMIO write): ACK, read 5 bytes `[addr0..2, val0..1]`,
/// write LE `u16` to the 24-bit address, and ACK.
///
/// `0x0200322A..0x02003262` (56 bytes)
fn cmd_1b_21_write16(s: &mut Section) {
    s.label(sym::CMD_1B_21_WRITE16);
    s.pushn(R1);
    s.sub_sp(2);
    s.ld_sym(R1, sym::USB_SEND_ACK, 0);
    s.call_reg(R1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 5));
    s.ld_sp_ub(R6, 2);
    s.mov(R5, R6);
    s.sll_i(R5, 16);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.mov(R6, R5);
    s.or(R6, R4);
    s.ld_sp_ub(R4, 0);
    s.or(R6, R4);
    s.ld_sp_ub(R5, 4);
    s.sll_i(R5, 8);
    s.ld_sp_ub(R4, 3);
    s.or(R4, R5);
    s.st_h(R6, R4);
    s.call_reg(R1);
    s.add_sp(2);
    s.popn(R1);
    s.ret();
}

/// Handle `1B 22` (32-bit memory/MMIO write): ACK, read 7 bytes `[addr0..2, val0..3]`,
/// write LE `u32` to the 24-bit address, and ACK.
///
/// `0x02003262..0x020032A6` (68 bytes)
fn cmd_1b_22_write32(s: &mut Section) {
    s.label(sym::CMD_1B_22_WRITE32);
    s.pushn(R1);
    s.sub_sp(2);
    s.ld_sym(R1, sym::USB_SEND_ACK, 0);
    s.call_reg(R1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 7));
    s.ld_sp_ub(R6, 2);
    s.mov(R5, R6);
    s.sll_i(R5, 16);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.mov(R6, R5);
    s.or(R6, R4);
    s.ld_sp_ub(R4, 0);
    s.or(R6, R4);
    s.ld_sp_ub(R5, 6);
    s.sll_i(R5, 24);
    s.ld_sp_ub(R4, 5);
    s.sll_i(R4, 16);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 4);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 3);
    s.or(R5, R4);
    s.st_w(R6, R5);
    s.call_reg(R1);
    s.add_sp(2);
    s.popn(R1);
    s.ret();
}

/// Handle `1B 23` (8-bit memory/MMIO read): ACK, read 3-byte LE address, and
/// transmit the 1-byte value via `USB_BULK_WRITE`.
///
/// `0x020032A6..0x020032D4` (46 bytes)
fn cmd_1b_23_read8(s: &mut Section) {
    s.label(sym::CMD_1B_23_READ8);
    s.sub_sp(2);
    s.call(sym::USB_SEND_ACK);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 3));
    s.ld_sp_ub(R5, 2);
    s.sll_i(R5, 16);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 0);
    s.or(R5, R4);
    s.ld_ub(R4, R5);
    s.st_sp_b(R4, 4);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.add_i(R6, 4);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 1));
    s.add_sp(2);
    s.ret();
}

/// Handle `1B 24` (16-bit memory/MMIO read): ACK, read 3-byte LE address, and
/// transmit the LE `u16` value (2 bytes) via `USB_BULK_WRITE`.
///
/// `0x020032D4..0x02003308` (52 bytes)
fn cmd_1b_24_read16(s: &mut Section) {
    s.label(sym::CMD_1B_24_READ16);
    s.sub_sp(2);
    s.call(sym::USB_SEND_ACK);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 3));
    s.ld_sp_ub(R5, 2);
    s.sll_i(R5, 16);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 0);
    s.or(R5, R4);
    s.ld_ub(R4, R5);
    s.st_sp_b(R4, 4);
    s.ld_uh(R4, R5);
    s.srl_i(R4, 8);
    s.st_sp_b(R4, 5);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.add_i(R6, 4);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 2));
    s.add_sp(2);
    s.ret();
}

/// Handle `1B 25` (32-bit memory/MMIO read): ACK, read 3-byte LE address, and
/// transmit 4 consecutive bytes via `USB_BULK_WRITE`.
///
/// `0x02003308..0x02003348` (64 bytes)
fn cmd_1b_25_read32(s: &mut Section) {
    s.label(sym::CMD_1B_25_READ32);
    s.sub_sp(2);
    s.call(sym::USB_SEND_ACK);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 3));
    s.ld_sp_ub(R5, 2);
    s.sll_i(R5, 16);
    s.ld_sp_ub(R4, 1);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_sp_ub(R4, 0);
    s.or(R5, R4);
    s.ld_ub(R4, R5);
    s.st_sp_b(R4, 4);
    s.ld_ub_d(R4, R5, 1);
    s.st_sp_b(R4, 5);
    s.ld_ub_d(R4, R5, 2);
    s.st_sp_b(R4, 6);
    s.ld_ub_d(R4, R5, 3);
    s.st_sp_b(R4, 7);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.add_i(R6, 4);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 4));
    s.add_sp(2);
    s.ret();
}

/// Handle `1B 40` soft reset: unless fatal error bits (`G_ERR_FLAGS & 0x1D`) are set,
/// reinitializes IRAM defaults (`SYS_INIT_IRAM_DEFAULTS(3)`), recovering faulted
/// motor/system flags and re-homing TPU/FBF carriages if needed, wakes from sleep,
/// and sends ACK.
///
/// `0x02003348..0x02003418` (208 bytes)
fn cmd_1b_40_reset(s: &mut Section) {
    let recover_from_fault = s.local();
    let chk_home_needed = s.local();
    let clear_tpu_err_flag = s.local();
    let chk_home_fbf = s.local();
    let reinit_defaults = s.local();
    let chk_final_wake = s.local();
    let send_ack = s.local();
    s.label(sym::CMD_1B_40_RESET);
    s.pushn(R1);
    s.load_u8(R4, G_ERR_FLAGS);
    s.and_i(R4, 29);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, send_ack);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, recover_from_fault);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, recover_from_fault);
    s.call_d(sym::SYS_INIT_IRAM_DEFAULTS, |s| s.ld_imm(R6, 3));
    s.jp(chk_final_wake);
    s.bind(recover_from_fault);
    s.load_u8_via(R4, R5, G_VENDOR_FLAGS);
    s.or_i(R4, 12);
    s.st_b(R5, R4);
    s.clr_bit(R5, sys_status::FATAL_ERR);
    s.ld_addr(R5, G_MOTOR_SEL);
    s.bclr(R5, 0, 7);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, chk_home_needed);
    s.call(sym::HW_WAKE_FROM_SLEEP);
    s.bind(chk_home_needed);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R1, R4);
    s.and_i(R1, 2);
    s.cmp_i(R1, 0);
    s.br(Cond::Ne, reinit_defaults);
    s.load_u8(R4, G_OPT_STATUS);
    s.mov(R0, R4);
    s.and_i(R0, 7);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, clear_tpu_err_flag);
    s.call_d(sym::LAMP_FBF_DUAL_OFF, |s| s.mov(R6, R0));
    s.call(sym::LAMP_TPU_VIS_ON);
    s.mov(R6, R0);
    s.call_d(sym::MOTOR_HOME_TPU, |s| s.mov(R7, R1));
    s.call(sym::LAMP_TPU_VIS_OFF);
    s.jp(chk_home_fbf);
    s.bind(clear_tpu_err_flag);
    s.clr_bit(R5, err_flags::TPU_ERR);
    s.bind(chk_home_fbf);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R0, R4);
    s.and_i(R0, 4);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, reinit_defaults);
    s.call_d(sym::LAMP_FBF_DUAL_ON, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 1);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R0));
    s.bind(reinit_defaults);
    s.call_d(sym::SYS_INIT_IRAM_DEFAULTS, |s| s.ld_imm(R6, 3));
    s.clr_bit(R5, err_flags::HOME_ERR);
    s.bind(chk_final_wake);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, send_ack);
    s.call(sym::HW_WAKE_FROM_SLEEP);
    s.bind(send_ack);
    s.call(sym::USB_SEND_ACK);
    s.popn(R1);
    s.ret();
}
