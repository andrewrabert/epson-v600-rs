//! 93Cxx Microwire EEPROM bit-bang driver, protected writes & lifetime counter/event logging.

use s1c33::asm::reg::*;
use s1c33::asm::{Reg, Section};
use s1c33::isa::Cond;

use crate::regs::*;
use crate::sym;

/// Emit the 93Cxx Microwire EEPROM driver and event/factory-init routines.
pub fn emit_eeprom(s: &mut Section) {
    eeprom_read16(s);
    eeprom_write16(s);
    eeprom_ewen(s);
    eeprom_ewds(s);
    eeprom_write16_protected(s);
    eeprom_write32(s);
    eeprom_read32(s);
    eeprom_log_event(s);
    eeprom_bulk_init(s);
}

/// Clock `last_bit_idx + 1` MSB-first bits from `word_reg` onto `ASIC_EEPROM_CTRL`
/// (held in `R5`) using bitmask `mask_reg` and loop counter `cnt_reg`.
fn emit_eeprom_shift_out(s: &mut Section, word_reg: Reg, mask_reg: Reg, cnt_reg: Reg, last_bit_idx: i32) {
    let bit_loop = s.local();
    let drive_low = s.local();
    let clock_bit = s.local();
    s.bind(bit_loop);
    s.mov(R4, word_reg);
    s.and(R4, mask_reg);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, drive_low);
    s.ld_ub(R4, R5);
    s.jp_d(clock_bit, |s| s.or_i(R4, eeprom_bit::DI.mask_i32()));
    s.bind(drive_low);
    s.ld_ub(R4, R5);
    s.and_i8(R4, !eeprom_bit::DI.mask());
    s.bind(clock_bit);
    s.st_b(R5, R4);
    s.bset(R5, 0, eeprom_bit::SK.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.mov(R4, cnt_reg);
    s.add_i(R4, 1);
    s.ext_ub(cnt_reg, R4);
    s.cmp_i(cnt_reg, last_bit_idx);
    s.br_d(Cond::Ule, bit_loop, |s| s.srl_i(mask_reg, 1));
}

/// Read a 16-bit word from 93Cxx Microwire EEPROM (`R6` = word address -> `R4` = `u16` data).
///
/// `0x02005F3E..0x02005FBC` (126 bytes)
fn eeprom_read16(s: &mut Section) {
    let rx_loop = s.local();
    let rx_bit_done = s.local();
    s.label(sym::EEPROM_READ16);
    s.ext_ub(R6, R6);
    s.or_i(R6, 0x80); // READ opcode (10 + 6-bit address)
    s.ld_imm(R8, 0x80);
    s.clr_bit(R5, eeprom_bit::CS);
    s.bclr(R5, 0, eeprom_bit::DI.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.bset(R5, 0, eeprom_bit::CS.bit());
    s.bset(R5, 0, eeprom_bit::DI.bit()); // Start bit = 1
    s.bset(R5, 0, eeprom_bit::SK.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.ld_imm(R7, 0);
    emit_eeprom_shift_out(s, R6, R8, R7, 7);
    s.ld_imm(R6, 0);
    s.mov(R7, R6);
    s.ld_addr(R5, ASIC_EEPROM_CTRL);
    s.ld_addr(R8, ASIC_EEPROM_STAT);
    s.bind(rx_loop);
    s.bset(R5, 0, eeprom_bit::SK.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.mov(R4, R6);
    s.sll_i(R4, 1);
    s.ext_uh(R6, R4);
    s.ld_ub(R4, R8);
    s.and_i(R4, eeprom_bit::DO.mask_i32());
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, rx_bit_done, |s| s.mov(R4, R7));
    s.or_i(R6, 1);
    s.bind(rx_bit_done);
    s.add_i(R4, 1);
    s.ext_ub(R7, R4);
    s.cmp_i(R7, 15);
    s.br(Cond::Ule, rx_loop);
    s.clr_bit(R5, eeprom_bit::CS);
    s.mov(R4, R6);
    s.ret();
}

/// Write a 16-bit word to 93Cxx Microwire EEPROM (`R6` = word address, `R7` = `u16` data).
///
/// `0x02005FBC..0x0200603E` (130 bytes)
fn eeprom_write16(s: &mut Section) {
    s.label(sym::EEPROM_WRITE16);
    s.ext_ub(R6, R6);
    s.ext_uh(R7, R7);
    s.or_i(R6, 0x40); // WRITE opcode (01 + 6-bit address)
    s.ld_imm(R9, 0x80);
    s.ld_imm(R11, 0x8000);
    s.clr_bit(R5, eeprom_bit::CS);
    s.bclr(R5, 0, eeprom_bit::DI.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.bset(R5, 0, eeprom_bit::CS.bit());
    s.bset(R5, 0, eeprom_bit::DI.bit()); // Start bit = 1
    s.bset(R5, 0, eeprom_bit::SK.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.ld_imm(R8, 0);
    emit_eeprom_shift_out(s, R6, R9, R8, 7);
    s.ld_imm(R8, 0);
    s.ld_addr(R5, ASIC_EEPROM_CTRL);
    emit_eeprom_shift_out(s, R7, R11, R8, 15);
    s.clr_bit(R4, eeprom_bit::CS);
    s.bclr(R4, 0, eeprom_bit::DI.bit());
    s.ret();
}

/// Send 93Cxx Microwire `EWEN` (erase/write enable, 9-bit command `0x130`).
///
/// `0x0200603E..0x02006086` (72 bytes)
fn eeprom_ewen(s: &mut Section) {
    s.label(sym::EEPROM_EWEN);
    s.ld_imm(R8, 0x130);
    s.ld_imm(R7, 0x100);
    s.clr_bit(R5, eeprom_bit::CS);
    s.bclr(R5, 0, eeprom_bit::DI.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.bset(R5, 0, eeprom_bit::CS.bit());
    s.ld_imm(R6, 0);
    emit_eeprom_shift_out(s, R8, R7, R6, 8);
    s.clr_bit(R4, eeprom_bit::CS);
    s.bclr(R4, 0, eeprom_bit::DI.bit());
    s.ret();
}

/// Send 93Cxx Microwire `EWDS` (erase/write disable, 9-bit command `0x100`).
///
/// `0x02006086..0x020060CC` (70 bytes)
fn eeprom_ewds(s: &mut Section) {
    s.label(sym::EEPROM_EWDS);
    s.ld_imm(R7, 0x100);
    s.mov(R8, R7);
    s.clr_bit(R5, eeprom_bit::CS);
    s.bclr(R5, 0, eeprom_bit::DI.bit());
    s.bclr(R5, 0, eeprom_bit::SK.bit());
    s.bset(R5, 0, eeprom_bit::CS.bit());
    s.ld_imm(R6, 0);
    emit_eeprom_shift_out(s, R8, R7, R6, 8);
    s.clr_bit(R4, eeprom_bit::CS);
    s.bclr(R4, 0, eeprom_bit::DI.bit());
    s.ret();
}

/// Write a 16-bit EEPROM word wrapped with `EWEN`, a `0x3E8` write-cycle delay,
/// and `EWDS` (`R6` = word address, `R7` = `u16` data; toggles `ASIC_EEPROM_CTRL` bit 5).
///
/// `0x020060CC..0x020060F4` (40 bytes)
fn eeprom_write16_protected(s: &mut Section) {
    s.label(sym::EEPROM_WRITE16_PROTECTED);
    s.pushn(R3);
    s.ext_ub(R1, R6);
    s.ext_uh(R2, R7);
    s.clr_bit(R3, eeprom_bit::CS);
    s.call(sym::EEPROM_EWEN);
    s.mov(R6, R1);
    s.call_d(sym::EEPROM_WRITE16, |s| s.mov(R7, R2));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.call(sym::EEPROM_EWDS);
    s.bset(R3, 0, 5);
    s.popn(R3);
    s.ret();
}

/// Write a 32-bit little-endian value across two consecutive 16-bit EEPROM words
/// (`R6` = base word address, `R7` = `u32` data; delays `0x3E8` after each word).
///
/// `0x020060F4..0x02006128` (52 bytes)
fn eeprom_write32(s: &mut Section) {
    s.label(sym::EEPROM_WRITE32);
    s.pushn(R3);
    s.mov(R2, R7);
    s.ext_ub(R1, R6);
    s.ext_uh(R7, R7);
    s.ld_sym(R0, sym::EEPROM_WRITE16_PROTECTED, 0);
    s.call_reg_d(R0, |s| s.mov(R6, R1));
    s.ld_sym(R3, sym::HW_DELAY_TIMER, 0);
    s.ld_imm(R6, 0x3E8);
    s.call_reg_d(R3, |s| s.add_i(R1, 1));
    s.ext_ub(R1, R1);
    s.srl_i(R2, 16);
    s.mov(R6, R1);
    s.call_reg_d(R0, |s| s.mov(R7, R2));
    s.ld_imm(R6, 0x3E8);
    s.call_reg(R3);
    s.popn(R3);
    s.ret();
}

/// Read a 32-bit little-endian value from two consecutive 16-bit EEPROM words
/// (`R6` = base word address -> `R4` = `u32` data).
///
/// `0x02006128..0x0200614C` (36 bytes)
fn eeprom_read32(s: &mut Section) {
    s.label(sym::EEPROM_READ32);
    s.pushn(R3);
    s.ext_ub(R2, R6);
    s.mov(R6, R2);
    s.add_i(R6, 1);
    s.ld_sym(R3, sym::EEPROM_READ16, 0);
    s.call_reg_d(R3, |s| s.ext_ub(R6, R6));
    s.ext_uh(R1, R4);
    s.sll_i(R1, 16);
    s.call_reg_d(R3, |s| s.mov(R6, R2));
    s.ext_uh(R4, R4);
    s.or(R1, R4);
    s.mov(R4, R1);
    s.popn(R3);
    s.ret();
}

/// Increment a 32-bit EEPROM lifetime counter (`R6` = word address; slot `28`
/// writes `G_LAST_ERR_CODE` instead), followed by an unlabelled fill-and-verify
/// helper over all 32 slots (`R6` = fill value, resets IRAM lamp/error counters,
/// sets `G_SYS_STATUS` bit 7 on mismatch).
///
/// `0x0200614C..0x020061D6` (138 bytes)
fn eeprom_log_event(s: &mut Section) {
    let use_incremented = s.local();
    let write_entry = s.local();
    let fill_slot_loop = s.local();
    let verify_ok = s.local();
    s.label(sym::EEPROM_LOG_EVENT);
    s.pushn(R0);
    s.ext_ub(R0, R6);
    s.call_d(sym::EEPROM_READ32, |s| s.mov(R6, R0));
    s.cmp_i(R0, 28);
    s.br_d(Cond::Ne, use_incremented, |s| s.add_i(R4, 1));
    s.ld_addr(R4, G_LAMP_TICK_SUB);
    s.ld_f8(R7, R4, G_LAST_ERR_CODE.from_base(G_LAMP_TICK_SUB));
    s.jp_d(write_entry, |s| s.mov(R6, R0));
    s.bind(use_incremented);
    s.mov(R6, R0);
    s.mov(R7, R4);
    s.bind(write_entry);
    s.call(sym::EEPROM_WRITE32);
    s.popn(R0);
    s.ret();
    s.pushn(R3);
    s.mov(R2, R6);
    s.ld_imm(R0, 0);
    s.ld_addr(R3, G_SYS_STATUS);
    s.bind(fill_slot_loop);
    s.mov(R1, R0);
    s.sll_i(R1, 1);
    s.ext_ub(R1, R1);
    s.mov(R6, R1);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R2));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.call_d(sym::EEPROM_READ32, |s| s.mov(R6, R1));
    s.cmp(R4, R2);
    s.br_d(Cond::Eq, verify_ok, |s| s.mov(R4, R0));
    s.bset(R3, 0, 7);
    s.mov(R4, R0);
    s.bind(verify_ok);
    s.add_i(R4, 1);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 31);
    s.br(Cond::Ule, fill_slot_loop);
    s.ld_addr(R4, G_LAMP_TICK_SUB);
    s.ld_imm(R6, 0);
    s.st_f16(R4, R6, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.st_f16(R4, R6, G_LAMP_CNT_SUB.from_base(G_LAMP_TICK_SUB));
    s.st_f16(R4, R6, G_LAMP_CNT_TPU.from_base(G_LAMP_TICK_SUB));
    s.st_f16(R4, R6, G_LAMP_CNT_IR.from_base(G_LAMP_TICK_SUB));
    s.ld_uh_d(R5, R4, 4);
    s.and_i(R5, 0xFFFFFF00_u32 as i32);
    s.st_h_d(R4, R5, 4);
    s.st_b_d(R4, R6, 1);
    s.st_f8(R4, R6, G_ERR_PENDING.from_base(G_LAMP_TICK_SUB));
    s.st_f8(R4, R6, G_LAST_ERR_CODE.from_base(G_LAMP_TICK_SUB));
    s.popn(R3);
    s.ret();
}

/// Initialize and verify EEPROM counter/config slots `0x1C..0x30` (plus `0x2A`
/// when EuP strap and enable are set) with `R6`, clear IRAM lamp/error counters,
/// and (in the trailing unlabelled routine) program all 32 slots from
/// `EEPROM_FACTORY_USB_DESC` (setting `G_SYS_STATUS` bit 7 on any verify mismatch).
///
/// `0x020061D6..0x020063E0` (522 bytes)
fn eeprom_bulk_init(s: &mut Section) {
    let slot_1c_ok = s.local();
    let slot_1e_ok = s.local();
    let slot_20_ok = s.local();
    let slot_22_ok = s.local();
    let slot_24_ok = s.local();
    let slot_26_ok = s.local();
    let slot_28_ok = s.local();
    let slot_2e_ok = s.local();
    let slot_30_ok = s.local();
    let exit = s.local();
    let factory_desc_loop = s.local();
    let factory_verify_ok = s.local();
    s.label(sym::EEPROM_BULK_INIT);
    s.pushn(R1);
    s.mov(R0, R6);
    s.ld_imm(R6, 0x1C);
    s.call_dw(2, sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.call_d(sym::EEPROM_READ32, |s| s.ld_imm(R6, 0x1C));
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_1c_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_1c_ok);
    s.ld_imm(R6, 0x1E);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.call_dw(2, sym::EEPROM_READ32, |s| s.ld_imm(R6, 0x1E));
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_1e_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_1e_ok);
    s.ld_imm(R6, 0x20);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x20);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_20_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_20_ok);
    s.ld_imm(R6, 0x22);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x22);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_22_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_22_ok);
    s.ld_imm(R6, 0x24);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x24);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_24_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_24_ok);
    s.ld_imm(R6, 0x26);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x26);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_26_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_26_ok);
    s.ld_imm(R6, 0x28);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x28);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_28_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_28_ok);
    s.ld_imm(R6, 0x2E);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x2E);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_2e_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_2e_ok);
    s.ld_imm(R6, 0x30);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x30);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, slot_30_ok);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(slot_30_ok);
    s.ld_addr(R5, G_LAMP_TICK_SUB);
    s.ld_imm(R6, 0);
    s.st_f16(R5, R6, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.st_f16(R5, R6, G_LAMP_CNT_SUB.from_base(G_LAMP_TICK_SUB));
    s.st_f16(R5, R6, G_LAMP_CNT_TPU.from_base(G_LAMP_TICK_SUB));
    s.st_f16(R5, R6, G_LAMP_CNT_IR.from_base(G_LAMP_TICK_SUB));
    s.ld_uh_d(R4, R5, 4);
    s.and_i(R4, 0xFFFFFF00_u32 as i32);
    s.st_h_d(R5, R4, 4);
    s.st_b_d(R5, R6, 1);
    s.st_f8(R5, R6, G_ERR_PENDING.from_base(G_LAMP_TICK_SUB));
    s.st_f8(R5, R6, G_LAST_ERR_CODE.from_base(G_LAMP_TICK_SUB));
    s.call(sym::EUP_SLEEP_GET_STRAP_FLAG);
    s.call_d(sym::EUP_SLEEP_GET_ENABLE_FLAG, |s| s.ext_ub(R1, R4));
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, exit, |s| s.ext_ub(R4, R4));
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, exit);
    s.ld_imm(R6, 0x2A);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_imm(R6, 0x2A);
    s.call(sym::EEPROM_READ32);
    s.cmp(R4, R0);
    s.br(Cond::Eq, exit);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.bind(exit);
    s.popn(R1);
    s.ret();
    s.pushn(R3);
    s.ld_imm(R0, 0);
    s.ld_addr(R3, G_SYS_STATUS);
    s.mov(R5, R0);
    s.bind(factory_desc_loop);
    s.sll_i(R5, 2);
    s.ld_sym(R4, sym::EEPROM_FACTORY_USB_DESC, 0);
    s.add(R5, R4);
    s.ld_ub_d(R1, R5, 2);
    s.sll_i(R1, 24);
    s.ld_ub_d(R4, R5, 3);
    s.sll_i(R4, 16);
    s.or(R1, R4);
    s.ld_ub(R4, R5);
    s.sll_i(R4, 8);
    s.or(R1, R4);
    s.ld_ub_d(R4, R5, 1);
    s.or(R1, R4);
    s.mov(R2, R0);
    s.sll_i(R2, 1);
    s.ext_ub(R2, R2);
    s.mov(R6, R2);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R1));
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.call_d(sym::EEPROM_READ32, |s| s.mov(R6, R2));
    s.cmp(R4, R1);
    s.br_d(Cond::Eq, factory_verify_ok, |s| s.mov(R4, R0));
    s.bset(R3, 0, 7);
    s.mov(R4, R0);
    s.bind(factory_verify_ok);
    s.add_i(R4, 1);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 31);
    s.br_d(Cond::Ule, factory_desc_loop, |s| s.mov(R5, R0));
    s.popn(R3);
    s.ret();
}
