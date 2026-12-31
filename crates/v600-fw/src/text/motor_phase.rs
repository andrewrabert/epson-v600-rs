//! Stepper hold bits, bipolar DAC phase alignment, motor selection & TPU optical home debounce.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::Cond;

use crate::regs::*;
use crate::sym;

/// Emit stepper hold-bit, phase-alignment, motor-select, and TPU home debounce routines.
pub fn emit_motor_phase(s: &mut Section) {
    motor_set_hold_bits(s);
    motor_align_phase(s);
    motor_compute_phase_align_steps(s);
    motor_select_and_enable(s);
    tpu_home_debounce_arm(s);
    tpu_home_irq_wait_settle(s);
    tpu_home_sensor_active(s);
    tpu_home_debounce(s);
}

/// Set stepper hold mask `0x78F2` across four `ASIC_MOT_PHASE_T_10` slots, followed
/// by an unlabelled helper (`R6 == 1` clears bit 12, else sets bit 12) that updates
/// `G_MOTOR_HOLD_BITS` and all 64 phase-table entries at `ASIC_MOT_ACCEL + 0x80`.
///
/// `0x020074BE..0x02007564` (166 bytes)
fn motor_set_hold_bits(s: &mut Section) {
    let clr_hold_bit_loop = s.local();
    let set_hold_bit_mode = s.local();
    let set_hold_bit_loop = s.local();
    let exit = s.local();
    s.label(sym::MOTOR_SET_HOLD_BITS);
    s.load_u16_via(R4, R5, ASIC_MOT_PHASE_T_10);
    s.or_i(R4, 0x78F2);
    s.st_h(R5, R4);
    s.add_i(R5, 0x20);
    s.ld_uh(R4, R5);
    s.or_i(R4, 0x78F2);
    s.st_h(R5, R4);
    s.add_i(R5, 0x20);
    s.ld_uh(R4, R5);
    s.or_i(R4, 0x78F2);
    s.st_h(R5, R4);
    s.add_i(R5, 0x20);
    s.ld_uh(R4, R5);
    s.or_i(R4, 0x78F2);
    s.st_h(R5, R4);
    s.ret();
    s.ext_ub(R6, R6);
    s.cmp_i(R6, 1);
    s.br_d(Cond::Ne, set_hold_bit_mode, |s| s.ld_i8(R5, 0xFF));
    s.ld_imm(R5, 0xFFFFEFFF);
    s.store_u16(R4, G_MOTOR_HOLD_BITS, R5);
    s.ld_imm(R7, 0);
    s.ld_addr(R12, ASIC_MOT_ACCEL);
    s.ld_imm(R11, 0x80);
    s.mov(R9, R4);
    s.ld_imm(R8, 0x3F);
    s.mov(R5, R7);
    s.bind(clr_hold_bit_loop);
    s.sll_i(R5, 1);
    s.add(R5, R12);
    s.add(R5, R11);
    s.ld_uh(R4, R5);
    s.ld_uh(R6, R9);
    s.and(R4, R6);
    s.st_h(R5, R4);
    s.mov(R4, R7);
    s.add_i(R4, 1);
    s.ext_ub(R7, R4);
    s.cmp(R7, R8);
    s.br_d(Cond::Ule, clr_hold_bit_loop, |s| s.mov(R5, R7));
    s.jp(exit);
    s.bind(set_hold_bit_mode);
    s.store_u16(R4, G_MOTOR_HOLD_BITS, R5);
    s.ld_imm(R7, 0);
    s.ld_addr(R11, ASIC_MOT_ACCEL);
    s.ld_imm(R9, 0x80);
    s.ld_imm(R8, 0x1000);
    s.ld_imm(R6, 0x3F);
    s.mov(R4, R7);
    s.bind(set_hold_bit_loop);
    s.sll_i(R4, 1);
    s.add(R4, R11);
    s.add(R4, R9);
    s.ld_uh(R5, R4);
    s.or(R5, R8);
    s.st_h(R4, R5);
    s.mov(R4, R7);
    s.add_i(R4, 1);
    s.ext_ub(R7, R4);
    s.cmp(R7, R6);
    s.br_d(Cond::Ule, set_hold_bit_loop, |s| s.mov(R4, R7));
    s.bind(exit);
    s.ret();
}

/// Rotate the 64-entry bipolar DAC phase table (`ASIC_MOT_ACCEL + 0x80`) from
/// `MOTOR_PHASE_Q0..Q3` to align `ASIC_MOT_PHASE_I` with the quadrant matching
/// `R6 & 0x8100` (defaulting to quadrant 0).
///
/// `0x02007564..0x0200760E` (170 bytes)
fn motor_align_phase(s: &mut Section) {
    let init_idx = s.local();
    let start_table_copy = s.local();
    let copy_phase_loop = s.local();
    s.label(sym::MOTOR_ALIGN_PHASE);
    s.load_u8(R4, ASIC_MOT_PHASE_I);
    s.ext_ub(R12, R4);
    s.and_i(R6, 0x8100);
    s.ld_sym(R4, sym::MOTOR_PHASE_Q0, 0);
    s.ld_uh_d(R4, R4, 0x10);
    s.and_i(R4, 0x8100);
    s.cmp(R6, R4);
    s.br_d(Cond::Eq, init_idx, |s| s.ld_imm(R8, 8));
    s.ld_sym(R4, sym::MOTOR_PHASE_Q1, 0);
    s.ld_uh(R4, R4);
    s.and_i(R4, 0x8100);
    s.cmp(R6, R4);
    s.br_d(Cond::Eq, init_idx, |s| s.ld_imm(R8, 0x18));
    s.ld_sym(R4, sym::MOTOR_PHASE_Q2, 0);
    s.ld_uh(R4, R4);
    s.and_i(R4, 0x8100);
    s.ld_imm(R8, 0x28);
    s.cmp(R6, R4);
    s.br_d(Cond::Eq, start_table_copy, |s| s.ld_imm(R7, 0));
    s.ld_sym(R4, sym::MOTOR_PHASE_Q3, 0);
    s.ld_uh(R4, R4);
    s.and_i(R4, 0x8100);
    s.ld_imm(R8, 0x38);
    s.cmp(R6, R4);
    s.br(Cond::Eq, start_table_copy);
    s.ld_imm(R8, 8);
    s.bind(init_idx);
    s.ld_imm(R7, 0);
    s.bind(start_table_copy);
    s.ld_addr(R11, ASIC_MOT_ACCEL);
    s.ld_imm(R9, 0x3F);
    s.mov(R6, R12);
    s.bind(copy_phase_loop);
    s.add(R6, R7);
    s.mov(R4, R6);
    s.and_i8(R4, !0x3F);
    s.sub(R6, R4);
    s.sll_i(R6, 1);
    s.add(R6, R11);
    s.add_i(R6, 0x80);
    s.mov(R4, R8);
    s.add(R4, R7);
    s.mov(R5, R4);
    s.and_i8(R5, !0x3F);
    s.sub(R4, R5);
    s.sll_i(R4, 1);
    s.ld_sym(R5, sym::MOTOR_PHASE_Q0, 0);
    s.add(R4, R5);
    s.ld_uh(R4, R4);
    s.or_i(R4, 2);
    s.st_h(R6, R4);
    s.mov(R4, R7);
    s.add_i(R4, 1);
    s.ext_ub(R7, R4);
    s.cmp(R7, R9);
    s.br_d(Cond::Ule, copy_phase_loop, |s| s.mov(R6, R12));
    s.ret();
}

/// Match `R6 & 0x8100` against `MOTOR_PHASE_Q0..Q3` (selecting quadrant offset
/// `0x08`/`0x18`/`0x28`/`0x38`) and write 64 rotated phase words from `MOTOR_PHASE_Q0`
/// into `ASIC_MOT_ACCEL + 0x80` relative to `ASIC_MOT_PHASE_I`.
///
/// `0x0200760E..0x020076C8` (186 bytes)
fn motor_compute_phase_align_steps(s: &mut Section) {
    let chk_quadrant_1 = s.local();
    let chk_quadrant_2 = s.local();
    let chk_quadrant_3 = s.local();
    let init_idx = s.local();
    let start_table_copy = s.local();
    let copy_phase_loop = s.local();
    let wrap_src_idx = s.local();
    s.label(sym::MOTOR_COMPUTE_PHASE_ALIGN_STEPS);
    s.load_u8(R4, ASIC_MOT_PHASE_I);
    s.ext_ub(R11, R4);
    s.and_i(R6, 0x8100);
    s.ld_sym(R4, sym::MOTOR_PHASE_Q0, 0);
    s.ld_uh_d(R4, R4, 0x10);
    s.and_i(R4, 0x8100);
    s.cmp(R6, R4);
    s.br(Cond::Ne, chk_quadrant_1);
    s.jp_d(init_idx, |s| s.ld_imm(R12, 8));
    s.bind(chk_quadrant_1);
    s.ld_sym(R4, sym::MOTOR_PHASE_Q1, 0);
    s.ld_uh(R4, R4);
    s.and_i(R4, 0x8100);
    s.cmp(R6, R4);
    s.br(Cond::Ne, chk_quadrant_2);
    s.jp_d(init_idx, |s| s.ld_imm(R12, 0x18));
    s.bind(chk_quadrant_2);
    s.ld_sym(R4, sym::MOTOR_PHASE_Q2, 0);
    s.ld_uh(R4, R4);
    s.and_i(R4, 0x8100);
    s.cmp(R6, R4);
    s.br(Cond::Ne, chk_quadrant_3);
    s.ld_imm(R12, 0x28);
    s.jp_d(start_table_copy, |s| s.ld_imm(R6, 0));
    s.bind(chk_quadrant_3);
    s.ld_sym(R4, sym::MOTOR_PHASE_Q3, 0);
    s.ld_uh(R4, R4);
    s.and_i(R4, 0x8100);
    s.cmp(R6, R4);
    s.br_d(Cond::Ne, start_table_copy, |s| s.ld_imm(R6, 0));
    s.ld_imm(R12, 0x38);
    s.bind(init_idx);
    s.ld_imm(R6, 0);
    s.bind(start_table_copy);
    s.ld_addr(R9, ASIC_MOT_ACCEL);
    s.ld_imm(R8, 0x3F);
    s.mov(R4, R11);
    s.bind(copy_phase_loop);
    s.add(R4, R6);
    s.mov(R5, R4);
    s.and_i8(R5, !0x3F);
    s.sub(R4, R5);
    s.sll_i(R4, 1);
    s.add(R4, R9);
    s.mov(R7, R4);
    s.add_i(R7, 0x80);
    s.mov(R5, R12);
    s.add(R5, R6);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Ge, wrap_src_idx, |s| s.mov(R4, R5));
    s.add(R4, R8);
    s.bind(wrap_src_idx);
    s.and_i8(R4, !0x3F);
    s.sub(R5, R4);
    s.mov(R4, R5);
    s.sll_i(R4, 1);
    s.ld_sym(R5, sym::MOTOR_PHASE_Q0, 0);
    s.add(R4, R5);
    s.ld_uh(R4, R4);
    s.or_i(R4, 2);
    s.st_h(R7, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp(R6, R8);
    s.br_d(Cond::Ule, copy_phase_loop, |s| s.mov(R4, R11));
    s.ret();
}

/// Select and enable active stepper motor (`R6`: `0` = FBF, `2` = TPU, `3` = dual;
/// no-op unless `G_OPT_STATUS & 7 == 1`), saving/restoring phase state in
/// `G_MOTOR_HOLD_STATE`, updating `G_MOTOR_SEL` & `ASIC_MOT_SEL_REG`, and realigning
/// phases; followed by an unlabelled TPU motor phase-init routine.
///
/// `0x020076C8..0x02007966` (670 bytes)
fn motor_select_and_enable(s: &mut Section) {
    let sel_tpu_chk_from_fbf = s.local();
    let sel_tpu_apply = s.local();
    let sel_tpu_enable_bit2 = s.local();
    let sel_tpu_chk_delay = s.local();
    let chk_sel_dual = s.local();
    let sel_dual_chk_from_fbf = s.local();
    let sel_dual_apply = s.local();
    let settle_delay = s.local();
    let chk_sel_fbf = s.local();
    let sel_fbf_chk_from_dual = s.local();
    let sel_fbf_apply = s.local();
    let sel_fbf_set_bit1 = s.local();
    let exit = s.local();
    s.label(sym::MOTOR_SELECT_AND_ENABLE);
    s.ext_ub(R6, R6);
    s.load_u8(R4, ASIC_MOT_PHASE_I);
    s.ext_ub(R8, R4);
    s.load_u8(R4, G_OPT_STATUS);
    s.and_i(R4, 7);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, exit);
    s.load_u8_via(R5, R7, G_MOTOR_SEL);
    s.and_i(R5, 3);
    s.sll_i(R5, 2);
    s.ld_ub(R4, R7);
    s.and_i8(R4, !0x0C);
    s.or(R4, R5);
    s.st_b(R7, R4);
    s.cmp_i(R6, 2);
    s.br_d(Cond::Ne, chk_sel_dual, |s| s.cmp_i(R6, 3));
    s.ld_ub(R4, R7);
    s.and_i(R4, 3);
    s.cmp_i(R4, 2);
    s.br(Cond::Eq, exit);
    s.ld_ub(R4, R7);
    s.and_i(R4, 3);
    s.cmp_i(R4, 3);
    s.br_d(Cond::Ne, sel_tpu_chk_from_fbf, |s| s.mov(R4, R8));
    s.store_u8(R6, G_MOTOR_HOLD_STATE.lo_byte(), R8);
    s.st_b_d(R6, R8, 1);
    s.sll_i(R4, 1);
    s.add_addr(R4, ASIC_MOT_ACCEL);
    s.ld_uh_d(R5, R4, 0x80);
    s.st_h_d(R6, R5, 8);
    s.ld_uh_d(R4, R4, 0x80);
    s.st_h_d(R6, R4, 10);
    s.jp(sel_tpu_apply);
    s.bind(sel_tpu_chk_from_fbf);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, sel_tpu_apply, |s| s.mov(R5, R8));
    s.store_u8(R4, G_MOTOR_HOLD_STATE.lo_byte(), R8);
    s.sll_i(R5, 1);
    s.add_addr(R5, ASIC_MOT_ACCEL);
    s.ld_uh_d(R5, R5, 0x80);
    s.st_h_d(R4, R5, 8);
    s.bind(sel_tpu_apply);
    s.load_u8_via(R4, R6, G_MOTOR_SEL);
    s.and_i8(R4, !0x03);
    s.or_i(R4, 2);
    s.st_b(R6, R4);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bclr(R5, 0, 1);
    s.ld_ub(R4, R6);
    s.and_i(R4, 12);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, sel_tpu_enable_bit2);
    s.ld_addr(R4, G_MOTOR_HOLD_STATE);
    s.ld_uh_d(R6, R4, 10);
    s.call(sym::MOTOR_COMPUTE_PHASE_ALIGN_STEPS);
    s.bind(sel_tpu_enable_bit2);
    s.load_u8_via(R4, R5, ASIC_MOT_SEL_REG);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, sel_tpu_chk_delay);
    s.bset(R5, 0, 2);
    s.bind(sel_tpu_chk_delay);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 12);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.jp(settle_delay);
    s.bind(chk_sel_dual);
    s.br_d(Cond::Ne, chk_sel_fbf, |s| s.cmp_i(R6, 0));
    s.load_u8_via(R4, R5, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 3);
    s.br(Cond::Eq, exit);
    s.ld_ub(R4, R5);
    s.and_i(R4, 3);
    s.cmp_i(R4, 2);
    s.br_d(Cond::Ne, sel_dual_chk_from_fbf, |s| s.mov(R4, R8));
    s.ld_addr(R5, G_MOTOR_HOLD_STATE);
    s.st_b_d(R5, R8, 1);
    s.sll_i(R4, 1);
    s.add_addr(R4, ASIC_MOT_ACCEL);
    s.ld_uh_d(R4, R4, 0x80);
    s.st_h_d(R5, R4, 10);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bset(R5, 0, 1);
    s.jp(sel_dual_apply);
    s.bind(sel_dual_chk_from_fbf);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, sel_dual_apply, |s| s.mov(R5, R8));
    s.store_u8(R4, G_MOTOR_HOLD_STATE.lo_byte(), R8);
    s.sll_i(R5, 1);
    s.add_addr(R5, ASIC_MOT_ACCEL);
    s.ld_uh_d(R5, R5, 0x80);
    s.st_h_d(R4, R5, 8);
    s.bind(sel_dual_apply);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bset(R5, 0, 2);
    s.load_u8_via(R4, R5, G_MOTOR_SEL);
    s.or_i(R4, 3);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and_i(R4, 12);
    s.cmp_i(R4, 8);
    s.br(Cond::Ne, exit);
    s.ld_addr(R4, G_MOTOR_HOLD_STATE);
    s.ld_uh_d(R6, R4, 8);
    s.call(sym::MOTOR_ALIGN_PHASE);
    s.bind(settle_delay);
    s.ld_imm(R6, 0x9C4);
    s.call(sym::HW_DELAY_TIMER);
    s.jp(exit);
    s.bind(chk_sel_fbf);
    s.br(Cond::Ne, exit);
    s.load_u8_via(R4, R5, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, exit);
    s.ld_ub(R4, R5);
    s.and_i(R4, 3);
    s.cmp_i(R4, 2);
    s.br_d(Cond::Ne, sel_fbf_chk_from_dual, |s| s.mov(R5, R8));
    s.ld_addr(R4, G_MOTOR_HOLD_STATE);
    s.st_b_d(R4, R8, 1);
    s.sll_i(R5, 1);
    s.add_addr(R5, ASIC_MOT_ACCEL);
    s.ld_uh_d(R5, R5, 0x80);
    s.st_h_d(R4, R5, 10);
    s.jp(sel_fbf_apply);
    s.bind(sel_fbf_chk_from_dual);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 3);
    s.br_d(Cond::Ne, sel_fbf_apply, |s| s.mov(R4, R8));
    s.store_u8(R6, G_MOTOR_HOLD_STATE.lo_byte(), R8);
    s.st_b_d(R6, R8, 1);
    s.sll_i(R4, 1);
    s.add_addr(R4, ASIC_MOT_ACCEL);
    s.ld_uh_d(R5, R4, 0x80);
    s.st_h_d(R6, R5, 8);
    s.ld_uh_d(R4, R4, 0x80);
    s.st_h_d(R6, R4, 10);
    s.bind(sel_fbf_apply);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bclr(R5, 0, 2);
    s.load_u8_via(R4, R5, G_MOTOR_SEL);
    s.and_i8(R4, !0x03);
    s.st_b(R5, R4);
    s.ld_ub(R4, R5);
    s.and_i(R4, 12);
    s.cmp_i(R4, 8);
    s.br(Cond::Ne, sel_fbf_set_bit1);
    s.ld_addr(R4, G_MOTOR_HOLD_STATE);
    s.ld_uh_d(R6, R4, 8);
    s.call(sym::MOTOR_ALIGN_PHASE);
    s.ld_imm(R6, 0x9C4);
    s.call(sym::HW_DELAY_TIMER);
    s.bind(sel_fbf_set_bit1);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bset(R5, 0, 1);
    s.bind(exit);
    s.ret();
    s.pushn(R3);
    s.ld_addr(R3, G_MOTOR_HOLD_STATE);
    s.ld_addr(R1, ASIC_MOT_ACCEL);
    s.load_u8(R4, ASIC_MOT_PHASE_I);
    s.st_b(R3, R4);
    s.ext_ub(R4, R4);
    s.sll_i(R4, 1);
    s.add(R4, R1);
    s.ld_uh_d(R4, R4, 0x80);
    s.st_h_d(R3, R4, 8);
    s.ld_imm(R4, 8);
    s.st_b_d(R3, R4, 1);
    s.mov(R0, R1);
    s.add_i(R0, 0x10);
    s.ld_uh_d(R4, R0, 0x80);
    s.st_h_d(R3, R4, 10);
    s.load_u8_via(R4, R5, G_MOTOR_SEL);
    s.and_i8(R4, !0x03);
    s.or_i(R4, 2);
    s.st_b(R5, R4);
    s.ld_uh_d(R6, R3, 10);
    s.call(sym::MOTOR_COMPUTE_PHASE_ALIGN_STEPS);
    s.ld_imm(R4, 0x1FF);
    s.st_h(R1, R4);
    s.ld_imm(R4, 0xFF);
    s.st_h_d(R1, R4, 2);
    s.ld_imm(R2, 0);
    s.st_w_d(R1, R2, 4);
    s.st_h_d(R1, R2, 8);
    s.ld_imm(R4, 0x10000);
    s.st_w(R0, R4);
    s.st_h_d(R1, R2, 0x14);
    s.store_u32(R4, ASIC_MOT_LINES, R2);
    s.ld_ub_d(R4, R3, 1);
    s.sll_i(R4, 1);
    s.add(R4, R1);
    s.ld_uh_d(R5, R4, 0x80);
    s.store_u16(R4, ASIC_MOT_DRIVE, R5);
    s.ld_imm(R6, 0x2710);
    s.call(sym::HW_DELAY_TIMER);
    s.store_u16(R4, ASIC_MOT_CTRL, R2);
    s.popn(R3);
    s.ret();
}

/// Clear pending TPU home IRQ (`ASIC_IRQ_ST3` bit 3) and enable TPU home IRQ bits
/// `6..7` in `ASIC_IRQ_EN4`.
///
/// `0x02007966..0x0200797E` (24 bytes)
fn tpu_home_debounce_arm(s: &mut Section) {
    s.label(sym::TPU_HOME_DEBOUNCE_ARM);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.bclr_f(R4, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0), 3);
    s.ld_f8(R5, R4, ASIC_IRQ_EN4.from_base(ASIC_IRQ_EN0));
    s.or_i8(R5, 0xC0);
    s.st_f8(R4, R5, ASIC_IRQ_EN4.from_base(ASIC_IRQ_EN0));
    s.ret();
}

/// Clear and mask the TPU home IRQ (`ASIC_IRQ_ST3` bit 3, `ASIC_IRQ_EN4` bits `6..7`)
/// and delay `0x57E4` ticks via `HW_DELAY_TIMER` for carriage settle.
///
/// `0x0200797E..0x020079B2` (52 bytes)
fn tpu_home_irq_wait_settle(s: &mut Section) {
    s.label(sym::TPU_HOME_IRQ_WAIT_SETTLE);
    s.pushn(R1);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.bclr_f(R5, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0), 3);
    s.ld_f8(R4, R5, ASIC_IRQ_EN4.from_base(ASIC_IRQ_EN0));
    s.and_i(R4, 63);
    s.st_f8(R5, R4, ASIC_IRQ_EN4.from_base(ASIC_IRQ_EN0));
    s.ld_sym(R1, sym::HW_DELAY_TIMER, 0);
    s.ld_imm(R6, 0x2710);
    s.call_reg(R1);
    s.ld_imm(R6, 0x2710);
    s.call_reg(R1);
    s.ld_imm(R6, 0x9C4);
    s.call_reg(R1);
    s.popn(R1);
    s.ret();
}

/// Read the TPU optical home sensor (`ASIC_TPU_HOME` bit 3) and return `R4 = 1`
/// if active or `0` otherwise.
///
/// `0x020079B2..0x020079C8` (22 bytes)
fn tpu_home_sensor_active(s: &mut Section) {
    s.label(sym::TPU_HOME_SENSOR_ACTIVE);
    s.load_u8(R4, ASIC_TPU_HOME);
    s.and_i(R4, 8);
    s.not(R5, R4);
    s.add_i(R5, 1);
    s.or(R5, R4);
    s.srl_i(R5, 31);
    s.mov(R4, R5);
    s.ret();
}

/// Debounce the TPU optical home sensor (`ASIC_TPU_HOME` bit 3 -> `G_TPU_HOME_DEB`);
/// stops the motor (`ASIC_MOT_CTRL` bit 0) and clears `G_SYS_STATUS` bit 6 at `0xEB` hits.
///
/// `0x020079C8..0x020079FC` (52 bytes)
fn tpu_home_debounce(s: &mut Section) {
    let chk_deb_threshold = s.local();
    let exit = s.local();
    s.label(sym::TPU_HOME_DEBOUNCE);
    s.load_u8(R4, ASIC_TPU_HOME);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, chk_deb_threshold);
    s.load_u16_via(R4, R5, G_TPU_HOME_DEB);
    s.add_i(R4, 1);
    s.st_h(R5, R4);
    s.bind(chk_deb_threshold);
    s.load_u16(R4, G_TPU_HOME_DEB);
    s.cmp_i(R4, 0xEB);
    s.br(Cond::Ne, exit);
    s.ld_addr(R5, ASIC_MOT_CTRL);
    s.bclr(R5, 0, 0);
    s.clr_bit(R5, sys_status::BUSY);
    s.bind(exit);
    s.ret();
}
