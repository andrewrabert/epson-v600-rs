//! Boot home-mark centroid scan, fast-shading preset calibration & AFE register wrappers.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Emit boot home-mark centroid scan, fast-shading calibration, preset slots, and AFE register wrappers.
pub fn emit_cal_boot(s: &mut Section) {
    cal_home_mark_and_ref(s);
    fw_home_mark_scan(s);
    fw_home_mark_init_gamma(s);
    fw_home_mark_centroid(s);
    cal_check_fbf_lamps(s);
    cal_fast_shading(s);
    cal_preset_slot(s);
    cal_fast_white_capture(s);
    cal_fast_white_avg(s);
    cal_fast_dark_capture(s);
    cal_fast_dark_avg(s);
    cal_fast_pack_shading(s);
    cal_fast_compute_xstart(s);
    cal_verify_fast_green(s);
    cpu_spin_delay(s);
    afe_write_param_idx(s);
    afe_read_param_idx(s);
    afe_reg_read16(s);
    afe_reg_write16(s);
    afe_reg_write16_wrap(s);
    afe_reg_read16_wrap(s);
    afe_reg_write32(s);
    afe_reg_read32(s);
}

/// Boot FBF lamp self-test, factory lamp reference calibration, and home-mark centroid scan (no args).
///
/// Clears `G_SCAN_FLAGS` bit 3 and runs `CAL_CHECK_FBF_LAMPS`; if `G_ERR_FLAGS` bit 4 is clear,
/// runs `CAL_FACTORY_LAMP_REF(3, 0x10E0)`, configures FBF motor (`0x314` steps, `0x164` lead),
/// sets CCD mode 3 / period `0x10E0`, runs `FW_HOME_MARK_SCAN`, and sets `G_SCAN_FLAGS` bit 3.
///
/// `0x020079FC..0x02007A68` (108 bytes)
fn cal_home_mark_and_ref(s: &mut Section) {
    let exit = s.local();
    s.label(sym::CAL_HOME_MARK_AND_REF);
    s.pushn(R1);
    s.clr_bit(R1, scan_flags::CAL_READY);
    s.call(sym::CAL_CHECK_FBF_LAMPS);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R0, R4);
    s.and_i(R0, 16);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, exit);
    s.ld_imm(R7, 0x10E0);
    s.call_d(sym::CAL_FACTORY_LAMP_REF, |s| s.ld_imm(R6, 3));
    s.ld_addr(R5, ASIC_MOT_ACCEL);
    s.ld_imm(R4, 0x314);
    s.st_w_d(R5, R4, 4);
    s.ld_imm(R4, 0x164);
    s.st_h_d(R5, R4, 8);
    s.st_h(R5, R0);
    s.st_h_d(R5, R0, 2);
    s.st_h_d(R5, R0, 0x14);
    s.ld_imm(R5, 8);
    s.store_u8(R4, G_MOT_FLAGS_SAVE, R5);
    s.ld_imm(R6, 3);
    s.call_d(sym::HW_SET_CCD_MODE_AND_TRIM, |s| s.ld_imm(R7, 1));
    s.ld_imm(R6, 0x10E0);
    s.mov(R7, R0);
    s.call_d(sym::HW_SET_LINE_PERIOD, |s| s.ld_imm(R8, 3));
    s.call(sym::CAL_RESET_SHADING_REGS);
    s.call(sym::FW_HOME_MARK_SCAN);
    s.bset(R1, 0, 3);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Scan a 128x216 8-bit strip over the FBF home fiducial mark, find its centroid, and re-home FBF (no args).
///
/// Initializes identity green gamma (`FW_HOME_MARK_INIT_GAMMA`), captures into SDRAM `0x11000`,
/// stops AFE (`HW_AFE_STOP_AND_STANDBY(1)`), calls `FW_HOME_MARK_CENTROID`, and calls `MOTOR_HOME_FBF(1, 1)`.
///
/// `0x02007A68..0x02007B9E` (310 bytes)
fn fw_home_mark_scan(s: &mut Section) {
    let wait_lines_done = s.local();
    s.label(sym::FW_HOME_MARK_SCAN);
    s.pushn(R2);
    s.ld_imm(R5, 0x420);
    s.ld_imm(R4, 0x134);
    s.st_h_d(R5, R4, 4);
    s.ld_imm(R4, 0x80);
    s.st_h_d(R5, R4, 6);
    s.ld_imm(R4, 0xD8);
    s.st_h_d(R5, R4, 10);
    s.ld_imm(R4, 1);
    s.st_b_d(R5, R4, 1);
    s.ld_imm(R6, 8);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.call(sym::FW_HOME_MARK_INIT_GAMMA);
    s.call(sym::BUSY_POLL_AND_SERVICE_USB_CMD);
    s.call(sym::HW_AFE_WAKE_DELAY);
    s.ld_i8(R5, 0x80);
    s.store_u8(R4, ASIC_GAMMA_CTRL, R5);
    s.ld_imm(R5, 0x11000);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.ld_imm(R6, 0x87);
    s.store_u16(R4, SDRAM_RAMP_BASE.half_at(0), R6);
    s.store_u32(R4, ASIC_BUF_WR, R5);
    s.st_w_d(R4, R5, 0x10);
    s.add_i(R4, 0xC0);
    s.st_w(R4, R5);
    s.ld_imm(R5, 0x1FFBFE);
    s.add_i(R4, 0x10);
    s.st_w(R4, R5);
    s.clr_bit(R5, asic_bit::BUF_EN);
    s.bset(R5, 0, 0);
    s.add_i(R5, 0x100);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 7);
    s.set_bit(R5, sys_status::BUSY);
    s.set_bit(R5, asic_bit::SCAN_GO);
    s.ld_addr(R2, ASIC_MOT_ACCEL);
    s.add_i(R5, 0x150);
    s.bset(R5, 0, 1);
    s.sub_i(R5, 0x1F);
    s.bclr(R5, 0, 3);
    s.load_u8_via(R1, R4, ASIC_MOT_PHASE_I);
    s.ext_ub(R1, R1);
    s.mov(R4, R1);
    s.sll_i(R4, 1);
    s.add(R4, R2);
    s.ld_uh_d(R6, R4, 0x80);
    s.call_d(sym::MOTOR_ALIGN_PHASE, |s| s.ext_uh(R6, R6));
    s.and_i(R1, 63);
    s.sll_i(R1, 1);
    s.add(R1, R2);
    s.ld_uh_d(R4, R1, 0x80);
    s.or_i(R4, 2);
    s.store_u16(R5, ASIC_MOT_DRIVE, R4);
    s.ld_imm(R5, 0x124);
    s.store_u16(R4, ASIC_MOT_CTRL, R5);
    s.ld_sym(R6, sym::MOTOR_TIMER1_STAGE1, 0);
    s.ld_imm(R7, 0x2710);
    s.call(sym::HW_ARM_TIMER1);
    s.ld_addr(R5, ASIC_MOT_LINES);
    s.bind(wait_lines_done);
    s.ld_w(R4, R5);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_lines_done);
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.clr_bit(R5, asic_bit::MOT_SYNC_SCAN);
    s.sub_i(R5, 0x150);
    s.bclr(R5, 0, 0);
    s.add_i(R5, 0x131);
    s.bclr(R5, 0, 3);
    s.call_d(sym::HW_AFE_STOP_AND_STANDBY, |s| s.ld_imm(R6, 1));
    s.ld_sym(R1, sym::BUSY_POLL_AND_SERVICE_USB_CMD, 0);
    s.call_reg(R1);
    s.call(sym::FW_HOME_MARK_CENTROID);
    s.call_reg(R1);
    s.ld_imm(R6, 1);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R6));
    s.popn(R2);
    s.ret();
}

/// Load bank-0 default gamma and an identity 0..=255 green user LUT (`SDRAM_UGAMMA_G`) into bank 1 (no args).
///
/// `0x02007B9E..0x02007BD6` (56 bytes)
fn fw_home_mark_init_gamma(s: &mut Section) {
    let fill_identity_lut = s.local();
    s.label(sym::FW_HOME_MARK_INIT_GAMMA);
    s.pushn(R1);
    s.ld_imm(R1, 0);
    s.ld_imm(R4, 0x5FC);
    s.st_b_d(R4, R1, 1);
    s.call_d(sym::GAMMA_BUILD_BANK0, |s| s.ld_imm(R6, 1));
    s.ld_addr(R6, SDRAM_UGAMMA_G);
    s.ld_imm(R5, 0xFF);
    s.mov(R4, R6);
    s.bind(fill_identity_lut);
    s.add(R4, R1);
    s.st_b(R4, R1);
    s.mov(R4, R1);
    s.add_i(R4, 1);
    s.ext_uh(R1, R4);
    s.cmp(R1, R5);
    s.br_d(Cond::Ule, fill_identity_lut, |s| s.mov(R4, R6));
    s.call_d(sym::GAMMA_BUILD_BANK1, |s| s.ld_imm(R6, 1));
    s.popn(R1);
    s.ret();
}

/// Locate the FBF home fiducial mark centroid from the 128x216 green channel at `0x0201_1001` (no args).
///
/// Builds a 26-bin histogram (`pixel / 10`) to compute threshold `G_FBF_CAL_THRESH`, binarizes into
/// `SDRAM_HM_BIN_CAL`, detects dark runs (`19..=51` px wide across `>18` rows), computes X/Y offsets
/// (`G_FBF_HOME_OFF`, `G_FBF_HOME_MARK_A..C`), adjusts `G_HOME_OFF_STEP`/`ASIC_MOT_HOME_OF`,
/// and logs error `0x1A` if `G_FBF_CAL_VALID == 0`.
///
/// `0x02007BD6..0x02007E28` (594 bytes)
fn fw_home_mark_centroid(s: &mut Section) {
    let extract_green_loop = s.local();
    let zero_hist_loop = s.local();
    let build_hist_loop = s.local();
    let find_peak_bin_loop = s.local();
    let next_hist_bin = s.local();
    let scan_row_loop = s.local();
    let scan_col_loop = s.local();
    let pixel_bright = s.local();
    let dark_run_end = s.local();
    let next_col = s.local();
    let row_scan_done = s.local();
    let check_row_match = s.local();
    let inc_match_rows = s.local();
    let row_no_match = s.local();
    let next_row = s.local();
    let compute_centroid = s.local();
    let calc_xy_offsets = s.local();
    let neg_y_div4 = s.local();
    let add_home_step = s.local();
    let pos_y_adjust = s.local();
    let sub_home_step = s.local();
    let write_asic_home_off = s.local();
    let mark_invalid = s.local();
    let store_mark_dims = s.local();
    let check_cal_valid = s.local();
    let exit = s.local();
    s.label(sym::FW_HOME_MARK_CENTROID);
    s.pushn(R3);
    s.sub_sp(14);
    s.ld_imm(R0, 0x2011001);
    s.ld_addr(R5, SDRAM_HM_RAW_CAL);
    s.ld_addr(R13, SDRAM_HM_BIN_CAL);
    s.ld_imm(R1, 0);
    s.ld_imm(R6, 0x6BFF);
    s.bind(extract_green_loop);
    s.ld_ub(R4, R0);
    s.st_b_inc(R5, R4);
    s.ld_ub(R4, R0);
    s.st_b_inc(R13, R4);
    s.mov(R4, R1);
    s.add_i(R4, 1);
    s.ext_uh(R1, R4);
    s.cmp(R1, R6);
    s.br_d(Cond::Ule, extract_green_loop, |s| s.add_i(R0, 3));
    s.ld_imm(R1, 0);
    s.ld_imm(R5, 0);
    s.mov(R4, R1);
    s.bind(zero_hist_loop);
    s.sll_i(R4, 1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.add(R4, R6);
    s.st_h(R4, R5);
    s.mov(R4, R1);
    s.add_i(R4, 1);
    s.ext_uh(R1, R4);
    s.cmp_i(R1, 25);
    s.br_d(Cond::Ule, zero_hist_loop, |s| s.mov(R4, R1));
    s.ld_addr(R0, SDRAM_HM_RAW_CAL);
    s.ld_imm(R1, 0);
    s.bind(build_hist_loop);
    s.ld_ub(R6, R0);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 10));
    s.ext_ub(R4, R4);
    s.sll_i(R4, 1);
    s.ld_from_sreg(R5, SpecialReg::Sp);
    s.add(R4, R5);
    s.ld_uh(R5, R4);
    s.add_i(R5, 1);
    s.st_h(R4, R5);
    s.mov(R4, R1);
    s.add_i(R4, 1);
    s.ext_uh(R1, R4);
    s.cmp_i(R1, 0x6BFF);
    s.br_d(Cond::Ule, build_hist_loop, |s| s.add_i(R0, 1));
    s.ld_imm(R5, 0);
    s.ld_imm(R1, 6);
    s.mov(R4, R1);
    s.bind(find_peak_bin_loop);
    s.sll_i(R4, 1);
    s.ld_from_sreg(R6, SpecialReg::Sp);
    s.add(R4, R6);
    s.ld_uh(R4, R4);
    s.cmp(R4, R5);
    s.br(Cond::Ule, next_hist_bin);
    s.mov(R5, R4);
    s.mov(R2, R1);
    s.bind(next_hist_bin);
    s.mov(R4, R1);
    s.add_i(R4, 1);
    s.ext_uh(R1, R4);
    s.cmp_i(R1, 18);
    s.br_d(Cond::Ule, find_peak_bin_loop, |s| s.mov(R4, R1));
    s.ld_imm(R4, 10);
    s.mltu_h(R2, R4);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.ext_uh(R2, R4);
    s.ld_imm(R6, 7);
    s.mltu_h(R2, R6);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 10));
    s.store_u8(R5, G_FBF_CAL_THRESH, R4);
    s.ld_imm(R2, 0);
    s.mov(R6, R2);
    s.mov(R3, R2);
    s.st_sp_w(R2, 0x34);
    s.ld_addr(R0, SDRAM_HM_RAW_CAL);
    s.ld_addr(R13, SDRAM_HM_BIN_CAL);
    s.store_u8(R4, G_FBF_CAL_VALID, R2);
    s.mov(R14, R2);
    s.ld_i8(R1, 0xFF);
    s.ld_imm(R12, 0);
    s.bind(scan_row_loop);
    s.mov(R9, R12);
    s.mov(R8, R12);
    s.mov(R11, R14);
    s.sll_i(R11, 7);
    s.mov(R7, R11);
    s.bind(scan_col_loop);
    s.add(R7, R8);
    s.mov(R4, R0);
    s.add(R4, R7);
    s.ld_ub(R5, R4);
    s.load_u8(R4, G_FBF_CAL_THRESH);
    s.cmp(R4, R5);
    s.br_d(Cond::Ule, pixel_bright, |s| s.cmp_i(R9, 18));
    s.mov(R4, R13);
    s.add(R4, R7);
    s.ld_imm(R5, 0);
    s.st_b(R4, R5);
    s.mov(R4, R9);
    s.add_i(R4, 1);
    s.jp_d(next_col, |s| s.ext_uh(R9, R4));
    s.bind(pixel_bright);
    s.br_d(Cond::Ugt, dark_run_end, |s| s.mov(R4, R13));
    s.add(R4, R7);
    s.st_b(R4, R1);
    s.ld_imm(R12, 1);
    s.jp_d(next_col, |s| s.ld_imm(R9, 0));
    s.bind(dark_run_end);
    s.add(R4, R7);
    s.st_b(R4, R1);
    s.mov(R4, R9);
    s.srl_i(R4, 1);
    s.sub(R8, R4);
    s.jp_d(row_scan_done, |s| s.ext_uh(R12, R8));
    s.bind(next_col);
    s.add_i(R8, 1);
    s.cmp_i(R8, 127);
    s.br_d(Cond::Ule, scan_col_loop, |s| s.mov(R7, R11));
    s.bind(row_scan_done);
    s.cmp_i(R9, 51);
    s.br(Cond::Ule, check_row_match);
    s.ld_imm(R12, 2);
    s.bind(check_row_match);
    s.cmp_i(R12, 2);
    s.br_d(Cond::Ule, row_no_match, |s| s.cmp_i(R3, 18));
    s.ext_h(R4, R12);
    s.add(R6, R4);
    s.sub_i(R6, 0x40);
    s.ext_h(R4, R14);
    s.add(R2, R4);
    s.sub_i(R2, 0x6C);
    s.ld_sp_w(R4, 0x34);
    s.cmp(R4, R9);
    s.br(Cond::Ge, inc_match_rows);
    s.st_sp_w(R9, 0x34);
    s.bind(inc_match_rows);
    s.jp_d(next_row, |s| s.add_i(R3, 1));
    s.bind(row_no_match);
    s.br(Cond::Gt, compute_centroid);
    s.ld_imm(R2, 0);
    s.mov(R6, R2);
    s.mov(R3, R2);
    s.st_sp_w(R2, 0x34);
    s.bind(next_row);
    s.add_i(R14, 1);
    s.cmp_i(R14, 0xD7);
    s.br_d(Cond::Ule, scan_row_loop, |s| s.ld_imm(R12, 0));
    s.bind(compute_centroid);
    s.ld_imm(R5, 0x247);
    s.store_u16(R4, G_HOME_OFF_STEP, R5);
    s.cmp_i(R3, 18);
    s.br_d(Cond::Gt, calc_xy_offsets, |s| s.ld_imm(R5, 0));
    s.store_u8(R4, G_FBF_CAL_VALID, R5);
    s.jp(check_cal_valid);
    s.bind(calc_xy_offsets);
    s.sll_i(R6, 3);
    s.ld_sym(R1, sym::RT_SDIV32, 0);
    s.call_reg_d(R1, |s| s.mov(R7, R3));
    s.store_u16(R5, G_FBF_HOME_OFF, R4);
    s.ld_imm(R0, 0x616);
    s.mov(R6, R2);
    s.sll_i(R6, 3);
    s.call_reg_d(R1, |s| s.mov(R7, R3));
    s.st_h(R0, R4);
    s.add_i(R4, 0x354);
    s.ext_uh(R4, R4);
    s.cmp_i(R4, 0x62A);
    s.br_d(Cond::Ugt, mark_invalid, |s| s.ld_imm(R5, 0));
    s.ld_imm(R4, 1);
    s.store_u8(R5, G_FBF_CAL_VALID, R4);
    s.ld_uh(R12, R0);
    s.ext_h(R4, R12);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, pos_y_adjust);
    s.and_i(R12, 0x7FFF);
    s.ld_imm(R4, 0x8000);
    s.sub(R4, R12);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, neg_y_div4);
    s.add_i(R4, 3);
    s.bind(neg_y_div4);
    s.sra_i(R4, 2);
    s.ext_uh(R12, R4);
    s.cmp_i(R12, 120);
    s.br(Cond::Ule, add_home_step);
    s.ld_imm(R12, 0x78);
    s.bind(add_home_step);
    s.load_u16_via(R5, R4, G_HOME_OFF_STEP);
    s.add(R12, R5);
    s.st_h(R4, R12);
    s.jp(write_asic_home_off);
    s.bind(pos_y_adjust);
    s.srl_i(R12, 2);
    s.load_u16_via(R4, R5, G_HOME_OFF_STEP);
    s.sub_i(R4, 1);
    s.cmp(R12, R4);
    s.br(Cond::Le, sub_home_step);
    s.ld_uh(R4, R5);
    s.sub_i(R4, 1);
    s.ext_uh(R12, R4);
    s.ld_addr(R5, G_HOME_OFF_STEP);
    s.bind(sub_home_step);
    s.ld_uh(R4, R5);
    s.sub(R4, R12);
    s.st_h(R5, R4);
    s.bind(write_asic_home_off);
    s.load_u16_via(R5, R4, G_HOME_OFF_STEP);
    s.ld_addr(R4, ASIC_MOT_ACCEL);
    s.st_h_d(R4, R5, 0x18);
    s.jp(store_mark_dims);
    s.bind(mark_invalid);
    s.store_u8(R4, G_FBF_CAL_VALID, R5);
    s.bind(store_mark_dims);
    s.ld_sp_w(R5, 0x34);
    s.sll_i(R5, 3);
    s.ld_imm(R4, 0x618);
    s.st_h(R4, R5);
    s.mov(R5, R3);
    s.sll_i(R5, 3);
    s.ld_imm(R4, 0x61A);
    s.st_h(R4, R5);
    s.bind(check_cal_valid);
    s.load_u8(R4, G_FBF_CAL_VALID);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.ld_addr(R4, G_LAMP_TICK_SUB);
    s.ld_ub_d(R5, R4, 2);
    s.add_i(R5, 1);
    s.st_b_d(R4, R5, 2);
    s.ld_imm(R5, 0x1A);
    s.st_b_d(R4, R5, 3);
    s.bind(exit);
    s.add_sp(14);
    s.popn(R3);
    s.ret();
}

/// Individually verify FBF main and sub lamps via `CAL_GAIN_AND_OFFSET(0)` (no args).
///
/// Tests `LAMP_FBF_MAIN_ON` then `LAMP_FBF_SUB_ON` requiring `G_CAL_ITER_CNT > 29`; on failure sets
/// `G_ERR_FLAGS` bit 4 and logs error `0x20`, otherwise enables dual lamps (`LAMP_FBF_DUAL_ON`).
///
/// `0x02007E28..0x02007E8C` (100 bytes)
fn cal_check_fbf_lamps(s: &mut Section) {
    let lamp_fault = s.local();
    let lamps_ok = s.local();
    let exit = s.local();
    s.label(sym::CAL_CHECK_FBF_LAMPS);
    s.ld_imm(R5, 0x594);
    s.ld_imm(R4, 5);
    s.st_b_d(R5, R4, 1);
    s.ld_addr(R4, G_SCAN_STATE);
    s.st_w_d(R5, R4, 8);
    s.call_d(sym::LAMP_FBF_MAIN_ON, |s| s.ld_imm(R6, 0));
    s.ld_imm(R6, 0);
    s.call(sym::CAL_GAIN_AND_OFFSET);
    s.ld_imm(R4, 0x53E);
    s.ld_ub(R4, R4);
    s.cmp_i(R4, 29);
    s.br(Cond::Ule, lamp_fault);
    s.call_d(sym::LAMP_FBF_SUB_ON, |s| s.ld_imm(R6, 0));
    s.ld_imm(R6, 0);
    s.call(sym::CAL_GAIN_AND_OFFSET);
    s.ld_imm(R4, 0x53E);
    s.ld_ub(R4, R4);
    s.cmp_i(R4, 29);
    s.br(Cond::Ugt, lamps_ok);
    s.bind(lamp_fault);
    s.set_bit(R5, err_flags::LAMP_ERR);
    s.ld_addr(R5, G_LAMP_TICK_SUB);
    s.ld_ub_d(R4, R5, 2);
    s.add_i(R4, 1);
    s.st_b_d(R5, R4, 2);
    s.ld_imm(R4, 0x20);
    s.st_b_d(R5, R4, 3);
    s.jp(exit);
    s.bind(lamps_ok);
    s.call_d(sym::LAMP_FBF_DUAL_ON, |s| s.ld_imm(R6, 0));
    s.bind(exit);
    s.ret();
}

/// Build the fast-scan white/dark shading table at `SDRAM_SH_BASE` for preset 0 / mode 5 (no args).
///
/// Skips if `G_ERR_FLAGS` bits 3..4 are set. Runs dual-lamp `CAL_GAIN_AND_OFFSET(0)` twice (error `0x20`
/// if `G_CAL_ITER_CNT <= 29`), computes X-start, captures white & dark references, packs `SDRAM_SH_BASE`,
/// and updates `G_FAST_MODE_FLAG` and `G_SCAN_FLAGS` bit 3.
///
/// `0x02007E8C..0x02007F6C` (224 bytes)
fn cal_fast_shading(s: &mut Section) {
    let clear_cal_flags = s.local();
    let run_fast_cal = s.local();
    let capture_shading = s.local();
    let exit = s.local();
    s.label(sym::CAL_FAST_SHADING);
    s.pushn(R1);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R5, R4);
    s.and_i(R5, 24);
    s.cmp_i(R5, 0);
    s.br(Cond::Ne, exit);
    s.store_u32(R4, G_P0_EXP, R5);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 10);
    s.br(Cond::Eq, clear_cal_flags);
    s.call(sym::LAMP_TURN_OFF_CURRENT);
    s.bind(clear_cal_flags);
    s.ld_addr(R5, G_FAST_MODE_FLAG);
    s.bclr(R5, 0, 3);
    s.clr_bit(R5, scan_flags::CAL_READY);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, run_fast_cal, |s| s.ld_imm(R6, 0));
    s.call(sym::MOTOR_SELECT_AND_ENABLE);
    s.bind(run_fast_cal);
    s.ld_imm(R5, 0x594);
    s.ld_imm(R4, 5);
    s.st_b_d(R5, R4, 1);
    s.ld_addr(R4, G_SCAN_STATE);
    s.st_w_d(R5, R4, 8);
    s.ld_addr(R1, G_P4_GAIN_R);
    s.ld_uh_d(R7, R5, 8);
    s.ld_w_d(R6, R1, 12);
    s.call_d(sym::LAMP_CAL_PWM, |s| s.ld_imm(R8, 2));
    s.ld_w_d(R5, R1, 12);
    s.store_u32(R4, G_P0_EXP, R5);
    s.ld_sym(R1, sym::CAL_GAIN_AND_OFFSET, 0);
    s.ld_imm(R6, 0);
    s.call_reg(R1);
    s.ld_imm(R6, 0);
    s.call_reg(R1);
    s.ld_imm(R4, 0x53E);
    s.ld_ub(R4, R4);
    s.cmp_i(R4, 29);
    s.br(Cond::Ugt, capture_shading);
    s.set_bit(R5, err_flags::LAMP_ERR);
    s.set_bit(R5, scan_flags::CAL_READY);
    s.ld_addr(R5, G_LAMP_TICK_SUB);
    s.ld_ub_d(R4, R5, 2);
    s.add_i(R4, 1);
    s.st_b_d(R5, R4, 2);
    s.ld_imm(R4, 0x20);
    s.st_b_d(R5, R4, 3);
    s.call_d(sym::LAMP_FBF_DUAL_OFF, |s| s.ld_imm(R6, 0));
    s.jp(exit);
    s.bind(capture_shading);
    s.call(sym::CAL_FAST_COMPUTE_XSTART);
    s.call(sym::CAL_FAST_WHITE_CAPTURE);
    s.call_d(sym::LAMP_FBF_DUAL_OFF, |s| s.ld_imm(R6, 0));
    s.call(sym::CAL_FAST_DARK_CAPTURE);
    s.call(sym::CAL_FAST_PACK_SHADING);
    s.load_u8_via(R4, R5, G_FAST_MODE_FLAG);
    s.and_i8(R4, !0x07);
    s.or_i(R4, 17);
    s.st_b(R5, R4);
    s.set_bit(R5, scan_flags::CAL_READY);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Calibrate and cache exposure, gains, offsets, peaks, and period for preset slot `R6` (`2`, `3`, or `4`).
///
/// Slot 4 (mode 5, period `0x528`) populates `G_P4_GAIN_R`/`G_P4_PERIOD`; slot 3 (mode 4, period `0x700`)
/// populates `G_P3_GAIN_R`/`G_P3_PERIOD`; slot 2 (mode 3, period `0x980`) populates `G_P2_GAIN_R`/`G_P2_PERIOD`.
///
/// `0x02007F6C..0x0200827C` (784 bytes)
fn cal_preset_slot(s: &mut Section) {
    let select_fbf_motor = s.local();
    let dispatch_slot = s.local();
    let check_slot_3 = s.local();
    let check_slot_2 = s.local();
    let store_slot_period = s.local();
    let done = s.local();
    s.label(sym::CAL_PRESET_SLOT);
    s.pushn(R3);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 10);
    s.br_d(Cond::Eq, select_fbf_motor, |s| s.ext_ub(R0, R6));
    s.call(sym::LAMP_TURN_OFF_CURRENT);
    s.bind(select_fbf_motor);
    s.clr_bit(R5, scan_flags::CAL_READY);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, dispatch_slot, |s| s.ld_imm(R6, 0));
    s.call(sym::MOTOR_SELECT_AND_ENABLE);
    s.bind(dispatch_slot);
    s.cmp_i(R0, 4);
    s.br_dw(2, Cond::Ne, check_slot_3, |s| s.cmp_i(R0, 3));
    s.ld_addr(R1, G_P4_GAIN_R);
    s.ld_imm(R4, 0);
    s.st_b_d(R1, R4, 6);
    s.st_b(R1, R4);
    s.st_b_d(R1, R4, 1);
    s.st_b_d(R1, R4, 2);
    s.st_b_d(R1, R4, 3);
    s.st_b_d(R1, R4, 4);
    s.st_b_d(R1, R4, 5);
    s.ld_imm(R2, 0);
    s.st_w_d(R1, R2, 12);
    s.st_b_d(R1, R2, 0x10);
    s.store_u32(R0, G_P4_PERIOD, R2);
    s.ld_imm(R4, 5);
    s.ld_imm(R5, 0x594);
    s.st_b_d(R5, R4, 1);
    s.ld_addr(R4, G_SCAN_STATE);
    s.st_w_d(R5, R4, 8);
    s.ld_uh_d(R7, R5, 8);
    s.ld_imm(R6, 5);
    s.ld_imm(R8, 2);
    s.call_d(sym::CAL_SEARCH_EXPOSURE, |s| s.mov(R9, R8));
    s.ld_imm(R5, 0x490);
    s.ld_w_d(R4, R5, 8);
    s.st_w_d(R1, R4, 12);
    s.ld_ub_d(R4, R5, 12);
    s.st_b_d(R1, R4, 0x10);
    s.call_d(sym::CAL_GAIN_AND_OFFSET, |s| s.mov(R6, R2));
    s.ld_imm(R5, 0x5F4);
    s.ld_ub(R4, R5);
    s.st_b_d(R1, R4, 7);
    s.ld_ub_d(R4, R5, 1);
    s.st_b_d(R1, R4, 8);
    s.ld_ub_d(R4, R5, 2);
    s.st_b_d(R1, R4, 9);
    s.ld_imm(R4, 0x542);
    s.ld_ub(R4, R4);
    s.sll_i(R4, 4);
    s.ld_imm(R5, 0x541);
    s.ld_ub(R5, R5);
    s.or(R4, R5);
    s.st_b_d(R1, R4, 6);
    s.ld_imm(R4, 0x538);
    s.ld_ub(R4, R4);
    s.st_b(R1, R4);
    s.ld_imm(R4, 0x539);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 1);
    s.ld_imm(R4, 0x53A);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 2);
    s.ld_imm(R4, 0x535);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 3);
    s.ld_imm(R4, 0x536);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 4);
    s.ld_imm(R4, 0x537);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 5);
    s.ld_imm(R5, 0x594);
    s.ld_w_d(R4, R5, 8);
    s.st_w(R0, R4);
    s.jp(done);
    s.bind(check_slot_3);
    s.br_dw(2, Cond::Ne, check_slot_2, |s| s.cmp_i(R0, 2));
    s.ld_addr(R1, G_P4_GAIN_R);
    s.ld_imm(R4, 0);
    s.st_b_d(R1, R4, 0x1A);
    s.st_b_d(R1, R4, 0x11);
    s.st_b_d(R1, R4, 0x12);
    s.st_b_d(R1, R4, 0x13);
    s.st_b_d(R1, R4, 0x14);
    s.st_b_d(R1, R4, 0x15);
    s.st_b_d(R1, R4, 0x16);
    s.ld_imm(R2, 0);
    s.st_w_d(R1, R2, 0x1C);
    s.ld_imm(R0, 0x45C);
    s.st_b(R0, R2);
    s.store_u32(R4, G_P3_PERIOD, R2);
    s.ld_imm(R4, 4);
    s.ld_imm(R5, 0x594);
    s.st_b_d(R5, R4, 1);
    s.ld_sym(R4, sym::ISR_VEC16_USB, 0);
    s.st_w_d(R5, R4, 8);
    s.ld_uh_d(R7, R5, 8);
    s.ld_imm(R6, 4);
    s.ld_imm(R8, 2);
    s.call_d(sym::CAL_SEARCH_EXPOSURE, |s| s.mov(R9, R8));
    s.ld_imm(R5, 0x490);
    s.ld_w_d(R4, R5, 8);
    s.st_w_d(R1, R4, 0x1C);
    s.ld_ub_d(R4, R5, 12);
    s.st_b(R0, R4);
    s.call_d(sym::CAL_GAIN_AND_OFFSET, |s| s.mov(R6, R2));
    s.ld_imm(R5, 0x5F4);
    s.ld_ub(R4, R5);
    s.st_b_d(R1, R4, 0x17);
    s.ld_ub_d(R4, R5, 1);
    s.st_b_d(R1, R4, 0x18);
    s.ld_ub_d(R4, R5, 2);
    s.st_b_d(R1, R4, 0x19);
    s.ld_imm(R4, 0x542);
    s.ld_ub(R4, R4);
    s.sll_i(R4, 4);
    s.ld_imm(R5, 0x541);
    s.ld_ub(R5, R5);
    s.or(R4, R5);
    s.st_b_d(R1, R4, 0x1A);
    s.ld_imm(R4, 0x538);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 0x11);
    s.ld_imm(R4, 0x539);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 0x12);
    s.ld_imm(R4, 0x53A);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 0x13);
    s.ld_imm(R4, 0x535);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 0x14);
    s.ld_imm(R4, 0x536);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 0x15);
    s.ld_imm(R4, 0x537);
    s.ld_ub(R4, R4);
    s.st_b_d(R1, R4, 0x16);
    s.ld_imm(R5, 0x594);
    s.ld_w_d(R4, R5, 8);
    s.ld_addr(R5, G_P3_PERIOD);
    s.jp(store_slot_period);
    s.bind(check_slot_2);
    s.br_d(Cond::Ne, done, |s| s.ld_imm(R4, 0));
    s.ld_imm(R5, 0x466);
    s.st_b(R5, R4);
    s.store_u8(R5, G_P2_GAIN_R, R4);
    s.ld_imm(R5, 0x45E);
    s.st_b(R5, R4);
    s.ld_imm(R5, 0x45F);
    s.st_b(R5, R4);
    s.ld_imm(R5, 0x460);
    s.st_b(R5, R4);
    s.ld_imm(R5, 0x461);
    s.st_b(R5, R4);
    s.ld_imm(R5, 0x462);
    s.st_b(R5, R4);
    s.ld_imm(R3, 0x468);
    s.ld_imm(R1, 0);
    s.st_w(R3, R1);
    s.ld_imm(R4, 0x46C);
    s.st_b(R4, R1);
    s.store_u32(R5, G_P2_PERIOD, R1);
    s.ld_imm(R2, 0x594);
    s.ld_imm(R4, 3);
    s.st_b_d(R2, R4, 1);
    s.ld_imm(R4, 0x980);
    s.st_w_d(R2, R4, 8);
    s.ld_uh_d(R7, R2, 8);
    s.ld_imm(R6, 3);
    s.mov(R8, R0);
    s.call_d(sym::CAL_SEARCH_EXPOSURE, |s| s.mov(R9, R0));
    s.ld_imm(R5, 0x490);
    s.ld_w_d(R4, R5, 8);
    s.st_w(R3, R4);
    s.ld_ub_d(R4, R5, 12);
    s.ld_imm(R5, 0x46C);
    s.st_b(R5, R4);
    s.call_d(sym::CAL_GAIN_AND_OFFSET, |s| s.mov(R6, R1));
    s.ld_imm(R5, 0x5F4);
    s.ld_ub(R6, R5);
    s.ld_imm(R4, 0x463);
    s.st_b(R4, R6);
    s.ld_ub_d(R6, R5, 1);
    s.ld_imm(R4, 0x464);
    s.st_b(R4, R6);
    s.ld_ub_d(R5, R5, 2);
    s.ld_imm(R4, 0x465);
    s.st_b(R4, R5);
    s.ld_imm(R4, 0x542);
    s.ld_ub(R4, R4);
    s.sll_i(R4, 4);
    s.ld_imm(R5, 0x541);
    s.ld_ub(R5, R5);
    s.or(R4, R5);
    s.ld_imm(R5, 0x466);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0x538);
    s.ld_ub(R4, R4);
    s.store_u8(R5, G_P2_GAIN_R, R4);
    s.ld_imm(R4, 0x539);
    s.ld_ub(R4, R4);
    s.ld_imm(R5, 0x45E);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0x53A);
    s.ld_ub(R4, R4);
    s.ld_imm(R5, 0x45F);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0x535);
    s.ld_ub(R4, R4);
    s.ld_imm(R5, 0x460);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0x536);
    s.ld_ub(R4, R4);
    s.ld_imm(R5, 0x461);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0x537);
    s.ld_ub(R4, R4);
    s.ld_imm(R5, 0x462);
    s.st_b(R5, R4);
    s.ld_w_d(R4, R2, 8);
    s.ld_addr(R5, G_P2_PERIOD);
    s.bind(store_slot_period);
    s.st_w(R5, R4);
    s.bind(done);
    s.set_bit(R5, scan_flags::CAL_READY);
    s.popn(R3);
    s.ret();
}

/// Capture 8-bit fast-shading white reference lines into `SDRAM_CAL_RAW_SH` and average them (no args).
///
/// Programs `ASIC_SH_DMIN_0..+10` from `SDRAM_CAL_OB_R/G/B`, sets `ASIC_SH_MODE = 0x40`, runs
/// `CAL_EXEC_CAPTURE(1)`, and calls `CAL_FAST_WHITE_AVG`.
///
/// `0x0200827C..0x020082D8` (92 bytes)
fn cal_fast_white_capture(s: &mut Section) {
    s.label(sym::CAL_FAST_WHITE_CAPTURE);
    s.ld_imm(R6, 8);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.load_u16(R5, SDRAM_CAL_OB_R);
    s.ld_addr(R4, ASIC_SH_WMIN_R);
    s.st_h_d(R4, R5, 0x10);
    s.st_h_d(R4, R5, 0x12);
    s.load_u16(R5, SDRAM_CAL_OB_G);
    s.st_h_d(R4, R5, 0x14);
    s.st_h_d(R4, R5, 0x16);
    s.load_u16(R5, SDRAM_CAL_OB_B);
    s.st_h_d(R4, R5, 0x18);
    s.st_h_d(R4, R5, 0x1A);
    s.ld_imm(R5, 0x40);
    s.add_i(R4, 0x40);
    s.st_b(R4, R5);
    s.ld_imm(R5, 0x1DA80);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.call_d(sym::CAL_EXEC_CAPTURE, |s| s.ld_imm(R6, 1));
    s.call(sym::CAL_FAST_WHITE_AVG);
    s.ret();
}

/// Average 4 captured 8-bit white lines from `SDRAM_CAL_RAW_SH` into `SDRAM_CAL_SH_8B` (no args).
///
/// Zeroes tail indices `>= 0x27D8` and averages 160 green pixels starting at byte `0x1C3F` (stride 3)
/// into `G_CAL_FAST_GREEN_OK` (`0x543`).
///
/// `0x020082D8..0x0200837A` (162 bytes)
fn cal_fast_white_avg(s: &mut Section) {
    let white_avg_loop = s.local();
    let avg_4_lines = s.local();
    let zero_tail_byte = s.local();
    let store_white_byte = s.local();
    let store_green_mean = s.local();
    s.label(sym::CAL_FAST_WHITE_AVG);
    s.pushn(R2);
    s.ld_addr(R8, SDRAM_CAL_RAW_SH);
    s.ld_addr(R1, SDRAM_CAL_SH_8B);
    s.ld_imm(R11, 0);
    s.ld_imm(R10, 0x1C3F);
    s.mov(R14, R11);
    s.ld_imm(R4, 0x420);
    s.ld_uh_d(R5, R4, 8);
    s.ld_imm(R4, 3);
    s.mltu_h(R5, R4);
    s.ld_from_sreg(R9, SpecialReg::Alr);
    s.ld_imm(R0, 0x27D8);
    s.cmp(R11, R9);
    s.br_d(Cond::Uge, store_green_mean, |s| s.mov(R7, R11));
    s.ld_imm(R2, 0x9F);
    s.mov(R12, R9);
    s.sll_i(R12, 1);
    s.mov(R13, R12);
    s.add(R13, R9);
    s.bind(white_avg_loop);
    s.cmp(R7, R10);
    s.br_d(Cond::Ne, avg_4_lines, |s| s.cmp(R14, R2));
    s.br_d(Cond::Ugt, avg_4_lines, |s| s.mov(R4, R7));
    s.add_i(R4, 3);
    s.ext_uh(R10, R4);
    s.ld_ub(R4, R8);
    s.add(R11, R4);
    s.ext_uh(R11, R11);
    s.mov(R4, R14);
    s.add_i(R4, 1);
    s.ext_ub(R14, R4);
    s.bind(avg_4_lines);
    s.cmp(R7, R0);
    s.br_d(Cond::Uge, zero_tail_byte, |s| s.mov(R4, R8));
    s.ld_ub(R6, R8);
    s.add(R4, R9);
    s.ld_ub(R4, R4);
    s.add(R6, R4);
    s.mov(R4, R12);
    s.add(R4, R8);
    s.ld_ub(R5, R4);
    s.add(R5, R6);
    s.mov(R4, R13);
    s.add(R4, R8);
    s.ld_ub(R4, R4);
    s.add(R4, R5);
    s.srl_i(R4, 2);
    s.mov(R5, R1);
    s.jp_d(store_white_byte, |s| s.add(R5, R7));
    s.bind(zero_tail_byte);
    s.mov(R5, R1);
    s.add(R5, R7);
    s.ld_imm(R4, 0);
    s.bind(store_white_byte);
    s.st_b(R5, R4);
    s.mov(R4, R7);
    s.add_i(R4, 1);
    s.ext_uh(R7, R4);
    s.cmp(R7, R9);
    s.br_d(Cond::Ult, white_avg_loop, |s| s.add_i(R8, 1));
    s.bind(store_green_mean);
    s.ld_imm(R7, 0xA0);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R6, R11));
    s.ld_imm(R5, 0x543);
    s.st_b(R5, R4);
    s.popn(R2);
    s.ret();
}

/// Capture 16-bit fast-shading dark reference lines into `SDRAM_CAL_RAW_SH` and call `CAL_FAST_DARK_AVG` (no args).
///
/// `0x0200837A..0x02008396` (28 bytes)
fn cal_fast_dark_capture(s: &mut Section) {
    s.label(sym::CAL_FAST_DARK_CAPTURE);
    s.ld_imm(R6, 0x10);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.ld_imm(R5, 0x1DA80);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.call_d(sym::CAL_EXEC_CAPTURE, |s| s.ld_imm(R6, 1));
    s.call(sym::CAL_FAST_DARK_AVG);
    s.ret();
}

/// Average 4 captured 16-bit dark lines into `SDRAM_CAL_SH_16B` and compute per-channel minima & shift (no args).
///
/// Tracks RGB min/max across `0..0x27D8`, records max dynamic range in `SDRAM_CAL_RANGE` and shift code
/// `0x81..=0x88` in `G_CAL_RUN_PARAMS`, subtracts each channel's minimum from `SDRAM_CAL_SH_16B`, and
/// stores channel minima to `SDRAM_CAL_DK_R/G/B`.
///
/// `0x02008396..0x0200853E` (424 bytes)
fn cal_fast_dark_avg(s: &mut Section) {
    let dark_avg_loop = s.local();
    let poll_and_avg_col = s.local();
    let update_ch_min = s.local();
    let store_dark_avg = s.local();
    let zero_tail_word = s.local();
    let next_dark_col = s.local();
    let find_max_range = s.local();
    let range_ch_loop = s.local();
    let next_range_ch = s.local();
    let store_shift_code = s.local();
    let subtract_min_loop = s.local();
    let sub_col_min = s.local();
    let store_dark_mins = s.local();
    s.label(sym::CAL_FAST_DARK_AVG);
    s.pushn(R3);
    s.sub_sp(5);
    s.ld_addr(R1, SDRAM_CAL_RAW_SH);
    s.ld_imm(R4, 0x420);
    s.ld_uh_d(R4, R4, 8);
    s.ld_imm(R5, 3);
    s.mltu_h(R4, R5);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.ext_uh(R3, R4);
    s.ld_imm(R4, 0);
    s.st_sp_h(R4, 4);
    s.st_sp_h(R4, 2);
    s.st_sp_h(R4, 0);
    s.ld_i8(R4, 0xFF);
    s.st_sp_h(R4, 12);
    s.st_sp_h(R4, 10);
    s.st_sp_h(R4, 8);
    s.ld_imm(R0, 0);
    s.cmp(R0, R3);
    s.br_d(Cond::Uge, find_max_range, |s| s.mov(R2, R0));
    s.mov(R4, R3);
    s.sll_i(R4, 1);
    s.st_sp_w(R4, 0x10);
    s.bind(dark_avg_loop);
    s.cmp_i(R2, 3);
    s.br(Cond::Ne, poll_and_avg_col);
    s.ld_imm(R2, 0);
    s.bind(poll_and_avg_col);
    s.call(sym::BUSY_POLL_AND_SERVICE_USB_CMD);
    s.cmp_i(R0, 0x27D8);
    s.br_d(Cond::Uge, zero_tail_word, |s| s.mov(R4, R0));
    s.ld_uh(R5, R1);
    s.ld_sp_w(R4, 0x10);
    s.add(R4, R1);
    s.ld_uh(R4, R4);
    s.add(R5, R4);
    s.mov(R4, R3);
    s.sll_i(R4, 2);
    s.add(R4, R1);
    s.ld_uh(R4, R4);
    s.add(R5, R4);
    s.ld_sp_w(R4, 0x10);
    s.add(R4, R3);
    s.sll_i(R4, 1);
    s.add(R4, R1);
    s.ld_uh(R4, R4);
    s.mov(R6, R5);
    s.add(R6, R4);
    s.srl_i(R6, 2);
    s.mov(R4, R2);
    s.sll_i(R4, 1);
    s.mov(R5, R4);
    s.ld_from_sreg(R7, SpecialReg::Sp);
    s.add(R5, R7);
    s.ld_uh(R4, R5);
    s.cmp(R6, R4);
    s.br_d(Cond::Ule, update_ch_min, |s| s.mov(R4, R2));
    s.st_h(R5, R6);
    s.bind(update_ch_min);
    s.sll_i(R4, 1);
    s.ld_from_sreg(R5, SpecialReg::Sp);
    s.add_i(R5, 8);
    s.add(R4, R5);
    s.mov(R5, R4);
    s.ld_uh(R4, R4);
    s.cmp(R6, R4);
    s.br(Cond::Uge, store_dark_avg);
    s.st_h(R5, R6);
    s.bind(store_dark_avg);
    s.mov(R4, R0);
    s.sll_i(R4, 1);
    s.add_addr(R4, SDRAM_CAL_SH_16B);
    s.st_h(R4, R6);
    s.jp_d(next_dark_col, |s| s.mov(R4, R2));
    s.bind(zero_tail_word);
    s.sll_i(R4, 1);
    s.add_addr(R4, SDRAM_CAL_SH_16B);
    s.ld_imm(R5, 0);
    s.st_h(R4, R5);
    s.mov(R4, R2);
    s.bind(next_dark_col);
    s.add_i(R4, 1);
    s.ext_ub(R2, R4);
    s.mov(R4, R0);
    s.add_i(R4, 1);
    s.ext_uh(R0, R4);
    s.cmp(R0, R3);
    s.br_d(Cond::Ult, dark_avg_loop, |s| s.add_i(R1, 2));
    s.ld_imm(R0, 0);
    s.bind(find_max_range);
    s.mov(R8, R0);
    s.ld_from_sreg(R9, SpecialReg::Sp);
    s.add_i(R9, 8);
    s.bind(range_ch_loop);
    s.mov(R4, R0);
    s.sll_i(R4, 1);
    s.mov(R7, R4);
    s.ld_from_sreg(R5, SpecialReg::Sp);
    s.add(R7, R5);
    s.ld_uh(R5, R7);
    s.mov(R6, R4);
    s.add(R6, R9);
    s.ld_uh(R4, R6);
    s.sub(R5, R4);
    s.cmp(R5, R8);
    s.br_d(Cond::Le, next_range_ch, |s| s.mov(R4, R0));
    s.ld_uh(R4, R7);
    s.ld_uh(R5, R6);
    s.sub(R4, R5);
    s.ext_uh(R8, R4);
    s.mov(R4, R0);
    s.bind(next_range_ch);
    s.add_i(R4, 1);
    s.ext_uh(R0, R4);
    s.cmp_i(R0, 2);
    s.br(Cond::Ule, range_ch_loop);
    s.store_u16(R1, SDRAM_CAL_RANGE, R8);
    s.ld_i8(R5, 0x81);
    s.cmp_i(R8, 0x1FF);
    s.br(Cond::Ule, store_shift_code);
    s.ld_i8(R5, 0x82);
    s.cmp_i(R8, 0x3FF);
    s.br(Cond::Ule, store_shift_code);
    s.ld_i8(R5, 0x83);
    s.cmp_i(R8, 0x7FF);
    s.br(Cond::Ule, store_shift_code);
    s.ld_i8(R5, 0x84);
    s.cmp_i(R8, 0xFFF);
    s.br(Cond::Ule, store_shift_code);
    s.ld_i8(R5, 0x85);
    s.cmp_i(R8, 0x1FFF);
    s.br(Cond::Ule, store_shift_code);
    s.ld_i8(R5, 0x86);
    s.cmp_i(R8, 0x3FFF);
    s.br_d(Cond::Ule, store_shift_code, |s| s.ext_h(R4, R8));
    s.ld_i8(R5, 0x87);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, store_shift_code);
    s.ld_i8(R5, 0x88);
    s.bind(store_shift_code);
    s.ld_imm(R4, 0x594);
    s.st_b(R4, R5);
    s.ld_imm(R0, 0);
    s.cmp_i(R0, 0x27D8);
    s.br_d(Cond::Uge, store_dark_mins, |s| s.mov(R2, R0));
    s.ld_from_sreg(R7, SpecialReg::Sp);
    s.add_i(R7, 8);
    s.bind(subtract_min_loop);
    s.cmp_i(R2, 3);
    s.br_d(Cond::Ne, sub_col_min, |s| s.mov(R6, R0));
    s.ld_imm(R2, 0);
    s.bind(sub_col_min);
    s.sll_i(R6, 1);
    s.add_addr(R6, SDRAM_CAL_SH_16B);
    s.ld_uh(R5, R6);
    s.mov(R4, R2);
    s.sll_i(R4, 1);
    s.add(R4, R7);
    s.ld_uh(R4, R4);
    s.sub(R5, R4);
    s.st_h(R6, R5);
    s.mov(R4, R2);
    s.add_i(R4, 1);
    s.ext_ub(R2, R4);
    s.mov(R4, R0);
    s.add_i(R4, 1);
    s.ext_uh(R0, R4);
    s.cmp_i(R0, 0x27D8);
    s.br(Cond::Ult, subtract_min_loop);
    s.bind(store_dark_mins);
    s.ld_addr(R1, SDRAM_CAL_DK_R);
    s.ld_sp_uh(R4, 8);
    s.st_h(R1, R4);
    s.add_i(R1, 2);
    s.ld_sp_uh(R4, 10);
    s.st_h(R1, R4);
    s.add_i(R1, 2);
    s.ld_sp_uh(R4, 12);
    s.st_h(R1, R4);
    s.add_sp(5);
    s.popn(R3);
    s.ret();
}

/// Pack 8-bit white (`SDRAM_CAL_SH_8B`) and shifted dark (`SDRAM_CAL_SH_16B`) into 16-bit `SDRAM_SH_BASE` (no args).
///
/// Uses shift count `G_CAL_RUN_PARAMS & 15` and zeroes entries at indices `>= 0x27D8`.
///
/// `0x0200853E..0x0200859C` (94 bytes)
fn cal_fast_pack_shading(s: &mut Section) {
    let pack_loop = s.local();
    let pack_zero_tail = s.local();
    let pack_next = s.local();
    let exit = s.local();
    s.label(sym::CAL_FAST_PACK_SHADING);
    s.ld_addr(R7, SDRAM_SH_BASE);
    s.ld_addr(R9, SDRAM_CAL_SH_16B);
    s.ld_addr(R8, SDRAM_CAL_SH_8B);
    s.ld_imm(R4, 0x594);
    s.ld_ub(R11, R4);
    s.ld_imm(R4, 0x420);
    s.ld_uh_d(R4, R4, 8);
    s.ld_imm(R5, 3);
    s.mltu_h(R4, R5);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.ext_uh(R12, R4);
    s.ld_imm(R13, 0x27D8);
    s.ld_imm(R6, 0);
    s.cmp(R6, R12);
    s.br_d(Cond::Uge, exit, |s| s.and_i(R11, 15));
    s.ld_imm(R14, 0);
    s.bind(pack_loop);
    s.cmp(R6, R13);
    s.br(Cond::Uge, pack_zero_tail);
    s.ld_ub(R5, R8);
    s.sll_i(R5, 8);
    s.ld_uh(R4, R9);
    s.sra(R4, R11);
    s.or(R4, R5);
    s.st_h(R7, R4);
    s.jp_d(pack_next, |s| s.add_i(R8, 1));
    s.bind(pack_zero_tail);
    s.st_h(R7, R14);
    s.add_i(R8, 1);
    s.bind(pack_next);
    s.add_i(R9, 2);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_uh(R6, R4);
    s.cmp(R6, R12);
    s.br_d(Cond::Ult, pack_loop, |s| s.add_i(R7, 2));
    s.bind(exit);
    s.ret();
}

/// Compute fast-shading horizontal start (`SDRAM_CAL_XSTART`) and initialize mode-5 capture geometry (no args).
///
/// Starts from `CAL_ROI_LUT_MODE5`, applies `G_FBF_HOME_OFF / 16` when `G_FBF_CAL_VALID == 1`,
/// writes width `0xD80` / 4 lines to `G_CAL_SCAN_CFG`, sets CCD mode 5 and line period `0x528`,
/// and calls `CAL_RESET_SHADING_REGS`.
///
/// `0x0200859C..0x02008644` (168 bytes)
fn cal_fast_compute_xstart(s: &mut Section) {
    let neg_off_div16 = s.local();
    let store_neg_xstart = s.local();
    let pos_off_add = s.local();
    let commit_geometry = s.local();
    s.label(sym::CAL_FAST_COMPUTE_XSTART);
    s.ld_sym(R4, sym::CAL_ROI_LUT_MODE5, 0);
    s.ld_uh(R5, R4);
    s.ld_imm(R4, 0x420);
    s.st_h_d(R4, R5, 4);
    s.load_u8(R4, G_FBF_CAL_VALID);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, commit_geometry);
    s.load_u16_via(R7, R4, G_FBF_HOME_OFF);
    s.ext_h(R4, R7);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ge, pos_off_add, |s| s.mov(R5, R7));
    s.and_i(R7, 0x7FFF);
    s.ld_imm(R4, 0x8000);
    s.sub(R4, R7);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, neg_off_div16);
    s.add_i(R4, 15);
    s.bind(neg_off_div16);
    s.sra_i(R4, 4);
    s.ext_uh(R7, R4);
    s.ld_imm(R5, 0x420);
    s.ld_uh_d(R4, R5, 4);
    s.cmp(R4, R7);
    s.br_d(Cond::Ult, store_neg_xstart, |s| s.ld_imm(R4, 0));
    s.ld_uh_d(R4, R5, 4);
    s.sub(R4, R7);
    s.bind(store_neg_xstart);
    s.st_h_d(R5, R4, 4);
    s.jp(commit_geometry);
    s.bind(pos_off_add);
    s.ld_imm(R6, 0x420);
    s.srl_i(R5, 4);
    s.ld_uh_d(R4, R6, 4);
    s.add(R4, R5);
    s.st_h_d(R6, R4, 4);
    s.bind(commit_geometry);
    s.ld_addr(R6, SDRAM_CAL_XSTART);
    s.ld_imm(R5, 0x420);
    s.ld_uh_d(R4, R5, 4);
    s.st_h(R6, R4);
    s.ld_imm(R4, 0xD80);
    s.st_h_d(R5, R4, 6);
    s.add_i(R6, 2);
    s.st_h(R6, R4);
    s.ld_imm(R4, 4);
    s.st_h_d(R5, R4, 10);
    s.ld_imm(R4, 1);
    s.st_b_d(R5, R4, 1);
    s.ld_imm(R6, 5);
    s.call_d(sym::HW_SET_CCD_MODE_AND_TRIM, |s| s.ld_imm(R7, 1));
    s.ld_addr(R6, G_SCAN_STATE);
    s.ld_imm(R7, 0);
    s.call_d(sym::HW_SET_LINE_PERIOD, |s| s.ld_imm(R8, 5));
    s.call(sym::CAL_RESET_SHADING_REGS);
    s.ret();
}

/// Verify fast-shading lamp brightness against `G_CAL_FAST_GREEN_OK` (no args -> `R4` = `1` if `|diff| <= 9`, else `0`).
///
/// Captures 1 line of 160 pixels at `x_start + 0x96A` with shading disabled and averages the green channel.
/// Followed by an unreferenced trailing helper stub programming `ASIC_MOT_LINES`/`ASIC_SCAN_WIDTH`/`ASIC_BLK_*`.
///
/// `0x02008644..0x02008728` (228 bytes)
fn cal_verify_fast_green(s: &mut Section) {
    let sum_green_loop = s.local();
    let check_diff = s.local();
    let done = s.local();
    s.label(sym::CAL_VERIFY_FAST_GREEN);
    s.pushn(R0);
    s.ld_imm(R0, 0xA0);
    s.ld_imm(R5, 0x420);
    s.ld_uh_d(R4, R5, 4);
    s.add_i(R4, 0x96A);
    s.st_h_d(R5, R4, 4);
    s.st_h_d(R5, R0, 6);
    s.ld_imm(R4, 1);
    s.st_h_d(R5, R4, 10);
    s.st_b_d(R5, R4, 1);
    s.ld_imm(R6, 8);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.ld_imm(R5, 0x1DA80);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.ld_imm(R6, 0);
    s.store_u8(R4, ASIC_SH_SHIFT, R6);
    s.add_i(R4, 0x10);
    s.st_b(R4, R5);
    s.sub_i(R4, 0x40);
    s.st_b(R4, R6);
    s.sub_i(R4, 0x10);
    s.st_b(R4, R6);
    s.call_d(sym::CAL_EXEC_CAPTURE, |s| s.ld_imm(R6, 1));
    s.ld_addr(R7, SDRAM_CAL_RAW_SH);
    s.ld_imm(R6, 0);
    s.mov(R5, R6);
    s.bind(sum_green_loop);
    s.ld_ub_d(R4, R7, 1);
    s.add(R6, R4);
    s.ext_uh(R6, R6);
    s.mov(R4, R5);
    s.add_i(R4, 1);
    s.ext_ub(R5, R4);
    s.ext_uh(R4, R5);
    s.cmp(R4, R0);
    s.br_d(Cond::Ult, sum_green_loop, |s| s.add_i(R7, 3));
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R0));
    s.ext_uh(R6, R4);
    s.ld_imm(R4, 0x543);
    s.ld_ub(R4, R4);
    s.cmp(R4, R6);
    s.br_d(Cond::Ugt, check_diff, |s| s.sub(R4, R6));
    s.ld_imm(R4, 0x543);
    s.ld_ub(R4, R4);
    s.cmp(R4, R6);
    s.br_d(Cond::Uge, done, |s| s.ld_imm(R5, 1));
    s.sub(R6, R4);
    s.mov(R4, R6);
    s.bind(check_diff);
    s.cmp_i(R4, 9);
    s.br_d(Cond::Gt, done, |s| s.ld_imm(R5, 0));
    s.ld_imm(R5, 1);
    s.bind(done);
    s.mov(R4, R5);
    s.popn(R0);
    s.ret();
    s.ld_imm(R7, 0x420);
    s.ld_uh_d(R5, R7, 10);
    s.store_u32(R4, ASIC_MOT_LINES, R5);
    s.ld_w_d(R5, R7, 12);
    s.sub_i(R4, 0x204);
    s.st_w(R4, R5);
    s.ld_imm(R6, 0);
    s.store_u32(R4, G_REM_BLOCKS, R6);
    s.store_u32(R5, ASIC_BLK_CTRL, R6);
    s.ld_w_d(R4, R7, 0x10);
    s.st_w_d(R5, R4, 0x10);
    s.ld_imm(R5, 1);
    s.store_u32(R4, ASIC_BLK_TRAILER, R5);
    s.ret();
}

/// CPU busy-wait spin delay loop (`R6` = `u32` iteration count).
///
/// `0x02008728..0x02008738` (16 bytes)
fn cpu_spin_delay(s: &mut Section) {
    let spin_loop = s.local();
    let exit = s.local();
    s.label(sym::CPU_SPIN_DELAY);
    s.ld_imm(R4, 0);
    s.cmp(R4, R6);
    s.br_d(Cond::Uge, exit, |s| s.add_i(R4, 1));
    s.bind(spin_loop);
    s.cmp(R4, R6);
    s.br_d(Cond::Ult, spin_loop, |s| s.add_i(R4, 1));
    s.bind(exit);
    s.ret();
}

/// Read-modify-write an AFE RGB offset or gain parameter (`R6` = `u8` idx `1..=6`, `R7` = `u8` value).
///
/// Indices `1..=3` write R/G/B offset to bits 15:8 and `4..=6` write R/G/B gain to bits 5:0 of AFE
/// registers `0x78..0x7A` via `JT_AFE_PARAM_IDX_A`.
///
/// `0x02008738..0x020087CE` (150 bytes)
fn afe_write_param_idx(s: &mut Section) {
    let write_reg_78 = s.local();
    let write_reg_79 = s.local();
    let write_reg_7a = s.local();
    let commit_afe_reg = s.local();
    s.label(sym::AFE_WRITE_PARAM_IDX);
    s.pushn(R0);
    s.ext_ub(R4, R6);
    s.cmp_i(R4, 6);
    s.br_d(Cond::Ugt, sym::AFE_W_PARAM_DONE, |s| s.ext_ub(R0, R7));
    s.sll_i(R4, 2);
    s.ld_sym(R5, sym::JT_AFE_PARAM_IDX_A, 0);
    s.add(R4, R5);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    s.label(sym::AFE_W_PARAM_1);
    s.ld_imm(R6, 0x78);
    s.call_w(2, sym::AFE_REG_READ16_WRAP);
    s.mov(R7, R4);
    s.and_i(R7, 63);
    s.mov(R4, R0);
    s.sll_i(R4, 8);
    s.jp_d(write_reg_78, |s| s.or(R7, R4));
    s.label(sym::AFE_W_PARAM_2);
    s.ld_imm(R6, 0x79);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.mov(R7, R4);
    s.and_i(R7, 63);
    s.mov(R4, R0);
    s.sll_i(R4, 8);
    s.jp_d(write_reg_79, |s| s.or(R7, R4));
    s.label(sym::AFE_W_PARAM_3);
    s.ld_imm(R6, 0x7A);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.mov(R7, R4);
    s.and_i(R7, 63);
    s.mov(R4, R0);
    s.sll_i(R4, 8);
    s.jp_d(write_reg_7a, |s| s.or(R7, R4));
    s.label(sym::AFE_W_PARAM_4);
    s.ld_imm(R6, 0x78);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.mov(R7, R4);
    s.and_i(R7, 0xFF00);
    s.or(R7, R0);
    s.bind(write_reg_78);
    s.ld_imm(R6, 0x78);
    s.jp(commit_afe_reg);
    s.label(sym::AFE_W_PARAM_5);
    s.ld_imm(R6, 0x79);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.mov(R7, R4);
    s.and_i(R7, 0xFF00);
    s.or(R7, R0);
    s.bind(write_reg_79);
    s.ld_imm(R6, 0x79);
    s.jp(commit_afe_reg);
    s.label(sym::AFE_W_PARAM_6);
    s.ld_imm(R6, 0x7A);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.mov(R7, R4);
    s.and_i(R7, 0xFF00);
    s.or(R7, R0);
    s.bind(write_reg_7a);
    s.ld_imm(R6, 0x7A);
    s.bind(commit_afe_reg);
    s.call(sym::AFE_REG_WRITE16_WRAP);
    s.label(sym::AFE_W_PARAM_DONE);
    s.popn(R0);
    s.ret();
}

/// Read an AFE RGB offset or gain parameter (`R6` = `u8` idx `1..=6` -> `R4` = `u8` value, `0` if `idx > 6`).
///
/// Dispatches via `JT_AFE_PARAM_IDX_B` on AFE registers `0x78..0x7A` (`1..=3` = bits 15:8, `4..=6` = bits 5:0).
///
/// `0x020087CE..0x02008818` (74 bytes)
fn afe_read_param_idx(s: &mut Section) {
    let read_offset_byte = s.local();
    let read_gain_6bit = s.local();
    s.label(sym::AFE_READ_PARAM_IDX);
    s.ext_ub(R4, R6);
    s.cmp_i(R4, 6);
    s.br_d(Cond::Ugt, sym::AFE_R_PARAM_DONE, |s| s.ld_imm(R5, 0));
    s.sll_i(R4, 2);
    s.ld_sym(R6, sym::JT_AFE_PARAM_IDX_B, 0);
    s.add(R4, R6);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    s.label(sym::AFE_R_PARAM_1);
    s.ld_imm(R6, 0x78);
    s.jp(read_offset_byte);
    s.label(sym::AFE_R_PARAM_2);
    s.ld_imm(R6, 0x79);
    s.jp(read_offset_byte);
    s.label(sym::AFE_R_PARAM_3);
    s.ld_imm(R6, 0x7A);
    s.bind(read_offset_byte);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.ext_uh(R5, R4);
    s.jp_d(sym::AFE_R_PARAM_DONE, |s| s.srl_i(R5, 8));
    s.label(sym::AFE_R_PARAM_4);
    s.ld_imm(R6, 0x78);
    s.jp(read_gain_6bit);
    s.label(sym::AFE_R_PARAM_5);
    s.ld_imm(R6, 0x79);
    s.jp(read_gain_6bit);
    s.label(sym::AFE_R_PARAM_6);
    s.ld_imm(R6, 0x7A);
    s.bind(read_gain_6bit);
    s.call(sym::AFE_REG_READ16_WRAP);
    s.mov(R5, R4);
    s.and_i(R5, 63);
    s.label(sym::AFE_R_PARAM_DONE);
    s.ext_ub(R4, R5);
    s.ret();
}

/// Read a 16-bit AFE register via `AFE_SPI_READ16` (`R6` = `u8` reg addr -> `R4` = `u16` data).
///
/// `0x02008818..0x02008822` (10 bytes)
fn afe_reg_read16(s: &mut Section) {
    s.label(sym::AFE_REG_READ16);
    s.call_d(sym::AFE_SPI_READ16, |s| s.ext_ub(R6, R6));
    s.ext_uh(R4, R4);
    s.ret();
}

/// Write a 16-bit AFE register via `AFE_SPI_WRITE16` (`R6` = `u8` reg addr, `R7` = `u16` data).
///
/// `0x02008822..0x0200882C` (10 bytes)
fn afe_reg_write16(s: &mut Section) {
    s.label(sym::AFE_REG_WRITE16);
    s.ext_ub(R6, R6);
    s.call_d(sym::AFE_SPI_WRITE16, |s| s.ext_uh(R7, R7));
    s.ret();
}

/// Thin forwarding wrapper around `AFE_REG_WRITE16` (`R6` = `u8` reg addr, `R7` = `u16` data).
///
/// `0x0200882C..0x02008834` (8 bytes)
fn afe_reg_write16_wrap(s: &mut Section) {
    s.label(sym::AFE_REG_WRITE16_WRAP);
    s.ext_ub(R6, R6);
    s.call_d(sym::AFE_REG_WRITE16, |s| s.ext_uh(R7, R7));
    s.ret();
}

/// Thin forwarding wrapper around `AFE_REG_READ16` (`R6` = `u8` reg addr -> `R4` = `u16` data).
///
/// `0x02008834..0x0200883C` (8 bytes)
fn afe_reg_read16_wrap(s: &mut Section) {
    s.label(sym::AFE_REG_READ16_WRAP);
    s.call_d(sym::AFE_REG_READ16, |s| s.ext_ub(R6, R6));
    s.ext_uh(R4, R4);
    s.ret();
}

/// Write a 32-bit value to two consecutive 16-bit AFE registers (`R6` = `u8` low reg, `R7` = `u32` data).
///
/// Writes `data[15:0]` to `R6` and `data[31:16]` to `(R6 + 1) & 0xFF`.
///
/// `0x0200883C..0x0200885E` (34 bytes)
fn afe_reg_write32(s: &mut Section) {
    s.label(sym::AFE_REG_WRITE32);
    s.pushn(R3);
    s.mov(R2, R7);
    s.ext_ub(R1, R6);
    s.ext_uh(R7, R7);
    s.ld_sym(R3, sym::AFE_REG_WRITE16, 0);
    s.call_reg_d(R3, |s| s.mov(R6, R1));
    s.add_i(R1, 1);
    s.ext_ub(R1, R1);
    s.srl_i(R2, 16);
    s.mov(R6, R1);
    s.call_reg_d(R3, |s| s.mov(R7, R2));
    s.popn(R3);
    s.ret();
}

/// Read a 32-bit value from two consecutive 16-bit AFE registers (`R6` = `u8` low reg -> `R4` = `u32` data).
///
/// Reads high 16 bits from `(R6 + 1) & 0xFF` and low 16 bits from `R6`.
///
/// `0x0200885E..0x02008882` (36 bytes)
fn afe_reg_read32(s: &mut Section) {
    s.label(sym::AFE_REG_READ32);
    s.pushn(R3);
    s.ext_ub(R2, R6);
    s.mov(R6, R2);
    s.add_i(R6, 1);
    s.ld_sym(R3, sym::AFE_REG_READ16, 0);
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
