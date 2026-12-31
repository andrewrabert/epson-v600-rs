//! Auto-calibration, lamp reference, exposure search & AFE wake/standby (`0x0200_2000..0x0200_2E3A`).

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Emit auto-calibration, factory lamp reference, exposure search, and AFE wake/standby routines.
pub fn emit_cal_auto(s: &mut Section) {
    text_entry_ret_pad(s);
    irq_motor_aux_noop(s);
    cmd_1e_46_auto_cal(s);
    cal_gain_and_offset(s);
    cal_factory_lamp_ref(s);
    cmd_1e_04_cal_status(s);
    cal_bright_step(s);
    cal_reset_gains(s);
    cal_measure_and_step_gains(s);
    cal_update_gain_ch(s);
    cal_lut_search_gain(s);
    cal_offset_sar(s);
    cal_offset_capture(s);
    cal_offset_avg_and_step(s);
    cal_update_off_ch(s);
    cal_search_exposure(s);
    lamp_cal_pwm(s);
    cal_set_and_read_afe_param(s);
    hw_afe_cold_boot_init(s);
    hw_afe_wake_init(s);
    hw_afe_ensure_active_for_scan(s);
    hw_afe_wake_delay(s);
    hw_afe_stop_and_standby(s);
    hw_set_line_period(s);
}

/// 29-instruction `ret` padding sled at the start of `.text` preserving ROM/SDRAM layout alignment.
///
/// `0x02002000..0x0200203A` (58 bytes)
fn text_entry_ret_pad(s: &mut Section) {
    s.label(sym::TEXT_ENTRY_RET_PAD);
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
    s.ret();
}

/// No-op auxiliary motor IRQ handler stub (returns immediately).
///
/// `0x0200203A..0x0200203C` (2 bytes)
fn irq_motor_aux_noop(s: &mut Section) {
    s.label(sym::IRQ_MOTOR_AUX_NOOP);
    s.ret();
}

/// Wire command `1E 46` (host auto-calibration): read 12-byte params, run gain/offset cal, latch results (no args).
///
/// Stores CCD mode (`G_CAL_RUN_PARAMS+1`) and 24-bit line period (`+8`), runs `CAL_GAIN_AND_OFFSET(1)`,
/// updates `G_SENSOR_STATE` (`0`/`1`/`3`), and copies `G_CAL_GAIN_*`/`G_CAL_OFF_*` to `G_AFE_GAIN_R`/`G_AFE_OFF_R`.
///
/// `0x0200203C..0x02002122` (230 bytes)
fn cmd_1e_46_auto_cal(s: &mut Section) {
    let finish_cal_status = s.local();
    let peak_below_thresh = s.local();
    let store_sensor_state = s.local();
    let copy_afe_results = s.local();
    s.label(sym::CMD_1E_46_AUTO_CAL);
    s.pushn(R2);
    s.ld_sym(R2, sym::USB_SEND_ACK, 0);
    s.call_reg(R2);
    s.ld_addr(R1, G_USB_IO_BUF);
    s.mov(R6, R1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 12));
    s.call_reg(R2);
    s.ld_addr(R6, G_CAL_RUN_PARAMS);
    s.ld_ub(R4, R1);
    s.st_b_d(R6, R4, 1);
    s.ld_ub_d(R5, R1, 4);
    s.sll_i(R5, 16);
    s.ld_ub_d(R4, R1, 3);
    s.sll_i(R4, 8);
    s.or(R5, R4);
    s.ld_ub_d(R4, R1, 2);
    s.or(R5, R4);
    s.st_w_d(R6, R5, 8);
    s.ld_addr(R1, G_SENSOR_STATE);
    s.ld_imm(R4, 2);
    s.st_b(R1, R4);
    s.ld_addr(R5, G_FAST_MODE_FLAG);
    s.bset(R5, 0, 7);
    s.call_d(sym::CAL_GAIN_AND_OFFSET, |s| s.ld_imm(R6, 1));
    s.st_b(R1, R4);
    s.load_u8(R4, G_CAL_ITER_CNT);
    s.cmp_i(R4, 29);
    s.br_d(Cond::Ugt, finish_cal_status, |s| s.ld_imm(R4, 3));
    s.st_b(R1, R4);
    s.bind(finish_cal_status);
    s.ld_addr(R5, G_FAST_MODE_FLAG);
    s.bclr(R5, 0, 7);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_LED_BLINK_DIV, R5);
    s.load_u8_via(R4, R6, G_SENSOR_STATE);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, copy_afe_results);
    s.load_u8_via(R4, R5, G_CAL_PEAK_RGB.byte_at(0));
    s.cmp_i(R4, 0x80);
    s.br(Cond::Ule, peak_below_thresh);
    s.ld_ub_d(R4, R5, 1);
    s.cmp_i(R4, 0x80);
    s.br(Cond::Ule, peak_below_thresh);
    s.ld_ub_d(R4, R5, 2);
    s.cmp_i(R4, 0x80);
    s.br_d(Cond::Ule, store_sensor_state, |s| s.ld_imm(R5, 0));
    s.ld_imm(R4, 1);
    s.st_b(R6, R4);
    s.jp(copy_afe_results);
    s.bind(peak_below_thresh);
    s.ld_imm(R5, 0);
    s.bind(store_sensor_state);
    s.store_u8(R4, G_SENSOR_STATE, R5);
    s.bind(copy_afe_results);
    s.ld_addr(R5, G_AFE_OFF_R);
    s.load_u8(R4, G_CAL_GAIN_R);
    s.st_f8(R5, R4, G_AFE_GAIN_R.from_base(G_AFE_OFF_R));
    s.load_u8(R4, G_CAL_GAIN_G);
    s.st_b_d(R5, R4, 7);
    s.load_u8(R4, G_CAL_GAIN_B);
    s.st_b_d(R5, R4, 8);
    s.load_u8(R4, G_CAL_OFF_R);
    s.st_h(R5, R4);
    s.load_u8(R4, G_CAL_OFF_G);
    s.st_h_d(R5, R4, 2);
    s.load_u8(R4, G_CAL_OFF_B);
    s.st_h_d(R5, R4, 4);
    s.popn(R2);
    s.ret();
}

/// Run iterative AFE gain convergence (<=10 steps) and dark-offset SAR (`R6` = `u8` `inline_1e04_poll` -> `R4` = `1` if all RGB converged).
///
/// Configures CCD mode and line period from `G_CAL_RUN_PARAMS`, resets gains via `CAL_RESET_GAINS`,
/// loops `CAL_BRIGHT_STEP` until `G_CAL_GAIN_DONE_MASK == 7`, then runs `CAL_OFFSET_SAR`.
///
/// `0x02002122..0x020021FE` (220 bytes)
fn cal_gain_and_offset(s: &mut Section) {
    let inline_poll_gain_loop = s.local();
    let inline_poll_next_iter = s.local();
    let full_poll_gain_loop = s.local();
    let run_offset_sar = s.local();
    s.label(sym::CAL_GAIN_AND_OFFSET);
    s.pushn(R2);
    s.ext_ub(R2, R6);
    s.ld_addr(R1, G_CAL_RUN_PARAMS);
    s.ld_ub_d(R6, R1, 1);
    s.call_d(sym::HW_SET_CCD_MODE_AND_TRIM, |s| s.ld_imm(R7, 1));
    s.ld_ub_d(R8, R1, 1);
    s.ld_w_d(R6, R1, 8);
    s.call_d(sym::HW_SET_LINE_PERIOD, |s| s.ld_imm(R7, 0));
    s.call_d(sym::CAL_RESET_GAINS, |s| s.ld_imm(R0, 0));
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_CAL_GAIN_DONE_MASK, R5);
    s.store_u8(R4, G_LED_BLINK_DIV, R5);
    s.st_b_d(R1, R0, 4);
    s.st_b_d(R1, R0, 3);
    s.st_b_d(R1, R0, 2);
    s.st_b_d(R1, R0, 7);
    s.st_b_d(R1, R0, 6);
    s.st_b_d(R1, R0, 5);
    s.ld_addr(R1, G_CAL_GAIN_DONE_MASK);
    s.cmp_i(R2, 1);
    s.br_d(Cond::Ne, full_poll_gain_loop, |s| s.ext_ub(R2, R5));
    s.bind(inline_poll_gain_loop);
    s.call(sym::CAL_BRIGHT_STEP);
    s.load_u8(R4, G_CAL_GAIN_DONE_MASK);
    s.cmp_i(R4, 7);
    s.br(Cond::Eq, run_offset_sar);
    s.call(sym::USB_POLL_RX);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, inline_poll_next_iter, |s| s.mov(R4, R0));
    s.store_u8(R1, G_CMD_RX_HDR.byte_at(0), R2);
    s.st_b_d(R1, R2, 1);
    s.mov(R6, R1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 2));
    s.ld_ub(R4, R1);
    s.cmp_i(R4, 30);
    s.br_d(Cond::Ne, inline_poll_next_iter, |s| s.mov(R4, R0));
    s.ld_ub_d(R4, R1, 1);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, inline_poll_next_iter, |s| s.mov(R4, R0));
    s.call(sym::CMD_1E_04_CAL_STATUS);
    s.mov(R4, R0);
    s.bind(inline_poll_next_iter);
    s.add_i(R4, 1);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 9);
    s.br(Cond::Ule, inline_poll_gain_loop);
    s.jp(run_offset_sar);
    s.bind(full_poll_gain_loop);
    s.call(sym::CAL_POLL_AND_SERVICE_USB_CMD);
    s.call(sym::CAL_BRIGHT_STEP);
    s.ld_ub(R4, R1);
    s.cmp_i(R4, 7);
    s.br_d(Cond::Eq, run_offset_sar, |s| s.mov(R4, R0));
    s.add_i(R4, 1);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 9);
    s.br(Cond::Ule, full_poll_gain_loop);
    s.bind(run_offset_sar);
    s.call(sym::CAL_OFFSET_SAR);
    s.load_u8(R4, G_CAL_GAIN_DONE_MASK);
    s.mov(R5, R4);
    s.xor_i(R5, 7);
    s.not(R4, R5);
    s.add_i(R4, 1);
    s.or(R4, R5);
    s.mov(R5, R4);
    s.srl_i(R5, 31);
    s.ld_imm(R4, 1);
    s.sub(R4, R5);
    s.popn(R2);
    s.ret();
}

/// Run factory/boot lamp reference calibration (`R6` = `u8` CCD mode `2..=5`, `R7` = `u16` period -> `R4` = `1` if green converged).
///
/// Populates the reference block at `G_A8_GAIN_R` (`0x480`) including mode factor, RGB gains/peaks,
/// minimum-gain channel & peak, and line period. On convergence runs `CAL_OFFSET_SAR`;
/// on failure resets `G_CCD_PERIOD`/`G_SHUTTER_*` and programs fallback AFE gains `0x3F` / offsets `0x80`.
///
/// `0x020021FE..0x020024A0` (674 bytes)
fn cal_factory_lamp_ref(s: &mut Section) {
    let check_mode_45 = s.local();
    let mode_4_factor = s.local();
    let load_a8_base = s.local();
    let store_mode_factor = s.local();
    let init_ref_loop = s.local();
    let gain_ref_loop = s.local();
    let check_green_converged = s.local();
    let ok_pick_g_min = s.local();
    let ok_cmp_b_min = s.local();
    let ok_run_offset_sar = s.local();
    let fallback_defaults = s.local();
    let fb_pick_g_min = s.local();
    let fb_cmp_b_min = s.local();
    let fb_write_afe_defaults = s.local();
    let exit = s.local();
    s.label(sym::CAL_FACTORY_LAMP_REF);
    s.pushn(R3);
    s.sub_sp(1);
    s.ext_ub(R3, R6);
    s.ext_uh(R7, R7);
    s.st_sp_w(R7, 0);
    s.ld_addr(R1, G_CAL_RUN_PARAMS);
    s.st_b_d(R1, R3, 1);
    s.st_w_d(R1, R7, 8);
    s.mov(R6, R3);
    s.call_d(sym::HW_SET_CCD_MODE_AND_TRIM, |s| s.ld_imm(R7, 1));
    s.ld_sp_w(R6, 0);
    s.ld_imm(R7, 0);
    s.call_d(sym::HW_SET_LINE_PERIOD, |s| s.mov(R8, R3));
    s.call_d(sym::CAL_RESET_GAINS, |s| s.ld_imm(R0, 0));
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_CAL_GAIN_DONE_MASK, R5);
    s.store_u8(R4, G_LED_BLINK_DIV, R5);
    s.ld_sym(R2, sym::CAL_SET_AND_READ_AFE_PARAM, 0);
    s.ld_imm(R6, 1);
    s.ld_imm(R7, 0x80);
    s.call_reg_d(R2, |s| s.mov(R8, R0));
    s.ld_imm(R6, 2);
    s.ld_imm(R7, 0x80);
    s.call_reg_d(R2, |s| s.mov(R8, R0));
    s.ld_imm(R6, 3);
    s.ld_imm(R7, 0x80);
    s.call_reg_d(R2, |s| s.mov(R8, R0));
    s.st_b_d(R1, R0, 4);
    s.st_b_d(R1, R0, 3);
    s.st_b_d(R1, R0, 2);
    s.st_b_d(R1, R0, 7);
    s.st_b_d(R1, R0, 6);
    s.st_b_d(R1, R0, 5);
    s.ld_addr(R4, G_A8_GAIN_R);
    s.st_b_d(R4, R0, 6);
    s.st_b_d(R4, R0, 7);
    s.st_b_d(R4, R0, 8);
    s.st_b(R4, R0);
    s.st_b_d(R4, R0, 1);
    s.st_b_d(R4, R0, 2);
    s.st_h_d(R4, R0, 12);
    s.st_b_d(R4, R0, 3);
    s.st_b_d(R4, R0, 9);
    s.st_b_d(R4, R0, 10);
    s.ld_imm(R5, 0x64);
    s.st_b_d(R4, R5, 4);
    s.ld_imm(R5, 2);
    s.st_b_d(R4, R5, 5);
    s.cmp_i(R3, 3);
    s.br_d(Cond::Eq, store_mode_factor, |s| s.cmp_i(R3, 3));
    s.br_d(Cond::Gt, check_mode_45, |s| s.cmp_i(R3, 4));
    s.cmp_i(R3, 2);
    s.br_d(Cond::Eq, store_mode_factor, |s| s.ld_imm(R5, 1));
    s.jp(init_ref_loop);
    s.bind(check_mode_45);
    s.br_d(Cond::Eq, mode_4_factor, |s| s.cmp_i(R3, 5));
    s.br_d(Cond::Eq, load_a8_base, |s| s.ld_imm(R5, 4));
    s.jp(init_ref_loop);
    s.bind(mode_4_factor);
    s.ld_imm(R5, 3);
    s.bind(load_a8_base);
    s.ld_addr(R4, G_A8_GAIN_R);
    s.bind(store_mode_factor);
    s.st_b_d(R4, R5, 3);
    s.bind(init_ref_loop);
    s.ld_addr(R4, G_A8_GAIN_R);
    s.ld_sp_w(R5, 0);
    s.st_h_d(R4, R5, 12);
    s.ld_addr(R1, G_CAL_SCAN_CFG);
    s.bind(gain_ref_loop);
    s.call(sym::CAL_POLL_AND_SERVICE_USB_CMD);
    s.ld_imm(R4, 0x134);
    s.st_h_d(R1, R4, 4);
    s.ld_imm(R4, 0x80);
    s.st_h_d(R1, R4, 6);
    s.ld_imm(R4, 4);
    s.st_h_d(R1, R4, 10);
    s.ld_imm(R4, 1);
    s.st_b_d(R1, R4, 1);
    s.ld_imm(R6, 8);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.ld_imm(R5, 0x11000);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.call_d(sym::CAL_EXEC_CAPTURE, |s| s.ld_imm(R6, 0));
    s.call_d(sym::CAL_MEASURE_AND_STEP_GAINS, |s| s.ld_imm(R6, 1));
    s.load_u8(R4, G_CAL_GAIN_DONE_MASK);
    s.cmp_i(R4, 7);
    s.br_d(Cond::Eq, check_green_converged, |s| s.mov(R4, R0));
    s.add_i(R4, 1);
    s.ext_ub(R0, R4);
    s.cmp_i(R0, 6);
    s.br(Cond::Ule, gain_ref_loop);
    s.bind(check_green_converged);
    s.load_u8(R4, G_CAL_GAIN_DONE_MASK);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, fallback_defaults);
    s.ld_addr(R6, G_A8_GAIN_R);
    s.load_u8_via(R7, R4, G_CAL_GAIN_R);
    s.st_b(R6, R7);
    s.load_u8(R4, G_CAL_GAIN_G);
    s.st_b_d(R6, R4, 1);
    s.load_u8(R4, G_CAL_GAIN_B);
    s.st_b_d(R6, R4, 2);
    s.ext_ub(R5, R7);
    s.ld_ub_d(R4, R6, 1);
    s.cmp(R5, R4);
    s.br(Cond::Uge, ok_pick_g_min);
    s.st_b_d(R6, R7, 10);
    s.ld_ub_d(R4, R6, 6);
    s.st_b_d(R6, R4, 9);
    s.jp(ok_cmp_b_min);
    s.bind(ok_pick_g_min);
    s.ld_addr(R4, G_A8_GAIN_R);
    s.ld_ub_d(R5, R4, 1);
    s.st_b_d(R4, R5, 10);
    s.ld_ub_d(R5, R4, 7);
    s.st_b_d(R4, R5, 9);
    s.bind(ok_cmp_b_min);
    s.ld_addr(R6, G_A8_GAIN_R);
    s.ld_ub_d(R5, R6, 10);
    s.ld_ub_d(R4, R6, 2);
    s.cmp(R5, R4);
    s.br(Cond::Ult, ok_run_offset_sar);
    s.ld_ub_d(R4, R6, 2);
    s.st_b_d(R6, R4, 10);
    s.ld_ub_d(R4, R6, 8);
    s.st_b_d(R6, R4, 9);
    s.bind(ok_run_offset_sar);
    s.call(sym::CAL_OFFSET_SAR);
    s.jp_d(exit, |s| s.ld_imm(R4, 1));
    s.bind(fallback_defaults);
    s.ld_addr(R4, G_CCD_PERIOD);
    s.ld_sp_w(R5, 0);
    s.st_w(R4, R5);
    s.st_f32(R4, R5, G_SHUTTER_R.from_base(G_CCD_PERIOD));
    s.st_f32(R4, R5, G_SHUTTER_G.from_base(G_CCD_PERIOD));
    s.st_f32(R4, R5, G_SHUTTER_B.from_base(G_CCD_PERIOD));
    s.ld_addr(R5, G_AFE_OFF_R);
    s.ld_imm(R4, 0x3F);
    s.st_f8(R5, R4, G_AFE_GAIN_R.from_base(G_AFE_OFF_R));
    s.st_b_d(R5, R4, 7);
    s.st_b_d(R5, R4, 8);
    s.ld_imm(R4, 0x80);
    s.st_h(R5, R4);
    s.st_h_d(R5, R4, 2);
    s.st_h_d(R5, R4, 4);
    s.ld_addr(R6, G_A8_GAIN_R);
    s.load_u8_via(R7, R4, G_CAL_GAIN_R);
    s.st_b(R6, R7);
    s.load_u8(R4, G_CAL_GAIN_G);
    s.st_b_d(R6, R4, 1);
    s.load_u8(R4, G_CAL_GAIN_B);
    s.st_b_d(R6, R4, 2);
    s.ext_ub(R5, R7);
    s.ld_ub_d(R4, R6, 1);
    s.cmp(R5, R4);
    s.br(Cond::Uge, fb_pick_g_min);
    s.st_b_d(R6, R7, 10);
    s.ld_ub_d(R4, R6, 6);
    s.st_b_d(R6, R4, 9);
    s.jp(fb_cmp_b_min);
    s.bind(fb_pick_g_min);
    s.ld_addr(R4, G_A8_GAIN_R);
    s.ld_ub_d(R5, R4, 1);
    s.st_b_d(R4, R5, 10);
    s.ld_ub_d(R5, R4, 7);
    s.st_b_d(R4, R5, 9);
    s.bind(fb_cmp_b_min);
    s.ld_addr(R6, G_A8_GAIN_R);
    s.ld_ub_d(R5, R6, 10);
    s.ld_ub_d(R4, R6, 2);
    s.cmp(R5, R4);
    s.br(Cond::Ult, fb_write_afe_defaults);
    s.ld_ub_d(R4, R6, 2);
    s.st_b_d(R6, R4, 10);
    s.ld_ub_d(R4, R6, 8);
    s.st_b_d(R6, R4, 9);
    s.bind(fb_write_afe_defaults);
    s.ld_sym(R1, sym::CAL_SET_AND_READ_AFE_PARAM, 0);
    s.ld_imm(R6, 1);
    s.ld_imm(R7, 0x80);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_imm(R6, 2);
    s.ld_imm(R7, 0x80);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_imm(R6, 3);
    s.ld_imm(R7, 0x80);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_imm(R6, 4);
    s.ld_imm(R7, 0x3F);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_imm(R6, 5);
    s.ld_imm(R7, 0x3F);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_imm(R6, 6);
    s.ld_imm(R7, 0x3F);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_imm(R4, 0);
    s.bind(exit);
    s.add_sp(1);
    s.popn(R3);
    s.ret();
}

/// Wire command `1E 04`: transmit 1-byte `G_SENSOR_STATE` to the host via `USB_BULK_WRITE` (no args).
///
/// `0x020024A0..0x020024B4` (20 bytes)
fn cmd_1e_04_cal_status(s: &mut Section) {
    s.label(sym::CMD_1E_04_CAL_STATUS);
    s.ld_addr(R6, G_USB_IO_BUF);
    s.load_u8(R4, G_SENSOR_STATE);
    s.st_b(R6, R4);
    s.call_d(sym::USB_BULK_WRITE, |s| s.ld_imm(R7, 1));
    s.ret();
}

/// Capture 4 lines of 8-bit bright ROI pixels from `CAL_ROI_LUT` and step RGB AFE gains (no args).
///
/// Configures `G_CAL_SCAN_CFG` from `CAL_ROI_LUT[G_CAL_RUN_PARAMS+1]`, captures to SDRAM `0x11000`,
/// and invokes `CAL_MEASURE_AND_STEP_GAINS(0)`.
///
/// `0x020024B4..0x0200250A` (86 bytes)
fn cal_bright_step(s: &mut Section) {
    s.label(sym::CAL_BRIGHT_STEP);
    s.ld_addr(R7, G_CAL_SCAN_CFG);
    s.ld_sym(R6, sym::CAL_ROI_LUT, 0);
    s.ld_addr(R4, G_CAL_RUN_PARAMS);
    s.ld_ub_d(R4, R4, 1);
    s.sll_i(R4, 3);
    s.mov(R5, R4);
    s.add(R5, R6);
    s.ld_uh(R5, R5);
    s.st_h_d(R7, R5, 4);
    s.add(R6, R4);
    s.ld_uh_d(R4, R6, 2);
    s.and_i(R4, 0xFFF8);
    s.st_h_d(R7, R4, 6);
    s.ld_imm(R4, 4);
    s.st_h_d(R7, R4, 10);
    s.ld_imm(R4, 8);
    s.st_b_d(R7, R4, 1);
    s.ld_imm(R6, 8);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.ld_imm(R5, 0x11000);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.call_d(sym::CAL_EXEC_CAPTURE, |s| s.ld_imm(R6, 0));
    s.call_d(sym::CAL_MEASURE_AND_STEP_GAINS, |s| s.ld_imm(R6, 0));
    s.ret();
}

/// Zero stationary motor step registers, shading regs, and RGB AFE gains `4..=6` (no args).
///
/// Sets `ASIC_MOT_STEPS = 1`, clears `G_MOT_FLAGS_SAVE` and `G_CAL_GAIN_R/G/B`, calls
/// `CAL_RESET_SHADING_REGS`, and writes `0` to AFE params 4, 5, and 6.
///
/// `0x0200250A..0x02002566` (92 bytes)
fn cal_reset_gains(s: &mut Section) {
    s.label(sym::CAL_RESET_GAINS);
    s.pushn(R3);
    s.ld_addr(R5, ASIC_MOT_ACCEL);
    s.ld_imm(R4, 1);
    s.st_f32(R5, R4, ASIC_MOT_STEPS.from_base(ASIC_MOT_ACCEL));
    s.ld_imm(R4, 0);
    s.st_f16(R5, R4, ASIC_MOT_LEAD.from_base(ASIC_MOT_ACCEL));
    s.st_h(R5, R4);
    s.st_f16(R5, R4, ASIC_MOT_DECEL.from_base(ASIC_MOT_ACCEL));
    s.st_f16(R5, R4, ASIC_MOT_RLEN.from_base(ASIC_MOT_ACCEL));
    s.store_u8(R5, G_MOT_FLAGS_SAVE, R4);
    s.store_u8(R1, G_CAL_GAIN_R, R4);
    s.store_u8(R2, G_CAL_GAIN_G, R4);
    s.store_u8(R3, G_CAL_GAIN_B, R4);
    s.call(sym::CAL_RESET_SHADING_REGS);
    s.ld_ub(R7, R1);
    s.ld_sym(R1, sym::CAL_SET_AND_READ_AFE_PARAM, 0);
    s.ld_imm(R6, 4);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_ub(R7, R2);
    s.ld_imm(R6, 5);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_ub(R7, R3);
    s.ld_imm(R6, 6);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.popn(R3);
    s.ret();
}

/// Measure 4-line RGB peaks from `SDRAM_SH_BASE` and step AFE gains (`R6` = `u8` `save_peaks_to_a8`).
///
/// Computes per-channel peaks (`G_CAL_PEAK_RGB`, clamped `>= 1`) and the minimum 20-column green window
/// average (`G_CAL_ITER_CNT`), calls `CAL_UPDATE_GAIN_CH` for R/G/B, marks stalled gains done in
/// `G_CAL_GAIN_DONE_MASK` after >2 unchanged iterations, and writes new RGB gains to AFE params `4..=6`.
///
/// `0x02002566..0x020027A2` (572 bytes)
fn cal_measure_and_step_gains(s: &mut Section) {
    let col_avg_loop = s.local();
    let meas_green_ch = s.local();
    let accum_green_win = s.local();
    let finish_green_win = s.local();
    let reset_green_win = s.local();
    let meas_blue_ch = s.local();
    let next_col = s.local();
    let clamp_peaks = s.local();
    let clamp_peak_g = s.local();
    let clamp_peak_b = s.local();
    let store_peaks = s.local();
    let step_rgb_gains = s.local();
    let check_g_stall = s.local();
    let check_b_stall = s.local();
    let apply_afe_gains = s.local();
    s.label(sym::CAL_MEASURE_AND_STEP_GAINS);
    s.pushn(R3);
    s.sub_sp(4);
    s.ext_ub(R6, R6);
    s.st_sp_w(R6, 4);
    s.ld_addr(R6, G_CAL_SCAN_CFG);
    s.ld_uh_d(R5, R6, 8);
    s.ld_imm(R4, 3);
    s.mltu_h(R5, R4);
    s.ld_from_sreg(R2, SpecialReg::Alr);
    s.mov(R3, R2);
    s.sll_i(R3, 1);
    s.mov(R0, R3);
    s.ld_imm(R4, 0);
    s.st_sp_b(R4, 0);
    s.st_sp_b(R4, 1);
    s.st_sp_b(R4, 2);
    s.ld_i8(R5, 0xFF);
    s.store_u8(R4, G_CAL_ITER_CNT, R5);
    s.ld_imm(R7, 0);
    s.st_sp_w(R7, 12);
    s.ld_addr(R1, SDRAM_SH_BASE);
    s.st_sp_w(R7, 8);
    s.ld_uh_d(R4, R6, 8);
    s.cmp(R4, R7);
    s.br_d(Cond::Ule, clamp_peaks, |s| s.add(R0, R2));
    s.bind(col_avg_loop);
    s.ld_ub(R4, R1);
    s.mov(R5, R1);
    s.add(R5, R2);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R5, R1);
    s.add(R5, R3);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R5, R1);
    s.add(R5, R0);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R6, R4);
    s.srl_i(R6, 2);
    s.ld_sp_ub(R4, 0);
    s.cmp(R4, R6);
    s.br(Cond::Uge, meas_green_ch);
    s.st_sp_b(R6, 0);
    s.bind(meas_green_ch);
    s.add_i(R1, 1);
    s.ld_ub(R4, R1);
    s.mov(R5, R1);
    s.add(R5, R2);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R5, R1);
    s.add(R5, R3);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R5, R1);
    s.add(R5, R0);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R6, R4);
    s.srl_i(R6, 2);
    s.ld_sp_ub(R4, 1);
    s.cmp(R4, R6);
    s.br(Cond::Uge, accum_green_win);
    s.st_sp_b(R6, 1);
    s.bind(accum_green_win);
    s.ld_sp_w(R4, 12);
    s.cmp_i(R4, 19);
    s.br_d(Cond::Ugt, finish_green_win, |s| s.ld_imm(R5, 0));
    s.add_i(R4, 1);
    s.ext_uh(R4, R4);
    s.st_sp_w(R4, 12);
    s.mov(R4, R7);
    s.add(R4, R6);
    s.jp_d(meas_blue_ch, |s| s.ext_uh(R7, R4));
    s.bind(finish_green_win);
    s.st_sp_w(R5, 12);
    s.mov(R6, R7);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 0x14));
    s.ext_uh(R7, R4);
    s.load_u8_via(R5, R6, G_CAL_ITER_CNT);
    s.ext_ub(R4, R7);
    s.cmp(R5, R4);
    s.br(Cond::Ule, reset_green_win);
    s.st_b(R6, R7);
    s.bind(reset_green_win);
    s.ld_imm(R7, 0);
    s.bind(meas_blue_ch);
    s.add_i(R1, 1);
    s.ld_ub(R4, R1);
    s.mov(R5, R1);
    s.add(R5, R2);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R5, R1);
    s.add(R5, R3);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R5, R1);
    s.add(R5, R0);
    s.ld_ub(R5, R5);
    s.add(R4, R5);
    s.mov(R6, R4);
    s.srl_i(R6, 2);
    s.ld_sp_ub(R4, 2);
    s.cmp(R4, R6);
    s.br(Cond::Uge, next_col);
    s.st_sp_b(R6, 2);
    s.bind(next_col);
    s.ld_sp_w(R4, 8);
    s.add_i(R4, 1);
    s.ext_uh(R4, R4);
    s.st_sp_w(R4, 8);
    s.ld_addr(R4, G_CAL_SCAN_CFG);
    s.ld_uh_d(R4, R4, 8);
    s.ld_sp_w(R5, 8);
    s.cmp(R4, R5);
    s.br_d(Cond::Ugt, col_avg_loop, |s| s.add_i(R1, 1));
    s.bind(clamp_peaks);
    s.ld_sp_ub(R4, 0);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, clamp_peak_g, |s| s.ld_imm(R4, 1));
    s.st_sp_b(R4, 0);
    s.bind(clamp_peak_g);
    s.ld_sp_ub(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, clamp_peak_b, |s| s.ld_imm(R4, 1));
    s.st_sp_b(R4, 1);
    s.bind(clamp_peak_b);
    s.ld_sp_ub(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, store_peaks, |s| s.ld_imm(R4, 1));
    s.st_sp_b(R4, 2);
    s.bind(store_peaks);
    s.ld_addr(R4, G_CAL_PEAK_RGB);
    s.ld_sp_ub(R7, 0);
    s.st_b(R4, R7);
    s.ld_sp_ub(R6, 1);
    s.st_b_d(R4, R6, 1);
    s.ld_sp_ub(R5, 2);
    s.st_b_d(R4, R5, 2);
    s.ld_sp_w(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, step_rgb_gains);
    s.ld_addr(R4, G_A8_GAIN_R);
    s.st_b_d(R4, R7, 6);
    s.st_b_d(R4, R6, 7);
    s.st_b_d(R4, R5, 8);
    s.bind(step_rgb_gains);
    s.ld_addr(R3, G_CAL_GAIN_R);
    s.ld_sp_ub(R7, 0);
    s.load_u16_via(R9, R1, G_SHADING_TARGETS.half_at(0));
    s.ld_sym(R2, sym::CAL_UPDATE_GAIN_CH, 0);
    s.mov(R6, R3);
    s.call_reg_d(R2, |s| s.ld_imm(R8, 0));
    s.ld_sp_ub(R7, 1);
    s.ld_uh_d(R9, R1, 2);
    s.ld_addr(R6, G_CAL_GAIN_G);
    s.call_reg_d(R2, |s| s.ld_imm(R8, 1));
    s.ld_sp_ub(R7, 2);
    s.ld_uh_d(R9, R1, 4);
    s.ld_addr(R6, G_CAL_GAIN_B);
    s.call_reg_d(R2, |s| s.ld_imm(R8, 2));
    s.ld_addr(R6, G_CAL_RUN_PARAMS);
    s.ld_ub(R5, R3);
    s.ld_ub_d(R4, R6, 2);
    s.cmp(R5, R4);
    s.br(Cond::Ne, check_g_stall);
    s.ld_ub_d(R4, R6, 5);
    s.add_i(R4, 1);
    s.st_b_d(R6, R4, 5);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 2);
    s.br(Cond::Ule, check_g_stall);
    s.ld_addr(R5, G_CAL_GAIN_DONE_MASK);
    s.bset(R5, 0, 0);
    s.bind(check_g_stall);
    s.load_u8(R4, G_CAL_GAIN_R);
    s.st_b_d(R6, R4, 2);
    s.load_u8_via(R5, R4, G_CAL_GAIN_G);
    s.ld_ub_d(R4, R6, 3);
    s.cmp(R5, R4);
    s.br(Cond::Ne, check_b_stall);
    s.ld_ub_d(R4, R6, 6);
    s.add_i(R4, 1);
    s.st_b_d(R6, R4, 6);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 2);
    s.br(Cond::Ule, check_b_stall);
    s.ld_addr(R5, G_CAL_GAIN_DONE_MASK);
    s.bset(R5, 0, 1);
    s.bind(check_b_stall);
    s.ld_addr(R6, G_CAL_RUN_PARAMS);
    s.load_u8(R4, G_CAL_GAIN_G);
    s.st_b_d(R6, R4, 3);
    s.load_u8_via(R5, R4, G_CAL_GAIN_B);
    s.ld_ub_d(R4, R6, 4);
    s.cmp(R5, R4);
    s.br(Cond::Ne, apply_afe_gains);
    s.ld_ub_d(R4, R6, 7);
    s.add_i(R4, 1);
    s.st_b_d(R6, R4, 7);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 2);
    s.br(Cond::Ule, apply_afe_gains);
    s.ld_addr(R5, G_CAL_GAIN_DONE_MASK);
    s.bset(R5, 0, 2);
    s.bind(apply_afe_gains);
    s.load_u8_via(R5, R2, G_CAL_GAIN_B);
    s.ld_addr(R4, G_CAL_RUN_PARAMS);
    s.st_b_d(R4, R5, 4);
    s.load_u8_via(R7, R4, G_CAL_GAIN_R);
    s.ld_sym(R1, sym::CAL_SET_AND_READ_AFE_PARAM, 0);
    s.ld_imm(R6, 4);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.load_u8_via(R7, R4, G_CAL_GAIN_G);
    s.ld_imm(R6, 5);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.ld_ub(R7, R2);
    s.ld_imm(R6, 6);
    s.call_reg_d(R1, |s| s.ld_imm(R8, 0));
    s.add_sp(4);
    s.popn(R3);
    s.ret();
}

/// Check one channel's peak against `[0xD2..=0xEC]` and update gain (`R6` = gain ptr, `R7` = `u8` peak, `R8` = `u8` ch `0..=2`).
///
/// Clears bit `R8` in `G_CAL_GAIN_DONE_MASK`; marks bit `R8` set when in range, otherwise calls
/// `CAL_LUT_SEARCH_GAIN` toward target `0xE2` unless already clamped at gain `63` or `0`.
///
/// `0x020027A2..0x020027F0` (78 bytes)
fn cal_update_gain_ch(s: &mut Section) {
    let check_too_bright = s.local();
    let search_new_gain = s.local();
    let mark_ch_done = s.local();
    let exit = s.local();
    s.label(sym::CAL_UPDATE_GAIN_CH);
    s.ext_ub(R9, R7);
    s.ext_ub(R8, R8);
    s.ld_addr(R7, G_CAL_GAIN_DONE_MASK);
    s.ld_i8(R5, !0x01);
    s.rl(R5, R8);
    s.ld_ub(R4, R7);
    s.and(R4, R5);
    s.st_b(R7, R4);
    s.ld_imm(R5, 0xE2);
    s.cmp_i(R9, 0xD1);
    s.br(Cond::Gt, check_too_bright);
    s.ld_ub(R4, R6);
    s.cmp_i(R4, 62);
    s.br_d(Cond::Ugt, exit, |s| s.mov(R7, R9));
    s.jp(search_new_gain);
    s.bind(check_too_bright);
    s.ld_imm(R4, 0xEC);
    s.cmp(R9, R4);
    s.br(Cond::Le, mark_ch_done);
    s.ld_ub(R4, R6);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.mov(R7, R9));
    s.bind(search_new_gain);
    s.call_d(sym::CAL_LUT_SEARCH_GAIN, |s| s.mov(R8, R5));
    s.jp(exit);
    s.bind(mark_ch_done);
    s.ld_addr(R6, G_CAL_GAIN_DONE_MASK);
    s.ld_imm(R5, 1);
    s.sll(R5, R8);
    s.ld_ub(R4, R6);
    s.or(R4, R5);
    s.st_b(R6, R4);
    s.bind(exit);
    s.ret();
}

/// Compute next AFE gain code from `AFE_GAIN_X1000` LUT (`R6` = gain ptr, `R7` = `u8` peak, `R8` = `u16` target).
///
/// Scales `AFE_GAIN_X1000[*R6] * target / max(peak, 1)`, selects the highest LUT index `<=` desired
/// (clamped to `0x3F`), forces `-1` if `peak > target` produced the same code, and writes back `*R6`.
///
/// `0x020027F0..0x02002872` (130 bytes)
fn cal_lut_search_gain(s: &mut Section) {
    let compute_desired_gain = s.local();
    let lut_scan_loop = s.local();
    let lut_scan_done = s.local();
    let ensure_step_down = s.local();
    let store_gain = s.local();
    s.label(sym::CAL_LUT_SEARCH_GAIN);
    s.pushn(R2);
    s.mov(R1, R6);
    s.ext_ub(R0, R7);
    s.cmp_i(R0, 0);
    s.br_d(Cond::Ne, compute_desired_gain, |s| s.ext_uh(R2, R8));
    s.ld_imm(R0, 1);
    s.bind(compute_desired_gain);
    s.ld_ub(R4, R1);
    s.sll_i(R4, 1);
    s.ld_sym(R5, sym::AFE_GAIN_X1000, 0);
    s.add(R4, R5);
    s.ld_uh(R4, R4);
    s.mltu_h(R2, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.call_d(sym::RT_UDIVMOD32, |s| s.mov(R7, R0));
    s.mov(R6, R4);
    s.ld_sym(R4, sym::AFE_GAIN_X1000_LAST, 0);
    s.ld_uh(R4, R4);
    s.ld_imm(R5, 0x3F);
    s.cmp(R6, R4);
    s.br_d(Cond::Ugt, ensure_step_down, |s| s.ext_uh(R4, R0));
    s.ld_imm(R5, 0);
    s.ld_sym(R8, sym::AFE_GAIN_X1000, 0);
    s.ld_imm(R7, 0x3F);
    s.mov(R4, R5);
    s.bind(lut_scan_loop);
    s.sll_i(R4, 1);
    s.add(R4, R8);
    s.ld_uh(R4, R4);
    s.cmp(R6, R4);
    s.br_d(Cond::Ult, lut_scan_done, |s| s.mov(R4, R5));
    s.add_i(R4, 1);
    s.ext_ub(R5, R4);
    s.cmp(R5, R7);
    s.br_d(Cond::Ule, lut_scan_loop, |s| s.mov(R4, R5));
    s.bind(lut_scan_done);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Eq, ensure_step_down, |s| s.ext_uh(R4, R0));
    s.mov(R4, R5);
    s.sub_i(R4, 1);
    s.ext_ub(R5, R4);
    s.ext_uh(R4, R0);
    s.bind(ensure_step_down);
    s.cmp(R4, R2);
    s.br(Cond::Ule, store_gain);
    s.ld_ub(R4, R1);
    s.cmp(R4, R5);
    s.br_d(Cond::Ne, store_gain, |s| s.mov(R4, R5));
    s.sub_i(R4, 1);
    s.ext_ub(R5, R4);
    s.bind(store_gain);
    s.st_b(R1, R5);
    s.popn(R2);
    s.ret();
}

/// 8-bit successive-approximation (SAR) calibration of RGB AFE dark offsets `G_CAL_OFF_R/G/B` (no args).
///
/// Tests bits `0x80` down to `0x01` in parallel on unconverged channels (`G_CAL_OFF_DONE_MASK`),
/// writing AFE params `1..=3`, capturing dark pixels (`CAL_OFFSET_CAPTURE`), and stepping via
/// `CAL_OFFSET_AVG_AND_STEP` until all three channels converge (`mask == 7`).
///
/// `0x02002872..0x02002914` (162 bytes)
fn cal_offset_sar(s: &mut Section) {
    let sar_bit_loop = s.local();
    let try_bit_g = s.local();
    let try_bit_b = s.local();
    let write_afe_offsets = s.local();
    let exit = s.local();
    s.label(sym::CAL_OFFSET_SAR);
    s.pushn(R3);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_CAL_OFF_DONE_MASK, R5);
    s.ld_imm(R0, 0x80);
    s.store_u8(R4, G_CAL_OFF_R, R5);
    s.store_u8(R4, G_CAL_OFF_G, R5);
    s.store_u8(R4, G_CAL_OFF_B, R5);
    s.ld_addr(R1, G_CAL_OFF_DONE_MASK);
    s.ld_addr(R3, G_CAL_OFF_G);
    s.ld_sym(R2, sym::CAL_SET_AND_READ_AFE_PARAM, 0);
    s.ld_ub(R4, R1);
    s.and_i(R4, 1);
    s.bind(sar_bit_loop);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, try_bit_g, |s| s.mov(R6, R0));
    s.load_u8_via(R4, R5, G_CAL_OFF_R);
    s.or(R6, R4);
    s.st_b(R5, R6);
    s.bind(try_bit_g);
    s.ld_ub(R4, R1);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, try_bit_b, |s| s.mov(R5, R0));
    s.ld_ub(R4, R3);
    s.or(R5, R4);
    s.st_b(R3, R5);
    s.bind(try_bit_b);
    s.ld_ub(R4, R1);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, write_afe_offsets);
    s.load_u8_via(R5, R4, G_CAL_OFF_B);
    s.mov(R6, R0);
    s.or(R6, R5);
    s.st_b(R4, R6);
    s.bind(write_afe_offsets);
    s.load_u8_via(R7, R4, G_CAL_OFF_R);
    s.ld_imm(R6, 1);
    s.call_reg_d(R2, |s| s.ld_imm(R8, 0));
    s.ld_ub(R7, R3);
    s.ld_imm(R6, 2);
    s.call_reg_d(R2, |s| s.ld_imm(R8, 0));
    s.load_u8_via(R7, R4, G_CAL_OFF_B);
    s.ld_imm(R6, 3);
    s.call_reg_d(R2, |s| s.ld_imm(R8, 0));
    s.call(sym::CAL_POLL_AND_SERVICE_USB_CMD);
    s.call(sym::CAL_OFFSET_CAPTURE);
    s.call_d(sym::CAL_OFFSET_AVG_AND_STEP, |s| s.mov(R6, R0));
    s.ld_ub(R4, R1);
    s.cmp_i(R4, 7);
    s.br_d(Cond::Eq, exit, |s| s.srl_i(R0, 1));
    s.cmp_i(R0, 0);
    s.br_d(Cond::Ne, sar_bit_loop, |s| s.and_i(R4, 1));
    s.bind(exit);
    s.popn(R3);
    s.ret();
}

/// Capture 4 lines of 16-bit optical-black pixels into SDRAM `0x11000` using `CAL_ROI_LUT` dark ROI (no args).
///
/// `0x02002914..0x02002964` (80 bytes)
fn cal_offset_capture(s: &mut Section) {
    s.label(sym::CAL_OFFSET_CAPTURE);
    s.ld_addr(R7, G_CAL_SCAN_CFG);
    s.ld_sym(R6, sym::CAL_ROI_LUT, 0);
    s.ld_addr(R4, G_CAL_RUN_PARAMS);
    s.ld_ub_d(R4, R4, 1);
    s.sll_i(R4, 3);
    s.mov(R5, R4);
    s.add(R5, R6);
    s.ld_uh_d(R5, R5, 4);
    s.st_h_d(R7, R5, 4);
    s.add(R6, R4);
    s.ld_uh_d(R4, R6, 6);
    s.st_h_d(R7, R4, 6);
    s.ld_imm(R4, 4);
    s.st_h_d(R7, R4, 10);
    s.ld_imm(R4, 1);
    s.st_b_d(R7, R4, 1);
    s.ld_imm(R6, 0x10);
    s.call_d(sym::CAL_CFG_SCAN, |s| s.ld_imm(R7, 1));
    s.ld_imm(R5, 0x11000);
    s.store_u32(R4, G_SCAN_BUF_ADDR, R5);
    s.call_d(sym::CAL_EXEC_CAPTURE, |s| s.ld_imm(R6, 0));
    s.ret();
}

/// Average 16-bit RGB dark pixels at `SDRAM_SH_BASE` and step SAR offsets (`R6` = `u8` current SAR bit).
///
/// Calls `CAL_UPDATE_OFF_CH` for R/G/B and stores the 16-bit channel means into `SDRAM_CAL_OB_R/G/B`.
///
/// `0x02002964..0x02002A1A` (182 bytes)
fn cal_offset_avg_and_step(s: &mut Section) {
    let sum_rgb_loop = s.local();
    let div_and_update = s.local();
    s.label(sym::CAL_OFFSET_AVG_AND_STEP);
    s.pushn(R2);
    s.sub_sp(3);
    s.ext_ub(R2, R6);
    s.ld_imm(R6, 0);
    s.st_sp_w(R6, 8);
    s.st_sp_w(R6, 4);
    s.st_sp_w(R6, 0);
    s.ld_addr(R5, G_CAL_SCAN_CFG);
    s.ld_uh_d(R4, R5, 8);
    s.ld_uh_d(R5, R5, 10);
    s.mltu_h(R4, R5);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.ext_uh(R0, R4);
    s.ld_addr(R7, SDRAM_SH_BASE);
    s.cmp(R6, R0);
    s.br(Cond::Uge, div_and_update);
    s.bind(sum_rgb_loop);
    s.ld_uh(R4, R7);
    s.ld_sp_w(R5, 0);
    s.add(R4, R5);
    s.st_sp_w(R4, 0);
    s.add_i(R7, 2);
    s.ld_uh(R4, R7);
    s.ld_sp_w(R5, 4);
    s.add(R4, R5);
    s.st_sp_w(R4, 4);
    s.add_i(R7, 2);
    s.ld_uh(R4, R7);
    s.ld_sp_w(R5, 8);
    s.add(R4, R5);
    s.st_sp_w(R4, 8);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_uh(R6, R4);
    s.cmp(R6, R0);
    s.br_d(Cond::Ult, sum_rgb_loop, |s| s.add_i(R7, 2));
    s.bind(div_and_update);
    s.ld_sym(R1, sym::RT_UDIVMOD32, 0);
    s.ld_sp_w(R6, 0);
    s.call_reg_d(R1, |s| s.mov(R7, R0));
    s.st_sp_w(R4, 0);
    s.ld_sp_w(R6, 4);
    s.call_reg_d(R1, |s| s.mov(R7, R0));
    s.st_sp_w(R4, 4);
    s.ld_sp_w(R6, 8);
    s.call_reg_d(R1, |s| s.mov(R7, R0));
    s.st_sp_w(R4, 8);
    s.ld_sp_uh(R7, 0);
    s.ld_sym(R1, sym::CAL_UPDATE_OFF_CH, 0);
    s.ld_addr(R6, G_CAL_OFF_R);
    s.ld_imm(R8, 0);
    s.call_reg_d(R1, |s| s.mov(R9, R2));
    s.ld_sp_uh(R7, 4);
    s.ld_addr(R6, G_CAL_OFF_G);
    s.ld_imm(R8, 1);
    s.call_reg_d(R1, |s| s.mov(R9, R2));
    s.ld_sp_uh(R7, 8);
    s.ld_addr(R6, G_CAL_OFF_B);
    s.ld_imm(R8, 2);
    s.call_reg_d(R1, |s| s.mov(R9, R2));
    s.ld_addr(R7, SDRAM_CAL_OB_R);
    s.ld_sp_uh(R4, 0);
    s.st_h(R7, R4);
    s.add_i(R7, 2);
    s.ld_sp_uh(R4, 4);
    s.st_h(R7, R4);
    s.add_i(R7, 2);
    s.ld_sp_uh(R4, 8);
    s.st_h(R7, R4);
    s.add_sp(3);
    s.popn(R2);
    s.ret();
}

/// Update one channel's SAR offset byte (`R6` = off ptr, `R7` = `u16` mean, `R8` = `u8` ch `0..=2`, `R9` = `u8` SAR bit).
///
/// Keeps bit `R9` set if `mean <= 0x3FF`, marks `G_CAL_OFF_DONE_MASK` bit `R8` if `0x400..=0x600`,
/// or clears bit `R9` in `*R6` if `mean > 0x600`.
///
/// `0x02002A1A..0x02002A52` (56 bytes)
fn cal_update_off_ch(s: &mut Section) {
    let mark_off_done = s.local();
    let exit = s.local();
    s.label(sym::CAL_UPDATE_OFF_CH);
    s.mov(R11, R6);
    s.ext_uh(R7, R7);
    s.ext_ub(R8, R8);
    s.ld_addr(R6, G_CAL_OFF_DONE_MASK);
    s.ld_i8(R5, !0x01);
    s.rl(R5, R8);
    s.ld_ub(R4, R6);
    s.and(R4, R5);
    s.st_b(R6, R4);
    s.cmp_i(R7, 0x3FF);
    s.br_d(Cond::Ule, exit, |s| s.ext_ub(R9, R9));
    s.cmp_i(R7, 0x600);
    s.br_d(Cond::Ule, mark_off_done, |s| s.ld_imm(R5, 1));
    s.not(R5, R9);
    s.ld_ub(R4, R11);
    s.and(R4, R5);
    s.st_b(R11, R4);
    s.jp(exit);
    s.bind(mark_off_done);
    s.sll(R5, R8);
    s.ld_ub(R4, R6);
    s.or(R4, R5);
    s.st_b(R6, R4);
    s.bind(exit);
    s.ret();
}

/// Search FBF lamp PWM exposure (`R6` = `u8` mode `2..=5`, `R7` = `u16` period, `R8` = `u8` lamp tag, `R9` = `u8` lamp sel).
///
/// Computes scaling ratios from `G_A8_GAIN_R` and iterates up to 7 descending duty steps (`LAMP_CAL_PWM` +
/// `CAL_GAIN_AND_OFFSET(0)`) until all three RGB gains satisfy `AFE_GAIN_X1000 > 0x5A2`, recording
/// final exposure and iteration count in `G_CAL_EXP_SEARCH+8/+12`.
///
/// `0x02002A52..0x02002BD6` (388 bytes)
fn cal_search_exposure(s: &mut Section) {
    let check_mode_45 = s.local();
    let mode_3_factor = s.local();
    let mode_4_factor = s.local();
    let store_mode_factor = s.local();
    let compute_ref_ratios = s.local();
    let exposure_step_loop = s.local();
    let next_exposure_step = s.local();
    let exit = s.local();
    s.label(sym::CAL_SEARCH_EXPOSURE);
    s.pushn(R3);
    s.sub_sp(7);
    s.ext_ub(R11, R6);
    s.ext_uh(R7, R7);
    s.st_sp_w(R7, 0);
    s.ext_ub(R9, R9);
    s.st_sp_w(R9, 4);
    s.ld_addr(R5, G_CAL_EXP_SEARCH);
    s.ld_imm(R6, 0);
    s.st_w_d(R5, R6, 8);
    s.ld_imm(R4, 0x16);
    s.st_b(R5, R4);
    s.ld_i8(R4, 0xE2);
    s.st_b_d(R5, R4, 3);
    s.st_b_d(R5, R8, 2);
    s.ld_imm(R0, 0x73);
    s.st_b_d(R5, R6, 12);
    s.cmp_i(R11, 3);
    s.br_d(Cond::Eq, mode_3_factor, |s| s.cmp_i(R11, 3));
    s.br_d(Cond::Gt, check_mode_45, |s| s.cmp_i(R11, 4));
    s.cmp_i(R11, 2);
    s.br_d(Cond::Eq, store_mode_factor, |s| s.ld_imm(R5, 1));
    s.jp(compute_ref_ratios);
    s.bind(check_mode_45);
    s.br_d(Cond::Eq, mode_4_factor, |s| s.cmp_i(R11, 5));
    s.br_d(Cond::Eq, store_mode_factor, |s| s.ld_imm(R5, 4));
    s.jp(compute_ref_ratios);
    s.bind(mode_3_factor);
    s.jp_d(store_mode_factor, |s| s.ld_imm(R5, 2));
    s.bind(mode_4_factor);
    s.ld_imm(R5, 3);
    s.bind(store_mode_factor);
    s.ld_addr(R4, G_CAL_EXP_SEARCH);
    s.st_b_d(R4, R5, 1);
    s.bind(compute_ref_ratios);
    s.ld_addr(R2, G_CAL_EXP_SEARCH);
    s.ld_sp_w(R4, 0);
    s.st_h_d(R2, R4, 4);
    s.ld_addr(R1, G_A8_GAIN_R);
    s.ld_ub_d(R4, R1, 3);
    s.mov(R6, R4);
    s.sll_i(R6, 2);
    s.add(R6, R4);
    s.ld_ub_d(R7, R2, 1);
    s.ld_sym(R3, sym::RT_SDIV32, 0);
    s.call_reg_d(R3, |s| s.sll_i(R6, 1));
    s.ext_ub(R4, R4);
    s.st_sp_w(R4, 8);
    s.ld_uh_d(R6, R1, 12);
    s.ld_imm(R5, 10);
    s.mltu_h(R6, R5);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_uh_d(R7, R2, 4);
    s.call_reg(R3);
    s.ext_uh(R4, R4);
    s.st_sp_w(R4, 0x18);
    s.ld_ub_d(R4, R1, 4);
    s.st_sp_w(R4, 12);
    s.ld_ub_d(R4, R2, 3);
    s.mov(R6, R4);
    s.sll_i(R6, 2);
    s.add(R6, R4);
    s.ld_ub_d(R7, R1, 9);
    s.call_reg_d(R3, |s| s.sll_i(R6, 1));
    s.ext_uh(R4, R4);
    s.st_sp_w(R4, 0x10);
    s.ld_sym(R5, sym::AFE_GAIN_X1000, 0);
    s.ld_ub_d(R4, R1, 10);
    s.sll_i(R4, 1);
    s.add(R4, R5);
    s.ld_uh(R6, R4);
    s.ld_imm(R4, 10);
    s.mltu_h(R6, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_ub(R4, R2);
    s.sll_i(R4, 1);
    s.add(R4, R5);
    s.ld_uh(R7, R4);
    s.call_reg_d(R3, |s| s.ld_imm(R1, 0));
    s.ext_uh(R4, R4);
    s.st_sp_w(R4, 0x14);
    s.ld_sym(R3, sym::AFE_GAIN_X1000, 0);
    s.mov(R4, R0);
    s.bind(exposure_step_loop);
    s.sub_i(R4, 0x14);
    s.ext_ub(R0, R4);
    s.ld_sp_w(R5, 8);
    s.ld_sp_w(R4, 0x18);
    s.mlt_w(R5, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_sp_w(R5, 12);
    s.mlt_w(R6, R5);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_sp_w(R4, 0x10);
    s.mlt_w(R6, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_sp_w(R5, 0x14);
    s.mlt_w(R6, R5);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_imm(R4, 1);
    s.mlt_w(R6, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.mlt_w(R6, R0);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_imm(R7, 0xF4240);
    s.call(sym::RT_UDIVMOD32);
    s.ld_uh_d(R6, R2, 4);
    s.mlt_w(R6, R4);
    s.ld_from_sreg(R6, SpecialReg::Alr);
    s.ld_imm(R7, 0x64);
    s.call(sym::RT_UDIVMOD32);
    s.st_w_d(R2, R4, 8);
    s.ld_sp_w(R7, 0);
    s.ld_sp_w(R8, 4);
    s.call_d(sym::LAMP_CAL_PWM, |s| s.mov(R6, R4));
    s.ld_imm(R6, 0);
    s.call(sym::CAL_GAIN_AND_OFFSET);
    s.st_b_d(R2, R1, 12);
    s.load_u8(R4, G_CAL_GAIN_R);
    s.sll_i(R4, 1);
    s.add(R4, R3);
    s.ld_uh(R4, R4);
    s.cmp_i(R4, 0x5A2);
    s.br_d(Cond::Ule, next_exposure_step, |s| s.mov(R4, R1));
    s.load_u8(R4, G_CAL_GAIN_G);
    s.sll_i(R4, 1);
    s.add(R4, R3);
    s.ld_uh(R4, R4);
    s.cmp_i(R4, 0x5A2);
    s.br_d(Cond::Ule, next_exposure_step, |s| s.mov(R4, R1));
    s.load_u8(R4, G_CAL_GAIN_B);
    s.sll_i(R4, 1);
    s.add(R4, R3);
    s.ld_uh(R4, R4);
    s.cmp_i(R4, 0x5A2);
    s.br_d(Cond::Ugt, exit, |s| s.mov(R4, R1));
    s.bind(next_exposure_step);
    s.add_i(R4, 1);
    s.ext_ub(R1, R4);
    s.cmp_i(R1, 6);
    s.br_d(Cond::Ule, exposure_step_loop, |s| s.mov(R4, R0));
    s.bind(exit);
    s.add_sp(7);
    s.popn(R3);
    s.ret();
}

/// Set calibration FBF lamp GPIO or PWM duty (`R6` = `u32` exposure, `R7` = `u16` period, `R8` = `u8` `0`=main/`1`=sub/`2`=dual).
///
/// Scales `duty = exposure * 10 / 3`; drives GPIO off when `exposure == 0`, full-on when `exposure >= period`,
/// or programs `LAMP_PWM_SET` on channel 0, channel 1, or both.
///
/// `0x02002BD6..0x02002C7E` (168 bytes)
fn lamp_cal_pwm(s: &mut Section) {
    let check_dual_lamp = s.local();
    let dual_check_full_on = s.local();
    let dual_set_pwm = s.local();
    let main_lamp_cfg = s.local();
    let main_set_gpio = s.local();
    let main_set_pwm = s.local();
    let sub_lamp_cfg = s.local();
    let sub_check_full_on = s.local();
    let sub_set_gpio = s.local();
    let sub_set_pwm = s.local();
    let call_lamp_pwm_set = s.local();
    let exit = s.local();
    s.label(sym::LAMP_CAL_PWM);
    s.pushn(R3);
    s.sub_sp(1);
    s.mov(R2, R6);
    s.ext_uh(R0, R7);
    s.ext_ub(R1, R8);
    s.sll_i(R6, 2);
    s.add(R6, R2);
    s.sll_i(R6, 1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 3));
    s.cmp_i(R1, 1);
    s.br_d(Cond::Eq, sub_lamp_cfg, |s| s.mov(R3, R4));
    s.br_d(Cond::Gt, check_dual_lamp, |s| s.cmp_i(R1, 2));
    s.cmp_i(R1, 0);
    s.br_d(Cond::Eq, main_lamp_cfg, |s| s.cmp_i(R2, 0));
    s.jp(exit);
    s.bind(check_dual_lamp);
    s.br_d(Cond::Ne, exit, |s| s.cmp_i(R2, 0));
    s.br_d(Cond::Ne, dual_check_full_on, |s| s.cmp(R2, R0));
    s.call_d(sym::LAMP_FBF_MAIN_GPIO, |s| s.mov(R6, R2));
    s.jp_d(sub_set_gpio, |s| s.mov(R6, R2));
    s.bind(dual_check_full_on);
    s.br_d(Cond::Ult, dual_set_pwm, |s| s.ld_imm(R1, 1));
    s.call_d(sym::LAMP_FBF_MAIN_GPIO, |s| s.ld_imm(R6, 1));
    s.jp_d(sub_set_gpio, |s| s.ld_imm(R6, 1));
    s.bind(dual_set_pwm);
    s.st_sp_w(R1, 0);
    s.ld_sym(R2, sym::LAMP_PWM_SET, 0);
    s.ld_imm(R6, 0);
    s.mov(R7, R1);
    s.mov(R8, R1);
    s.call_reg_d(R2, |s| s.mov(R9, R4));
    s.st_sp_w(R1, 0);
    s.mov(R6, R1);
    s.mov(R7, R1);
    s.mov(R8, R1);
    s.call_reg_d(R2, |s| s.mov(R9, R3));
    s.jp(exit);
    s.bind(main_lamp_cfg);
    s.br_d(Cond::Eq, main_set_gpio, |s| s.mov(R6, R2));
    s.cmp(R2, R0);
    s.br_d(Cond::Ult, main_set_pwm, |s| s.ld_imm(R8, 1));
    s.ld_imm(R6, 1);
    s.bind(main_set_gpio);
    s.call(sym::LAMP_FBF_MAIN_GPIO);
    s.jp(exit);
    s.bind(main_set_pwm);
    s.st_sp_w(R8, 0);
    s.jp_d(call_lamp_pwm_set, |s| s.ld_imm(R6, 0));
    s.bind(sub_lamp_cfg);
    s.cmp_i(R2, 0);
    s.br_d(Cond::Ne, sub_check_full_on, |s| s.cmp(R2, R0));
    s.jp_d(sub_set_gpio, |s| s.mov(R6, R2));
    s.bind(sub_check_full_on);
    s.br_d(Cond::Ult, sub_set_pwm, |s| s.ld_imm(R8, 1));
    s.ld_imm(R6, 1);
    s.bind(sub_set_gpio);
    s.call(sym::LAMP_FBF_SUB_GPIO);
    s.jp(exit);
    s.bind(sub_set_pwm);
    s.st_sp_w(R8, 0);
    s.mov(R6, R8);
    s.bind(call_lamp_pwm_set);
    s.mov(R7, R8);
    s.call_d(sym::LAMP_PWM_SET, |s| s.mov(R9, R3));
    s.bind(exit);
    s.add_sp(1);
    s.popn(R3);
    s.ret();
}

/// Write an AFE offset/gain param (`R6` = idx `1..=6`, `R7` = `u16` val, `R8` = `u8` mirror to `G_AFE_OFF_R`/`G_AFE_GAIN_R`).
///
/// Calls `AFE_WRITE_PARAM_IDX` and dispatches via `JT_CAL_LAMP_PWM_0` when `R8 != 0`.
/// Followed immediately by its unreferenced read counterpart (`AFE_READ_PARAM_IDX` + `JT_CAL_LAMP_PWM_1`).
///
/// `0x02002C7E..0x02002D44` (198 bytes)
fn cal_set_and_read_afe_param(s: &mut Section) {
    s.label(sym::CAL_SET_AND_READ_AFE_PARAM);
    s.pushn(R2);
    s.ext_ub(R0, R6);
    s.ext_uh(R2, R7);
    s.ext_ub(R1, R8);
    s.ext_ub(R7, R2);
    s.call_d(sym::AFE_WRITE_PARAM_IDX, |s| s.mov(R6, R0));
    s.cmp_i(R1, 0);
    s.br_d(Cond::Eq, sym::CAL_AFE_W_DONE, |s| s.cmp_i(R0, 6));
    s.br_d(Cond::Ugt, sym::CAL_AFE_W_DONE, |s| s.mov(R4, R0));
    s.sll_i(R4, 2);
    s.ld_sym(R5, sym::JT_CAL_LAMP_PWM_0, 0);
    s.add(R4, R5);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    s.label(sym::CAL_AFE_W_CASE_1);
    s.store_u16(R4, G_AFE_OFF_R, R2);
    s.jp(sym::CAL_AFE_W_DONE);
    s.label(sym::CAL_AFE_W_CASE_2);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_h_d(R4, R2, 2);
    s.jp(sym::CAL_AFE_W_DONE);
    s.label(sym::CAL_AFE_W_CASE_3);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_h_d(R4, R2, 4);
    s.jp(sym::CAL_AFE_W_DONE);
    s.label(sym::CAL_AFE_W_CASE_4);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_f8(R4, R2, G_AFE_GAIN_R.from_base(G_AFE_OFF_R));
    s.jp(sym::CAL_AFE_W_DONE);
    s.label(sym::CAL_AFE_W_CASE_5);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_b_d(R4, R2, 7);
    s.jp(sym::CAL_AFE_W_DONE);
    s.label(sym::CAL_AFE_W_CASE_6);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_b_d(R4, R2, 8);
    s.label(sym::CAL_AFE_W_DONE);
    s.popn(R2);
    s.ret();
    s.pushn(R1);
    s.ext_ub(R0, R6);
    s.ext_ub(R1, R7);
    s.call_d(sym::AFE_READ_PARAM_IDX, |s| s.mov(R6, R0));
    s.cmp_i(R1, 0);
    s.br_d(Cond::Eq, sym::CAL_AFE_R_DONE, |s| s.ext_ub(R5, R4));
    s.cmp_i(R0, 6);
    s.br_d(Cond::Ugt, sym::CAL_AFE_R_DONE, |s| s.mov(R4, R0));
    s.sll_i(R4, 2);
    s.ld_sym(R6, sym::JT_CAL_LAMP_PWM_1, 0);
    s.add(R4, R6);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    s.label(sym::CAL_AFE_R_CASE_1);
    s.store_u16(R4, G_AFE_OFF_R, R5);
    s.jp(sym::CAL_AFE_R_DONE);
    s.label(sym::CAL_AFE_R_CASE_2);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_h_d(R4, R5, 2);
    s.jp(sym::CAL_AFE_R_DONE);
    s.label(sym::CAL_AFE_R_CASE_3);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_h_d(R4, R5, 4);
    s.jp(sym::CAL_AFE_R_DONE);
    s.label(sym::CAL_AFE_R_CASE_4);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_f8(R4, R5, G_AFE_GAIN_R.from_base(G_AFE_OFF_R));
    s.jp(sym::CAL_AFE_R_DONE);
    s.label(sym::CAL_AFE_R_CASE_5);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_b_d(R4, R5, 7);
    s.jp(sym::CAL_AFE_R_DONE);
    s.label(sym::CAL_AFE_R_CASE_6);
    s.ld_addr(R4, G_AFE_OFF_R);
    s.st_b_d(R4, R5, 8);
    s.label(sym::CAL_AFE_R_DONE);
    s.popn(R1);
    s.ret();
}

/// Cold-boot AFE init wrapper: calls `HW_AFE_INIT_AND_SELFTEST` (plus trailing unreferenced `0x70 = 0` stub).
///
/// `0x02002D44..0x02002D56` (18 bytes)
fn hw_afe_cold_boot_init(s: &mut Section) {
    s.label(sym::HW_AFE_COLD_BOOT_INIT);
    s.call(sym::HW_AFE_INIT_AND_SELFTEST);
    s.ret();
    s.ld_imm(R6, 0x70);
    s.call_d(sym::AFE_REG_WRITE16_WRAP, |s| s.ld_imm(R7, 0));
    s.ret();
}

/// Wake-from-sleep AFE init wrapper: calls `HW_AFE_INIT_AND_SELFTEST` (no args).
///
/// `0x02002D56..0x02002D5C` (6 bytes)
fn hw_afe_wake_init(s: &mut Section) {
    s.label(sym::HW_AFE_WAKE_INIT);
    s.call(sym::HW_AFE_INIT_AND_SELFTEST);
    s.ret();
}

/// Ensure AFE is active and sync-clocked before a scan (`R6` = `u8` unused).
///
/// If `ASIC_MOT_SYNC` bit 0 is clear, calls `HW_AFE_ACTIVE` and sets bit 0; waits `0x2710` ticks
/// and clears `G_RTC_FLAGS` bit 1.
///
/// `0x02002D5C..0x02002D88` (44 bytes)
fn hw_afe_ensure_active_for_scan(s: &mut Section) {
    let afe_already_active = s.local();
    s.label(sym::HW_AFE_ENSURE_ACTIVE_FOR_SCAN);
    s.pushn(R0);
    s.ext_ub(R6, R6);
    s.load_u8_via(R4, R0, ASIC_MOT_SYNC);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, afe_already_active);
    s.bclr(R0, 0, 0);
    s.call(sym::HW_AFE_ACTIVE);
    s.bset(R0, 0, 0);
    s.bind(afe_already_active);
    s.ld_imm(R6, 0x2710);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_addr(R5, G_RTC_FLAGS);
    s.bclr(R5, 0, 1);
    s.popn(R0);
    s.ret();
}

/// Wake AFE if inactive and wait line-period-scaled analog settle delay (no args).
///
/// Delays by `ASIC_LINE_PERIOD` if `G_RTC_FLAGS` bit 1 is set, else `ASIC_LINE_PERIOD / 3`,
/// clears `G_RTC_FLAGS` bit 1, and waits an additional `0x3E8` ticks.
///
/// `0x02002D88..0x02002DDC` (84 bytes)
fn hw_afe_wake_delay(s: &mut Section) {
    let calc_settle_delay = s.local();
    let wait_settle_delay = s.local();
    s.label(sym::HW_AFE_WAKE_DELAY);
    s.pushn(R1);
    s.load_u32(R4, ASIC_LINE_PERIOD);
    s.ext_uh(R1, R4);
    s.load_u8_via(R4, R0, ASIC_MOT_SYNC);
    s.mov(R6, R4);
    s.and_i(R6, 1);
    s.cmp_i(R6, 0);
    s.br(Cond::Ne, calc_settle_delay);
    s.bclr(R0, 0, 0);
    s.call(sym::HW_AFE_ACTIVE);
    s.bset(R0, 0, 0);
    s.bind(calc_settle_delay);
    s.load_u8(R4, G_RTC_FLAGS);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, wait_settle_delay, |s| s.mov(R6, R1));
    s.mov(R6, R1);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 3));
    s.ext_uh(R4, R4);
    s.mov(R6, R4);
    s.bind(wait_settle_delay);
    s.call(sym::HW_DELAY_TIMER);
    s.ld_addr(R5, G_RTC_FLAGS);
    s.bclr(R5, 0, 1);
    s.ld_imm(R6, 0x3E8);
    s.call(sym::HW_DELAY_TIMER);
    s.popn(R1);
    s.ret();
}

/// Disable AFE sync clock (`ASIC_MOT_SYNC` bit 0), wait `ASIC_LINE_PERIOD / 10 + 500`, and enter standby (`R6` = `u8` mode).
///
/// `0x02002DDC..0x02002E0C` (48 bytes)
fn hw_afe_stop_and_standby(s: &mut Section) {
    s.label(sym::HW_AFE_STOP_AND_STANDBY);
    s.pushn(R1);
    s.ext_ub(R1, R6);
    s.clr_bit(R5, asic_bit::MOT_SYNC_AFE);
    s.load_u32_via(R6, R4, ASIC_LINE_PERIOD);
    s.call_d(sym::RT_UDIVMOD32, |s| s.ld_imm(R7, 10));
    s.add_i(R4, 0x1F4);
    s.ext_uh(R4, R4);
    s.call_d(sym::HW_DELAY_TIMER, |s| s.mov(R6, R4));
    s.call_d(sym::HW_AFE_STANDBY, |s| s.mov(R6, R1));
    s.popn(R1);
    s.ret();
}

/// Program `ASIC_LINE_PERIOD` clamped to `0x1F_FFFF` (`R6` = `u32` period, `R7` = `u8` `skip_tg_reset`, `R8` = `u8` mode).
///
/// When `R7 == 0`, also resets TG banks 2 and 4 via `HW_TG_RESET_BANKS24(R8)`.
///
/// `0x02002E0C..0x02002E3A` (46 bytes)
fn hw_set_line_period(s: &mut Section) {
    let clamp_period_max = s.local();
    let store_period = s.local();
    let exit = s.local();
    s.label(sym::HW_SET_LINE_PERIOD);
    s.ext_ub(R7, R7);
    s.cmp_i(R6, 0x1FFFFE);
    s.br_d(Cond::Ugt, clamp_period_max, |s| s.ext_ub(R8, R8));
    s.and_i(R6, 0x1FFFFF);
    s.jp(store_period);
    s.bind(clamp_period_max);
    s.ld_imm(R6, 0x1FFFFF);
    s.bind(store_period);
    s.store_u32(R4, ASIC_LINE_PERIOD, R6);
    s.cmp_i(R7, 0);
    s.br(Cond::Ne, exit);
    s.call_d(sym::HW_TG_RESET_BANKS24, |s| s.mov(R6, R8));
    s.bind(exit);
    s.ret();
}
