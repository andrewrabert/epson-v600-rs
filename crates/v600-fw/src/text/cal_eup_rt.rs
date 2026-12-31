//! Calibration scan capture helpers, EuP auto-sleep/power-off state machine & S1C33 software math/memcpy runtime.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Emit calibration capture helpers, EuP auto-sleep state machine, and S1C33 software math/memcpy runtime.
pub fn emit_cal_eup_rt(s: &mut Section) {
    hw_usb_aux_84e_bit4_clr_r5(s);
    hw_usb_aux_84e_bit4_set(s);
    hw_usb_aux_84e_bit4_clr(s);
    fw_arm_post_home_cal(s);
    cal_cfg_scan(s);
    cal_exec_capture(s);
    cal_reset_shading_regs(s);
    eup_sleep_init(s);
    eup_sleep_set_timeout_mins(s);
    eup_sleep_load_eeprom_timeout(s);
    eup_sleep_reset_elapsed(s);
    eup_sleep_arm_timer(s);
    eup_sleep_disarm_timer(s);
    eup_sleep_tick_and_check(s);
    hw_init_eup_strap(s);
    eup_sleep_enable_flag(s);
    eup_sleep_get_strap_flag(s);
    eup_sleep_get_enable_flag(s);
    eup_power_off_halt(s);
    rt_memcpy(s);
    rt_udivmod32(s);
    rt_sdiv32(s);
    rt_umod32(s);
    rt_smod32(s);
}

/// Clear bit 4 of the MMIO byte pointed to by `R5` (typically `ASIC_MOT_AUX_84E`).
///
/// `0x0200CFDC..0x0200CFE0` (4 bytes)
fn hw_usb_aux_84e_bit4_clr_r5(s: &mut Section) {
    s.label(sym::HW_USB_AUX_84E_BIT4_CLR_R5);
    s.bclr(R5, 0, 4);
    s.ret();
}

/// Set bit 4 of `ASIC_MOT_AUX_84E`.
///
/// `0x0200CFE0..0x0200CFEA` (10 bytes)
fn hw_usb_aux_84e_bit4_set(s: &mut Section) {
    s.label(sym::HW_USB_AUX_84E_BIT4_SET);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bset(R5, 0, 4);
    s.ret();
}

/// Clear bit 4 of `ASIC_MOT_AUX_84E`.
///
/// `0x0200CFEA..0x0200CFF4` (10 bytes)
fn hw_usb_aux_84e_bit4_clr(s: &mut Section) {
    s.label(sym::HW_USB_AUX_84E_BIT4_CLR);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bclr(R5, 0, 4);
    s.ret();
}

/// Arm post-home calibration state: clears vendor busy flag, updates `G_BOOT_TASK_MASK`,
/// sets green AFE gain `0x20`, homes FBF if dual lamps are active, clears `G_LAMP_STATE`
/// bit 6, configures CCD mode/line period/`G_CAL_SCAN_CFG`, and cycles AFE wake/standby.
///
/// `0x0200CFF4..0x0200D0A0` (172 bytes)
fn fw_arm_post_home_cal(s: &mut Section) {
    let arm_cal_task = s.local();
    let clear_lamp_warmup_bit = s.local();
    let configure_cal_ccd = s.local();
    s.label(sym::FW_ARM_POST_HOME_CAL);
    s.load_u8(R4, G_VENDOR_FLAGS);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, arm_cal_task);
    s.call(sym::VENDOR_FLAGS_CLEAR_BUSY);
    s.bind(arm_cal_task);
    s.load_u8_via(R4, R5, G_BOOT_TASK_MASK);
    s.and_i8(R4, !0x20);
    s.or_i(R4, 2);
    s.st_b(R5, R4);
    s.ld_imm(R5, 0x20);
    s.store_u8(R4, G_CAL_GAIN_G, R5);
    s.ld_imm(R6, 5);
    s.ld_imm(R7, 0x20);
    s.call_d(sym::CAL_SET_AND_READ_AFE_PARAM, |s| s.ld_imm(R8, 0));
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 10);
    s.br_d(Cond::Ne, clear_lamp_warmup_bit, |s| s.ld_imm(R6, 0));
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R6));
    s.bind(clear_lamp_warmup_bit);
    s.load_u16_via(R5, R6, G_LAMP_STATE);
    s.mov(R4, R5);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, configure_cal_ccd, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x40);
    s.st_h(R6, R4);
    s.bind(configure_cal_ccd);
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x40);
    s.st_h(R5, R4);
    s.ld_imm(R6, 3);
    s.call_d(sym::HW_SET_CCD_MODE_AND_TRIM, |s| s.ld_imm(R7, 1));
    s.ld_imm(R6, 0x1000);
    s.ld_imm(R7, 0);
    s.call_d(sym::HW_SET_LINE_PERIOD, |s| s.ld_imm(R8, 3));
    s.ld_addr(R5, G_CAL_SCAN_CFG);
    s.ld_imm(R4, 0xD7);
    s.st_f16(R5, R4, cal_scan_cfg::X_START);
    s.ld_imm(R4, 0x1A80);
    s.st_f16(R5, R4, cal_scan_cfg::X_LEN);
    s.ld_imm(R4, 1);
    s.st_f16(R5, R4, cal_scan_cfg::LINES);
    s.ld_imm(R4, 8);
    s.st_f8(R5, R4, cal_scan_cfg::HORIZ_DIV);
    s.call(sym::HW_AFE_WAKE_DELAY);
    s.call_d(sym::HW_AFE_STOP_AND_STANDBY, |s| s.ld_imm(R6, 0));
    s.ret();
}

/// Configure ASIC CCD X-window, horizontal binning divisor, pixel format, and
/// scan-line byte geometry from `G_CAL_SCAN_CFG` (`R6` = bit depth 8|16, `R7` = TPU flag).
///
/// `0x0200D0A0..0x0200D29E` (510 bytes)
fn cal_cfg_scan(s: &mut Section) {
    let chk_nonzero_hi_div = s.local();
    let align_low_div = s.local();
    let chk_nonzero_lo_div = s.local();
    let clamp_div = s.local();
    let compute_line_bytes = s.local();
    let fbf_xwindow = s.local();
    let write_xwindow = s.local();
    let write_scan_fmt = s.local();
    let depth_16bit = s.local();
    let write_scan_go = s.local();
    s.label(sym::CAL_CFG_SCAN);
    s.pushn(R3);
    s.sub_sp(1);
    s.ext_ub(R6, R6);
    s.st_sp_w(R6, 0);
    s.ld_addr(R1, G_CAL_SCAN_CFG);
    s.ld_f8(R0, R1, cal_scan_cfg::HORIZ_DIV);
    s.cmp_i(R0, 8);
    s.br_d(Cond::Ule, align_low_div, |s| s.ext_ub(R3, R7));
    s.ld_f16(R2, R1, cal_scan_cfg::X_LEN);
    s.mov(R6, R2);
    s.call_d(sym::RT_SMOD32, |s| s.mov(R7, R0));
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_nonzero_hi_div, |s| s.mov(R6, R2));
    s.call_d(sym::RT_SDIV32, |s| s.mov(R7, R0));
    s.mlt_w(R4, R0);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.st_f16(R1, R4, cal_scan_cfg::X_LEN);
    s.bind(chk_nonzero_hi_div);
    s.ld_addr(R5, G_CAL_SCAN_CFG);
    s.ld_f16(R4, R5, cal_scan_cfg::X_LEN);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, compute_line_bytes);
    s.ld_f8(R4, R5, cal_scan_cfg::HORIZ_DIV);
    s.st_f16(R5, R4, cal_scan_cfg::X_LEN);
    s.jp(compute_line_bytes);
    s.bind(align_low_div);
    s.ld_addr(R6, G_CAL_SCAN_CFG);
    s.ld_f16(R5, R6, cal_scan_cfg::X_LEN);
    s.mov(R4, R5);
    s.and_i(R4, 7);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, chk_nonzero_lo_div, |s| s.mov(R4, R5));
    s.and_i(R4, 0xFFF8);
    s.st_f16(R6, R4, cal_scan_cfg::X_LEN);
    s.bind(chk_nonzero_lo_div);
    s.ld_addr(R5, G_CAL_SCAN_CFG);
    s.ld_f16(R4, R5, cal_scan_cfg::X_LEN);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, clamp_div, |s| s.ld_imm(R4, 8));
    s.st_f16(R5, R4, cal_scan_cfg::X_LEN);
    s.ld_addr(R5, G_CAL_SCAN_CFG);
    s.bind(clamp_div);
    s.ld_f8(R4, R5, cal_scan_cfg::HORIZ_DIV);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Eq, compute_line_bytes, |s| s.cmp_i(R4, 8));
    s.br_d(Cond::Eq, compute_line_bytes, |s| s.ld_imm(R4, 1));
    s.st_f8(R5, R4, cal_scan_cfg::HORIZ_DIV);
    s.bind(compute_line_bytes);
    s.ld_addr(R0, G_CAL_SCAN_CFG);
    s.ld_f16(R6, R0, cal_scan_cfg::X_LEN);
    s.ld_f8(R7, R0, cal_scan_cfg::HORIZ_DIV);
    s.call(sym::RT_SDIV32);
    s.st_f16(R0, R4, cal_scan_cfg::PIXELS_PER_LINE);
    s.ld_imm(R5, 3);
    s.mltu_h(R4, R5);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.st_f32(R0, R4, cal_scan_cfg::BYTES_PER_LINE);
    s.cmp_i(R3, 1);
    s.br(Cond::Ne, fbf_xwindow);
    s.ld_f16(R7, R0, cal_scan_cfg::X_START);
    s.mov(R6, R7);
    s.add_i(R6, 0x266);
    s.ld_f16(R4, R0, cal_scan_cfg::X_LEN);
    s.add(R7, R4);
    s.add_i(R7, 0x266);
    s.jp_d(write_xwindow, |s| s.ext_uh(R6, R6));
    s.bind(fbf_xwindow);
    s.ld_addr(R4, G_CAL_SCAN_CFG);
    s.ld_f16(R7, R4, cal_scan_cfg::X_START);
    s.mov(R6, R7);
    s.add_i(R6, 0x190);
    s.ext_uh(R6, R6);
    s.ld_f16(R4, R4, cal_scan_cfg::X_LEN);
    s.add(R7, R4);
    s.add_i(R7, 0x190);
    s.bind(write_xwindow);
    s.call_d(sym::HW_WRITE_CCD_XWINDOW, |s| s.ext_uh(R7, R7));
    s.ld_addr(R4, G_CAL_SCAN_CFG);
    s.ld_f8(R4, R4, cal_scan_cfg::HORIZ_DIV);
    s.ld_i8(R5, 0x95);
    s.cmp_i(R4, 32);
    s.br(Cond::Eq, write_scan_fmt);
    s.ld_addr(R4, G_CAL_SCAN_CFG);
    s.ld_f8(R4, R4, cal_scan_cfg::HORIZ_DIV);
    s.ld_i8(R5, 0x94);
    s.cmp_i(R4, 16);
    s.br(Cond::Eq, write_scan_fmt);
    s.ld_addr(R4, G_CAL_SCAN_CFG);
    s.ld_f8(R4, R4, cal_scan_cfg::HORIZ_DIV);
    s.ld_i8(R5, 0x93);
    s.cmp_i(R4, 8);
    s.br(Cond::Eq, write_scan_fmt);
    s.ld_addr(R4, G_CAL_SCAN_CFG);
    s.ld_f8(R4, R4, cal_scan_cfg::HORIZ_DIV);
    s.ld_i8(R5, 0x92);
    s.cmp_i(R4, 4);
    s.br(Cond::Eq, write_scan_fmt);
    s.ld_i8(R5, 0x90);
    s.bind(write_scan_fmt);
    s.store_u8(R4, ASIC_SCAN_FMT, R5);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_SCAN_STATE, R5);
    s.ld_sp_w(R4, 0);
    s.cmp_i(R4, 8);
    s.br(Cond::Ne, depth_16bit);
    s.ld_imm(R5, 0x40);
    s.store_u8(R4, ASIC_SCAN_GO, R5);
    s.jp_d(write_scan_go, |s| s.ld_imm(R4, 1));
    s.bind(depth_16bit);
    s.store_u8(R4, ASIC_SCAN_GO, R5);
    s.ld_imm(R4, 2);
    s.bind(write_scan_go);
    s.ld_addr(R7, G_CAL_SCAN_CFG);
    s.ld_uh_d(R6, R7, 10);
    s.ld_w_d(R9, R7, 12);
    s.mlt_w(R6, R9);
    s.ld_from_sreg(R8, SpecialReg::Alr);
    s.mlt_w(R8, R4);
    s.ld_from_sreg(R8, SpecialReg::Alr);
    s.st_w_d(R7, R8, 0x10);
    s.load_u8(R4, ASIC_SCAN_GO);
    s.st_b(R7, R4);
    s.ld_imm(R5, 1);
    s.store_u16(R4, G_SCAN_MOT_LINES_LO, R5);
    s.store_u32(R4, ASIC_MOT_LINES, R6);
    s.ld_imm(R6, 0);
    s.sub_i(R4, 0x1F4);
    s.st_b(R4, R6);
    s.add_i(R4, 0x40);
    s.st_b(R4, R6);
    s.add_i(R4, 0x10);
    s.st_b(R4, R6);
    s.ld_ub_d(R4, R7, 1);
    s.mlt_w(R4, R9);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.store_u32(R5, ASIC_SCAN_WIDTH, R4);
    s.store_u8(R4, ASIC_GAMMA_CTRL, R6);
    s.ld_imm(R5, 0xFFFF8000);
    s.add_i(R4, 0x20);
    s.st_h(R4, R5);
    s.mov(R7, R8);
    s.add_i(R7, 8);
    s.store_u32(R4, G_FULL_BLK_BYTES, R7);
    s.store_u32(R4, G_LAST_BLK_BYTES, R7);
    s.ld_addr(R4, ASIC_BLK_CTRL);
    s.ld_imm(R6, 0);
    s.st_w(R4, R6);
    s.st_f32(R4, R8, ASIC_BLK_BYTES.from_base(ASIC_BLK_CTRL));
    s.ld_imm(R5, 1);
    s.add_i(R4, 0x20);
    s.st_w(R4, R5);
    s.store_u32(R4, G_REM_BLOCKS, R6);
    s.store_u32(R4, G_TOTAL_BYTES, R7);
    s.store_u32(R4, G_SCAN_BLK_COUNT, R6);
    s.add_sp(1);
    s.popn(R3);
    s.ret();
}

/// Execute a calibration scan capture into `G_SCAN_BUF_ADDR`: wakes AFE, initializes
/// ASIC ring-buffer/scan/motor triggers, polls `ASIC_MOT_LINES` until zero, clears
/// triggers, and calls `HW_AFE_STOP_AND_STANDBY` (`R6` = standby flag).
///
/// `0x0200D29E..0x0200D318` (122 bytes)
fn cal_exec_capture(s: &mut Section) {
    let wait_lines_done = s.local();
    s.label(sym::CAL_EXEC_CAPTURE);
    s.pushn(R0);
    s.call_d(sym::HW_AFE_WAKE_DELAY, |s| s.ext_ub(R0, R6));
    s.ld_addr(R5, ASIC_BUF_WR);
    s.load_u32(R4, G_SCAN_BUF_ADDR);
    s.st_w(R5, R4);
    s.st_f32(R5, R4, ASIC_BUF_RD.from_base(ASIC_BUF_WR));
    s.add_i(R5, 0xC0);
    s.st_w(R5, R4);
    s.ld_imm(R5, 0x1FFBFE);
    s.store_u32(R4, ASIC_BUF_END, R5);
    s.clr_bit(R5, asic_bit::BUF_EN);
    s.bset(R5, 0, 0);
    s.add_i(R5, 0x100);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 7);
    s.add_i(R5, 0x100);
    s.bset(R5, 0, 0);
    s.add_i(R5, 0x150);
    s.bset(R5, 0, 1);
    s.sub_i(R5, 0x20);
    s.bset(R5, 0, 2);
    s.add_i(R5, 1);
    s.bset(R5, 0, 3);
    s.add_i(R5, 0x13);
    s.bind(wait_lines_done);
    s.ld_w(R4, R5);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_lines_done);
    s.clr_bit(R5, asic_bit::MOT_SYNC_SCAN);
    s.sub_i(R5, 0x150);
    s.bclr(R5, 0, 0);
    s.add_i(R5, 0x131);
    s.bclr(R5, 0, 3);
    s.call_d(sym::HW_AFE_STOP_AND_STANDBY, |s| s.mov(R6, R0));
    s.popn(R0);
    s.ret();
}

/// Zero ASIC shading white/dark minimum registers (`ASIC_SH_WMIN_*`, `ASIC_SH_DMIN_0..+0x1A`)
/// and reset RGB shading gains (`ASIC_SH_GAIN_R/G/B`) to unity (`0x8000`).
///
/// `0x0200D318..0x0200D358` (64 bytes)
fn cal_reset_shading_regs(s: &mut Section) {
    s.label(sym::CAL_RESET_SHADING_REGS);
    s.ld_addr(R5, ASIC_SH_WMIN_R);
    s.ld_imm(R4, 0);
    s.st_h(R5, R4);
    s.st_f16(R5, R4, ASIC_SH_WMIN_G.from_base(ASIC_SH_WMIN_R));
    s.st_f16(R5, R4, ASIC_SH_WMIN_B.from_base(ASIC_SH_WMIN_R));
    s.st_f16(R5, R4, ASIC_SH_DMIN_0.from_base(ASIC_SH_WMIN_R));
    s.st_h_d(R5, R4, 0x12);
    s.st_h_d(R5, R4, 0x14);
    s.st_h_d(R5, R4, 0x16);
    s.st_h_d(R5, R4, 0x18);
    s.st_h_d(R5, R4, 0x1A);
    s.ld_imm(R5, 0xFFFF8000);
    s.store_u16(R4, ASIC_SH_GAIN_R, R5);
    s.add_i(R4, 2);
    s.st_h(R4, R5);
    s.add_i(R4, 2);
    s.st_h(R4, R5);
    s.ret();
}

/// Initialize the EuP auto-sleep subsystem (enable flag, sample strap, disarm/reset
/// timer, and load timeout from EEPROM slot `0x2A`).
///
/// `0x0200D358..0x0200D368` (16 bytes)
fn eup_sleep_init(s: &mut Section) {
    s.label(sym::EUP_SLEEP_INIT);
    s.call(sym::EUP_SLEEP_ENABLE_FLAG);
    s.call(sym::HW_INIT_EUP_STRAP);
    s.call(sym::EUP_SLEEP_DISARM_TIMER);
    s.call(sym::EUP_SLEEP_RESET_ELAPSED);
    s.call(sym::EUP_SLEEP_LOAD_EEPROM_TIMEOUT);
    s.ret();
}

/// Set EuP auto-sleep timeout (`R6` = minutes, clamped to `<= 0x1E0`), update
/// `G_SLEEP_LIMIT` (`mins * 0x960`) and EEPROM slot `0x2A` on change, and re-arm
/// when `G_SLEEP_MAGIC == 0x0101`.
///
/// `0x0200D368..0x0200D3AE` (70 bytes)
fn eup_sleep_set_timeout_mins(s: &mut Section) {
    let convert_to_ticks = s.local();
    let rearm_sleep_timer = s.local();
    let exit = s.local();
    s.label(sym::EUP_SLEEP_SET_TIMEOUT_MINS);
    s.pushn(R0);
    s.call_d(sym::EUP_SLEEP_DISARM_TIMER, |s| s.mov(R0, R6));
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.ld_f16(R4, R4, G_SLEEP_MAGIC.from_base(G_EUP_SLEEP_CTX));
    s.cmp_i(R4, 0x101);
    s.br(Cond::Ne, exit);
    s.cmp_i(R0, 0x1E0);
    s.br_d(Cond::Ule, convert_to_ticks, |s| s.mov(R7, R0));
    s.ld_imm(R7, 0x1E0);
    s.bind(convert_to_ticks);
    s.ld_imm(R4, 0x960);
    s.mlt_w(R7, R4);
    s.ld_from_sreg(R5, SpecialReg::Alr);
    s.ld_addr(R6, G_EUP_SLEEP_CTX);
    s.ld_f32(R4, R6, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.cmp(R5, R4);
    s.br(Cond::Eq, rearm_sleep_timer);
    s.st_f32(R6, R5, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.ld_imm(R6, 0x2A);
    s.call(sym::EEPROM_WRITE32);
    s.bind(rearm_sleep_timer);
    s.call(sym::EUP_SLEEP_ARM_TIMER);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Load EuP auto-sleep timeout in minutes from EEPROM slot `0x2A` (defaulting to `0x78`
/// min if `> 0x1E0`), store `mins * 0x960` into `G_SLEEP_LIMIT`, and return `R4` = minutes
/// (or `0` when `G_SLEEP_MAGIC != 0x0101`).
///
/// `0x0200D3AE..0x0200D400` (82 bytes)
fn eup_sleep_load_eeprom_timeout(s: &mut Section) {
    let store_tick_limit = s.local();
    let eup_disabled = s.local();
    let exit = s.local();
    s.label(sym::EUP_SLEEP_LOAD_EEPROM_TIMEOUT);
    s.pushn(R0);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.ld_f16(R4, R4, G_SLEEP_MAGIC.from_base(G_EUP_SLEEP_CTX));
    s.cmp_i(R4, 0x101);
    s.br_d(Cond::Ne, eup_disabled, |s| s.ld_imm(R0, 0));
    s.ld_imm(R6, 0x2A);
    s.call(sym::EEPROM_READ32);
    s.cmp_i(R4, 0x1E0);
    s.br_d(Cond::Ule, store_tick_limit, |s| s.mov(R0, R4));
    s.ld_imm(R0, 0x78);
    s.ld_imm(R6, 0x2A);
    s.call_d(sym::EEPROM_WRITE32, |s| s.mov(R7, R0));
    s.bind(store_tick_limit);
    s.ld_imm(R4, 0x960);
    s.mlt_w(R0, R4);
    s.ld_from_sreg(R4, SpecialReg::Alr);
    s.ld_addr(R5, G_EUP_SLEEP_CTX);
    s.st_f32(R5, R4, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.jp_d(exit, |s| s.mov(R4, R0));
    s.bind(eup_disabled);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.st_f32(R4, R0, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Reset `G_SLEEP_ELAPSED` to `0`.
///
/// `0x0200D400..0x0200D40C` (12 bytes)
fn eup_sleep_reset_elapsed(s: &mut Section) {
    s.label(sym::EUP_SLEEP_RESET_ELAPSED);
    s.ld_imm(R5, 0);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.st_f32(R4, R5, G_SLEEP_ELAPSED.from_base(G_EUP_SLEEP_CTX));
    s.ret();
}

/// Disarm and zero `G_SLEEP_ELAPSED`, then arm (`G_EUP_SLEEP_CTX[0] = 1`) if `G_SLEEP_LIMIT != 0`.
///
/// `0x0200D40C..0x0200D422` (22 bytes)
fn eup_sleep_arm_timer(s: &mut Section) {
    let exit = s.local();
    s.label(sym::EUP_SLEEP_ARM_TIMER);
    s.call(sym::EUP_SLEEP_DISARM_TIMER);
    s.call(sym::EUP_SLEEP_RESET_ELAPSED);
    s.ld_addr(R5, G_EUP_SLEEP_CTX);
    s.ld_f32(R4, R5, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.ld_imm(R4, 1));
    s.st_w(R5, R4);
    s.bind(exit);
    s.ret();
}

/// Disarm the EuP auto-sleep timer (`G_EUP_SLEEP_CTX[0] = 0`).
///
/// `0x0200D422..0x0200D42C` (10 bytes)
fn eup_sleep_disarm_timer(s: &mut Section) {
    s.label(sym::EUP_SLEEP_DISARM_TIMER);
    s.ld_imm(R5, 0);
    s.store_u32(R4, G_EUP_SLEEP_CTX.word_at(0), R5);
    s.ret();
}

/// Advance `G_SLEEP_ELAPSED` when armed; if `G_SLEEP_ELAPSED >= G_SLEEP_LIMIT` (and
/// limit != 0), invoke `EUP_POWER_OFF_HALT` and return `R4 = 1`, else return `R4 = 0`.
///
/// `0x0200D42C..0x0200D46A` (62 bytes)
fn eup_sleep_tick_and_check(s: &mut Section) {
    let chk_limit_reached = s.local();
    let exit = s.local();
    s.label(sym::EUP_SLEEP_TICK_AND_CHECK);
    s.pushn(R0);
    s.ld_imm(R0, 0);
    s.ld_addr(R5, G_EUP_SLEEP_CTX);
    s.ld_f32(R4, R5, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.cmp(R4, R0);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.ld_w(R4, R5);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, chk_limit_reached);
    s.ld_f32(R4, R5, G_SLEEP_ELAPSED.from_base(G_EUP_SLEEP_CTX));
    s.add_i(R4, 1);
    s.st_f32(R5, R4, G_SLEEP_ELAPSED.from_base(G_EUP_SLEEP_CTX));
    s.bind(chk_limit_reached);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.ld_f32(R5, R4, G_SLEEP_ELAPSED.from_base(G_EUP_SLEEP_CTX));
    s.ld_f32(R4, R4, G_SLEEP_LIMIT.from_base(G_EUP_SLEEP_CTX));
    s.cmp(R5, R4);
    s.br_d(Cond::Ult, exit, |s| s.mov(R4, R0));
    s.call_d(sym::EUP_POWER_OFF_HALT, |s| s.ld_imm(R0, 1));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Sample `ASIC_EUP_STRAP` bit 0 into `G_SLEEP_MAGIC`; if strapped, configure power-off
/// GPIO pins (`ASIC_PWR_FD0C` bit 1 low, `ASIC_PWR_FD0E` bit 1 high).
///
/// `0x0200D46A..0x0200D498` (46 bytes)
fn hw_init_eup_strap(s: &mut Section) {
    let exit = s.local();
    s.label(sym::HW_INIT_EUP_STRAP);
    s.ld_addr(R5, G_EUP_SLEEP_CTX);
    s.ld_imm(R4, 0);
    s.st_f8(R5, R4, G_SLEEP_MAGIC.lo_byte().from_base(G_EUP_SLEEP_CTX));
    s.load_u8(R4, ASIC_EUP_STRAP);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.ld_imm(R4, 1));
    s.st_f8(R5, R4, G_SLEEP_MAGIC.lo_byte().from_base(G_EUP_SLEEP_CTX));
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_PWR_FD0C.from_base(ASIC_LED_PORT), 1);
    s.bset_f(R5, ASIC_PWR_FD0E.from_base(ASIC_LED_PORT), 1);
    s.bind(exit);
    s.ret();
}

/// Set the EuP software enable byte (`G_EUP_SLEEP_CTX + eup_ctx::ENABLED = 1`).
///
/// `0x0200D498..0x0200D4A4` (12 bytes)
fn eup_sleep_enable_flag(s: &mut Section) {
    s.label(sym::EUP_SLEEP_ENABLE_FLAG);
    s.ld_imm(R5, 1);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.st_f8(R4, R5, eup_ctx::ENABLED);
    s.ret();
}

/// Return the EuP hardware strap flag (`G_SLEEP_MAGIC` low byte) in `R4`.
///
/// `0x0200D4A4..0x0200D4AE` (10 bytes)
fn eup_sleep_get_strap_flag(s: &mut Section) {
    s.label(sym::EUP_SLEEP_GET_STRAP_FLAG);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.ld_f8(R4, R4, G_SLEEP_MAGIC.lo_byte().from_base(G_EUP_SLEEP_CTX));
    s.ret();
}

/// Return the EuP software enable flag (`G_EUP_SLEEP_CTX + eup_ctx::ENABLED`) in `R4`.
///
/// `0x0200D4AE..0x0200D4B8` (10 bytes)
fn eup_sleep_get_enable_flag(s: &mut Section) {
    s.label(sym::EUP_SLEEP_GET_ENABLE_FLAG);
    s.ld_addr(R4, G_EUP_SLEEP_CTX);
    s.ld_f8(R4, R4, eup_ctx::ENABLED);
    s.ret();
}

/// Disable IRQs, assert power-off GPIOs (`ASIC_PWR_FD0C`/`FD0E` bit 1), and halt forever;
/// followed by an unlabelled helper lighting status LED mode 2 until a button press.
///
/// `0x0200D4B8..0x0200D4EA` (50 bytes)
fn eup_power_off_halt(s: &mut Section) {
    let halt_forever = s.local();
    let wait_button_press = s.local();
    s.label(sym::EUP_POWER_OFF_HALT);
    s.call(sym::IRQ_DISABLE);
    s.ld_addr(R4, ASIC_LED_PORT);
    s.bset_f(R4, ASIC_PWR_FD0C.from_base(ASIC_LED_PORT), 1);
    s.bset_f(R4, ASIC_PWR_FD0E.from_base(ASIC_LED_PORT), 1);
    s.bind(halt_forever);
    s.jp(halt_forever);
    s.ret();
    s.pushn(R0);
    s.ld_imm(R0, 15);
    s.bind(wait_button_press);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 2));
    s.call(sym::HW_READ_BUTTONS);
    s.mov(R5, R0);
    s.and(R5, R4);
    s.cmp(R5, R0);
    s.br(Cond::Eq, wait_button_press);
    s.popn(R0);
    s.ret();
}

/// Copy `R8` bytes from `R7` (src) to `R6` (dst) and return original `dst` in `R4`.
///
/// `0x0200D4EA..0x0200D4FA` (16 bytes)
fn rt_memcpy(s: &mut Section) {
    let copy_byte_loop = s.local();
    let exit = s.local();
    s.label(sym::RT_MEMCPY);
    s.mov(R4, R6);
    s.bind(copy_byte_loop);
    s.cmp_i(R8, 0);
    s.br(Cond::Eq, exit);
    s.ld_ub_inc(R10, R7);
    s.st_b_inc(R6, R10);
    s.sub_i(R8, 1);
    s.jp(copy_byte_loop);
    s.bind(exit);
    s.ret();
}

/// Unsigned 32-bit binary long division (`R6` = dividend, `R7` = divisor -> `R4` = quotient, `R5` = remainder).
///
/// `0x0200D4FA..0x0200D524` (42 bytes)
fn rt_udivmod32(s: &mut Section) {
    let align_divisor_loop = s.local();
    let div_bit_loop = s.local();
    let shift_next_bit = s.local();
    let chk_mask_nonzero = s.local();
    s.label(sym::RT_UDIVMOD32);
    s.ld_imm(R5, 1);
    s.ld_imm(R4, 0);
    s.bind(align_divisor_loop);
    s.cmp(R7, R6);
    s.br(Cond::Uge, chk_mask_nonzero);
    s.cmp_i(R5, 0);
    s.br(Cond::Eq, chk_mask_nonzero);
    s.cmp_i(R7, 0);
    s.br(Cond::Lt, chk_mask_nonzero);
    s.sll_i(R7, 1);
    s.sll_i(R5, 1);
    s.jp(align_divisor_loop);
    s.bind(div_bit_loop);
    s.cmp(R6, R7);
    s.br(Cond::Ult, shift_next_bit);
    s.sub(R6, R7);
    s.or(R4, R5);
    s.bind(shift_next_bit);
    s.srl_i(R5, 1);
    s.srl_i(R7, 1);
    s.bind(chk_mask_nonzero);
    s.cmp_i(R5, 0);
    s.br(Cond::Ne, div_bit_loop);
    s.mov(R5, R6);
    s.ret();
}

/// Signed 32-bit division (`R6` = dividend, `R7` = divisor -> `R4` = quotient) via `RT_UDIVMOD32`.
///
/// `0x0200D524..0x0200D54A` (38 bytes)
fn rt_sdiv32(s: &mut Section) {
    let chk_divisor_sign = s.local();
    let do_udiv = s.local();
    let exit = s.local();
    s.label(sym::RT_SDIV32);
    s.pushn(R0);
    s.ld_imm(R0, 0);
    s.cmp_i(R6, 0);
    s.br(Cond::Ge, chk_divisor_sign);
    s.xor_i8(R6, 0xFF);
    s.add_i(R6, 1);
    s.xor_i8(R0, 0xFF);
    s.bind(chk_divisor_sign);
    s.cmp_i(R7, 0);
    s.br(Cond::Ge, do_udiv);
    s.xor_i8(R7, 0xFF);
    s.add_i(R7, 1);
    s.xor_i8(R0, 0xFF);
    s.bind(do_udiv);
    s.call(sym::RT_UDIVMOD32);
    s.cmp_i(R0, 0);
    s.br(Cond::Eq, exit);
    s.xor_i8(R4, 0xFF);
    s.add_i(R4, 1);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Unsigned 32-bit modulo (`R6` = dividend, `R7` = divisor -> `R4` = remainder) via `RT_UDIVMOD32`.
///
/// `0x0200D54A..0x0200D554` (10 bytes)
fn rt_umod32(s: &mut Section) {
    s.label(sym::RT_UMOD32);
    s.call_w(3, sym::RT_UDIVMOD32);
    s.mov(R4, R5);
    s.ret();
}

/// Signed 32-bit remainder (`R6` = dividend, `R7` = divisor -> `R4` = remainder matching dividend sign) via `RT_UDIVMOD32`.
///
/// `0x0200D554..0x0200D57C` (40 bytes)
fn rt_smod32(s: &mut Section) {
    let chk_divisor_sign = s.local();
    let do_udiv = s.local();
    let exit = s.local();
    s.label(sym::RT_SMOD32);
    s.pushn(R0);
    s.ld_imm(R0, 0);
    s.cmp_i(R6, 0);
    s.br(Cond::Ge, chk_divisor_sign);
    s.xor_i8(R6, 0xFF);
    s.add_i(R6, 1);
    s.ld_imm(R0, 1);
    s.bind(chk_divisor_sign);
    s.cmp_i(R7, 0);
    s.br(Cond::Ge, do_udiv);
    s.xor_i8(R7, 0xFF);
    s.add_i(R7, 1);
    s.bind(do_udiv);
    s.call(sym::RT_UDIVMOD32);
    s.mov(R4, R5);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, exit);
    s.xor_i8(R4, 0xFF);
    s.add_i(R4, 1);
    s.bind(exit);
    s.popn(R0);
    s.ret();
    s.nop();
}
