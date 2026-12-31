//! Top-level IRQ handlers, ITC setup, cold/warm ASIC initialization, `fw_main` & IRAM defaults.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::Cond;

use crate::regs::*;
use crate::sym;

/// Emits top-level IRQ handlers, ITC/ASIC init, sleep/wake, `fw_main`, and IRAM defaults routines.
pub fn emit_sys_init(s: &mut Section) {
    irq_vec16_usb_handler(s);
    irq_vec17_buf_handler(s);
    irq_vec18_scan_handler(s);
    itc_configure_irq_slot(s);
    hw_cold_init_all(s);
    hw_init_gpio_and_buttons(s);
    hw_clear_asic_irqs(s);
    hw_reset_timers(s);
    hw_reset_dma(s);
    hw_init_ccd_afe_and_sdram_meta(s);
    hw_set_ccd_mode_and_trim(s);
    hw_reset_shading_and_packer(s);
    hw_reset_ring_buffer(s);
    motor_load_phase_table(s);
    hw_reset_shading_ram_ctrl(s);
    hw_clear_lamp_and_sleep_state(s);
    hw_warm_reinit_subsystems(s);
    hw_pulse_aux_fcf2_reset(s);
    hw_set_opt_status_ready(s);
    fw_bg_error_flush(s);
    hw_wake_from_sleep(s);
    hw_enter_sleep(s);
    hw_fatal_error_sleep_blink(s);
    vendor_flags_set_busy(s);
    vendor_flags_clear_busy(s);
    hw_bcu_unlock_and_sdram_cfg(s);
    fw_main(s);
    sys_init_state_usb_and_itc(s);
    sys_init_iram_defaults(s);
    fw_init_param_blk42(s);
    usb_enter_suspend_asic(s);
    hw_phy_reset_and_sdram_test(s);
}

/// ISR handler for S1C33 external interrupt `vec[16]` (USB controller & DMA IRQ).
///
/// ABI: no arguments, void return.
/// Clears `ASIC_IRQ_ST0` DMA OUT/IN latches (bits 0, 1); when bit 7 (USB IRQ) is set,
/// masks `ASIC_IRQ_EN0 = 0x40`, calls `USB_IRQ_DISPATCH`, increments `G_USB_DMA_REMAIN`
/// or `G_USB_DMA_TOTAL` on EP1 IN/EP2 OUT flags, and acknowledges ITC `CLR_VEC16`.
fn irq_vec16_usb_handler(s: &mut Section) {
    let check_dma_in_irq = s.local();
    let check_usb_ctrl_irq = s.local();
    let check_ep2_out_stat = s.local();
    let clear_itc_vec16 = s.local();
    s.label(sym::IRQ_VEC16_USB_HANDLER);
    s.pushn(R0);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_f8(R4, R5, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.ext_ub(R6, R4);
    s.mov(R4, R6);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_dma_in_irq, |s| s.mov(R4, R6));
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R6);
    s.bind(check_dma_in_irq);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_usb_ctrl_irq, |s| s.ext_b(R4, R6));
    s.ld_i8(R5, !0x02);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.ext_b(R4, R6);
    s.bind(check_usb_ctrl_irq);
    s.cmp_i(R4, 0);
    s.br(Cond::Ge, clear_itc_vec16);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_imm(R4, 0x40);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0x7F);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.call(sym::USB_IRQ_DISPATCH);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP1_IN);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_ep2_out_stat);
    s.bset_f(R0, usb_reg::INT_STAT_EP1_IN, 1);
    s.load_u32_via(R4, R5, G_USB_DMA_REMAIN);
    s.add_i(R4, 1);
    s.st_w(R5, R4);
    s.bind(check_ep2_out_stat);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP2_OUT);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, clear_itc_vec16);
    s.bset_f(R0, usb_reg::INT_STAT_EP2_OUT, 0);
    s.load_u32_via(R4, R5, G_USB_DMA_TOTAL);
    s.add_i(R4, 1);
    s.st_w(R5, R4);
    s.bind(clear_itc_vec16);
    s.load_u32_via(R5, R4, G_ITC_BASE_PTR);
    s.bset_flag(R5, itc::VEC16_CLR);
    s.popn(R0);
    s.ret();
}

/// ISR handler for S1C33 external interrupt `vec[17]` (SDRAM ring-buffer backtrack IRQ).
///
/// ABI: no arguments, void return.
/// If `ASIC_IRQ_ST1` bit 0 is pending, masks `ASIC_IRQ_EN1` bits `[1:0]`, clears
/// `ASIC_IRQ_ST1` bit 0, sets `G_SCAN_FLAGS` bit 6, and clears ITC `CLR_VEC17`.
fn irq_vec17_buf_handler(s: &mut Section) {
    let clear_itc_vec17 = s.local();
    s.label(sym::IRQ_VEC17_BUF_HANDLER);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_f8(R4, R5, ASIC_IRQ_ST1.from_base(ASIC_IRQ_EN0));
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, clear_itc_vec17);
    s.ld_f8(R4, R5, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST1.from_base(ASIC_IRQ_EN0));
    s.set_bit(R5, scan_flags::BACKTRACK_HIT);
    s.bind(clear_itc_vec17);
    s.load_u32_via(R5, R4, G_ITC_BASE_PTR);
    s.bset_flag(R5, itc::VEC17_CLR);
    s.ret();
}

/// ISR handler for S1C33 external interrupt `vec[18]` (scan & motor completion IRQ).
///
/// ABI: no arguments, void return.
/// Inspects `ASIC_IRQ_ST2`: handles bit 4 (`SCAN_IRQ_CLEAR_AND_MASK`), bit 3 (ack only),
/// bit 0 (`MOTOR_IRQ_STAGE2`), and bit 6 (ack only), then clears ITC `CLR_VEC18`.
fn irq_vec18_scan_handler(s: &mut Section) {
    let check_st2_bit3 = s.local();
    let check_motor_irq = s.local();
    let check_st2_bit6 = s.local();
    let clear_itc_vec18 = s.local();
    s.label(sym::IRQ_VEC18_SCAN_HANDLER);
    s.pushn(R0);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_f8(R4, R5, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.ext_ub(R0, R4);
    s.mov(R4, R0);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_st2_bit3, |s| s.mov(R4, R0));
    s.ld_i8(R4, !0x10);
    s.st_f8(R5, R4, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.call(sym::SCAN_IRQ_CLEAR_AND_MASK);
    s.mov(R4, R0);
    s.bind(check_st2_bit3);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_motor_irq, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x08);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R0);
    s.bind(check_motor_irq);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_st2_bit6, |s| s.mov(R4, R0));
    s.ld_i8(R5, !0x01);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.call(sym::MOTOR_IRQ_STAGE2);
    s.mov(R4, R0);
    s.bind(check_st2_bit6);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, clear_itc_vec18);
    s.ld_i8(R5, !0x40);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.bind(clear_itc_vec18);
    s.load_u32_via(R5, R4, G_ITC_BASE_PTR);
    s.bset_flag(R5, itc::VEC18_CLR);
    s.popn(R0);
    s.ret();
}

/// Configures and enables one S1C33 ITC external interrupt vector (`vec[16..=19]`).
///
/// ABI: `R6` = slot index (`0..=3` for `vec[16..=19]`); void return.
/// Clears priority bits `[1:0]` in `itc::PRIO_VEC*`, clears any pending factor in
/// `itc::CLR_VEC*`, and sets enable bit 2 in `itc::PRIO_VEC*`.
fn itc_configure_irq_slot(s: &mut Section) {
    let check_slot_2_3 = s.local();
    let cfg_vec16 = s.local();
    let cfg_vec17 = s.local();
    let cfg_vec18 = s.local();
    let cfg_vec19 = s.local();
    let exit = s.local();
    s.label(sym::ITC_CONFIGURE_IRQ_SLOT);
    s.ext_ub(R6, R6);
    s.cmp_i(R6, 1);
    s.br_d(Cond::Eq, cfg_vec17, |s| s.cmp_i(R6, 1));
    s.br_d(Cond::Gt, check_slot_2_3, |s| s.cmp_i(R6, 2));
    s.cmp_i(R6, 0);
    s.br(Cond::Eq, cfg_vec16);
    s.jp(exit);
    s.bind(check_slot_2_3);
    s.br_d(Cond::Eq, cfg_vec18, |s| s.cmp_i(R6, 3));
    s.br(Cond::Eq, cfg_vec19);
    s.jp(exit);
    s.bind(cfg_vec16);
    s.load_u32_via(R5, R6, G_ITC_BASE_PTR);
    s.ld_f8(R4, R5, itc::PRIO_VEC16);
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, itc::PRIO_VEC16);
    s.ld_w(R5, R6);
    s.bset_flag(R5, itc::VEC16_CLR);
    s.ld_w(R5, R6);
    s.bset_f(R5, itc::PRIO_VEC16, 2);
    s.jp(exit);
    s.bind(cfg_vec17);
    s.load_u32_via(R5, R6, G_ITC_BASE_PTR);
    s.ld_f8(R4, R5, itc::PRIO_VEC17);
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, itc::PRIO_VEC17);
    s.ld_w(R5, R6);
    s.bset_flag(R5, itc::VEC17_CLR);
    s.ld_w(R5, R6);
    s.bset_f(R5, itc::PRIO_VEC17, 2);
    s.jp(exit);
    s.bind(cfg_vec18);
    s.load_u32_via(R5, R6, G_ITC_BASE_PTR);
    s.ld_f8(R4, R5, itc::PRIO_VEC18);
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, itc::PRIO_VEC18);
    s.ld_w(R5, R6);
    s.bset_flag(R5, itc::VEC18_CLR);
    s.ld_w(R5, R6);
    s.bset_f(R5, itc::PRIO_VEC18, 2);
    s.jp(exit);
    s.bind(cfg_vec19);
    s.load_u32_via(R5, R6, G_ITC_BASE_PTR);
    s.ld_f8(R4, R5, itc::PRIO_VEC19);
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, itc::PRIO_VEC19);
    s.ld_w(R5, R6);
    s.bset_flag(R5, itc::VEC19_CLR);
    s.ld_w(R5, R6);
    s.bset_f(R5, itc::PRIO_VEC19, 2);
    s.bind(exit);
    s.ret();
}

/// Runs full cold-boot ASIC hardware initialization across all scanner subsystems.
///
/// ABI: `R6` = boot mode (`0` pulses `HW_PULSE_AUX_FCF2_RESET(1, 1)`; non-zero skips pulse); void return.
/// Clears ASIC IRQs, initializes GPIO/buttons, timers, DMA, and CCD/AFE/SDRAM metadata;
/// if `G_ERR_FLAGS` bit 3 (AFE/boot error) is clear, also resets shading/packer, lamp/sleep
/// state, shading RAM, ring buffer, motor phase table, and `HW_INIT_SH_AUX_5E0_5E2(0, 0x10000)`.
fn hw_cold_init_all(s: &mut Section) {
    let init_asic_blocks = s.local();
    let exit = s.local();
    s.label(sym::HW_COLD_INIT_ALL);
    s.pushn(R0);
    s.cmp_i(R6, 0);
    s.br_d(Cond::Ne, init_asic_blocks, |s| s.ld_imm(R6, 1));
    s.call_d(sym::HW_PULSE_AUX_FCF2_RESET, |s| s.mov(R7, R6));
    s.bind(init_asic_blocks);
    s.call(sym::HW_CLEAR_ASIC_IRQS);
    s.call(sym::HW_INIT_GPIO_AND_BUTTONS);
    s.call(sym::HW_RESET_TIMERS);
    s.call(sym::HW_RESET_DMA);
    s.call(sym::HW_INIT_CCD_AFE_AND_SDRAM_META);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R0, R4);
    s.and_i(R0, 8);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, exit);
    s.call(sym::HW_RESET_SHADING_AND_PACKER);
    s.call(sym::HW_CLEAR_LAMP_AND_SLEEP_STATE);
    s.call(sym::HW_RESET_SHADING_RAM_CTRL);
    s.call(sym::HW_RESET_RING_BUFFER);
    s.call(sym::MOTOR_LOAD_PHASE_TABLE);
    s.ld_imm(R7, 0x10000);
    s.call_d(sym::HW_INIT_SH_AUX_5E0_5E2, |s| s.mov(R6, R0));
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Initializes GPIO/LED/lamp ports, button latch, and optical unit ready status.
///
/// ABI: no arguments, void return.
/// Clears `ASIC_MOT_AUX_84F` bits `[3:1]`, calls `HW_INIT_LED_AND_LAMP_PORTS`, sets
/// `G_BTN_LATCH = 0x0F`, and calls `HW_SET_OPT_STATUS_READY(0)`.
fn hw_init_gpio_and_buttons(s: &mut Section) {
    s.label(sym::HW_INIT_GPIO_AND_BUTTONS);
    s.load_u8_via(R4, R5, ASIC_MOT_AUX_84F);
    s.and_i8(R4, !0x0E);
    s.st_b(R5, R4);
    s.call(sym::HW_INIT_LED_AND_LAMP_PORTS);
    s.ld_imm(R5, 15);
    s.store_u8(R4, G_BTN_LATCH, R5);
    s.call_d(sym::HW_SET_OPT_STATUS_READY, |s| s.ld_imm(R6, 0));
    s.ret();
}

/// Masks and clears all ASIC interrupt enable (`EN0..EN6`) and status (`ST0..ST4`) registers.
///
/// ABI: no arguments, void return.
fn hw_clear_asic_irqs(s: &mut Section) {
    s.label(sym::HW_CLEAR_ASIC_IRQS);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_imm(R4, 0);
    s.st_b(R5, R4);
    s.st_f8(R5, R4, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_EN2.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_EN3.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_EN4.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_EN5.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_EN6.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST1.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST3.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0));
    s.ret();
}

/// Stops and resets ASIC timers 0/1 and delay counter to default reload and prescaler values.
///
/// ABI: no arguments, void return.
/// Zeroes `ASIC_TMR_CTRL`, `ASIC_TMR_CTRL2`, `ASIC_TMR1_RELOAD`, and `ASIC_DELAY_LOAD`;
/// sets `ASIC_TMR0_RELOAD = 0xFF` and `ASIC_TMR_PRESC = 0x31`.
fn hw_reset_timers(s: &mut Section) {
    s.label(sym::HW_RESET_TIMERS);
    s.ld_addr(R5, ASIC_TMR0_RELOAD);
    s.ld_imm(R6, 0);
    s.store_u8(R4, ASIC_TMR_CTRL, R6);
    s.add_i(R4, 1);
    s.st_b(R4, R6);
    s.ld_i8(R4, 0xFF);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0);
    s.st_f16(R5, R4, ASIC_TMR1_RELOAD.from_base(ASIC_TMR0_RELOAD));
    s.st_f16(R5, R4, ASIC_DELAY_LOAD.from_base(ASIC_TMR0_RELOAD));
    s.ld_imm(R5, 0x31);
    s.store_u8(R4, ASIC_TMR_PRESC, R5);
    s.ret();
}

/// Halts and resets the ASIC DMA controller registers.
///
/// ABI: no arguments, void return.
/// Clears `ASIC_DMA_GO` bits 0 and 7, clears `ASIC_DMA_CTRL` direction bits `[6:5]`,
/// and zeroes `ASIC_DMA_ADDR` and `ASIC_DMA_LEN`.
fn hw_reset_dma(s: &mut Section) {
    s.label(sym::HW_RESET_DMA);
    s.ld_addr(R5, ASIC_DMA_CTRL);
    s.bclr_flag(R5, asic_bit::DMA_GO.from_base(ASIC_DMA_CTRL));
    s.bclr_f(R5, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL), 7);
    s.ld_ub(R4, R5);
    s.and_i8(R4, !0x60);
    s.st_b(R5, R4);
    s.ld_imm(R4, 0);
    s.st_f32(R5, R4, ASIC_DMA_ADDR.from_base(ASIC_DMA_CTRL));
    s.st_f32(R5, R4, ASIC_DMA_LEN.from_base(ASIC_DMA_CTRL));
    s.ret();
}

/// Clears SDRAM calibration metadata, powers up analog rails, and initializes CCD/AFE.
///
/// ABI: no arguments, void return.
/// Zeroes `0x021F_FF00..0x021F_FFFF`, runs GPIO/power-rail sequencing (`FD0C`, `FD08`,
/// `HW_MOTOR_AND_IO_WAKE_CFG`), configures `ASIC_GPIO_E4`/`C3`, CCD X-window `(0x2F9, 0x3A98)`,
/// `ASIC_LINE_PERIOD = 0x7600`, and calls `HW_AFE_COLD_BOOT_INIT`.
fn hw_init_ccd_afe_and_sdram_meta(s: &mut Section) {
    let zero_sdram_meta_loop = s.local();
    s.label(sym::HW_INIT_CCD_AFE_AND_SDRAM_META);
    s.pushn(R2);
    s.ld_imm(R8, 0x21FFF00);
    s.ld_imm(R5, 0);
    s.ld_imm(R7, 0);
    s.ld_imm(R6, 0xFF);
    s.mov(R4, R8);
    s.bind(zero_sdram_meta_loop);
    s.add(R4, R5);
    s.st_b(R4, R7);
    s.mov(R4, R5);
    s.add_i(R4, 1);
    s.ext_uh(R5, R4);
    s.cmp(R5, R6);
    s.br_d(Cond::Ule, zero_sdram_meta_loop, |s| s.mov(R4, R8));
    s.call(sym::HW_INIT_GPIO_DEFAULTS);
    s.call_d(sym::HW_SET_PWR_FD0C_BIT0, |s| s.ld_imm(R6, 1));
    s.ld_sym(R2, sym::HW_DELAY_TIMER, 0);
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.call_d(sym::HW_SET_PWR_FD08_BIT7_INV, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0xFA0);
    s.call_reg(R2);
    s.call(sym::HW_MOTOR_AND_IO_WAKE_CFG);
    s.ld_sym(R1, sym::HW_SET_PWR_FD08_BIT4, 0);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 0));
    s.ld_imm(R6, 0xFA0);
    s.call_reg(R2);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.ld_addr(R5, ASIC_GPIO_E4);
    s.bset(R5, 0, 5);
    s.ld_imm(R6, 0x49);
    s.call(sym::HW_WRITE_GPIO_C3);
    s.ld_imm(R6, 0x2F9);
    s.ld_imm(R7, 0x3A98);
    s.call(sym::HW_WRITE_CCD_XWINDOW);
    s.ld_imm(R5, 0x7600);
    s.store_u32(R4, ASIC_LINE_PERIOD, R5);
    s.call(sym::HW_AFE_COLD_BOOT_INIT);
    s.popn(R2);
    s.ret();
}

/// Configures CCD mode and applies EEPROM-calibrated CCD clock trim registers.
///
/// ABI: `R6` = CCD mode (`u8`), `R7` = speed/clock variant (`u8`: `1` = alternate trim, else standard); void return.
/// Calls `HW_SET_CCD_MODE(R6, R7)`, reads EEPROM word `0x2C`, decodes low-nibble (`JT_CCD_CLK_TRIM`)
/// and high-nibble clock trims, programs `HW_WRITE_CCD_CLK_REGS`, `HW_INIT_POWER_PINS`,
/// `HW_WRITE_GPIO_C3`, `HW_WRITE_GPIO_C2`, and sets `G_RTC_FLAGS` bit 1.
fn hw_set_ccd_mode_and_trim(s: &mut Section) {
    let low_trim_no_sub = s.local();
    let low_trim_sub_one = s.local();
    let decode_high_trim = s.local();
    let check_hi_48 = s.local();
    let check_hi_gt_64 = s.local();
    let check_hi_112 = s.local();
    let hi_trim_16 = s.local();
    let hi_trim_sub_zero = s.local();
    let apply_ccd_trim = s.local();
    let apply_std_variant = s.local();
    let write_gpio_c2_done = s.local();
    s.label(sym::HW_SET_CCD_MODE_AND_TRIM);
    s.pushn(R1);
    s.ext_ub(R6, R6);
    s.ext_ub(R1, R7);
    s.call_d(sym::HW_SET_CCD_MODE, |s| s.mov(R7, R1));
    s.ld_imm(R6, 0x2C);
    s.call(sym::EEPROM_READ32);
    s.ext_ub(R5, R4);
    s.mov(R4, R5);
    s.and_i(R4, 15);
    s.cmp_i(R4, 7);
    s.br_d(Cond::Ugt, low_trim_sub_one, |s| s.ld_imm(R9, 0x1B));
    s.sll_i(R4, 2);
    s.ld_sym(R6, sym::JT_CCD_CLK_TRIM, 0);
    s.add(R4, R6);
    s.ld_w(R4, R4);
    s.jp_reg(R4);
    s.label(sym::CCD_CLK_TRIM_1);
    s.jp_d(low_trim_sub_one, |s| s.ld_imm(R9, 0x18));
    s.label(sym::CCD_CLK_TRIM_2);
    s.jp_d(low_trim_sub_one, |s| s.ld_imm(R9, 0x19));
    s.label(sym::CCD_CLK_TRIM_3);
    s.jp_d(low_trim_sub_one, |s| s.ld_imm(R9, 0x1A));
    s.label(sym::CCD_CLK_TRIM_4);
    s.jp_d(low_trim_sub_one, |s| s.ld_imm(R9, 0x1C));
    s.label(sym::CCD_CLK_TRIM_5);
    s.jp_d(low_trim_sub_one, |s| s.ld_imm(R9, 0x1D));
    s.label(sym::CCD_CLK_TRIM_6);
    s.jp_d(low_trim_no_sub, |s| s.ld_imm(R9, 0));
    s.label(sym::CCD_CLK_TRIM_7);
    s.ld_imm(R9, 1);
    s.bind(low_trim_no_sub);
    s.jp_d(decode_high_trim, |s| s.ld_imm(R6, 0));
    s.label(sym::CCD_CLK_TRIM_0);
    s.ld_imm(R9, 0x1B);
    s.bind(low_trim_sub_one);
    s.ld_imm(R6, 1);
    s.bind(decode_high_trim);
    s.mov(R4, R5);
    s.and_i(R4, 0xF0);
    s.cmp_i(R4, 64);
    s.br_d(Cond::Eq, hi_trim_sub_zero, |s| s.ld_imm(R8, 2));
    s.cmp_i(R4, 64);
    s.br(Cond::Gt, check_hi_gt_64);
    s.cmp_i(R4, 32);
    s.br_d(Cond::Eq, hi_trim_sub_zero, |s| s.ld_imm(R8, 0));
    s.cmp_i(R4, 32);
    s.br_d(Cond::Gt, check_hi_48, |s| s.cmp_i(R4, 16));
    s.br(Cond::Eq, hi_trim_16);
    s.jp_d(hi_trim_sub_zero, |s| s.ld_imm(R8, 4));
    s.bind(check_hi_48);
    s.cmp_i(R4, 48);
    s.br_d(Cond::Eq, hi_trim_sub_zero, |s| s.ld_imm(R8, 1));
    s.jp_d(hi_trim_sub_zero, |s| s.ld_imm(R8, 4));
    s.bind(check_hi_gt_64);
    s.cmp_i(R4, 96);
    s.br_d(Cond::Eq, hi_trim_sub_zero, |s| s.ld_imm(R8, 5));
    s.cmp_i(R4, 96);
    s.br(Cond::Gt, check_hi_112);
    s.cmp_i(R4, 80);
    s.br_d(Cond::Eq, hi_trim_sub_zero, |s| s.ld_imm(R8, 3));
    s.jp_d(hi_trim_sub_zero, |s| s.ld_imm(R8, 4));
    s.bind(check_hi_112);
    s.cmp_i(R4, 112);
    s.br_d(Cond::Eq, hi_trim_sub_zero, |s| s.ld_imm(R8, 6));
    s.jp_d(hi_trim_sub_zero, |s| s.ld_imm(R8, 4));
    s.bind(hi_trim_16);
    s.ld_imm(R8, 0x23);
    s.jp_d(apply_ccd_trim, |s| s.ld_imm(R4, 1));
    s.bind(hi_trim_sub_zero);
    s.ld_imm(R4, 0);
    s.bind(apply_ccd_trim);
    s.cmp_i(R1, 1);
    s.br_d(Cond::Ne, apply_std_variant, |s| s.ld_imm(R1, 2));
    s.ld_imm(R6, 2);
    s.sub(R6, R4);
    s.ext_uh(R6, R6);
    s.call_d(sym::HW_WRITE_CCD_CLK_REGS, |s| s.ld_imm(R7, 0x14));
    s.call_d(sym::HW_INIT_POWER_PINS, |s| s.ld_imm(R6, 4));
    s.ld_imm(R6, 0x5B);
    s.call(sym::HW_WRITE_GPIO_C3);
    s.jp_d(write_gpio_c2_done, |s| s.ld_imm(R6, 3));
    s.bind(apply_std_variant);
    s.mov(R4, R1);
    s.sub(R4, R6);
    s.ext_uh(R6, R4);
    s.ld_imm(R7, 0x14);
    s.call_d(sym::HW_WRITE_CCD_CLK_REGS, |s| s.mov(R8, R9));
    s.call_d(sym::HW_INIT_POWER_PINS, |s| s.ld_imm(R6, 3));
    s.ld_imm(R6, 0x49);
    s.call(sym::HW_WRITE_GPIO_C3);
    s.mov(R6, R1);
    s.bind(write_gpio_c2_done);
    s.call(sym::HW_WRITE_GPIO_C2);
    s.ld_addr(R5, G_RTC_FLAGS);
    s.bset(R5, 0, 1);
    s.popn(R1);
    s.ret();
}

/// Resets ASIC shading correction, gamma/format pipeline, and scan block packer registers.
///
/// ABI: no arguments, void return.
/// Zeroes `ASIC_SH_WMIN_*`, `ASIC_SH_DMIN_*`, `ASIC_SH_MODE`, `ASIC_SCAN_WIDTH`,
/// sets unity shading gains (`0x8000`) and `ASIC_SCAN_FMT = 0x10`, stops `ASIC_PACK_GO`,
/// and clears `ASIC_BLK_CTRL`/`BYTES`/`TRAILER` and `ASIC_TOT_BYTES`.
fn hw_reset_shading_and_packer(s: &mut Section) {
    s.label(sym::HW_RESET_SHADING_AND_PACKER);
    s.ld_addr(R4, ASIC_SH_WMIN_R);
    s.ld_imm(R6, 0);
    s.st_h(R4, R6);
    s.st_f16(R4, R6, ASIC_SH_WMIN_G.from_base(ASIC_SH_WMIN_R));
    s.st_f16(R4, R6, ASIC_SH_WMIN_B.from_base(ASIC_SH_WMIN_R));
    s.store_u8(R5, ASIC_SH_MODE, R6);
    s.st_f16(R4, R6, ASIC_SH_DMIN_0.from_base(ASIC_SH_WMIN_R));
    s.st_h_d(R4, R6, 0x12);
    s.st_h_d(R4, R6, 0x14);
    s.st_h_d(R4, R6, 0x16);
    s.st_h_d(R4, R6, 0x18);
    s.st_h_d(R4, R6, 0x1A);
    s.ld_imm(R8, 0);
    s.add_i(R4, 0x30);
    s.st_w(R4, R8);
    s.ld_imm(R7, 0xFFFF8000);
    s.sub_i(R4, 0x10);
    s.st_h(R4, R7);
    s.add_i(R4, 2);
    s.st_h(R4, R7);
    s.add_i(R4, 2);
    s.st_h(R4, R7);
    s.add_i(R4, 0x2C);
    s.st_b(R4, R6);
    s.ld_imm(R5, 0x10);
    s.add_i(R4, 0x10);
    s.st_b(R4, R5);
    s.add_i(R4, 0x10);
    s.st_h(R4, R7);
    s.add_i(R4, 0x80);
    s.st_b(R4, R6);
    s.ld_addr(R7, ASIC_BLK_CTRL);
    s.ld_addr(R5, ASIC_PACK_GO);
    s.bclr(R5, 0, 0);
    s.bset(R5, 0, 7);
    s.st_w(R7, R8);
    s.st_f32(R7, R8, ASIC_BLK_BYTES.from_base(ASIC_BLK_CTRL));
    s.store_u32(R4, ASIC_BLK_TRAILER, R8);
    s.add_i(R4, 0x10);
    s.st_w(R4, R8);
    s.add_i(R4, 4);
    s.st_b(R4, R6);
    s.ret();
}

/// Zeroes all ASIC SDRAM ring-buffer pointer and control registers.
///
/// ABI: no arguments, void return.
/// Clears `ASIC_BUF_WR`, `ASIC_BUF_RD`, `ASIC_BUF_START`, `ASIC_BUF_END`, and `ASIC_BUF_CTRL`.
fn hw_reset_ring_buffer(s: &mut Section) {
    s.label(sym::HW_RESET_RING_BUFFER);
    s.ld_addr(R4, ASIC_BUF_WR);
    s.ld_imm(R5, 0);
    s.st_w(R4, R5);
    s.st_f32(R4, R5, ASIC_BUF_RD.from_base(ASIC_BUF_WR));
    s.add_i(R4, 0xC0);
    s.st_w(R4, R5);
    s.add_i(R4, 0x10);
    s.st_w(R4, R5);
    s.add_i(R4, 0x20);
    s.st_b(R4, R5);
    s.ret();
}

/// Loads the 64-entry stepper microstepping phase table and resets motor controller state.
///
/// ABI: no arguments, void return.
/// Sets `ASIC_MOT_CTRL = 0x144`, copies `MOTOR_PHASE_Q0[0..64]` (ORed with `2`) into
/// `ASIC_MOT_PHASE_T`, initializes motor accel/decel/steps/lead/ramp/home-offset/lines
/// registers, and resets `G_MOTOR_HOLD_STATE`, `G_FBF_POS`, `G_TPU_POS`, and `G_MOTOR_SEL[1:0]`.
fn motor_load_phase_table(s: &mut Section) {
    let load_phase_loop = s.local();
    s.label(sym::MOTOR_LOAD_PHASE_TABLE);
    s.ld_imm(R5, 0x144);
    s.store_u16(R4, ASIC_MOT_CTRL, R5);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bset(R5, 0, 1);
    s.bclr(R5, 0, 2);
    s.ld_imm(R6, 0);
    s.ld_addr(R11, ASIC_MOT_ACCEL);
    s.ld_imm(R9, 0x80);
    s.ld_sym(R8, sym::MOTOR_PHASE_Q0, 0);
    s.ld_imm(R7, 0x3F);
    s.mov(R4, R6);
    s.bind(load_phase_loop);
    s.sll_i(R4, 1);
    s.mov(R5, R4);
    s.add(R5, R11);
    s.add(R5, R9);
    s.add(R4, R8);
    s.ld_uh(R4, R4);
    s.or_i(R4, 2);
    s.st_h(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_uh(R6, R4);
    s.cmp(R6, R7);
    s.br_d(Cond::Ule, load_phase_loop, |s| s.mov(R4, R6));
    s.ld_addr(R5, ASIC_MOT_ACCEL);
    s.ld_imm(R4, 0x1FF);
    s.st_h(R5, R4);
    s.ld_imm(R4, 0xFF);
    s.st_f16(R5, R4, ASIC_MOT_DECEL.from_base(ASIC_MOT_ACCEL));
    s.ld_imm(R6, 0);
    s.st_f32(R5, R6, ASIC_MOT_STEPS.from_base(ASIC_MOT_ACCEL));
    s.st_f16(R5, R6, ASIC_MOT_LEAD.from_base(ASIC_MOT_ACCEL));
    s.ld_imm(R4, 0x10000);
    s.st_f32(R5, R4, ASIC_MOT_RAMP.from_base(ASIC_MOT_ACCEL));
    s.st_f16(R5, R6, ASIC_MOT_RLEN.from_base(ASIC_MOT_ACCEL));
    s.load_u16(R4, G_HOME_OFF_STEP);
    s.st_f16(R5, R4, ASIC_MOT_HOME_OF.from_base(ASIC_MOT_ACCEL));
    s.store_u32(R4, ASIC_MOT_LINES, R6);
    s.ld_addr(R5, G_MOTOR_HOLD_STATE);
    s.ld_imm(R4, 8);
    s.st_b(R5, R4);
    s.st_b_d(R5, R4, 1);
    s.st_f16(R5, R6, G_TPU_POS.from_base(G_MOTOR_HOLD_STATE));
    s.st_f16(R5, R6, G_FBF_POS.from_base(G_MOTOR_HOLD_STATE));
    s.st_h_d(R5, R6, 14);
    s.st_h_d(R5, R6, 12);
    s.st_w_d(R5, R6, 0x14);
    s.st_w_d(R5, R6, 0x10);
    s.ld_w(R4, R5);
    s.and_i(R4, 0xE0FFFFFF_u32 as i32);
    s.st_w(R5, R4);
    s.load_u8_via(R4, R5, G_MOTOR_SEL);
    s.and_i8(R4, !0x03);
    s.st_b(R5, R4);
    s.ret();
}

/// Resets the ASIC shading RAM DMA address, length, and control bit 7.
///
/// ABI: no arguments, void return.
/// Pulses `ASIC_SH_CTRL2` bit 7 low-then-high and zeroes `ASIC_SH_ADDR` and `ASIC_SH_LEN`.
fn hw_reset_shading_ram_ctrl(s: &mut Section) {
    s.label(sym::HW_RESET_SHADING_RAM_CTRL);
    s.ld_addr(R6, ASIC_SH_ADDR);
    s.ld_addr(R5, ASIC_SH_CTRL2);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 7);
    s.ld_imm(R4, 0);
    s.st_w(R6, R4);
    s.st_f32(R6, R4, ASIC_SH_LEN.from_base(ASIC_SH_ADDR));
    s.ret();
}

/// Clears lamp state bits and idle/sleep counters in IRAM.
///
/// ABI: no arguments, void return.
/// Masks off `0x4F` in `G_LAMP_STATE` and zeroes `G_IDLE_TICKS` and `G_SLEEP_MODE`.
fn hw_clear_lamp_and_sleep_state(s: &mut Section) {
    s.label(sym::HW_CLEAR_LAMP_AND_SLEEP_STATE);
    s.load_u16_via(R4, R5, G_LAMP_STATE);
    s.and_i8(R4, !0x4F);
    s.st_h(R5, R4);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.ret();
}

/// Re-initializes GPIO, CCD/AFE, motor phase table, and lamp state on warm firmware entry.
///
/// ABI: no arguments, void return.
/// Runs `HW_INIT_GPIO_AND_BUTTONS` and `HW_INIT_CCD_AFE_AND_SDRAM_META`; if `G_ERR_FLAGS`
/// bit 3 is clear, reloads `MOTOR_LOAD_PHASE_TABLE`, clears lamp/sleep state, and calls
/// `HW_INIT_SH_AUX_5E0_5E2(0, 0x10000)`.
fn hw_warm_reinit_subsystems(s: &mut Section) {
    let exit = s.local();
    s.label(sym::HW_WARM_REINIT_SUBSYSTEMS);
    s.pushn(R0);
    s.call(sym::HW_INIT_GPIO_AND_BUTTONS);
    s.call(sym::HW_INIT_CCD_AFE_AND_SDRAM_META);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R0, R4);
    s.and_i(R0, 8);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, exit);
    s.call(sym::MOTOR_LOAD_PHASE_TABLE);
    s.call(sym::HW_CLEAR_LAMP_AND_SLEEP_STATE);
    s.ld_imm(R7, 0x10000);
    s.call_d(sym::HW_INIT_SH_AUX_5E0_5E2, |s| s.mov(R6, R0));
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Drives `ASIC_AUX_FCF2` bit 0 (reset/auxiliary line) with optional pre/post spin delays.
///
/// ABI: `R6` = bit level (`0` = clear, non-zero = set), `R7` = if non-zero, calls
/// `CPU_SPIN_DELAY(5000)` before and after updating `ASIC_AUX_FCF2`; void return.
fn hw_pulse_aux_fcf2_reset(s: &mut Section) {
    let select_bit_level = s.local();
    let clear_bit0 = s.local();
    let write_aux_fcf2 = s.local();
    let exit = s.local();
    s.label(sym::HW_PULSE_AUX_FCF2_RESET);
    s.pushn(R1);
    s.ext_ub(R1, R7);
    s.cmp_i(R1, 0);
    s.br_d(Cond::Eq, select_bit_level, |s| s.ext_ub(R0, R6));
    s.ld_imm(R6, 0x1388);
    s.call(sym::CPU_SPIN_DELAY);
    s.bind(select_bit_level);
    s.cmp_i(R0, 0);
    s.br(Cond::Eq, clear_bit0);
    s.load_u8_via(R4, R5, ASIC_AUX_FCF2);
    s.jp_d(write_aux_fcf2, |s| s.or_i(R4, 1));
    s.bind(clear_bit0);
    s.load_u8_via(R4, R5, ASIC_AUX_FCF2);
    s.and_i8(R4, !0x01);
    s.bind(write_aux_fcf2);
    s.st_b(R5, R4);
    s.cmp_i(R1, 0);
    s.br(Cond::Eq, exit);
    s.ld_imm(R6, 0x1388);
    s.call(sym::CPU_SPIN_DELAY);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Marks the optical/TPU unit status ready by writing `1` to `G_OPT_STATUS`.
///
/// ABI: `R6` = unused argument (passed by callers); void return.
fn hw_set_opt_status_ready(s: &mut Section) {
    s.label(sym::HW_SET_OPT_STATUS_READY);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_OPT_STATUS, R5);
    s.ret();
}

/// Periodic background tick handler for optical status refresh and front-panel buttons.
///
/// ABI: no arguments, void return.
/// When awake (`G_SLEEP_MODE == 0`), counts 251 ticks in `G_MOTOR_STAGE3_FLAG` to re-probe
/// `G_OPT_STATUS[2:0]`; always reads `HW_READ_BUTTONS`, latches new button presses into
/// `G_BTN_LATCH`, and calls `HW_WAKE_FROM_SLEEP` if pressed while sleeping.
fn fw_bg_error_flush(s: &mut Section) {
    let poll_buttons = s.local();
    let exit = s.local();
    s.label(sym::FW_BG_ERROR_FLUSH);
    s.pushn(R1);
    s.load_u8_via(R6, R4, G_SLEEP_MODE);
    s.cmp_i(R6, 0);
    s.br(Cond::Ne, poll_buttons);
    s.load_u8_via(R4, R1, G_OPT_STATUS);
    s.mov(R0, R4);
    s.and_i(R0, 7);
    s.cmp_i(R0, 0);
    s.br(Cond::Eq, poll_buttons);
    s.load_u8_via(R4, R5, G_MOTOR_STAGE3_FLAG);
    s.add_i(R4, 1);
    s.st_b(R5, R4);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0xFA);
    s.br(Cond::Ule, poll_buttons);
    s.st_b(R5, R6);
    s.call_d(sym::HW_SET_OPT_STATUS_READY, |s| s.ld_imm(R6, 1));
    s.ld_ub(R5, R1);
    s.mov(R4, R5);
    s.and_i(R4, 7);
    s.cmp(R0, R4);
    s.br_d(Cond::Eq, poll_buttons, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x07);
    s.st_b(R1, R4);
    s.bind(poll_buttons);
    s.call(sym::HW_READ_BUTTONS);
    s.mov(R5, R4);
    s.and_i(R5, 15);
    s.load_u8_via(R4, R6, G_BTN_LATCH);
    s.cmp(R4, R5);
    s.br_d(Cond::Eq, exit, |s| s.cmp_i(R5, 15));
    s.br(Cond::Eq, exit);
    s.st_b(R6, R5);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, exit);
    s.call(sym::HW_WAKE_FROM_SLEEP);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Wakes scanner hardware from low-power sleep unless latched in fatal error (`G_SYS_STATUS` bit 7).
///
/// ABI: no arguments, void return.
/// Powers up `ASIC_PWR_FD0C`/`FD08` rails, restores motor/IO and phase table, wakes AFE
/// (`HW_AFE_WAKE_INIT`), sets `G_VENDOR_FLAGS |= 0x0C`, clears `G_SLEEP_MODE`/`G_IDLE_TICKS`,
/// runs `CAL_FAST_SHADING`, and resets EuP sleep elapsed timer (`EUP_SLEEP_RESET_ELAPSED`).
fn hw_wake_from_sleep(s: &mut Section) {
    let exit = s.local();
    s.label(sym::HW_WAKE_FROM_SLEEP);
    s.pushn(R2);
    s.load_u8(R4, G_SYS_STATUS);
    s.mov(R0, R4);
    s.and_i(R0, 0x80);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, exit);
    s.call_d(sym::HW_SET_PWR_FD0C_BIT0, |s| s.ld_imm(R6, 1));
    s.ld_sym(R2, sym::HW_DELAY_TIMER, 0);
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.call_d(sym::HW_SET_PWR_FD08_BIT7_INV, |s| s.ld_imm(R6, 1));
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bset_f(R5, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 2);
    s.ld_imm(R6, 0xFA0);
    s.call_reg(R2);
    s.ld_imm(R6, 0xFA0);
    s.call_reg(R2);
    s.call(sym::HW_MOTOR_AND_IO_WAKE_CFG);
    s.call(sym::MOTOR_LOAD_PHASE_TABLE);
    s.ld_addr(R5, ASIC_GPIO_BE);
    s.bclr(R5, 0, 0);
    s.call_d(sym::HW_SET_GPIO_BE_BIT3, |s| s.ld_imm(R6, 1));
    s.ld_sym(R1, sym::HW_SET_PWR_FD08_BIT4, 0);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.call_reg_d(R1, |s| s.mov(R6, R0));
    s.ld_imm(R6, 0xFA0);
    s.call_reg(R2);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.ld_addr(R5, ASIC_GPIO_E4);
    s.bset(R5, 0, 5);
    s.call(sym::HW_AFE_WAKE_INIT);
    s.load_u8_via(R4, R5, G_VENDOR_FLAGS);
    s.or_i(R4, 12);
    s.st_b(R5, R4);
    s.call_d(sym::MOTOR_SELECT_AND_ENABLE, |s| s.mov(R6, R0));
    s.store_u8(R4, G_SLEEP_MODE, R0);
    s.store_u16(R4, G_IDLE_TICKS, R0);
    s.ld_addr(R5, G_RTC_FLAGS);
    s.bset(R5, 0, 1);
    s.call(sym::CAL_FAST_SHADING);
    s.call(sym::EUP_SLEEP_RESET_ELAPSED);
    s.bind(exit);
    s.popn(R2);
    s.ret();
}

/// Powers down scanner analog/motor/lamp subsystems into low-power sleep mode.
///
/// ABI: no arguments, void return.
/// Sets `G_SLEEP_MODE = 1`, turns off lamp (`LAMP_TURN_OFF_CURRENT`), disables AFE/CCD/motor
/// drive (`ASIC_MOT_DRIVE = 0`), resets `G_IDLE_TICKS`/`G_BTN_LATCH`/`G_TPU_HOME_OFF`,
/// configures sleep I/O (`HW_MOTOR_AND_IO_SLEEP_CFG`), and sequences off `ASIC_PWR_FD08`/`FD0C`.
fn hw_enter_sleep(s: &mut Section) {
    s.label(sym::HW_ENTER_SLEEP);
    s.pushn(R2);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_SLEEP_MODE, R5);
    s.call(sym::LAMP_TURN_OFF_CURRENT);
    s.call_d(sym::HW_SET_PWR_FD08_BIT4, |s| s.ld_imm(R6, 0));
    s.ld_addr(R5, ASIC_GPIO_E4);
    s.bclr(R5, 0, 5);
    s.call_d(sym::HW_SET_GPIO_BE_BIT3, |s| s.ld_imm(R6, 0));
    s.ld_addr(R5, ASIC_GPIO_BE);
    s.bset(R5, 0, 0);
    s.call_d(sym::MOTOR_SELECT_AND_ENABLE, |s| s.ld_imm(R6, 0));
    s.ld_addr(R1, ASIC_MOT_CTRL1);
    s.bclr(R1, 0, 0);
    s.ld_sym(R2, sym::HW_DELAY_TIMER, 0);
    s.ld_imm(R6, 0x9C4);
    s.call_reg(R2);
    s.ld_imm(R6, 0);
    s.store_u16(R4, ASIC_MOT_DRIVE, R6);
    s.bset(R1, 0, 0);
    s.store_u16(R4, G_IDLE_TICKS, R6);
    s.ld_imm(R5, 15);
    s.store_u8(R4, G_BTN_LATCH, R5);
    s.store_u16(R4, G_TPU_HOME_OFF, R6);
    s.call(sym::HW_MOTOR_AND_IO_SLEEP_CFG);
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.ld_imm(R6, 0x9C4);
    s.call_reg(R2);
    s.call_d(sym::HW_SET_PWR_FD08_BIT7_INV, |s| s.ld_imm(R6, 0));
    s.ld_addr(R5, ASIC_LED_PORT);
    s.bclr_f(R5, ASIC_PWR_FD08.from_base(ASIC_LED_PORT), 2);
    s.ld_imm(R6, 0x9C4);
    s.call_reg(R2);
    s.call_d(sym::HW_SET_PWR_FD0C_BIT0, |s| s.ld_imm(R6, 0));
    s.ld_imm(R6, 0x2710);
    s.call_reg(R2);
    s.popn(R2);
    s.ret();
}

/// Latches fatal error, puts hardware to sleep, and blinks the status LED forever.
///
/// ABI: no arguments, does not return.
/// Sets `G_SYS_STATUS` bit 7, calls `HW_ENTER_SLEEP`, and toggles `HW_SET_STATUS_LED`
/// between `0` and `2` using `G_SCAN_FLAGS` bit 2 with a `0x927B`-iteration delay loop.
fn hw_fatal_error_sleep_blink(s: &mut Section) {
    let blink_cycle = s.local();
    let blink_delay_loop = s.local();
    let turn_led_on = s.local();
    s.label(sym::HW_FATAL_ERROR_SLEEP_BLINK);
    s.pushn(R2);
    s.set_bit(R5, sys_status::FATAL_ERR);
    s.call(sym::HW_ENTER_SLEEP);
    s.ld_imm(R1, 0x927B);
    s.ld_addr(R2, G_SCAN_FLAGS);
    s.ld_imm(R4, 0);
    s.bind(blink_cycle);
    s.add_i(R4, 1);
    s.bind(blink_delay_loop);
    s.ext_uh(R4, R4);
    s.cmp(R4, R1);
    s.br_d(Cond::Ule, blink_delay_loop, |s| s.add_i(R4, 1));
    s.load_u8_via(R4, R0, G_SCAN_FLAGS);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, turn_led_on);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 0));
    s.bclr(R0, 0, 2);
    s.jp_d(blink_cycle, |s| s.ld_imm(R4, 0));
    s.bind(turn_led_on);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 2));
    s.bset(R2, 0, 2);
    s.jp_d(blink_cycle, |s| s.ld_imm(R4, 0));
    s.popn(R2);
    s.ret();
}

/// Sets the vendor busy flag (`G_VENDOR_FLAGS` bit 1).
///
/// ABI: no arguments, void return.
fn vendor_flags_set_busy(s: &mut Section) {
    s.label(sym::VENDOR_FLAGS_SET_BUSY);
    s.ld_addr(R5, G_VENDOR_FLAGS);
    s.bset(R5, 0, 1);
    s.ret();
}

/// Clears the vendor busy flag (`G_VENDOR_FLAGS` bit 1).
///
/// ABI: no arguments, void return.
fn vendor_flags_clear_busy(s: &mut Section) {
    s.label(sym::VENDOR_FLAGS_CLEAR_BUSY);
    s.ld_addr(R5, G_VENDOR_FLAGS);
    s.bclr(R5, 0, 1);
    s.ret();
}

/// Unlocks the S1C33 BCU to configure SDRAM base and resets ITC `vec[16..=19]` registers.
///
/// ABI: no arguments, void return.
/// Writes unlock key `0x59` to `BCU_CFG_812D`, sets `BCU_CTRL = SDRAM_FW_BASE`, re-locks
/// `BCU_CFG_812D = 0`, and zeroes ITC `PRIO_VEC16..19` and `CLR_VEC16..19`.
fn hw_bcu_unlock_and_sdram_cfg(s: &mut Section) {
    s.label(sym::HW_BCU_UNLOCK_AND_SDRAM_CFG);
    s.load_u32_via(R5, R6, G_ITC_BASE_PTR);
    s.ld_imm(R4, 0x59);
    s.st_b_d(R5, R4, 0x812D);
    s.ld_w(R5, R6);
    s.ld_addr(R4, SDRAM_FW_BASE);
    s.st_w_d(R5, R4, 0x8134);
    s.ld_w(R4, R6);
    s.ld_imm(R5, 0);
    s.st_b_d(R4, R5, 0x812D);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::PRIO_VEC16);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::PRIO_VEC17);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::PRIO_VEC18);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::PRIO_VEC19);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::CLR_VEC16);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::CLR_VEC17);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::CLR_VEC18);
    s.ld_w(R4, R6);
    s.st_f8(R4, R5, itc::CLR_VEC19);
    s.ret();
}

/// Top-level GT-X820 / Epson V600 firmware entry point and main event loop.
///
/// ABI: `R6` = boot mode (`0` = cold boot, `1` = warm VBUS restart, `> 1` = bootloader
/// firmware-upload handoff); never returns.
/// Initializes `G_ITC_BASE_PTR`/`G_USB_BASE_PTR`, ASIC/USB/ITC subsystems, homes TPU and
/// flatbed carriages, starts Timer 0 and EuP auto-sleep, arms post-home calibration, and
/// loops forever dispatching USB commands (`DISPATCH_COMMAND`), background tasks in
/// `G_BOOT_TASK_MASK`, and deferred EEPROM lamp/error event logs (`EEPROM_LOG_EVENT`).
fn fw_main(s: &mut Section) {
    let store_cold_usb_speed = s.local();
    let usb_aux_settle_delay = s.local();
    let cold_enable_irqs = s.local();
    let check_cold_home_errors = s.local();
    let cold_home_carriages = s.local();
    let cold_no_tpu_clear_err = s.local();
    let cold_home_fbf = s.local();
    let cold_after_homing = s.local();
    let warm_entry_init = s.local();
    let store_warm_usb_speed = s.local();
    let warm_no_tpu_clear_err = s.local();
    let warm_home_fbf = s.local();
    let check_sleep_on_home_err = s.local();
    let start_timers_and_cal = s.local();
    let enter_main_loop = s.local();
    let main_loop = s.local();
    let poll_usb_cmd = s.local();
    let check_fatal_err_flags = s.local();
    let err_enter_sleep = s.local();
    let check_task_bg_flush = s.local();
    let check_task_boot_cal = s.local();
    let run_boot_cal = s.local();
    let run_preset_cals = s.local();
    let check_task_rehome = s.local();
    let rehome_no_tpu_arm_fast_cal = s.local();
    let rehome_prepare_fbf = s.local();
    let rehome_call_fbf = s.local();
    let check_task_fast_shading = s.local();
    let run_fast_shading = s.local();
    let finish_fast_shading = s.local();
    let check_task_sleep = s.local();
    let do_enter_sleep = s.local();
    let check_eeprom_lamp_fbf = s.local();
    let check_eeprom_lamp_sub = s.local();
    let check_eeprom_lamp_tpu = s.local();
    let check_eeprom_lamp_ir = s.local();
    let check_eeprom_err_pending = s.local();
    let check_eeprom_last_err = s.local();
    s.label(sym::FW_MAIN);
    s.pushn(R3);
    s.ld_addr(R5, ITC_BASE);
    s.store_u32(R4, G_ITC_BASE_PTR, R5);
    s.ld_addr(R5, USB_BASE);
    s.store_u32(R4, G_USB_BASE_PTR, R5);
    s.cmp_i(R6, 1);
    s.br_dw(2, Cond::Ugt, warm_entry_init, |s| s.mov(R1, R6));
    s.call(sym::IRQ_DISABLE);
    s.call(sym::HW_BCU_UNLOCK_AND_SDRAM_CFG);
    s.call_d(sym::HW_COLD_INIT_ALL, |s| s.mov(R6, R1));
    s.call_d(sym::SYS_INIT_STATE_USB_AND_ITC, |s| s.mov(R6, R1));
    s.ld_addr(R4, ASIC_SYS_CFG300);
    s.ld_f8(R4, R4, ASIC_SYS_CFG302.from_base(ASIC_SYS_CFG300));
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, store_cold_usb_speed, |s| s.ld_imm(R5, 1));
    s.ld_imm(R5, 0);
    s.bind(store_cold_usb_speed);
    s.store_u8(R4, G_USB_SPEED_FLAG, R5);
    s.load_u8(R4, G_USB_SPEED_FLAG);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, cold_enable_irqs);
    s.call(sym::HW_USB_AUX_84E_INIT);
    s.call(sym::HW_USB_AUX_84E_BIT0_SET);
    s.call(sym::HW_USB_AUX_84E_BIT4_CLR);
    s.ld_imm(R4, 0);
    s.ld_imm(R5, 0x3E7);
    s.bind(usb_aux_settle_delay);
    s.nop();
    s.add_i(R4, 1);
    s.cmp(R4, R5);
    s.br(Cond::Le, usb_aux_settle_delay);
    s.bind(cold_enable_irqs);
    s.call(sym::IRQ_ENABLE);
    s.load_u8_via(R5, R6, G_ERR_FLAGS);
    s.mov(R4, R5);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, start_timers_and_cal);
    s.load_u8(R4, G_OPT_STATUS);
    s.and_i(R4, 7);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Eq, check_cold_home_errors, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x04);
    s.st_b(R6, R4);
    s.bind(check_cold_home_errors);
    s.load_u8(R4, G_ERR_FLAGS);
    s.and_i(R4, 5);
    s.cmp_i(R4, 0);
    s.br_dw(2, Cond::Ne, check_sleep_on_home_err, |s| s.cmp_i(R1, 0));
    s.br(Cond::Eq, cold_home_carriages);
    s.load_u8(R4, ASIC_FBF_HOME);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, cold_after_homing);
    s.bind(cold_home_carriages);
    s.load_u8(R4, G_OPT_STATUS);
    s.mov(R0, R4);
    s.and_i(R0, 7);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, cold_no_tpu_clear_err);
    s.call(sym::LAMP_TPU_VIS_ON);
    s.mov(R6, R0);
    s.call_d(sym::MOTOR_HOME_TPU, |s| s.ld_imm(R7, 0));
    s.call(sym::LAMP_TPU_VIS_OFF);
    s.jp(cold_home_fbf);
    s.bind(cold_no_tpu_clear_err);
    s.clr_bit(R5, err_flags::TPU_ERR);
    s.bind(cold_home_fbf);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R0, R4);
    s.and_i(R0, 4);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, cold_after_homing);
    s.call_d(sym::LAMP_FBF_DUAL_ON, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 1);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R0));
    s.bind(cold_after_homing);
    s.cmp_i(R1, 1);
    s.br(Cond::Ne, check_sleep_on_home_err);
    s.ld_addr(R5, G_VENDOR_FLAGS);
    s.bset(R5, 0, 4);
    s.jp(check_sleep_on_home_err);
    s.bind(warm_entry_init);
    s.call(sym::HW_WARM_REINIT_SUBSYSTEMS);
    s.ld_addr(R4, ASIC_SYS_CFG300);
    s.ld_f8(R4, R4, ASIC_SYS_CFG302.from_base(ASIC_SYS_CFG300));
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, store_warm_usb_speed, |s| s.ld_imm(R5, 1));
    s.ld_imm(R5, 0);
    s.bind(store_warm_usb_speed);
    s.store_u8(R4, G_USB_SPEED_FLAG, R5);
    s.call(sym::IRQ_ENABLE);
    s.load_u32_via(R5, R6, G_USB_BASE_PTR);
    s.bclr_f(R5, usb_reg::INT_EN_EP1_IN, 1);
    s.ld_w(R5, R6);
    s.bclr(R5, 0x1A, 0);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R1, R4);
    s.and_i(R1, 8);
    s.cmp_i(R1, 0);
    s.br(Cond::Ne, start_timers_and_cal);
    s.call_d(sym::SYS_INIT_IRAM_DEFAULTS, |s| s.ld_imm(R6, 2));
    s.call(sym::MOTOR_BOOT_NUDGE_TPU);
    s.load_u8(R4, G_OPT_STATUS);
    s.mov(R0, R4);
    s.and_i(R0, 7);
    s.cmp_i(R0, 1);
    s.br(Cond::Ne, warm_no_tpu_clear_err);
    s.call(sym::LAMP_TPU_VIS_ON);
    s.mov(R6, R0);
    s.call_d(sym::MOTOR_HOME_TPU, |s| s.mov(R7, R1));
    s.call(sym::LAMP_TPU_VIS_OFF);
    s.jp(warm_home_fbf);
    s.bind(warm_no_tpu_clear_err);
    s.clr_bit(R5, err_flags::TPU_ERR);
    s.bind(warm_home_fbf);
    s.load_u8(R4, G_ERR_FLAGS);
    s.mov(R0, R4);
    s.and_i(R0, 4);
    s.cmp_i(R0, 0);
    s.br(Cond::Ne, check_sleep_on_home_err);
    s.call_d(sym::LAMP_FBF_DUAL_ON, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 1);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R0));
    s.bind(check_sleep_on_home_err);
    s.load_u8(R4, G_ERR_FLAGS);
    s.and_i(R4, 5);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, start_timers_and_cal);
    s.call(sym::HW_ENTER_SLEEP);
    s.bind(start_timers_and_cal);
    s.call(sym::HW_ENABLE_TIMER0);
    s.call(sym::EUP_SLEEP_ARM_TIMER);
    s.load_u8(R4, G_ERR_FLAGS);
    s.and_i(R4, 13);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, enter_main_loop, |s| s.ld_imm(R5, 0));
    s.call(sym::FW_ARM_POST_HOME_CAL);
    s.ld_imm(R5, 0);
    s.bind(enter_main_loop);
    s.store_u8(R4, G_CMD_DEFERRED_FLAG, R5);
    s.clr_bit(R5, sys_status::BUSY);
    s.ld_imm(R3, 0);
    s.mov(R2, R5);
    s.bind(main_loop);
    s.load_u8(R4, G_CMD_DEFERRED_FLAG);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, poll_usb_cmd);
    s.call(sym::DISPATCH_COMMAND);
    s.bind(poll_usb_cmd);
    s.call(sym::USB_POLL_RX);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_fatal_err_flags);
    s.store_u8(R6, G_CMD_RX_HDR.byte_at(0), R3);
    s.st_b_d(R6, R3, 1);
    s.call_d(sym::USB_BULK_READ, |s| s.ld_imm(R7, 2));
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, check_fatal_err_flags);
    s.call(sym::DISPATCH_COMMAND);
    s.bind(check_fatal_err_flags);
    s.load_u8(R4, G_ERR_FLAGS);
    s.and_i(R4, 29);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_task_bg_flush);
    s.ld_addr(R1, G_LAMP_TICK_SUB);
    s.ld_f8(R4, R1, G_ERR_PENDING.from_base(G_LAMP_TICK_SUB));
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, main_loop);
    s.ld_sym(R0, sym::EEPROM_LOG_EVENT, 0);
    s.ld_imm(R6, 0x2E);
    s.call_reg(R0);
    s.ld_ub_d(R4, R1, 2);
    s.sub_i(R4, 1);
    s.st_b_d(R1, R4, 2);
    s.ld_ub_d(R4, R1, 3);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, err_enter_sleep);
    s.call_reg_d(R0, |s| s.ld_imm(R6, 0x1C));
    s.st_b_d(R1, R3, 3);
    s.bind(err_enter_sleep);
    s.clr_bit(R5, boot_task::ENTER_SLEEP);
    s.jp(do_enter_sleep);
    s.bind(check_task_bg_flush);
    s.load_u8_via(R5, R6, G_BOOT_TASK_MASK);
    s.mov(R4, R5);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_task_boot_cal, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x01);
    s.st_b(R6, R4);
    s.call(sym::FW_BG_ERROR_FLUSH);
    s.bind(check_task_boot_cal);
    s.load_u8_via(R4, R1, G_BOOT_TASK_MASK);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_task_rehome);
    s.call(sym::VENDOR_FLAGS_CLEAR_BUSY);
    s.bclr(R1, 0, 1);
    s.ld_ub(R4, R2);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, main_loop);
    s.load_u8_via(R5, R6, G_VENDOR_FLAGS);
    s.mov(R4, R5);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, run_boot_cal, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x10);
    s.st_b(R6, R4);
    s.jp(main_loop);
    s.bind(run_boot_cal);
    s.bset(R2, 0, 1);
    s.load_u8_via(R5, R6, G_RTC_FLAGS);
    s.mov(R4, R5);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, run_preset_cals, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x01);
    s.st_b(R6, R4);
    s.call(sym::CAL_HOME_MARK_AND_REF);
    s.ld_imm(R5, 0);
    s.store_u16(R4, G_IDLE_TICKS, R5);
    s.bind(run_preset_cals);
    s.load_u8_via(R4, R5, G_FAST_MODE_FLAG);
    s.and_i8(R4, !0x07);
    s.or_i(R4, 8);
    s.st_b(R5, R4);
    s.bclr(R2, 0, 1);
    s.ld_sym(R1, sym::CAL_PRESET_SLOT, 0);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 2));
    s.call_reg_d(R1, |s| s.ld_imm(R6, 3));
    s.call_reg_d(R1, |s| s.ld_imm(R6, 4));
    s.call(sym::VENDOR_FLAGS_SET_BUSY);
    s.call(sym::LAMP_TURN_OFF_CURRENT);
    s.jp(main_loop);
    s.bind(check_task_rehome);
    s.load_u8_via(R5, R6, G_BOOT_TASK_MASK);
    s.mov(R4, R5);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_task_fast_shading, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x08);
    s.st_b(R6, R4);
    s.load_u8(R4, G_OPT_STATUS);
    s.and_i(R4, 7);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, rehome_no_tpu_arm_fast_cal);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Ule, rehome_prepare_fbf, |s| s.cmp_i(R4, 9));
    s.br_d(Cond::Eq, rehome_prepare_fbf, |s| s.cmp_i(R4, 8));
    s.br_d(Cond::Eq, rehome_prepare_fbf, |s| s.cmp_i(R4, 10));
    s.br_d(Cond::Eq, rehome_prepare_fbf, |s| s.cmp_i(R4, 11));
    s.br_d(Cond::Eq, rehome_prepare_fbf, |s| s.ld_imm(R6, 0));
    s.call_d(sym::MOTOR_HOME_TPU, |s| s.mov(R7, R6));
    s.jp_d(rehome_call_fbf, |s| s.ld_imm(R6, 0));
    s.bind(rehome_no_tpu_arm_fast_cal);
    s.ld_addr(R5, G_BOOT_TASK_MASK);
    s.bset(R5, 0, 2);
    s.bind(rehome_prepare_fbf);
    s.ld_imm(R6, 0);
    s.bind(rehome_call_fbf);
    s.call_d(sym::MOTOR_HOME_FBF, |s| s.mov(R7, R6));
    s.call(sym::VENDOR_FLAGS_SET_BUSY);
    s.jp(main_loop);
    s.bind(check_task_fast_shading);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_task_sleep, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x04);
    s.st_b(R6, R4);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Ule, run_fast_shading, |s| s.cmp_i(R4, 9));
    s.br_d(Cond::Eq, run_fast_shading, |s| s.cmp_i(R4, 8));
    s.br_d(Cond::Eq, run_fast_shading, |s| s.cmp_i(R4, 11));
    s.br_d(Cond::Eq, run_fast_shading, |s| s.cmp_i(R4, 10));
    s.br(Cond::Ne, main_loop);
    s.bind(run_fast_shading);
    s.bset(R2, 0, 1);
    s.call(sym::CAL_FAST_SHADING);
    s.load_u8(R4, G_ERR_FLAGS);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, finish_fast_shading);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.ld_f8(R4, R0, G_ERR_PENDING.from_base(G_LAMP_TICK_SUB));
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, finish_fast_shading);
    s.ld_sym(R1, sym::EEPROM_LOG_EVENT, 0);
    s.ld_imm(R6, 0x2E);
    s.call_reg(R1);
    s.ld_ub_d(R4, R0, 2);
    s.sub_i(R4, 1);
    s.st_b_d(R0, R4, 2);
    s.ld_ub_d(R4, R0, 3);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, finish_fast_shading);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 0x1C));
    s.st_b_d(R0, R3, 3);
    s.bind(finish_fast_shading);
    s.bclr(R2, 0, 1);
    s.jp(main_loop);
    s.bind(check_task_sleep);
    s.load_u8_via(R5, R6, G_BOOT_TASK_MASK);
    s.mov(R4, R5);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_eeprom_lamp_fbf, |s| s.mov(R4, R5));
    s.and_i8(R4, !0x10);
    s.st_b(R6, R4);
    s.bind(do_enter_sleep);
    s.call(sym::HW_ENTER_SLEEP);
    s.jp(main_loop);
    s.bind(check_eeprom_lamp_fbf);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.ld_f16(R4, R0, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.cmp_i(R4, 9);
    s.br(Cond::Ule, check_eeprom_lamp_sub);
    s.call_d(sym::EEPROM_LOG_EVENT, |s| s.ld_imm(R6, 0x1E));
    s.ld_uh_d(R4, R0, 6);
    s.sub_i(R4, 10);
    s.st_h_d(R0, R4, 6);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.bind(check_eeprom_lamp_sub);
    s.ld_uh_d(R4, R0, 12);
    s.cmp_i(R4, 9);
    s.br(Cond::Ule, check_eeprom_lamp_tpu);
    s.ld_imm(R6, 0x28);
    s.call(sym::EEPROM_LOG_EVENT);
    s.ld_uh_d(R4, R0, 12);
    s.sub_i(R4, 10);
    s.st_h_d(R0, R4, 12);
    s.bind(check_eeprom_lamp_tpu);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.ld_f16(R4, R0, G_LAMP_CNT_TPU.from_base(G_LAMP_TICK_SUB));
    s.cmp_i(R4, 9);
    s.br(Cond::Ule, check_eeprom_lamp_ir);
    s.ld_imm(R6, 0x20);
    s.call(sym::EEPROM_LOG_EVENT);
    s.ld_uh_d(R4, R0, 8);
    s.sub_i(R4, 10);
    s.st_h_d(R0, R4, 8);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.bind(check_eeprom_lamp_ir);
    s.ld_uh_d(R4, R0, 10);
    s.cmp_i(R4, 9);
    s.br(Cond::Ule, check_eeprom_err_pending);
    s.ld_imm(R6, 0x22);
    s.call(sym::EEPROM_LOG_EVENT);
    s.ld_uh_d(R4, R0, 10);
    s.sub_i(R4, 10);
    s.st_h_d(R0, R4, 10);
    s.bind(check_eeprom_err_pending);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.ld_f8(R4, R0, G_ERR_PENDING.from_base(G_LAMP_TICK_SUB));
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_eeprom_last_err);
    s.ld_imm(R6, 0x2E);
    s.call(sym::EEPROM_LOG_EVENT);
    s.ld_ub_d(R4, R0, 2);
    s.sub_i(R4, 1);
    s.st_b_d(R0, R4, 2);
    s.ld_addr(R0, G_LAMP_TICK_SUB);
    s.bind(check_eeprom_last_err);
    s.ld_ub_d(R4, R0, 3);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, main_loop);
    s.call_d(sym::EEPROM_LOG_EVENT, |s| s.ld_imm(R6, 0x1C));
    s.st_b_d(R0, R3, 3);
    s.jp(main_loop);
    s.popn(R3);
    s.ret();
}

/// Initializes IRAM state defaults, USB endpoints, ASIC IRQ flags, and ITC slots `0..=3`.
///
/// ABI: `R6` = boot mode passed through to `SYS_INIT_IRAM_DEFAULTS`; void return.
fn sys_init_state_usb_and_itc(s: &mut Section) {
    s.label(sym::SYS_INIT_STATE_USB_AND_ITC);
    s.pushn(R1);
    s.call(sym::SYS_INIT_IRAM_DEFAULTS);
    s.call(sym::USB_INIT_ENDPOINTS);
    s.call(sym::HW_CLEAR_ASIC_IRQS);
    s.ld_sym(R1, sym::ITC_CONFIGURE_IRQ_SLOT, 0);
    s.call_reg_d(R1, |s| s.ld_imm(R6, 0));
    s.call_reg_d(R1, |s| s.ld_imm(R6, 1));
    s.call_reg_d(R1, |s| s.ld_imm(R6, 2));
    s.call_reg_d(R1, |s| s.ld_imm(R6, 3));
    s.popn(R1);
    s.ret();
}

/// Initializes IRAM firmware state variables according to the boot/reset mode.
///
/// ABI: `R6` = mode (`0` = cold boot, `1` = warm restart, `2` = bootloader handoff
/// preserving configured USB state, `3` = soft reset preserving `G_MOTOR_SEL[4:0]`); void return.
/// Resets `G_SYS_STATUS`, `G_SCAN_{FLAGS,STATE,MOT_*,BLK_COUNT}`, USB state & `G_USB_CFG_BUF`
/// (mode `2`), home marks/shading targets/TPU fiducials (modes `0`/`2`), `G_PARAM_BLK42`
/// (`FW_INIT_PARAM_BLK42`), DMA/LED/button counters, and `EUP_SLEEP_INIT` (modes `!= 3`).
fn sys_init_iram_defaults(s: &mut Section) {
    let init_warm_sys_status = s.local();
    let set_sys_hs_bit = s.local();
    let store_sys_status = s.local();
    let init_scan_flags = s.local();
    let preserve_scan_flags = s.local();
    let zero_scan_counters = s.local();
    let copy_cfg_desc_loop = s.local();
    let store_usb_mps = s.local();
    let init_alt_if_and_cal = s.local();
    let init_cal_defaults = s.local();
    let init_common_defaults = s.local();
    let soft_reset_motor_sel = s.local();
    let exit = s.local();
    s.label(sym::SYS_INIT_IRAM_DEFAULTS);
    s.pushn(R0);
    s.load_u32_via(R9, R4, G_USB_BASE_PTR);
    s.cmp_i(R6, 0);
    s.br_d(Cond::Ne, init_warm_sys_status, |s| s.mov(R0, R6));
    s.ld_imm(R5, 0x10);
    s.store_u8(R4, G_SYS_STATUS, R5);
    s.jp_d(init_scan_flags, |s| s.ld_imm(R5, 0));
    s.bind(init_warm_sys_status);
    s.ld_f8(R4, R9, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, set_sys_hs_bit);
    s.load_u8_via(R4, R5, G_SYS_STATUS);
    s.jp_d(store_sys_status, |s| s.and_i8(R4, !0x08));
    s.bind(set_sys_hs_bit);
    s.load_u8_via(R4, R5, G_SYS_STATUS);
    s.or_i(R4, 8);
    s.bind(store_sys_status);
    s.st_b(R5, R4);
    s.set_bit(R5, sys_status::READY);
    s.ld_imm(R5, 0);
    s.bind(init_scan_flags);
    s.store_u8(R4, G_MOT_FLAGS_SAVE, R5);
    s.cmp_i(R0, 0);
    s.br_d(Cond::Ne, preserve_scan_flags, |s| s.ld_imm(R5, 1));
    s.store_u8(R4, G_SCAN_FLAGS, R5);
    s.jp_d(zero_scan_counters, |s| s.ld_imm(R5, 0));
    s.bind(preserve_scan_flags);
    s.load_u8_via(R4, R5, G_SCAN_FLAGS);
    s.and_i(R4, 9);
    s.st_b(R5, R4);
    s.ld_imm(R5, 0);
    s.bind(zero_scan_counters);
    s.store_u8(R4, G_SCAN_STATE, R5);
    s.ld_imm(R6, 0);
    s.store_u32(R4, G_SCAN_MOT_STEPS, R6);
    s.store_u16(R4, G_SCAN_MOT_LEAD, R6);
    s.store_u16(R4, G_SCAN_MOT_LINES_LO, R6);
    s.store_u32(R4, G_TOTAL_BYTES, R6);
    s.store_u32(R4, G_SCAN_BLK_COUNT, R6);
    s.cmp_i(R0, 2);
    s.br_d(Cond::Ne, init_alt_if_and_cal, |s| s.ld_imm(R5, 0));
    s.store_u8(R4, G_EP0_STAGE, R6);
    s.ld_imm(R5, 4);
    s.store_u8(R4, G_USB_STATE, R5);
    s.ld_f8(R5, R9, usb_reg::DEV_CTRL_28);
    s.store_u8(R4, G_USB_DEV_ADDR, R5);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_CFG_VAL, R5);
    s.ld_f8(R5, R9, usb_reg::DEV_CTRL_28);
    s.store_u8(R4, G_USB_REMOTE_WAKE, R5);
    s.ld_addr(R8, G_USB_CFG_BUF);
    s.ld_sym(R7, sym::USB_CFG_DESC, 0);
    s.mov(R5, R6);
    s.bind(copy_cfg_desc_loop);
    s.add(R5, R8);
    s.mov(R4, R6);
    s.add(R4, R7);
    s.ld_ub(R4, R4);
    s.st_b(R5, R4);
    s.mov(R4, R6);
    s.add_i(R4, 1);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 31);
    s.br_d(Cond::Ule, copy_cfg_desc_loop, |s| s.mov(R5, R6));
    s.ld_imm(R5, 0);
    s.store_u32(R4, G_USB_EP0_TX_PTR, R5);
    s.store_u32(R4, G_USB_EP0_RX_PTR, R5);
    s.store_u16(R4, G_USB_EP0_TX_LEN, R5);
    s.store_u16(R4, G_USB_EP0_RX_LEN, R5);
    s.ld_f8(R4, R9, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.ld_imm(R5, 0x40);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, store_usb_mps);
    s.ld_imm(R5, 0x200);
    s.bind(store_usb_mps);
    s.store_u16(R4, G_USB_MPS, R5);
    s.ld_f8(R4, R9, usb_reg::LINK_STAT);
    s.ext_ub(R4, R4);
    s.srl_i(R4, 7);
    s.store_u8(R5, G_USB_VBUS_STATE, R4);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_CMD_DEFERRED_FLAG, R5);
    s.ld_imm(R5, 0);
    s.bind(init_alt_if_and_cal);
    s.store_u8(R4, G_USB_ALT_IF, R5);
    s.cmp_i(R0, 0);
    s.br_d(Cond::Eq, init_cal_defaults, |s| s.ld_imm(R9, 1));
    s.cmp_i(R0, 2);
    s.br(Cond::Ne, init_common_defaults);
    s.bind(init_cal_defaults);
    s.st_b(R4, R9);
    s.ld_imm(R6, 0);
    s.store_u16(R4, G_FBF_HOME_MARK_C, R6);
    s.store_u16(R4, G_FBF_HOME_MARK_B, R6);
    s.store_u16(R4, G_FBF_HOME_MARK_A, R6);
    s.store_u16(R4, G_FBF_HOME_OFF, R6);
    s.ld_i8(R5, 0xFF);
    s.store_u8(R4, G_FBF_CAL_VALID, R5);
    s.load_u8_via(R7, R8, G_VENDOR_FLAGS);
    s.or_i(R7, 12);
    s.ld_imm(R5, 0x21F);
    s.store_u16(R4, G_HOME_OFF_STEP, R5);
    s.ld_addr(R5, G_RTC_FLAGS);
    s.bset(R5, 0, 0);
    s.ld_addr(R5, G_SHADING_TARGETS);
    s.ld_imm(R4, 0xFFFF8000);
    s.st_h(R5, R4);
    s.st_h_d(R5, R4, 2);
    s.st_h_d(R5, R4, 4);
    s.store_u16(R4, G_TPU_FID_BASE, R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x0A), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x08), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x06), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x04), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x12), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x10), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x0E), R6);
    s.store_u16(R4, G_TPU_FID_BASE.offset(0x0C), R6);
    s.store_u16(R4, G_TPU_HOME_OFF, R6);
    s.store_u8(R4, G_BOOT_TASK_MASK, R6);
    s.store_u8(R4, G_ERR_FLAGS, R6);
    s.store_u8(R4, G_BREATHE_LED_VAL, R6);
    s.store_u8(R4, G_BREATHE_LED_DIR, R9);
    s.and_i8(R7, !0x10);
    s.st_b(R8, R7);
    s.bind(init_common_defaults);
    s.call(sym::FW_INIT_PARAM_BLK42);
    s.ld_addr(R5, G_VENDOR_FLAGS);
    s.bclr(R5, 0, 7);
    s.set_bit(R5, scan_flags::CAL_READY);
    s.clr_bit(R5, sys_status::FATAL_ERR);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_LED_BLINK_DIV, R5);
    s.ld_imm(R6, 0);
    s.store_u32(R4, G_USB_DMA_TOTAL, R6);
    s.store_u32(R4, G_USB_DMA_REMAIN, R6);
    s.store_u8(R4, G_USB_SUSPEND, R6);
    s.ld_imm(R5, 15);
    s.store_u8(R4, G_BTN_LATCH, R5);
    s.store_u8(R4, G_BOOT_TASK_MASK, R6);
    s.ld_addr(R5, G_OPT_STATUS);
    s.bset(R5, 0, 7);
    s.cmp_i(R0, 3);
    s.br(Cond::Eq, soft_reset_motor_sel);
    s.store_u8(R4, G_MOTOR_SEL, R6);
    s.call(sym::EUP_SLEEP_INIT);
    s.jp(exit);
    s.bind(soft_reset_motor_sel);
    s.ld_addr(R5, G_MOTOR_SEL);
    s.bclr(R5, 0, 5);
    s.bclr(R5, 0, 6);
    s.bclr(R5, 0, 7);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Initializes the 42-byte scan parameter block (`G_PARAM_BLK42`..`G_PARAM_BLK_TAIL+5`).
///
/// ABI: no arguments, void return.
/// Sets default X/Y resolutions (`0x64`, `0x50`), zeroes geometry fields, links extension
/// buffers `G_PARAM_BLK_EXT_A`/`B`, initializes control bytes (`+0x19 = 1`, `+0x1D = 3`,
/// `TAIL+1 = 0x80`), and sets `G_SCAN_FLAGS` bit 3.
fn fw_init_param_blk42(s: &mut Section) {
    s.label(sym::FW_INIT_PARAM_BLK42);
    s.ld_addr(R5, G_PARAM_BLK42);
    s.ld_imm(R4, 0x64);
    s.st_w(R5, R4);
    s.sub_i(R4, 0x14);
    s.st_w_d(R5, R4, 4);
    s.ld_imm(R6, 0);
    s.st_w_d(R5, R6, 8);
    s.st_w_d(R5, R6, 12);
    s.ld_addr(R4, G_PARAM_BLK_EXT_A);
    s.st_w_d(R5, R4, 0x10);
    s.ld_addr(R4, G_PARAM_BLK_EXT_B);
    s.st_w_d(R5, R4, 0x14);
    s.ld_i8(R7, 0x80);
    s.store_u8(R4, G_PARAM_BLK_TAIL.byte_at(1), R7);
    s.ld_imm(R4, 3);
    s.st_b_d(R5, R4, 0x1D);
    s.ld_imm(R4, 1);
    s.st_b_d(R5, R4, 0x19);
    s.st_b_d(R5, R6, 0x1C);
    s.st_b_d(R5, R6, 0x18);
    s.st_b_d(R5, R6, 0x1A);
    s.st_b_d(R5, R6, 0x1B);
    s.st_b_d(R5, R6, 0x1E);
    s.st_b_d(R5, R6, 0x1F);
    s.store_u8(R4, G_PARAM_BLK_TAIL.byte_at(0), R6);
    s.store_u8(R4, G_PARAM_BLK_TAIL.byte_at(2), R6);
    s.store_u8(R4, G_PARAM_BLK_TAIL.byte_at(3), R6);
    s.store_u8(R4, G_PARAM_BLK_TAIL.byte_at(4), R6);
    s.store_u8(R4, G_PARAM_BLK_TAIL.byte_at(5), R6);
    s.set_bit(R5, scan_flags::CAL_READY);
    s.ret();
}

/// Waits for ASIC timer counters to drain and clears `ASIC_SH_CTRL2` bit 2 for USB suspend.
///
/// ABI: no arguments, void return.
/// Polls `ASIC_TMR0_RELOAD + 0x12` and `+ 0x16` until both read zero, then clears `ASIC_SH_CTRL2` bit 2.
fn usb_enter_suspend_asic(s: &mut Section) {
    let wait_asic_idle = s.local();
    s.label(sym::USB_ENTER_SUSPEND_ASIC);
    s.ld_addr(R5, ASIC_TMR0_RELOAD);
    s.bind(wait_asic_idle);
    s.ld_uh_d(R4, R5, 0x12);
    s.ext_uh(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_asic_idle);
    s.ld_uh_d(R4, R5, 0x16);
    s.ext_uh(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_asic_idle);
    s.ld_addr(R5, ASIC_SH_CTRL2);
    s.bclr(R5, 0, 2);
    s.ret();
}

/// Pulses PHY reset via `ASIC_SH_CTRL2` bit 3 (plus dead-code SDRAM half-word pattern test).
///
/// ABI: `HW_PHY_RESET_AND_SDRAM_TEST` takes no arguments and returns void after setting
/// `ASIC_SH_CTRL2` bit 3 and spinning 500 ticks (`CPU_SPIN_DELAY(0x1F4)`). Followed by an
/// unreachable SDRAM `0xA55A`/`0x5AA5`/`0x0000` half-word test (`R6` = base, `R7` = bytes, `R4` = `1`/`0`).
fn hw_phy_reset_and_sdram_test(s: &mut Section) {
    let sdram_test_loop = s.local();
    let return_result = s.local();
    let exit = s.local();
    s.label(sym::HW_PHY_RESET_AND_SDRAM_TEST);
    s.ld_addr(R5, ASIC_SH_CTRL2);
    s.bset(R5, 0, 3);
    s.ld_imm(R6, 0x1F4);
    s.call(sym::CPU_SPIN_DELAY);
    s.ret();
    s.ld_imm(R5, 0);
    s.mov(R4, R7);
    s.srl_i(R4, 1);
    s.cmp(R5, R4);
    s.br_d(Cond::Uge, return_result, |s| s.ld_imm(R8, 1));
    s.ld_imm(R13, 0xFFFFA55A);
    s.ld_imm(R12, 0xA55A);
    s.ld_imm(R11, 0x5AA5);
    s.ld_imm(R9, 0x5AA5);
    s.mov(R7, R4);
    s.bind(sdram_test_loop);
    s.st_h(R6, R13);
    s.ld_uh(R4, R6);
    s.ld_uh(R4, R6);
    s.ext_uh(R4, R4);
    s.cmp(R4, R12);
    s.br_d(Cond::Ne, return_result, |s| s.ld_imm(R8, 0));
    s.st_h(R6, R11);
    s.ld_uh(R4, R6);
    s.ld_uh(R4, R6);
    s.ext_uh(R4, R4);
    s.cmp(R4, R9);
    s.br_d(Cond::Ne, return_result, |s| s.ld_imm(R8, 0));
    s.ld_imm(R4, 0);
    s.st_h(R6, R4);
    s.ld_uh(R4, R6);
    s.ld_uh(R4, R6);
    s.ext_uh(R4, R4);
    s.ld_imm(R8, 0);
    s.cmp(R4, R8);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R8));
    s.add_i(R5, 1);
    s.cmp(R5, R7);
    s.br_d(Cond::Ult, sdram_test_loop, |s| s.add_i(R6, 2));
    s.ld_imm(R8, 1);
    s.bind(return_result);
    s.mov(R4, R8);
    s.bind(exit);
    s.ret();
}
