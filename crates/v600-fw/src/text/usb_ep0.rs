//! USB 2.0 endpoint/IRQ init, bus reset, suspend/resume & complete EP0 standard request stack.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::Cond;

use crate::regs::*;
use crate::sym;

/// Emits USB 2.0 endpoint/IRQ init, bus reset, suspend/resume, and EP0 standard request routines.
pub fn emit_usb_ep0(s: &mut Section) {
    usb_init_endpoints(s);
    usb_init_irqs(s);
    usb_bus_reset(s);
    usb_enter_suspend(s);
    usb_resume_kstate(s);
    usb_ep0_status_stage_done(s);
    usb_ep0_in_continue(s);
    usb_ep0_out_complete(s);
    usb_ep0_handle_setup(s);
    usb_ep0_stall(s);
    usb_ep0_send_data(s);
    usb_ep0_arm_status_in(s);
    usb_ep0_get_desc_device(s);
    usb_ep0_get_desc_config(s);
    usb_ep0_get_desc_str0(s);
    usb_ep0_get_desc_str1(s);
    usb_ep0_get_desc_str2(s);
    usb_ep0_get_desc_str3_stall(s);
    usb_ep0_get_desc_qualifier(s);
    usb_ep0_get_desc_other_speed(s);
    usb_ep0_get_status_device(s);
    usb_ep0_get_status_interface(s);
    usb_ep0_get_status_endpoint(s);
    usb_ep0_get_configuration(s);
    usb_ep0_get_interface(s);
    usb_ep0_set_configuration(s);
    usb_ep0_set_interface(s);
    usb_ep0_clear_feature_endpoint(s);
    usb_ep0_set_feature_device(s);
    usb_ep0_set_feature_endpoint(s);
    usb_ep0_set_address(s);
}

/// Initializes the USB 2.0 device controller, endpoints, DMA engine, and EP0 state.
///
/// ABI: no arguments, void return.
/// Masks and clears all USB controller IRQ registers, waits for `CLK_CTRL_22` bit 7
/// to clear, configures EP0, EP1 (Bulk IN `0x81`), EP2 (Bulk OUT `0x02`), and EP3,
/// resets `G_EP0_STAGE`/`G_USB_STATE`/`G_USB_MPS`/`G_USB_EP0_{TX,RX}_*`, and copies
/// the 32-byte `USB_CFG_DESC` template into `G_USB_CFG_BUF` under `IRQ_DISABLE`/`IRQ_ENABLE`.
fn usb_init_endpoints(s: &mut Section) {
    let after_first_init = s.local();
    let wait_clk_ready = s.local();
    let clear_bus_no_enum = s.local();
    let write_bus_int_stat = s.local();
    let copy_cfg_desc_loop = s.local();
    s.label(sym::USB_INIT_ENDPOINTS);
    s.pushn(R0);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.call(sym::IRQ_DISABLE);
    s.load_u8_via(R5, R6, G_USB_CFG_VAL);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Ne, after_first_init, |s| s.ld_imm(R4, 0));
    s.ld_imm(R4, 1);
    s.st_b(R6, R4);
    s.bset_f(R0, usb_reg::PWR_CTRL_20, 0);
    s.store_u8(R4, G_USB_VBUS_STATE, R5);
    s.ld_imm(R4, 0);
    s.bind(after_first_init);
    s.st_f8(R0, R4, usb_reg::CLK_CTRL_22);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.mov(R5, R4);
    s.add_i(R5, 0x22);
    s.ld_i8(R6, 0x80);
    s.bind(wait_clk_ready);
    s.ld_ub(R4, R5);
    s.and(R4, R6);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_clk_ready);
    s.set_bit(R5, asic_bit::AUX_FCF2_RST);
    s.ld_imm(R4, 0);
    s.st_f8(R0, R4, usb_reg::DEV_CTRL_28);
    s.st_f8(R0, R4, usb_reg::INT_EN_MAIN);
    s.st_f8(R0, R4, usb_reg::INT_EN_BUS);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.st_f8(R0, R4, usb_reg::INT_EN_13);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP);
    s.st_f8(R0, R4, usb_reg::INT_EN_16);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP0);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP1_IN);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP2_OUT);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP3);
    s.ld_i8(R4, 0xFF);
    s.st_b(R0, R4);
    s.load_u8(R4, G_USB_ENUM_PENDING);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, clear_bus_no_enum);
    s.ld_imm(R4, 0x7F);
    s.jp(write_bus_int_stat);
    s.bind(clear_bus_no_enum);
    s.ld_imm(R4, 0x7B);
    s.bind(write_bus_int_stat);
    s.st_f8(R0, R4, usb_reg::INT_STAT_BUS);
    s.ld_i8(R4, 0xFF);
    s.st_f8(R0, R4, usb_reg::INT_STAT_DMA);
    s.st_f8(R0, R4, usb_reg::INT_STAT_03);
    s.st_f8(R0, R4, usb_reg::INT_STAT_EP);
    s.st_f8(R0, R4, usb_reg::INT_STAT_06);
    s.st_f8(R0, R4, usb_reg::INT_STAT_EP0);
    s.st_f8(R0, R4, usb_reg::INT_STAT_EP1_IN);
    s.st_f8(R0, R4, usb_reg::INT_STAT_EP2_OUT);
    s.st_f8(R0, R4, usb_reg::INT_STAT_EP3);
    s.ld_imm(R4, 5);
    s.st_f8(R0, R4, usb_reg::DMA_CFG_81);
    s.ld_imm(R6, 0);
    s.st_f8(R0, R6, usb_reg::DMA_CFG_82);
    s.ld_f8(R4, R0, usb_reg::DMA_EP_SEL_84);
    s.and_i(R4, 15);
    s.st_f8(R0, R4, usb_reg::DMA_EP_SEL_84);
    s.ld_f8(R4, R0, usb_reg::DMA_EP_SEL_84);
    s.and_i8(R4, !0x0F);
    s.st_f8(R0, R4, usb_reg::DMA_EP_SEL_84);
    s.ld_f8(R4, R0, usb_reg::DMA_EP_SEL_85);
    s.and_i(R4, 15);
    s.st_f8(R0, R4, usb_reg::DMA_EP_SEL_85);
    s.ld_f8(R4, R0, usb_reg::DMA_EP_SEL_85);
    s.and_i8(R4, !0x0F);
    s.st_f8(R0, R4, usb_reg::DMA_EP_SEL_85);
    s.st_f8(R0, R6, usb_reg::DMA_GO);
    s.st_f8(R0, R6, usb_reg::DMA_LEN_HI);
    s.st_f8(R0, R6, usb_reg::DMA_LEN_MID);
    s.st_f8(R0, R6, usb_reg::DMA_LEN_LO);
    s.bset_flag(R0, usb_bit::EP0_EN);
    s.st_f8(R0, R6, usb_reg::EP0_CTRL);
    s.st_f8(R0, R6, usb_reg::EP0_CTRL_HI);
    s.bset_f(R0, usb_reg::EP1_CFG, 7);
    s.ld_f8(R4, R0, usb_reg::EP1_CFG);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 1);
    s.st_f8(R0, R4, usb_reg::EP1_CFG);
    s.ld_imm(R4, 0x14);
    s.st_f8(R0, R4, usb_reg::EP1_DMA_EN);
    s.ld_imm(R8, 2);
    s.st_f8(R0, R8, usb_reg::EP1_CTRL);
    s.ld_imm(R7, 1);
    s.st_f8(R0, R7, usb_reg::EP1_CTRL_HI);
    s.ld_imm(R5, 4);
    s.st_f8(R0, R5, usb_reg::EP1_FIFO_CTRL);
    s.bclr_f(R0, usb_reg::EP2_CFG, 7);
    s.ld_f8(R4, R0, usb_reg::EP2_CFG);
    s.and_i8(R4, !0x0F);
    s.or_i(R4, 2);
    s.st_f8(R0, R4, usb_reg::EP2_CFG);
    s.st_f8(R0, R5, usb_reg::EP2_DMA_EN);
    s.st_f8(R0, R8, usb_reg::EP2_CTRL);
    s.st_f8(R0, R7, usb_reg::EP2_CTRL_HI);
    s.st_f8(R0, R5, usb_reg::EP2_FIFO_CTRL);
    s.bset_f(R0, usb_reg::EP3_CFG, 7);
    s.ld_f8(R4, R0, usb_reg::EP3_CFG);
    s.and_i8(R4, !0x0F);
    s.st_f8(R0, R4, usb_reg::EP3_CFG);
    s.st_f8(R0, R5, usb_reg::EP3_DMA_EN);
    s.st_f8(R0, R6, usb_reg::EP3_CTRL);
    s.st_f8(R0, R6, usb_reg::EP3_CTRL_HI);
    s.st_f8(R0, R6, usb_reg::EP3_FIFO_CTRL);
    s.ld_imm(R4, 0x10);
    s.st_f8(R0, R4, usb_reg::AUTO_SHORT_CTRL);
    s.load_u8_via(R4, R5, ASIC_DMA_CTRL);
    s.and_i8(R4, !0x60);
    s.st_b(R5, R4);
    s.store_u8(R4, G_EP0_STAGE, R6);
    s.store_u8(R4, G_USB_STATE, R7);
    s.ld_imm(R5, 0x40);
    s.store_u16(R4, G_USB_MPS, R5);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R6);
    s.store_u8(R4, G_USB_TEST_MODE, R6);
    s.ld_imm(R5, 0);
    s.store_u32(R4, G_USB_EP0_TX_PTR, R5);
    s.store_u16(R4, G_USB_EP0_TX_LEN, R5);
    s.store_u32(R4, G_USB_EP0_RX_PTR, R5);
    s.store_u16(R4, G_USB_EP0_RX_LEN, R5);
    s.store_u8(R4, G_USB_REMOTE_WAKE, R5);
    s.mov(R6, R5);
    s.ld_addr(R8, G_USB_CFG_BUF);
    s.ld_sym(R7, sym::USB_CFG_DESC, 0);
    s.mov(R4, R6);
    s.bind(copy_cfg_desc_loop);
    s.add(R4, R8);
    s.mov(R5, R6);
    s.add(R5, R7);
    s.ld_ub(R5, R5);
    s.st_b(R4, R5);
    s.add_i(R6, 1);
    s.cmp_i(R6, 31);
    s.br_d(Cond::Le, copy_cfg_desc_loop, |s| s.mov(R4, R6));
    s.call(sym::IRQ_ENABLE);
    s.popn(R0);
    s.ret();
}

/// Enables USB controller and ASIC IRQ masks and runs initial PHY attach if pending.
///
/// ABI: no arguments, void return.
/// Configures `INT_EN_{MAIN,BUS,DMA,13,EP,16,EP0,EP1_IN,EP2_OUT}`, clears and enables
/// `ASIC_IRQ_EN0` (`0xC0`), arms `DMA_CFG_82` bit 7, and when `G_USB_ENUM_PENDING` is
/// set, enables the PHY pull-up (`PHY_CTRL_23`/`TEST_CTRL_25`) and polls
/// `USB_WAIT_LINE_STATE_STABLE` until J-state (`1`) or VBUS drop (`INT_STAT_BUS` bit 7).
fn usb_init_irqs(s: &mut Section) {
    let setup_attach_poll = s.local();
    let poll_line_state = s.local();
    let line_j_detected = s.local();
    let enable_irqs_done = s.local();
    s.label(sym::USB_INIT_IRQS);
    s.pushn(R2);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.call(sym::IRQ_DISABLE);
    s.ld_i8(R4, 0xE1);
    s.st_f8(R0, R4, usb_reg::INT_EN_MAIN);
    s.ld_imm(R4, 0x27);
    s.st_f8(R0, R4, usb_reg::INT_EN_BUS);
    s.ld_imm(R4, 2);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.ld_imm(R4, 14);
    s.st_f8(R0, R4, usb_reg::INT_EN_13);
    s.ld_imm(R6, 0);
    s.st_f8(R0, R6, usb_reg::INT_EN_EP);
    s.st_f8(R0, R6, usb_reg::INT_EN_16);
    s.ld_imm(R4, 0x3C);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP0);
    s.st_f8(R0, R6, usb_reg::INT_EN_EP1_IN);
    s.st_f8(R0, R6, usb_reg::INT_EN_EP2_OUT);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_imm(R4, 0x7F);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.ld_i8(R4, !0x02);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.ld_ub(R4, R5);
    s.or_i8(R4, 0xC0);
    s.st_b(R5, R4);
    s.bset_f(R0, usb_reg::DMA_CFG_82, 7);
    s.load_u8_via(R4, R5, G_USB_ENUM_PENDING);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, enable_irqs_done);
    s.st_b(R5, R6);
    s.ld_i8(R4, 0x81);
    s.st_f8(R0, R4, usb_reg::PHY_CTRL_23);
    s.ld_i8(R4, 0xC2);
    s.st_f8(R0, R4, usb_reg::TEST_CTRL_25);
    s.load_u8(R4, G_USB_SPEED_FLAG);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, setup_attach_poll, |s| s.mov(R2, R0));
    s.call(sym::HW_USB_AUX_84E_BIT0_CLR);
    s.bind(setup_attach_poll);
    s.add_i(R2, 0x25);
    s.mov(R1, R0);
    s.add_i(R1, 0x23);
    s.bind(poll_line_state);
    s.call(sym::USB_WAIT_LINE_STATE_STABLE);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 1);
    s.br(Cond::Eq, line_j_detected);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R4, usb_reg::INT_STAT_BUS);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, poll_line_state);
    s.ld_imm(R4, 0x41);
    s.st_b(R2, R4);
    s.bclr(R1, 0, 0);
    s.bclr(R1, 0, 2);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 1);
    s.jp(enable_irqs_done);
    s.bind(line_j_detected);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bclr_f(R5, usb_reg::PHY_CTRL_23, 7);
    s.bind(enable_irqs_done);
    s.call(sym::IRQ_ENABLE);
    s.popn(R2);
    s.ret();
}

/// Handles a USB bus reset and re-initializes endpoints and IRQs.
///
/// ABI: `R6` = `i8` flag (`1` to mask/unmask IRQs around HS chirp wait, `0` otherwise); void return.
/// Suppressed if motor/sys-status (`G_MOTOR_SEL & 3 == 2` and `G_SYS_STATUS & 0x40`) or
/// `G_SCAN_ACTIVE_CFG & 0x2000_0000` is set. Initiates PHY reset (`PHY_CTRL_23` bits 7, 1),
/// updates external speed aux pins (`HW_USB_AUX_84E_*`) per `LINK_STAT` bit 6 when
/// `G_USB_SPEED_FLAG != 0`, clears `G_USB_ENUM_PENDING`, re-runs `USB_INIT_ENDPOINTS`
/// and `USB_INIT_IRQS`, and sets `G_USB_VBUS_STATE = 1`.
fn usb_bus_reset(s: &mut Section) {
    let check_scan_cfg = s.local();
    let start_hs_chirp = s.local();
    let wait_chirp_done = s.local();
    let set_fs_aux_pins = s.local();
    let after_aux_pins = s.local();
    let start_reset_no_speed_flag = s.local();
    let clear_enum_zero = s.local();
    let reinit_usb = s.local();
    let exit = s.local();
    s.label(sym::USB_BUS_RESET);
    s.pushn(R1);
    s.ext_b(R1, R6);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 3);
    s.cmp_i(R4, 2);
    s.br(Cond::Ne, check_scan_cfg);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.bind(check_scan_cfg);
    s.load_u32(R4, G_SCAN_ACTIVE_CFG);
    s.and_i(R4, 0x20000000);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R0, usb_reg::TEST_CTRL_25);
    s.and_i8(R4, !0x03);
    s.st_f8(R0, R4, usb_reg::TEST_CTRL_25);
    s.bset_f(R0, usb_reg::PHY_CTRL_23, 7);
    s.ld_imm(R4, 4);
    s.st_f8(R0, R4, usb_reg::INT_STAT_BUS);
    s.load_u8(R4, G_USB_SPEED_FLAG);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, start_reset_no_speed_flag, |s| s.cmp_i(R1, 1));
    s.br(Cond::Ne, start_hs_chirp);
    s.call(sym::IRQ_DISABLE);
    s.bind(start_hs_chirp);
    s.bset_f(R0, usb_reg::PHY_CTRL_23, 1);
    s.bind(wait_chirp_done);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_BUS);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_chirp_done);
    s.ld_f8(R4, R0, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, set_fs_aux_pins);
    s.call(sym::HW_USB_AUX_84E_BIT0_SET);
    s.call(sym::HW_USB_AUX_84E_BIT4_SET);
    s.jp(after_aux_pins);
    s.bind(set_fs_aux_pins);
    s.call(sym::HW_USB_AUX_84E_BIT0_CLR);
    s.call(sym::HW_USB_AUX_84E_BIT4_CLR);
    s.bind(after_aux_pins);
    s.cmp_i(R1, 1);
    s.br(Cond::Ne, clear_enum_zero);
    s.call(sym::IRQ_ENABLE);
    s.jp_d(reinit_usb, |s| s.ld_imm(R5, 0));
    s.bind(start_reset_no_speed_flag);
    s.bset_f(R0, usb_reg::PHY_CTRL_23, 1);
    s.bind(clear_enum_zero);
    s.ld_imm(R5, 0);
    s.bind(reinit_usb);
    s.store_u8(R4, G_USB_ENUM_PENDING, R5);
    s.call(sym::USB_INIT_ENDPOINTS);
    s.call(sym::USB_INIT_IRQS);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_VBUS_STATE, R5);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Enters USB suspend state on the USB controller and ASIC.
///
/// ABI: no arguments, void return.
/// Clears speed aux pins if `G_USB_SPEED_FLAG != 0`, clears `G_USB_CONN_ACTIVE` bit 1
/// and `INT_STAT_BUS` bit 6 (`0x40`), sets `PHY_CTRL_23` bit 7, calls
/// `USB_ENTER_SUSPEND_ASIC`, sets `G_USB_SUSPEND = 1`, and sets `G_USB_CONN_ACTIVE` bit 3.
fn usb_enter_suspend(s: &mut Section) {
    let enter_suspend_regs = s.local();
    s.label(sym::USB_ENTER_SUSPEND);
    s.pushn(R2);
    s.load_u8(R4, G_USB_SPEED_FLAG);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, enter_suspend_regs);
    s.call(sym::HW_USB_AUX_84E_BIT0_CLR);
    s.call(sym::HW_USB_AUX_84E_BIT4_CLR);
    s.bind(enter_suspend_regs);
    s.ld_addr(R2, G_USB_CONN_ACTIVE);
    s.bclr(R2, 0, 1);
    s.call(sym::IRQ_DISABLE);
    s.load_u32_via(R5, R1, G_USB_BASE_PTR);
    s.ld_imm(R4, 0x40);
    s.st_f8(R5, R4, usb_reg::INT_STAT_BUS);
    s.call(sym::IRQ_ENABLE);
    s.ld_w(R5, R1);
    s.bset(R5, 0x23, 7);
    s.call(sym::USB_ENTER_SUSPEND_ASIC);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_SUSPEND, R5);
    s.bset(R2, 0, 3);
    s.popn(R2);
    s.ret();
}

/// Resumes USB clocks from suspend (K-state) and resets the PHY.
///
/// ABI: no arguments, void return.
/// Clears `CLK_CTRL_22`, polls until `CLK_CTRL_22` bit 7 clears, clears `G_USB_SUSPEND`,
/// and invokes `HW_PHY_RESET_AND_SDRAM_TEST`.
fn usb_resume_kstate(s: &mut Section) {
    let wait_clk_ready = s.local();
    s.label(sym::USB_RESUME_KSTATE);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_imm(R4, 0);
    s.st_f8(R5, R4, usb_reg::CLK_CTRL_22);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.mov(R5, R4);
    s.add_i(R5, 0x22);
    s.ld_i8(R6, 0x80);
    s.bind(wait_clk_ready);
    s.ld_ub(R4, R5);
    s.and(R4, R6);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_clk_ready);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_USB_SUSPEND, R5);
    s.call(sym::HW_PHY_RESET_AND_SDRAM_TEST);
    s.ret();
}

/// Completes deferred EP0 status-stage actions for `SET_FEATURE(TEST_MODE)` and `SET_ADDRESS`.
///
/// ABI: no arguments, void return (never returns if entering HS test mode).
/// Inspects `G_USB_SETUP_REQ`: for `SET_FEATURE` (`3`) with `G_USB_SETUP_VAL == 2`,
/// activates USB 2.0 HS test mode (`DEV_ADDR` bit 7), masks all USB IRQs, waits for VBUS
/// disconnect, and halts; for `SET_ADDRESS` (`5`), commits `G_USB_DEV_ADDR` to
/// `DEV_CTRL_28` (mirrored to `G_USB_REMOTE_WAKE`) and updates `G_USB_STATE` (`2` or `1`).
fn usb_ep0_status_stage_done(s: &mut Section) {
    let handle_set_feature = s.local();
    let set_test_ctrl_mode2 = s.local();
    let enter_test_mode = s.local();
    let wait_vbus_drop = s.local();
    let halt_after_test_mode = s.local();
    let handle_set_address = s.local();
    let store_usb_state = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_STATUS_STAGE_DONE);
    s.pushn(R0);
    s.sub_sp(1);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.load_u16(R4, G_USB_SETUP_REQ);
    s.cmp_i(R4, 3);
    s.br_d(Cond::Eq, handle_set_feature, |s| s.cmp_i(R4, 5));
    s.br(Cond::Eq, handle_set_address);
    s.jp(exit);
    s.bind(handle_set_feature);
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 2);
    s.br(Cond::Ne, exit);
    s.ld_f8(R4, R0, usb_reg::DEV_ADDR);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, set_test_ctrl_mode2);
    s.ld_f8(R4, R0, usb_reg::DEV_ADDR);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, enter_test_mode);
    s.bind(set_test_ctrl_mode2);
    s.ld_f8(R4, R0, usb_reg::TEST_CTRL_25);
    s.and_i8(R4, !0x03);
    s.or_i(R4, 2);
    s.st_f8(R0, R4, usb_reg::TEST_CTRL_25);
    s.bind(enter_test_mode);
    s.bset_f(R0, usb_reg::DEV_ADDR, 7);
    s.call(sym::IRQ_DISABLE);
    s.ld_imm(R4, 0);
    s.st_f8(R0, R4, usb_reg::INT_EN_MAIN);
    s.st_f8(R0, R4, usb_reg::INT_EN_BUS);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.st_f8(R0, R4, usb_reg::INT_EN_13);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP);
    s.st_f8(R0, R4, usb_reg::INT_EN_16);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP0);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP1_IN);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP2_OUT);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP3);
    s.ld_i8(R4, 0x81);
    s.st_f8(R0, R4, usb_reg::PHY_CTRL_23);
    s.bind(wait_vbus_drop);
    s.call(sym::USB_READ_VBUS_DEBOUNCED);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_vbus_drop);
    s.bclr_f(R0, usb_reg::DEV_ADDR, 7);
    s.ld_imm(R4, 0x41);
    s.st_f8(R0, R4, usb_reg::TEST_CTRL_25);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 0);
    s.ld_imm(R5, 0x55);
    s.ld_i8(R4, 0xAA);
    s.bind(halt_after_test_mode);
    s.st_sp_b(R5, 0);
    s.st_sp_b(R4, 0);
    s.jp(halt_after_test_mode);
    s.bind(handle_set_address);
    s.load_u8_via(R4, R6, G_USB_DEV_ADDR);
    s.st_f8(R0, R4, usb_reg::DEV_CTRL_28);
    s.ld_f8(R5, R0, usb_reg::DEV_CTRL_28);
    s.store_u8(R4, G_USB_REMOTE_WAKE, R5);
    s.ld_ub(R4, R6);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, store_usb_state, |s| s.ld_imm(R5, 2));
    s.ld_imm(R5, 1);
    s.bind(store_usb_state);
    s.store_u8(R4, G_USB_STATE, R5);
    s.bind(exit);
    s.add_sp(1);
    s.popn(R0);
    s.ret();
}

/// Continues or finishes an active EP0 Control-IN data stage transfer.
///
/// ABI: no arguments, void return.
/// Checks `G_USB_EP0_TX_ACTIVE == 1` and `G_USB_IRQ_FLAGS` bit 5; if `G_USB_EP0_TX_PTR != 0`,
/// transmits the next chunk via `USB_EP0_SEND_DATA`, otherwise transitions `G_EP0_STAGE = 6`
/// (status OUT) and clears `EP0_CFG` bit 7 and `EP0_CTRL` bit 1. Stalls EP0 if unexpected.
fn usb_ep0_in_continue(s: &mut Section) {
    let enter_status_out = s.local();
    let stall_unexpected = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_IN_CONTINUE);
    s.load_u32_via(R7, R4, G_USB_BASE_PTR);
    s.load_u8_via(R4, R5, G_USB_EP0_TX_ACTIVE);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, stall_unexpected);
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.ld_imm(R4, 0));
    s.st_b(R5, R4);
    s.load_u32_via(R6, R4, G_USB_EP0_TX_PTR);
    s.cmp_i(R6, 0);
    s.br_d(Cond::Eq, enter_status_out, |s| s.ld_imm(R5, 6));
    s.load_u16_via(R7, R4, G_USB_EP0_TX_LEN);
    s.call(sym::USB_EP0_SEND_DATA);
    s.jp(exit);
    s.bind(enter_status_out);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bclr(R7, 0x40, 7);
    s.bclr(R7, 0x42, 1);
    s.jp(exit);
    s.bind(stall_unexpected);
    s.call(sym::USB_EP0_STALL);
    s.bind(exit);
    s.ret();
}

/// Switches EP0 into the status OUT stage after an early OUT completion event.
///
/// ABI: no arguments, void return.
/// Sets `G_EP0_STAGE = 6`, flushes the EP0 FIFO (`EP0_FIFO_CTRL` bit 2), sets EP0
/// direction to OUT (`EP0_CFG` bit 7 = 0), and clears `EP0_CTRL` bits 6 and 1.
fn usb_ep0_out_complete(s: &mut Section) {
    s.label(sym::USB_EP0_OUT_COMPLETE);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_imm(R6, 6);
    s.store_u8(R4, G_EP0_STAGE, R6);
    s.bclr_f(R5, usb_reg::EP0_CTRL, 6);
    s.bset_f(R5, usb_reg::EP0_FIFO_CTRL, 2);
    s.bclr_flag(R5, usb_bit::EP0_EN);
    s.bclr_f(R5, usb_reg::EP0_CTRL, 1);
    s.ret();
}

/// Latches an 8-byte USB SETUP packet and dispatches standard USB 2.0 Chapter 9 requests.
///
/// ABI: no arguments, void return.
/// Reads `SETUP_REQ_TYPE..SETUP_LEN_HI` into `G_USB_SETUP_{REQ,VAL,IDX,LEN}`, clears
/// `INT_STAT_EP0` and `INT_STAT_MAIN` bit 0, flushes EP0 FIFO, and dispatches
/// `GET_DESCRIPTOR`, `GET_STATUS`, `GET/SET_CONFIGURATION`, `GET/SET_INTERFACE`,
/// `CLEAR/SET_FEATURE`, and `SET_ADDRESS`. Calls `USB_EP0_STALL` on unsupported or failing requests.
fn usb_ep0_handle_setup(s: &mut Section) {
    let check_if_ep_out_req = s.local();
    let check_in_req = s.local();
    let check_if_ep_in_req = s.local();
    let check_ep_get_status = s.local();
    let dispatch_get_descriptor = s.local();
    let check_desc_str0 = s.local();
    let check_desc_high = s.local();
    let do_get_desc_device = s.local();
    let do_get_desc_config = s.local();
    let do_get_desc_str0 = s.local();
    let do_get_desc_str1 = s.local();
    let do_get_desc_str2 = s.local();
    let do_get_desc_str3 = s.local();
    let do_get_desc_qualifier = s.local();
    let do_get_desc_other_speed = s.local();
    let do_get_status_device = s.local();
    let do_get_status_interface = s.local();
    let do_get_status_endpoint = s.local();
    let do_get_configuration = s.local();
    let do_get_interface = s.local();
    let do_set_configuration = s.local();
    let do_set_interface = s.local();
    let do_clear_feature_ep = s.local();
    let do_set_feature_device = s.local();
    let do_set_feature_ep = s.local();
    let do_set_address = s.local();
    let check_stall = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_HANDLE_SETUP);
    s.pushn(R0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R6, usb_reg::INT_STAT_EP0);
    s.ext_ub(R4, R4);
    s.st_f8(R6, R4, usb_reg::INT_STAT_EP0);
    s.bclr_f(R6, usb_reg::EP0_CTRL, 6);
    s.bset_f(R6, usb_reg::EP0_FIFO_CTRL, 2);
    s.ld_addr(R7, G_USB_SETUP_REQ);
    s.ld_f8(R5, R6, usb_reg::SETUP_REQ_TYPE);
    s.ext_ub(R5, R5);
    s.sll_i(R5, 8);
    s.ld_f8(R4, R6, usb_reg::SETUP_REQ);
    s.ext_ub(R4, R4);
    s.add(R4, R5);
    s.st_h(R7, R4);
    s.ld_f8(R5, R6, usb_reg::SETUP_VAL_HI);
    s.ext_ub(R5, R5);
    s.sll_i(R5, 8);
    s.ld_f8(R4, R6, usb_reg::SETUP_VAL_LO);
    s.ext_ub(R4, R4);
    s.add(R4, R5);
    s.store_u16(R5, G_USB_SETUP_VAL, R4);
    s.ld_f8(R5, R6, usb_reg::SETUP_IDX_HI);
    s.ext_ub(R5, R5);
    s.sll_i(R5, 8);
    s.ld_f8(R4, R6, usb_reg::SETUP_IDX_LO);
    s.ext_ub(R4, R4);
    s.add(R4, R5);
    s.store_u16(R5, G_USB_SETUP_IDX, R4);
    s.ld_f8(R5, R6, usb_reg::SETUP_LEN_HI);
    s.ext_ub(R5, R5);
    s.sll_i(R5, 8);
    s.ld_f8(R4, R6, usb_reg::SETUP_LEN_LO);
    s.ext_ub(R4, R4);
    s.add(R4, R5);
    s.store_u16(R5, G_USB_SETUP_LEN, R4);
    s.ld_imm(R0, 0);
    s.ld_imm(R4, 1);
    s.st_b(R6, R4);
    s.ld_uh(R4, R7);
    s.cmp_i(R4, 0x203);
    s.br(Cond::Eq, do_set_feature_ep);
    s.br_d(Cond::Gt, check_in_req, |s| s.cmp_i(R4, 9));
    s.br_d(Cond::Eq, do_set_configuration, |s| s.cmp_i(R4, 9));
    s.br_d(Cond::Gt, check_if_ep_out_req, |s| s.cmp_i(R4, 3));
    s.br_d(Cond::Eq, do_set_feature_device, |s| s.cmp_i(R4, 5));
    s.br(Cond::Eq, do_set_address);
    s.jp_d(check_stall, |s| s.ld_imm(R0, 1));
    s.bind(check_if_ep_out_req);
    s.cmp_i(R4, 0x10B);
    s.br_w(2, Cond::Eq, do_set_interface);
    s.cmp_i(R4, 0x201);
    s.br_w(2, Cond::Eq, do_clear_feature_ep);
    s.jp_d(check_stall, |s| s.ld_imm(R0, 1));
    s.bind(check_in_req);
    s.cmp_i(R4, 0x8008);
    s.br(Cond::Eq, do_get_configuration);
    s.br(Cond::Gt, check_if_ep_in_req);
    s.cmp_i(R4, 0x8000);
    s.br(Cond::Eq, do_get_status_device);
    s.cmp_i(R4, 0x8006);
    s.br(Cond::Eq, dispatch_get_descriptor);
    s.jp_dw(2, check_stall, |s| s.ld_imm(R0, 1));
    s.bind(check_if_ep_in_req);
    s.cmp_i(R4, 0x810A);
    s.br(Cond::Eq, do_get_interface);
    s.br(Cond::Gt, check_ep_get_status);
    s.cmp_i(R4, 0x8100);
    s.br(Cond::Eq, do_get_status_interface);
    s.jp_dw(2, check_stall, |s| s.ld_imm(R0, 1));
    s.bind(check_ep_get_status);
    s.cmp_i(R4, 0x8200);
    s.br(Cond::Eq, do_get_status_endpoint);
    s.jp_d(check_stall, |s| s.ld_imm(R0, 1));
    s.bind(dispatch_get_descriptor);
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0x301);
    s.br(Cond::Eq, do_get_desc_str1);
    s.br(Cond::Gt, check_desc_high);
    s.cmp_i(R4, 0x200);
    s.br(Cond::Eq, do_get_desc_config);
    s.br(Cond::Gt, check_desc_str0);
    s.cmp_i(R4, 0x100);
    s.br(Cond::Eq, do_get_desc_device);
    s.jp_d(check_stall, |s| s.ld_imm(R0, 1));
    s.bind(check_desc_str0);
    s.cmp_i(R4, 0x300);
    s.br(Cond::Eq, do_get_desc_str0);
    s.jp_d(check_stall, |s| s.ld_imm(R0, 1));
    s.bind(check_desc_high);
    s.cmp_i(R4, 0x303);
    s.br(Cond::Eq, do_get_desc_str3);
    s.br(Cond::Lt, do_get_desc_str2);
    s.cmp_i(R4, 0x600);
    s.br(Cond::Eq, do_get_desc_qualifier);
    s.cmp_i(R4, 0x700);
    s.br(Cond::Eq, do_get_desc_other_speed);
    s.jp_d(check_stall, |s| s.ld_imm(R0, 1));
    s.bind(do_get_desc_device);
    s.call(sym::USB_EP0_GET_DESC_DEVICE);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_desc_config);
    s.call(sym::USB_EP0_GET_DESC_CONFIG);
    s.jp(check_stall);
    s.bind(do_get_desc_str0);
    s.call(sym::USB_EP0_GET_DESC_STR0);
    s.jp(check_stall);
    s.bind(do_get_desc_str1);
    s.call(sym::USB_EP0_GET_DESC_STR1);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_desc_str2);
    s.call(sym::USB_EP0_GET_DESC_STR2);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_desc_str3);
    s.call(sym::USB_EP0_GET_DESC_STR3_STALL);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_desc_qualifier);
    s.call(sym::USB_EP0_GET_DESC_QUALIFIER);
    s.jp(check_stall);
    s.bind(do_get_desc_other_speed);
    s.call(sym::USB_EP0_GET_DESC_OTHER_SPEED);
    s.jp(check_stall);
    s.bind(do_get_status_device);
    s.call(sym::USB_EP0_GET_STATUS_DEVICE);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_status_interface);
    s.call(sym::USB_EP0_GET_STATUS_INTERFACE);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_status_endpoint);
    s.call(sym::USB_EP0_GET_STATUS_ENDPOINT);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_configuration);
    s.call(sym::USB_EP0_GET_CONFIGURATION);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_get_interface);
    s.call(sym::USB_EP0_GET_INTERFACE);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_set_configuration);
    s.call(sym::USB_EP0_SET_CONFIGURATION);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_set_interface);
    s.call(sym::USB_EP0_SET_INTERFACE);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_clear_feature_ep);
    s.call(sym::USB_EP0_CLEAR_FEATURE_ENDPOINT);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_set_feature_device);
    s.call(sym::USB_EP0_SET_FEATURE_DEVICE);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_set_feature_ep);
    s.call(sym::USB_EP0_SET_FEATURE_ENDPOINT);
    s.jp_d(check_stall, |s| s.ext_ub(R0, R4));
    s.bind(do_set_address);
    s.call(sym::USB_EP0_SET_ADDRESS);
    s.ext_ub(R0, R4);
    s.bind(check_stall);
    s.cmp_i(R0, 0);
    s.br(Cond::Eq, exit);
    s.call(sym::USB_EP0_STALL);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Stalls control endpoint EP0 (sets `EP0_CTRL` bits 2 and 0).
///
/// ABI: no arguments, void return.
fn usb_ep0_stall(s: &mut Section) {
    s.label(sym::USB_EP0_STALL);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bset_f(R5, usb_reg::EP0_CTRL, 2);
    s.bset_f(R5, usb_reg::EP0_CTRL, 0);
    s.ret();
}

/// Loads up to 64 bytes into the EP0 IN FIFO and arms transmission.
///
/// ABI: `R6` = source buffer pointer, `R7` = remaining byte count (`u16`); void return.
/// Sets `EP0_CFG` bit 7 (IN), copies up to 64 bytes into `EP0_FIFO_DATA`, commits a short
/// packet (`EP0_CTRL` bit 6) and clears `R6` when `< 64` bytes were sent, updates
/// `G_USB_EP0_TX_{PTR,LEN}`, sets `G_EP0_STAGE = 2` and `G_USB_EP0_TX_ACTIVE = 1`, and clears `EP0_CTRL` bit 3.
fn usb_ep0_send_data(s: &mut Section) {
    let write_fifo_loop = s.local();
    let finish_packet = s.local();
    let save_tx_state = s.local();
    s.label(sym::USB_EP0_SEND_DATA);
    s.ext_uh(R7, R7);
    s.load_u32_via(R8, R4, G_USB_BASE_PTR);
    s.bset_flag(R8, usb_bit::EP0_EN);
    s.ld_f8(R4, R8, usb_reg::EP0_FIFO_CTRL);
    s.bset_flag(R8, usb_bit::EP0_FIFO_COMMIT);
    s.ld_imm(R5, 0);
    s.cmp(R7, R5);
    s.br(Cond::Eq, finish_packet);
    s.mov(R9, R8);
    s.add_i(R9, 0x46);
    s.ld_imm(R11, 0x3F);
    s.bind(write_fifo_loop);
    s.ld_ub_inc(R4, R6);
    s.st_b(R9, R4);
    s.mov(R4, R5);
    s.add_i(R4, 1);
    s.ext_ub(R5, R4);
    s.mov(R4, R7);
    s.sub_i(R4, 1);
    s.cmp(R5, R11);
    s.br_d(Cond::Ugt, finish_packet, |s| s.ext_uh(R7, R4));
    s.cmp_i(R7, 0);
    s.br(Cond::Ne, write_fifo_loop);
    s.bind(finish_packet);
    s.bclr_flag(R8, usb_bit::EP0_FIFO_COMMIT);
    s.cmp_i(R5, 64);
    s.br(Cond::Eq, save_tx_state);
    s.bset_f(R8, usb_reg::EP0_CTRL, 6);
    s.ld_imm(R6, 0);
    s.bind(save_tx_state);
    s.store_u32(R4, G_USB_EP0_TX_PTR, R6);
    s.store_u16(R4, G_USB_EP0_TX_LEN, R7);
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bclr_f(R8, usb_reg::EP0_CTRL, 3);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.ret();
}

/// Arms EP0 to transmit a short/ZLP IN status or single-packet response.
///
/// ABI: no arguments, void return.
/// Sets `EP0_CTRL` bit 6 (commit short packet), zeroes `G_USB_EP0_TX_{PTR,LEN}`, and clears `EP0_CTRL` bit 3.
fn usb_ep0_arm_status_in(s: &mut Section) {
    s.label(sym::USB_EP0_ARM_STATUS_IN);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bset_f(R5, usb_reg::EP0_CTRL, 6);
    s.ld_imm(R6, 0);
    s.store_u32(R4, G_USB_EP0_TX_PTR, R6);
    s.store_u16(R4, G_USB_EP0_TX_LEN, R6);
    s.bclr_f(R5, usb_reg::EP0_CTRL, 3);
    s.ret();
}

/// Handles `GET_DESCRIPTOR(Device)` (`0x0100`).
///
/// ABI: no arguments; returns `R4 = 0` (success).
/// Sends `USB_DEV_DESC` clamped to `G_USB_SETUP_LEN` via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_device(s: &mut Section) {
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_DEVICE);
    s.ld_sym(R6, sym::USB_DEV_DESC, 0);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub(R5, R6);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ld_imm(R4, 0);
    s.ret();
}

/// Handles `GET_DESCRIPTOR(Configuration)` (`0x0200`).
///
/// ABI: no arguments, void return.
/// Patches `G_USB_CFG_BUF` with descriptor type `2` and current-speed EP1/EP2 max packet
/// size (`64` Full-Speed or `512` High-Speed per `LINK_STAT` bit 6), then sends
/// `min(wTotalLength, G_USB_SETUP_LEN)` bytes via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_config(s: &mut Section) {
    let fill_hs_endpoints = s.local();
    let clamp_len = s.local();
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_CONFIG);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_addr(R6, G_USB_CFG_BUF);
    s.ld_imm(R4, 2);
    s.st_b_d(R6, R4, 1);
    s.ld_f8(R4, R5, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, fill_hs_endpoints, |s| s.ld_imm(R5, 1));
    s.ld_imm(R4, 1);
    s.st_b_d(R6, R4, 5);
    s.ld_imm(R4, 0x40);
    s.st_b_d(R6, R4, 0x1D);
    s.st_b_d(R6, R4, 0x16);
    s.ld_imm(R4, 0);
    s.st_b_d(R6, R4, 0x1E);
    s.st_b_d(R6, R4, 0x17);
    s.st_b_d(R6, R4, 0x1F);
    s.st_b_d(R6, R4, 0x18);
    s.jp(clamp_len);
    s.bind(fill_hs_endpoints);
    s.ld_addr(R4, G_USB_CFG_BUF);
    s.st_b_d(R4, R5, 5);
    s.ld_imm(R5, 0);
    s.st_b_d(R4, R5, 0x1D);
    s.st_b_d(R4, R5, 0x16);
    s.ld_imm(R5, 2);
    s.st_b_d(R4, R5, 0x1E);
    s.st_b_d(R4, R5, 0x17);
    s.ld_i8(R5, 0xFF);
    s.st_b_d(R4, R5, 0x1F);
    s.st_b_d(R4, R5, 0x18);
    s.bind(clamp_len);
    s.ld_addr(R6, G_USB_CFG_BUF);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub_d(R5, R6, 2);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ret();
}

/// Handles `GET_DESCRIPTOR(String 0 — Language ID)` (`0x0300`).
///
/// ABI: no arguments, void return.
/// Sends `USB_STR0_DESC` clamped to `G_USB_SETUP_LEN` via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_str0(s: &mut Section) {
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_STR0);
    s.ld_sym(R6, sym::USB_STR0_DESC, 0);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub(R5, R6);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ret();
}

/// Handles `GET_DESCRIPTOR(String 1 — Manufacturer)` (`0x0301`).
///
/// ABI: no arguments; returns `R4 = 0` (success).
/// Sends `USB_STR1_DESC` clamped to `G_USB_SETUP_LEN` via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_str1(s: &mut Section) {
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_STR1);
    s.ld_sym(R6, sym::USB_STR1_DESC, 0);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub(R5, R6);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ld_imm(R4, 0);
    s.ret();
}

/// Handles `GET_DESCRIPTOR(String 2 — Product)` (`0x0302`).
///
/// ABI: no arguments; returns `R4 = 0` (success).
/// Sends `USB_STR2_DESC` clamped to `G_USB_SETUP_LEN` via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_str2(s: &mut Section) {
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_STR2);
    s.ld_sym(R6, sym::USB_STR2_DESC, 0);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub(R5, R6);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ld_imm(R4, 0);
    s.ret();
}

/// Rejects `GET_DESCRIPTOR(String 3)` (`0x0303`) so the caller stalls EP0.
///
/// ABI: no arguments; returns `R4 = 1` (stall).
fn usb_ep0_get_desc_str3_stall(s: &mut Section) {
    s.label(sym::USB_EP0_GET_DESC_STR3_STALL);
    s.ld_imm(R4, 1);
    s.ret();
}

/// Handles `GET_DESCRIPTOR(Device_Qualifier)` (`0x0600`).
///
/// ABI: no arguments, void return.
/// Sends `USB_QUAL_DESC` clamped to `G_USB_SETUP_LEN` via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_qualifier(s: &mut Section) {
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_QUALIFIER);
    s.ld_sym(R6, sym::USB_QUAL_DESC, 0);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub(R5, R6);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ret();
}

/// Handles `GET_DESCRIPTOR(Other_Speed_Configuration)` (`0x0700`).
///
/// ABI: no arguments, void return.
/// Patches `G_USB_CFG_BUF` with descriptor type `7` and opposite-speed EP1/EP2 max packet
/// size (`512` when Full-Speed, `64` when High-Speed per `LINK_STAT` bit 6), then sends
/// `min(wTotalLength, G_USB_SETUP_LEN)` bytes via `USB_EP0_SEND_DATA`.
fn usb_ep0_get_desc_other_speed(s: &mut Section) {
    let fill_other_fs_endpoints = s.local();
    let clamp_len = s.local();
    let send_desc = s.local();
    s.label(sym::USB_EP0_GET_DESC_OTHER_SPEED);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_addr(R6, G_USB_CFG_BUF);
    s.ld_imm(R4, 7);
    s.st_b_d(R6, R4, 1);
    s.ld_f8(R4, R5, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, fill_other_fs_endpoints, |s| s.ld_imm(R4, 1));
    s.st_b_d(R6, R4, 5);
    s.ld_imm(R4, 0);
    s.st_b_d(R6, R4, 0x1D);
    s.st_b_d(R6, R4, 0x16);
    s.ld_imm(R4, 2);
    s.st_b_d(R6, R4, 0x1E);
    s.st_b_d(R6, R4, 0x17);
    s.ld_i8(R4, 0xFF);
    s.st_b_d(R6, R4, 0x1F);
    s.st_b_d(R6, R4, 0x18);
    s.jp(clamp_len);
    s.bind(fill_other_fs_endpoints);
    s.ld_addr(R5, G_USB_CFG_BUF);
    s.st_b_d(R5, R4, 5);
    s.ld_imm(R4, 0x40);
    s.st_b_d(R5, R4, 0x1D);
    s.st_b_d(R5, R4, 0x16);
    s.ld_imm(R4, 0);
    s.st_b_d(R5, R4, 0x1E);
    s.st_b_d(R5, R4, 0x17);
    s.st_b_d(R5, R4, 0x1F);
    s.st_b_d(R5, R4, 0x18);
    s.bind(clamp_len);
    s.ld_addr(R6, G_USB_CFG_BUF);
    s.ld_addr(R8, G_USB_SETUP_LEN);
    s.ld_ub_d(R5, R6, 2);
    s.ld_uh(R4, R8);
    s.cmp(R5, R4);
    s.br_d(Cond::Ule, send_desc, |s| s.ext_uh(R7, R5));
    s.ld_uh(R7, R8);
    s.bind(send_desc);
    s.call_d(sym::USB_EP0_SEND_DATA, |s| s.ext_uh(R7, R7));
    s.ret();
}

/// Handles standard `GET_STATUS(Device)` (`0x8000`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid parameters (stall).
/// Validates `wValue == 0`, `wIndex == 0`, and `wLength != 0`; writes `[0x01, 0x00]`
/// (self-powered) into `EP0_FIFO_DATA`, sets `G_EP0_STAGE = 2` and `G_USB_EP0_TX_ACTIVE = 1`,
/// and calls `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_get_status_device(s: &mut Section) {
    let commit_status = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_GET_STATUS_DEVICE);
    s.pushn(R0);
    s.load_u16_via(R7, R8, G_USB_SETUP_LEN);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_imm(R5, 4);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R5, R4, G_USB_SETUP_IDX);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_uh(R4, R8);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.bset_flag(R6, usb_bit::EP0_FIFO_COMMIT);
    s.st_f8(R6, R0, usb_reg::EP0_FIFO_DATA);
    s.mov(R4, R7);
    s.sub_i(R4, 1);
    s.ext_uh(R7, R4);
    s.cmp_i(R7, 0);
    s.br(Cond::Eq, commit_status);
    s.st_f8(R6, R5, usb_reg::EP0_FIFO_DATA);
    s.bind(commit_status);
    s.bclr_flag(R6, usb_bit::EP0_FIFO_COMMIT);
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.ld_imm(R0, 0));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `GET_STATUS(Interface)` (`0x8100`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid state/parameters (stall).
/// Validates `G_USB_STATE == 4` (Configured), `wValue == 0`, `wIndex == 0`, and `wLength != 0`;
/// writes `[0x00, 0x00]` into `EP0_FIFO_DATA` and arms EP0 TX via `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_get_status_interface(s: &mut Section) {
    let commit_status = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_GET_STATUS_INTERFACE);
    s.pushn(R0);
    s.load_u16_via(R7, R8, G_USB_SETUP_LEN);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_imm(R5, 4);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R5, R4, G_USB_SETUP_IDX);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_uh(R4, R8);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.bset_flag(R6, usb_bit::EP0_FIFO_COMMIT);
    s.st_f8(R6, R5, usb_reg::EP0_FIFO_DATA);
    s.mov(R4, R7);
    s.sub_i(R4, 1);
    s.ext_uh(R7, R4);
    s.cmp_i(R7, 0);
    s.br(Cond::Eq, commit_status);
    s.st_f8(R6, R5, usb_reg::EP0_FIFO_DATA);
    s.bind(commit_status);
    s.bclr_flag(R6, usb_bit::EP0_FIFO_COMMIT);
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.ld_imm(R0, 0));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `GET_STATUS(Endpoint)` (`0x8200`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid endpoint/state (stall).
/// Matches `G_USB_SETUP_IDX` against EP0 (`0x00`), EP1 (`EP1_CFG`), or EP2 (`EP2_CFG`,
/// requiring `G_USB_STATE == 4`), reads the endpoint halt bit from `EP{0,1,2}_CTRL`,
/// writes `[halt, 0x00]` to `EP0_FIFO_DATA`, and arms EP0 TX via `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_get_status_endpoint(s: &mut Section) {
    let check_ep1 = s.local();
    let check_ep2 = s.local();
    let test_ep_halt = s.local();
    let set_halted = s.local();
    let write_status_fifo = s.local();
    let commit_status = s.local();
    let return_status = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_GET_STATUS_ENDPOINT);
    s.pushn(R0);
    s.load_u16_via(R6, R4, G_USB_SETUP_IDX);
    s.ld_imm(R8, 0);
    s.load_u32_via(R7, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_imm(R5, 4);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_flag(R7, usb_bit::EP0_EN);
    s.mov(R4, R6);
    s.and_i(R4, 0xFF00);
    s.cmp(R4, R8);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R5, R4, G_USB_SETUP_LEN);
    s.cmp(R5, R8);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.ext_ub(R4, R6);
    s.cmp(R4, R8);
    s.br(Cond::Ne, check_ep1);
    s.ld_f8(R4, R7, usb_reg::EP0_CTRL);
    s.and_i(R4, 4);
    s.cmp(R4, R8);
    s.br(Cond::Ne, set_halted);
    s.ld_f8(R4, R7, usb_reg::EP0_CTRL);
    s.and(R4, R0);
    s.cmp(R4, R8);
    s.br(Cond::Eq, write_status_fifo);
    s.jp_d(write_status_fifo, |s| s.ld_imm(R8, 1));
    s.bind(check_ep1);
    s.ld_f8(R4, R7, usb_reg::EP1_CFG);
    s.ext_ub(R4, R4);
    s.ext_ub(R5, R6);
    s.cmp(R4, R5);
    s.br(Cond::Ne, check_ep2);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br(Cond::Ne, return_status);
    s.load_u16_via(R5, R4, G_USB_SETUP_LEN);
    s.ld_f8(R4, R7, usb_reg::EP1_CTRL);
    s.jp_d(test_ep_halt, |s| s.and_i(R4, 1));
    s.bind(check_ep2);
    s.ld_f8(R4, R7, usb_reg::EP2_CFG);
    s.ext_ub(R4, R4);
    s.ext_ub(R5, R6);
    s.cmp(R4, R5);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R5, R4, G_USB_SETUP_LEN);
    s.ld_f8(R4, R7, usb_reg::EP2_CTRL);
    s.and_i(R4, 1);
    s.bind(test_ep_halt);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, write_status_fifo);
    s.bind(set_halted);
    s.ld_imm(R8, 1);
    s.bind(write_status_fifo);
    s.bset_flag(R7, usb_bit::EP0_FIFO_COMMIT);
    s.st_f8(R7, R8, usb_reg::EP0_FIFO_DATA);
    s.mov(R4, R5);
    s.sub_i(R4, 1);
    s.ext_uh(R5, R4);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Eq, commit_status, |s| s.ld_imm(R4, 0));
    s.st_f8(R7, R4, usb_reg::EP0_FIFO_DATA);
    s.bind(commit_status);
    s.bclr_flag(R7, usb_bit::EP0_FIFO_COMMIT);
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.ld_imm(R0, 0));
    s.bind(return_status);
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `GET_CONFIGURATION` (`0x8008`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid parameters (stall).
/// Writes the active configuration byte (`G_USB_EP_HALT_MASK` when `G_USB_STATE == 4`,
/// else `0`) into `EP0_FIFO_DATA` and arms EP0 TX via `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_get_configuration(s: &mut Section) {
    let write_cfg_byte = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_GET_CONFIGURATION);
    s.pushn(R0);
    s.ld_imm(R7, 0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_imm(R5, 4);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp(R4, R7);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_IDX);
    s.cmp(R4, R7);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_LEN);
    s.cmp(R4, R7);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br(Cond::Ne, write_cfg_byte);
    s.load_u8_via(R7, R4, G_USB_EP_HALT_MASK);
    s.bind(write_cfg_byte);
    s.bset_flag(R6, usb_bit::EP0_FIFO_COMMIT);
    s.st_f8(R6, R7, usb_reg::EP0_FIFO_DATA);
    s.bclr_flag(R6, usb_bit::EP0_FIFO_COMMIT);
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.ld_imm(R0, 0));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `GET_INTERFACE` (`0x810A`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid state/parameters (stall).
/// Validates `G_USB_STATE == 4`, `wValue == 0`, `wIndex == 0`, and `wLength != 0`; writes
/// alternate setting `0` to `EP0_FIFO_DATA` and arms EP0 TX via `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_get_interface(s: &mut Section) {
    let exit = s.local();
    s.label(sym::USB_EP0_GET_INTERFACE);
    s.pushn(R0);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_addr(R7, G_EP0_STAGE);
    s.ld_imm(R4, 4);
    s.st_b(R7, R4);
    s.bset_flag(R5, usb_bit::EP0_EN);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R6, R4, G_USB_SETUP_IDX);
    s.cmp_i(R6, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_LEN);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.bset_flag(R5, usb_bit::EP0_FIFO_COMMIT);
    s.st_f8(R5, R6, usb_reg::EP0_FIFO_DATA);
    s.bclr_flag(R5, usb_bit::EP0_FIFO_COMMIT);
    s.ld_imm(R4, 2);
    s.st_b(R7, R4);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.mov(R0, R6));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `SET_CONFIGURATION` (`0x0009`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid state/parameters (stall).
/// Requires non-zero `DEV_CTRL_28`, `wIndex == 0`, `wLength == 0`, and `wValue` in `{0, 1}`.
/// Unconfigures (`G_USB_STATE = 2`, disables EP1/EP2) for `0`, or configures (`G_USB_STATE = 4`,
/// `G_USB_MPS = 512` HS / `64` FS, enables EP1/EP2) for `1`, then arms status IN (`G_EP0_STAGE = 5`).
fn usb_ep0_set_configuration(s: &mut Section) {
    let unconfigure = s.local();
    let configure_ep = s.local();
    let configure_fs = s.local();
    let enable_endpoints = s.local();
    let finish_set_config = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_SET_CONFIGURATION);
    s.pushn(R0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_imm(R5, 7);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.ld_f8(R4, R6, usb_reg::DEV_CTRL_28);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_dw(2, Cond::Eq, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_IDX);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_LEN);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, unconfigure, |s| s.cmp(R4, R0));
    s.br_d(Cond::Eq, configure_ep, |s| s.mov(R4, R0));
    s.jp(exit);
    s.bind(unconfigure);
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_USB_STATE, R5);
    s.bset_flag(R6, usb_bit::EP1_CTRL_STALL);
    s.bclr_f(R6, usb_reg::EP1_DMA_EN, 5);
    s.bset_flag(R6, usb_bit::EP2_CTRL_STALL);
    s.ld_f8(R4, R6, usb_reg::EP2_DMA_EN);
    s.and_i8(R4, !0x20);
    s.jp(finish_set_config);
    s.bind(configure_ep);
    s.load_u8_via(R5, R4, G_USB_SETUP_VAL.lo_byte());
    s.store_u8(R4, G_USB_EP_HALT_MASK, R5);
    s.ld_f8(R4, R6, usb_reg::LINK_STAT);
    s.mov(R7, R4);
    s.and_i(R7, 64);
    s.cmp_i(R7, 0);
    s.br_d(Cond::Ne, configure_fs, |s| s.ld_imm(R5, 4));
    s.store_u8(R4, G_USB_STATE, R5);
    s.ld_imm(R5, 0x200);
    s.store_u16(R4, G_USB_MPS, R5);
    s.ld_f8(R4, R6, usb_reg::EP1_DMA_EN);
    s.and_i8(R4, !0x07);
    s.or_i(R4, 5);
    s.st_f8(R6, R4, usb_reg::EP1_DMA_EN);
    s.bset_f(R6, usb_reg::EP1_CTRL_HI, 0);
    s.ld_f8(R4, R6, usb_reg::EP2_DMA_EN);
    s.and_i8(R4, !0x07);
    s.jp_d(enable_endpoints, |s| s.or_i(R4, 5));
    s.bind(configure_fs);
    s.store_u8(R4, G_USB_STATE, R5);
    s.ld_imm(R5, 0x40);
    s.store_u16(R4, G_USB_MPS, R5);
    s.ld_f8(R4, R6, usb_reg::EP1_DMA_EN);
    s.and_i8(R4, !0x07);
    s.or_i(R4, 4);
    s.st_f8(R6, R4, usb_reg::EP1_DMA_EN);
    s.bset_f(R6, usb_reg::EP1_CTRL_HI, 0);
    s.ld_f8(R4, R6, usb_reg::EP2_DMA_EN);
    s.and_i8(R4, !0x07);
    s.or_i(R4, 4);
    s.bind(enable_endpoints);
    s.st_f8(R6, R4, usb_reg::EP2_DMA_EN);
    s.bset_f(R6, usb_reg::EP2_CTRL_HI, 0);
    s.bset_f(R6, usb_reg::AUTO_SHORT_CTRL, 4);
    s.bset_f(R6, usb_reg::EP1_DMA_EN, 5);
    s.ld_f8(R4, R6, usb_reg::EP2_DMA_EN);
    s.or_i(R4, 32);
    s.bind(finish_set_config);
    s.st_f8(R6, R4, usb_reg::EP2_DMA_EN);
    s.ld_imm(R5, 5);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.ld_imm(R0, 0));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `SET_INTERFACE` (`0x010B`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid state/parameters (stall).
/// Validates `G_USB_STATE == 4` and `wValue == wIndex == wLength == 0`, resets EP1/EP2
/// data toggles (`EP{1,2}_CTRL_HI` bit 0) and NAK bits (`EP{1,2}_CTRL` bit 1), sets
/// `G_EP0_STAGE = 5`, and calls `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_set_interface(s: &mut Section) {
    let exit = s.local();
    s.label(sym::USB_EP0_SET_INTERFACE);
    s.pushn(R0);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_addr(R6, G_EP0_STAGE);
    s.ld_imm(R4, 7);
    s.st_b(R6, R4);
    s.bset_flag(R5, usb_bit::EP0_EN);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_IDX);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R7, R4, G_USB_SETUP_LEN);
    s.cmp_i(R7, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_f8(R4, R5, usb_reg::EP1_CTRL_HI);
    s.or(R4, R0);
    s.st_f8(R5, R4, usb_reg::EP1_CTRL_HI);
    s.bset_flag(R5, usb_bit::EP1_CTRL_STALL);
    s.ld_f8(R4, R5, usb_reg::EP2_CTRL_HI);
    s.or(R4, R0);
    s.st_f8(R5, R4, usb_reg::EP2_CTRL_HI);
    s.bset_flag(R5, usb_bit::EP2_CTRL_STALL);
    s.ld_imm(R4, 5);
    s.st_b(R6, R4);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.mov(R0, R7));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `CLEAR_FEATURE(ENDPOINT_HALT)` (`0x0201`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid endpoint/state (stall).
/// Validates `wValue == 0`, `wLength == 0`, `wIndex` high byte `0`, and `G_USB_STATE == 4`;
/// clears halt (`EP{1,2}_CTRL` bit 0), resets data toggle, flushes FIFO, sets
/// `G_EP0_STAGE = 5`, and calls `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_clear_feature_endpoint(s: &mut Section) {
    let check_ep2 = s.local();
    let arm_status_in = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_CLEAR_FEATURE_ENDPOINT);
    s.pushn(R0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_addr(R7, G_EP0_STAGE);
    s.ld_imm(R4, 7);
    s.st_b(R7, R4);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_LEN);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R4, R5, G_USB_SETUP_IDX);
    s.mov(R8, R4);
    s.and_i(R8, 0xFF00);
    s.cmp_i(R8, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_ub(R5, R5);
    s.ld_f8(R4, R6, usb_reg::EP1_CFG);
    s.ext_ub(R4, R4);
    s.cmp(R5, R4);
    s.br(Cond::Ne, check_ep2);
    s.load_u8_via(R5, R4, G_USB_STATE);
    s.cmp_i(R5, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.st_f8(R6, R0, usb_reg::EP1_CTRL_HI);
    s.bset_flag(R6, usb_bit::EP1_CTRL_STALL);
    s.bclr_f(R6, usb_reg::EP1_CTRL, 0);
    s.st_f8(R6, R5, usb_reg::EP1_FIFO_CTRL);
    s.ld_imm(R4, 5);
    s.st_b(R7, R4);
    s.jp_d(arm_status_in, |s| s.mov(R0, R8));
    s.bind(check_ep2);
    s.load_u8_via(R5, R4, G_USB_SETUP_IDX.lo_byte());
    s.ld_f8(R4, R6, usb_reg::EP2_CFG);
    s.ext_ub(R4, R4);
    s.cmp(R5, R4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u8_via(R5, R4, G_USB_STATE);
    s.cmp_i(R5, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_imm(R4, 1);
    s.st_f8(R6, R4, usb_reg::EP2_CTRL_HI);
    s.bset_flag(R6, usb_bit::EP2_CTRL_STALL);
    s.bclr_f(R6, usb_reg::EP2_CTRL, 0);
    s.st_f8(R6, R5, usb_reg::EP2_FIFO_CTRL);
    s.ld_imm(R0, 0);
    s.ld_imm(R5, 5);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bind(arm_status_in);
    s.call(sym::USB_EP0_ARM_STATUS_IN);
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `SET_FEATURE(TEST_MODE)` on Device (`0x0003`, `wValue == 2`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid selector/speed (stall).
/// Requires High-Speed (`LINK_STAT` bit 6 == 0) and `wLength == 0`. Selects Test_J (`1`),
/// Test_K (`2`), Test_SE0_NAK (`3`), or Test_Packet (`4`, configuring EP3 and loading the
/// 53-byte `USB_TEST_PKT` into `EP3_FIFO_DATA`), sets `DEV_ADDR` test bits, sets
/// `G_EP0_STAGE = 5`, and calls `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_set_feature_device(s: &mut Section) {
    let check_test_sel_3_4 = s.local();
    let test_j = s.local();
    let test_k = s.local();
    let test_se0_nak = s.local();
    let test_packet = s.local();
    let load_test_pkt_loop = s.local();
    let write_test_mode_reg = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_SET_FEATURE_DEVICE);
    s.pushn(R0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_imm(R5, 7);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 2);
    s.br_dw(2, Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_LEN);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_f8(R4, R6, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_IDX);
    s.srl_i(R4, 8);
    s.cmp_i(R4, 2);
    s.br_d(Cond::Eq, test_k, |s| s.cmp_i(R4, 2));
    s.br_d(Cond::Gt, check_test_sel_3_4, |s| s.cmp_i(R4, 3));
    s.cmp(R4, R0);
    s.br_d(Cond::Eq, test_j, |s| s.ld_imm(R5, 5));
    s.jp_d(exit, |s| s.mov(R4, R0));
    s.bind(check_test_sel_3_4);
    s.br_d(Cond::Eq, test_se0_nak, |s| s.cmp_i(R4, 4));
    s.br_d(Cond::Eq, test_packet, |s| s.mov(R4, R0));
    s.jp(exit);
    s.bind(test_j);
    s.ld_imm(R0, 0);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_f8(R4, R6, usb_reg::DEV_ADDR);
    s.jp_d(write_test_mode_reg, |s| s.or_i(R4, 4));
    s.bind(test_k);
    s.ld_imm(R0, 0);
    s.ld_imm(R5, 5);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_f8(R4, R6, usb_reg::DEV_ADDR);
    s.jp_d(write_test_mode_reg, |s| s.or_i(R4, 2));
    s.bind(test_se0_nak);
    s.ld_imm(R0, 0);
    s.ld_imm(R5, 5);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_f8(R4, R6, usb_reg::DEV_ADDR);
    s.jp_d(write_test_mode_reg, |s| s.or_i(R4, 8));
    s.bind(test_packet);
    s.ld_imm(R0, 0);
    s.ld_imm(R5, 5);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bset_f(R6, usb_reg::EP3_CFG, 7);
    s.ld_f8(R4, R6, usb_reg::EP3_CFG);
    s.or_i(R4, 15);
    s.st_f8(R6, R4, usb_reg::EP3_CFG);
    s.bclr_f(R6, usb_reg::EP1_DMA_EN, 5);
    s.bclr_f(R6, usb_reg::EP2_DMA_EN, 5);
    s.bset_f(R6, usb_reg::EP3_DMA_EN, 5);
    s.bclr_f(R6, usb_reg::INT_EN_EP3, 1);
    s.ld_f8(R4, R6, usb_reg::EP3_DMA_EN);
    s.and_i8(R4, !0x07);
    s.or_i(R4, 4);
    s.st_f8(R6, R4, usb_reg::EP3_DMA_EN);
    s.bset_f(R6, usb_reg::EP3_DMA_EN, 5);
    s.bset_f(R6, usb_reg::AUTO_SHORT_CTRL, 4);
    s.bset_f(R6, usb_reg::EP3_FIFO_CTRL, 2);
    s.bset_f(R6, usb_reg::EP3_FIFO_CTRL, 1);
    s.mov(R5, R0);
    s.ld_imm(R9, 0x34);
    s.mov(R7, R6);
    s.add_i(R7, 0x66);
    s.ld_sym(R8, sym::USB_TEST_PKT, 0);
    s.mov(R4, R5);
    s.bind(load_test_pkt_loop);
    s.add(R4, R8);
    s.ld_ub(R4, R4);
    s.st_b(R7, R4);
    s.add_i(R5, 1);
    s.cmp(R5, R9);
    s.br_d(Cond::Le, load_test_pkt_loop, |s| s.mov(R4, R5));
    s.bclr_f(R6, usb_reg::EP3_FIFO_CTRL, 1);
    s.ld_f8(R4, R6, usb_reg::DEV_ADDR);
    s.or_i(R4, 1);
    s.bind(write_test_mode_reg);
    s.st_f8(R6, R4, usb_reg::DEV_ADDR);
    s.call(sym::USB_EP0_ARM_STATUS_IN);
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `SET_FEATURE(ENDPOINT_HALT)` (`0x0203`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid endpoint/state (stall).
/// Validates `G_USB_STATE == 4`, `wValue == 0`, `wLength == 0`, and `wIndex` high byte `0`;
/// sets stall bit 0 in `EP1_CTRL` or `EP2_CTRL`, sets `G_EP0_STAGE = 5`, and calls `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_set_feature_endpoint(s: &mut Section) {
    let check_ep2 = s.local();
    let arm_status_in = s.local();
    let exit = s.local();
    s.label(sym::USB_EP0_SET_FEATURE_ENDPOINT);
    s.pushn(R0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_addr(R7, G_EP0_STAGE);
    s.ld_imm(R4, 7);
    s.st_b(R7, R4);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_VAL);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_LEN);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R4, R5, G_USB_SETUP_IDX);
    s.mov(R8, R4);
    s.and_i(R8, 0xFF00);
    s.cmp_i(R8, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.ld_ub(R5, R5);
    s.ld_f8(R4, R6, usb_reg::EP1_CFG);
    s.ext_ub(R4, R4);
    s.cmp(R5, R4);
    s.br(Cond::Ne, check_ep2);
    s.ld_f8(R4, R6, usb_reg::EP1_CTRL);
    s.or(R4, R0);
    s.st_f8(R6, R4, usb_reg::EP1_CTRL);
    s.ld_imm(R4, 5);
    s.st_b(R7, R4);
    s.jp_d(arm_status_in, |s| s.mov(R0, R8));
    s.bind(check_ep2);
    s.load_u8_via(R5, R4, G_USB_SETUP_IDX.lo_byte());
    s.ld_f8(R4, R6, usb_reg::EP2_CFG);
    s.ext_ub(R4, R4);
    s.cmp(R5, R4);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.bset_f(R6, usb_reg::EP2_CTRL, 0);
    s.ld_imm(R0, 0);
    s.ld_imm(R5, 5);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.bind(arm_status_in);
    s.call(sym::USB_EP0_ARM_STATUS_IN);
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Handles standard `SET_ADDRESS` (`0x0005`).
///
/// ABI: no arguments; returns `R4 = 0` on success, `1` on invalid state/parameters (stall).
/// Validates `G_USB_STATE` in `{1, 2}`, `wIndex == 0`, `wLength == 0`, and `wValue <= 127`;
/// saves the pending address in `G_USB_DEV_ADDR` (committed in `USB_EP0_STATUS_STAGE_DONE`),
/// flushes EP0 FIFO, sets `G_EP0_STAGE = 5`, and calls `USB_EP0_ARM_STATUS_IN`.
fn usb_ep0_set_address(s: &mut Section) {
    let exit = s.local();
    s.label(sym::USB_EP0_SET_ADDRESS);
    s.pushn(R0);
    s.load_u32_via(R6, R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 1);
    s.ld_addr(R8, G_EP0_STAGE);
    s.ld_imm(R4, 7);
    s.st_b(R8, R4);
    s.load_u8(R4, G_USB_STATE);
    s.sub_i(R4, 1);
    s.ext_ub(R4, R4);
    s.cmp(R4, R0);
    s.br_d(Cond::Ugt, exit, |s| s.mov(R4, R0));
    s.load_u16(R4, G_USB_SETUP_IDX);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R7, R4, G_USB_SETUP_LEN);
    s.cmp_i(R7, 0);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R0));
    s.load_u16_via(R4, R5, G_USB_SETUP_VAL);
    s.cmp_i(R4, 127);
    s.br_d(Cond::Ugt, exit, |s| s.mov(R4, R0));
    s.ld_ub(R5, R5);
    s.store_u8(R4, G_USB_DEV_ADDR, R5);
    s.bset_flag(R6, usb_bit::EP0_EN);
    s.bset_f(R6, usb_reg::EP0_FIFO_CTRL, 2);
    s.ld_imm(R4, 5);
    s.st_b(R8, R4);
    s.call_d(sym::USB_EP0_ARM_STATUS_IN, |s| s.mov(R0, R7));
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}
