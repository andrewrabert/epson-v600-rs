//! ASIC Timer 0 tick (LED/buttons/lamp-hours/EuP), Timer 1 callback & microsecond delay timer.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::Cond;

use crate::regs::*;
use crate::sym;

/// Emit ASIC Timer 0/1 setup, periodic tick handler, and busy-wait delay routines.
pub fn emit_timer(s: &mut Section) {
    hw_enable_timer0(s);
    timer0_tick_handler(s);
    hw_arm_timer1(s);
    timer1_dispatch_cb(s);
    hw_delay_timer(s);
}

/// Initialize and start ASIC Timer 0 (`ASIC_TMR0_RELOAD = 0x64`), resetting
/// `G_TMR0_DIV`, clearing `ASIC_IRQ_ST4` bit 0, and enabling `ASIC_IRQ_EN6` bits `0..1`.
///
/// `0x0200B152..0x0200B186` (52 bytes)
fn hw_enable_timer0(s: &mut Section) {
    s.label(sym::HW_ENABLE_TIMER0);
    s.ld_imm(R5, 0);
    s.store_u8(R4, G_TMR0_DIV, R5);
    s.clr_bit(R6, asic_bit::TMR0_EN);
    s.ld_imm(R5, 0x64);
    s.store_u16(R4, ASIC_TMR0_RELOAD, R5);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.bclr_f(R5, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0), 0);
    s.ld_f8(R4, R5, ASIC_IRQ_EN6.from_base(ASIC_IRQ_EN0));
    s.or_i(R4, 3);
    s.st_f8(R5, R4, ASIC_IRQ_EN6.from_base(ASIC_IRQ_EN0));
    s.bset(R6, 0, 0);
    s.ret();
}

/// Periodic Timer 0 ISR tick handler (÷25 via `G_TMR0_DIV`): updates breathing/status
/// LEDs, accumulates active lamp hours (`G_LAMP_CNT_*`), enforces motor-hold release
/// (`G_MOTOR_HOLD_STATE`, `ASIC_MOT_CTRL`), ticks EuP auto-sleep, and schedules idle tasks
/// in `G_BOOT_TASK_MASK`.
///
/// `0x0200B186..0x0200B4AE` (808 bytes)
fn timer0_tick_handler(s: &mut Section) {
    let breathe_set_dir = s.local();
    let breathe_step = s.local();
    let breathe_chk_inc = s.local();
    let breathe_store_val = s.local();
    let breathe_load_arg = s.local();
    let awake_led_level = s.local();
    let apply_breathe_led = s.local();
    let fault_blink_led = s.local();
    let fault_led_on = s.local();
    let fault_eup_check = s.local();
    let lamp_hour_tick = s.local();
    let lamp_chk_sub = s.local();
    let lamp_chk_dual = s.local();
    let lamp_chk_tpu = s.local();
    let lamp_chk_ir = s.local();
    let chk_busy_or_idle = s.local();
    let busy_blink_led = s.local();
    let busy_led_on = s.local();
    let chk_motor_hold_timeout = s.local();
    let idle_status_led = s.local();
    let idle_tick_tasks = s.local();
    let idle_chk_park = s.local();
    let idle_chk_fast_cal = s.local();
    let exit = s.local();
    s.label(sym::TIMER0_TICK_HANDLER);
    s.pushn(R0);
    s.load_u8_via(R4, R5, G_TMR0_DIV);
    s.add_i(R4, 1);
    s.st_b(R5, R4);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 24);
    s.br_d(Cond::Ule, exit, |s| s.ld_imm(R4, 0));
    s.st_b(R5, R4);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, awake_led_level);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, apply_breathe_led, |s| s.ld_imm(R6, 0));
    s.load_u8(R4, G_ERR_FLAGS);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, apply_breathe_led);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, apply_breathe_led);
    s.load_u8(R4, G_BREATHE_LED_VAL);
    s.cmp_i(R4, 50);
    s.br_d(Cond::Eq, breathe_set_dir, |s| s.ld_imm(R5, 1));
    s.load_u8_via(R5, R4, G_BREATHE_LED_VAL);
    s.cmp_i(R5, 0);
    s.br(Cond::Ne, breathe_step);
    s.bind(breathe_set_dir);
    s.store_u8(R4, G_BREATHE_LED_DIR, R5);
    s.bind(breathe_step);
    s.load_u8(R4, G_BREATHE_LED_DIR);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, breathe_chk_inc);
    s.load_u8_via(R4, R5, G_BREATHE_LED_VAL);
    s.jp_d(breathe_store_val, |s| s.sub_i(R4, 1));
    s.bind(breathe_chk_inc);
    s.load_u8(R4, G_BREATHE_LED_DIR);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, breathe_load_arg);
    s.load_u8_via(R4, R5, G_BREATHE_LED_VAL);
    s.add_i(R4, 1);
    s.bind(breathe_store_val);
    s.st_b(R5, R4);
    s.bind(breathe_load_arg);
    s.load_u8_via(R6, R4, G_BREATHE_LED_VAL);
    s.jp(apply_breathe_led);
    s.bind(awake_led_level);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, apply_breathe_led, |s| s.ld_imm(R6, 0));
    s.load_u8(R4, G_ERR_FLAGS);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, apply_breathe_led);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.ld_imm(R6, 0xFF);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, apply_breathe_led);
    s.ld_imm(R6, 0);
    s.bind(apply_breathe_led);
    s.call(sym::HW_SET_BREATHE_LED);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, fault_blink_led);
    s.load_u8(R4, G_ERR_FLAGS);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, fault_blink_led);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, lamp_hour_tick);
    s.bind(fault_blink_led);
    s.load_u8_via(R4, R0, G_LED_BLINK_DIV);
    s.add_i(R4, 1);
    s.st_b(R0, R4);
    s.ext_ub(R6, R4);
    s.call_d(sym::RT_UMOD32, |s| s.ld_imm(R7, 0x14));
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 0);
    s.br(Cond::Ne, fault_eup_check);
    s.st_b(R0, R6);
    s.load_u8_via(R4, R0, G_SCAN_FLAGS);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, fault_led_on);
    s.call(sym::HW_SET_STATUS_LED);
    s.bclr(R0, 0, 2);
    s.jp(fault_eup_check);
    s.bind(fault_led_on);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 2));
    s.set_bit(R5, scan_flags::LED_BLINK);
    s.bind(fault_eup_check);
    s.call(sym::EUP_SLEEP_TICK_AND_CHECK);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.set_bit(R5, boot_task::ENTER_SLEEP);
    s.jp(exit);
    s.bind(lamp_hour_tick);
    s.load_u8_via(R4, R5, G_LAMP_TICK_SUB);
    s.add_i(R4, 1);
    s.st_b(R5, R4);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0xF0);
    s.br_d(Cond::Ne, chk_busy_or_idle, |s| s.ld_imm(R4, 0));
    s.st_b(R5, R4);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, lamp_chk_sub);
    s.ld_f16(R4, R5, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.add_i(R4, 1);
    s.st_f16(R5, R4, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.jp(chk_busy_or_idle);
    s.bind(lamp_chk_sub);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 8);
    s.br(Cond::Ne, lamp_chk_dual);
    s.ld_addr(R5, G_LAMP_TICK_SUB);
    s.ld_f16(R4, R5, G_LAMP_CNT_SUB.from_base(G_LAMP_TICK_SUB));
    s.add_i(R4, 1);
    s.st_f16(R5, R4, G_LAMP_CNT_SUB.from_base(G_LAMP_TICK_SUB));
    s.jp(chk_busy_or_idle);
    s.bind(lamp_chk_dual);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 10);
    s.br(Cond::Ne, lamp_chk_tpu);
    s.ld_addr(R4, G_LAMP_TICK_SUB);
    s.ld_f16(R5, R4, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.add_i(R5, 1);
    s.st_f16(R4, R5, G_LAMP_CNT_FBF.from_base(G_LAMP_TICK_SUB));
    s.ld_f16(R5, R4, G_LAMP_CNT_SUB.from_base(G_LAMP_TICK_SUB));
    s.add_i(R5, 1);
    s.st_f16(R4, R5, G_LAMP_CNT_SUB.from_base(G_LAMP_TICK_SUB));
    s.jp(chk_busy_or_idle);
    s.bind(lamp_chk_tpu);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 2);
    s.br(Cond::Ne, lamp_chk_ir);
    s.ld_addr(R5, G_LAMP_TICK_SUB);
    s.ld_f16(R4, R5, G_LAMP_CNT_TPU.from_base(G_LAMP_TICK_SUB));
    s.add_i(R4, 1);
    s.st_f16(R5, R4, G_LAMP_CNT_TPU.from_base(G_LAMP_TICK_SUB));
    s.jp(chk_busy_or_idle);
    s.bind(lamp_chk_ir);
    s.load_u16(R4, G_LAMP_STATE);
    s.and_i(R4, 15);
    s.cmp_i(R4, 4);
    s.br(Cond::Ne, chk_busy_or_idle);
    s.ld_addr(R5, G_LAMP_TICK_SUB);
    s.ld_f16(R4, R5, G_LAMP_CNT_IR.from_base(G_LAMP_TICK_SUB));
    s.add_i(R4, 1);
    s.st_f16(R5, R4, G_LAMP_CNT_IR.from_base(G_LAMP_TICK_SUB));
    s.bind(chk_busy_or_idle);
    s.load_u8(R4, G_SCAN_FLAGS);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, busy_blink_led);
    s.load_u8(R4, G_FAST_MODE_FLAG);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, busy_blink_led);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 64);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, idle_status_led);
    s.bind(busy_blink_led);
    s.load_u8_via(R4, R5, G_LED_BLINK_DIV);
    s.add_i(R4, 1);
    s.st_b(R5, R4);
    s.ext_ub(R6, R4);
    s.call_d(sym::RT_UMOD32, |s| s.ld_imm(R7, 0x14));
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 0);
    s.br_w(2, Cond::Ne, exit);
    s.load_u8_via(R4, R0, G_SCAN_FLAGS);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, busy_led_on);
    s.call(sym::HW_SET_STATUS_LED);
    s.bclr(R0, 0, 2);
    s.jp(chk_motor_hold_timeout);
    s.bind(busy_led_on);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 1));
    s.set_bit(R5, scan_flags::LED_BLINK);
    s.bind(chk_motor_hold_timeout);
    s.load_u32_via(R4, R6, G_MOTOR_HOLD_STATE);
    s.and_i(R4, 0x80000000_u32 as i32);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, exit);
    s.ld_ub_d(R4, R6, 2);
    s.add_i(R4, 1);
    s.st_b_d(R6, R4, 2);
    s.ext_ub(R7, R4);
    s.cmp_i(R7, 30);
    s.br(Cond::Ule, exit);
    s.ld_addr(R5, ASIC_MOT_CTRL);
    s.bclr(R5, 0, 0);
    s.cmp_i(R7, 40);
    s.br(Cond::Ule, exit);
    s.clr_bit(R4, sys_status::BUSY);
    s.ld_w(R4, R6);
    s.and_i(R4, 0x7FFFFFFF);
    s.st_w(R6, R4);
    s.jp(exit);
    s.bind(idle_status_led);
    s.load_u8(R4, G_VENDOR_FLAGS);
    s.and_i(R4, 0x80);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, idle_tick_tasks);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 2));
    s.jp(exit);
    s.bind(idle_tick_tasks);
    s.call_d(sym::HW_SET_STATUS_LED, |s| s.ld_imm(R6, 0));
    s.ld_addr(R0, G_BOOT_TASK_MASK);
    s.bset(R0, 0, 0);
    s.call(sym::EUP_SLEEP_TICK_AND_CHECK);
    s.load_u8(R4, G_SLEEP_MODE);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.load_u16_via(R5, R4, G_IDLE_TICKS);
    s.add_i(R5, 1);
    s.st_h(R4, R5);
    s.ext_uh(R4, R5);
    s.cmp_i(R4, 0x87F0);
    s.br(Cond::Ne, idle_chk_park);
    s.bset(R0, 0, 4);
    s.jp(exit);
    s.bind(idle_chk_park);
    s.load_u8_via(R4, R6, G_MOTOR_SEL);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, idle_chk_fast_cal);
    s.load_u16(R4, G_IDLE_TICKS);
    s.cmp_i(R4, 0xC8);
    s.br(Cond::Ne, exit);
    s.ld_addr(R4, G_BOOT_TASK_MASK);
    s.bset(R4, 0, 3);
    s.bclr(R6, 0, 5);
    s.jp(exit);
    s.bind(idle_chk_fast_cal);
    s.load_u8(R4, G_MOTOR_SEL);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, exit);
    s.load_u8_via(R6, R7, G_FAST_MODE_FLAG);
    s.mov(R4, R6);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, exit);
    s.ld_addr(R4, G_BOOT_TASK_MASK);
    s.bset(R4, 0, 2);
    s.mov(R4, R6);
    s.and_i8(R4, !0x08);
    s.st_b(R7, R4);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Arm ASIC Timer 1 (`R6` = callback fn ptr saved to `G_TIMER1_CB`, `R7` = `u16` reload
/// written to `ASIC_TMR1_RELOAD`; clears `ASIC_IRQ_ST4` bit 1 and enables `ASIC_IRQ_EN6` bits `4..5`).
///
/// `0x0200B4AE..0x0200B4D8` (42 bytes)
fn hw_arm_timer1(s: &mut Section) {
    s.label(sym::HW_ARM_TIMER1);
    s.ext_uh(R7, R7);
    s.store_u32(R4, G_TIMER1_CB, R6);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.bclr_f(R5, ASIC_IRQ_ST4.from_base(ASIC_IRQ_EN0), 1);
    s.ld_f8(R4, R5, ASIC_IRQ_EN6.from_base(ASIC_IRQ_EN0));
    s.or_i(R4, 48);
    s.st_f8(R5, R4, ASIC_IRQ_EN6.from_base(ASIC_IRQ_EN0));
    s.ld_addr(R4, ASIC_TMR0_RELOAD);
    s.st_f16(R4, R7, ASIC_TMR1_RELOAD.from_base(ASIC_TMR0_RELOAD));
    s.ret();
}

/// Invoke the registered Timer 1 ISR callback stored in `G_TIMER1_CB`.
///
/// `0x0200B4D8..0x0200B4E2` (10 bytes)
fn timer1_dispatch_cb(s: &mut Section) {
    s.label(sym::TIMER1_DISPATCH_CB);
    s.load_u32(R4, G_TIMER1_CB);
    s.call_reg(R4);
    s.ret();
}

/// Busy-wait using the ASIC hardware delay counter (`R6` = `u16` ticks loaded into
/// `ASIC_DELAY_LOAD`, polls `ASIC_DELAY_CNT` until zero).
///
/// `0x0200B4E2..0x0200B4FC` (26 bytes)
fn hw_delay_timer(s: &mut Section) {
    let wait_delay_zero = s.local();
    s.label(sym::HW_DELAY_TIMER);
    s.ext_uh(R6, R6);
    s.ld_addr(R4, ASIC_TMR0_RELOAD);
    s.st_f16(R4, R6, ASIC_DELAY_LOAD.from_base(ASIC_TMR0_RELOAD));
    s.mov(R5, R4);
    s.bind(wait_delay_zero);
    s.ld_uh_d(R4, R5, 0x16);
    s.ext_uh(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_delay_zero);
    s.ret();
}
