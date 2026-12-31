//! Complete `.text` section (`0x0200_2000..0x0200_D57C`), partitioned into
//! 16 contiguous subsystem modules emitted in exact `esfwA1.bin` link order.

mod afe_motor;
mod cal_auto;
mod cal_boot;
mod cal_eup_rt;
mod cmd_busy_poll;
mod cmd_dispatch;
mod cmd_hw_cfg;
mod cmd_scan_ctrl;
mod eeprom;
mod gamma;
mod lamp_gpio;
mod motor_phase;
mod sys_init;
mod timer;
mod usb_bulk_dma;
mod usb_ep0;

use s1c33::asm::Section;

/// Build the complete `.text` section (`0x0200_2000..0x0200_D57C`).
pub fn build_text() -> Section {
    let mut s = Section::new();
    cal_auto::emit_cal_auto(&mut s);
    cmd_dispatch::emit_cmd_dispatch(&mut s);
    cmd_hw_cfg::emit_cmd_hw_cfg(&mut s);
    cmd_scan_ctrl::emit_cmd_scan_ctrl(&mut s);
    cmd_busy_poll::emit_cmd_busy_poll(&mut s);
    eeprom::emit_eeprom(&mut s);
    sys_init::emit_sys_init(&mut s);
    motor_phase::emit_motor_phase(&mut s);
    cal_boot::emit_cal_boot(&mut s);
    afe_motor::emit_afe_motor(&mut s);
    lamp_gpio::emit_lamp_gpio(&mut s);
    gamma::emit_gamma(&mut s);
    timer::emit_timer(&mut s);
    usb_ep0::emit_usb_ep0(&mut s);
    usb_bulk_dma::emit_usb_bulk_dma(&mut s);
    cal_eup_rt::emit_cal_eup_rt(&mut s);
    s
}
