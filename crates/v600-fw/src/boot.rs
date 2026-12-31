//! S1C33 exception/interrupt vector table (`0x0200_0000`) and boot/trap stubs
//! (`0x0200_0400..0x0200_0566`).

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::{Cond, SpecialReg};

use crate::regs::*;
use crate::sym;

/// Initial internal SRAM stack pointer (`0x0000_4000`, top of 16 KiB IRAM).
const IRAM_STACK_TOP: u32 = 0x0000_4000;
/// Base of zero-initialized IRAM globals (`0x0000_0300..0x0000_0C00`).
const IRAM_BSS_BASE: u32 = 0x0000_0300;
const IRAM_BSS_LEN: u32 = 0x0000_0900;
/// Load address and copy size of the relocated zero-wait `.iram_isr` region.
const IRAM_ISR_LMA: u32 = 0x0200_1000;
const IRAM_ISR_COPY_LEN: u32 = 0x0000_0500;

/// Build the exact 72-entry S1C33 exception & interrupt vector table at `0x0200_0000`.
pub fn build_vectors() -> Section {
    let mut vecs = [sym::VEC_DEFAULT_TRAP; 72];
    vecs[0] = sym::RESET_ENTRY;
    vecs[7] = sym::VEC07_EXCEPTION_RESTART;
    vecs[16] = sym::ISR_VEC16_USB;
    vecs[17] = sym::ISR_VEC17_BUF;
    vecs[18] = sym::ISR_VEC18_SCAN;
    vecs[19] = sym::ISR_VEC19_TIMER;
    vecs[20] = sym::VEC20_IRQ_RESTART;

    let mut s = Section::new();
    for sym in vecs {
        s.sym_addr32(sym);
    }
    s
}

/// Emit all boot and trap handlers into `.boot` (`0x0200_0400..0x0200_0566`).
pub fn emit_boot(s: &mut Section) {
    reset_entry(s);
    warm_restart_entry(s);
    vec07_exception_restart(s);
    vec20_irq_restart(s);
    vec_default_trap(s);
}

/// Clear all 16 general-purpose registers (`%r0..%r15`) to zero.
fn emit_zero_all_gprs(s: &mut Section) {
    for r in [
        R0, R1, R2, R3, R4, R5, R6, R7, R8, R9, R10, R11, R12, R13, R14, R15,
    ] {
        s.ld_imm(r, 0);
    }
}

/// Zero IRAM BSS (`0x0300..0x0C00`), copy `.iram_isr` from SDRAM `0x0200_1000`
/// to zero-wait IRAM `0x0000_0700`, and invoke `fw_main(boot_mode = 2)`.
fn emit_init_iram_and_run_main(s: &mut Section) {
    let bss_loop = s.local();
    let copy_loop = s.local();
    let halt_spin = s.local();

    s.ld_imm(R12, 0);
    s.ld_imm(R13, IRAM_BSS_BASE);
    s.ld_imm(R14, IRAM_BSS_LEN);
    s.bind(bss_loop);
    s.st_b_inc(R13, R12);
    s.sub_i(R14, 1);
    s.br(Cond::Gt, bss_loop);

    s.ld_sym(R12, sym::ISR_VEC16_USB, 0);
    s.ld_imm(R13, IRAM_ISR_LMA);
    s.ld_imm(R14, IRAM_ISR_COPY_LEN);
    s.bind(copy_loop);
    s.ld_uh_inc(R4, R13);
    s.st_h_inc(R12, R4);
    s.sub_i(R14, 2);
    s.br(Cond::Gt, copy_loop);

    s.ld_imm(R6, 2);
    s.call_w(3, sym::FW_MAIN);
    s.bind(halt_spin);
    s.jp(halt_spin);
}

/// Vector 0: cold reset entry (`0x0200_0400..0x0200_04B2`, 178 bytes).
///
/// Clears architectural state, configures `TTBR` and `SP`, and checks
/// `ASIC_AUX_FC02 & 1`: on normal boot it initializes IRAM and calls
/// `fw_main(2)`; if bit 0 is set it pulses `ASIC_SH_CTRL2` / `ASIC_SH_AUX_5F2`
/// and restarts from `SDRAM_FW_BASE`.
fn reset_entry(s: &mut Section) {
    let reboot_path = s.local();
    let delay_loop = s.local();
    let reboot_spin = s.local();

    s.label(sym::RESET_ENTRY);
    emit_zero_all_gprs(s);
    s.ld_to_sreg(SpecialReg::Psr, R0);
    s.ld_to_sreg(SpecialReg::Ahr, R0);
    s.ld_to_sreg(SpecialReg::Alr, R0);
    s.ld_addr(R10, SDRAM_FW_BASE);
    s.ld_to_sreg(SpecialReg::Ttbr, R10);
    s.ld_imm(R15, IRAM_STACK_TOP);
    s.ld_to_sreg(SpecialReg::Sp, R15);
    s.ld_imm(R15, 0);

    s.load_u8_via(R11, R10, ASIC_AUX_FC02);
    s.and_i(R11, 1);
    s.ld_imm(R12, 1);
    s.cmp(R11, R12);
    s.br(Cond::Eq, reboot_path);

    emit_init_iram_and_run_main(s);

    s.bind(reboot_path);
    s.ld_addr(R10, ASIC_SH_CTRL2);
    s.ld_imm(R11, 0x11);
    s.st_b(R10, R11);
    s.ld_addr(R10, ASIC_SH_AUX_5F2);
    s.ld_imm(R11, 0x80);
    s.st_b(R10, R11);
    s.ld_imm(R6, 10);
    s.bind(delay_loop);
    s.sub_i(R6, 1);
    s.br(Cond::Gt, delay_loop);
    s.ld_addr(R10, ASIC_SH_CTRL2);
    s.ld_imm(R11, 0x19);
    s.st_b(R10, R11);
    s.ld_imm(R11, 0x99);
    s.st_b(R10, R11);
    s.ld_addr(R11, SDRAM_FW_BASE);
    s.jp_reg(R11);
    s.bind(reboot_spin);
    s.jp(reboot_spin);
    s.ret();
    s.jp(sym::RESET_ENTRY);
    s.ret();
}

/// Software warm-restart entry (`0x0200_04B2..0x0200_04BC`, 10 bytes).
///
/// Called on USB VBUS disconnect to reset registers and re-enter `fw_main(1)`.
fn warm_restart_entry(s: &mut Section) {
    let trap_spin = s.local();
    s.label(sym::WARM_RESTART_ENTRY);
    s.jp(sym::WARM_RESTART_BODY);
    s.ret();
    s.bind(trap_spin);
    s.nop();
    s.jp(trap_spin);
    s.reti();
}

/// Vector 7 trap stub followed by `warm_restart_body` (`0x0200_04BC..0x0200_04FA`, 62 bytes).
fn vec07_exception_restart(s: &mut Section) {
    let halt_spin = s.local();
    s.label(sym::VEC07_EXCEPTION_RESTART);
    s.nop();
    s.jp(sym::VEC07_EXCEPTION_RESTART);
    s.reti();

    s.label(sym::WARM_RESTART_BODY);
    emit_zero_all_gprs(s);
    s.ld_to_sreg(SpecialReg::Ahr, R0);
    s.ld_to_sreg(SpecialReg::Alr, R0);
    s.ld_imm(R15, IRAM_STACK_TOP);
    s.ld_to_sreg(SpecialReg::Sp, R15);
    s.ld_imm(R15, 0);
    s.ld_imm(R6, 1);
    s.call_w(3, sym::FW_MAIN);
    s.bind(halt_spin);
    s.jp(halt_spin);
    s.ret();
}

/// Vector 20 full-reinit restart stub (`0x0200_04FA..0x0200_0560`, 102 bytes).
fn vec20_irq_restart(s: &mut Section) {
    s.label(sym::VEC20_IRQ_RESTART);
    emit_zero_all_gprs(s);
    s.ld_to_sreg(SpecialReg::Ahr, R0);
    s.ld_to_sreg(SpecialReg::Alr, R0);
    s.ld_addr(R10, SDRAM_FW_BASE);
    s.ld_to_sreg(SpecialReg::Ttbr, R10);
    s.ld_imm(R15, IRAM_STACK_TOP);
    s.ld_to_sreg(SpecialReg::Sp, R15);
    s.ld_imm(R15, 0);
    emit_init_iram_and_run_main(s);
    s.ret();
}

/// Default trap spin loop for unused exception/interrupt vectors (`0x0200_0560..0x0200_0566`, 6 bytes).
fn vec_default_trap(s: &mut Section) {
    s.label(sym::VEC_DEFAULT_TRAP);
    s.nop();
    s.jp(sym::VEC_DEFAULT_TRAP);
    s.reti();
}
