//! USB 2.0 Bulk IN/OUT, SDRAM scan DMA transfers, VBUS attach & USB interrupt dispatch.

use s1c33::asm::Section;
use s1c33::asm::reg::*;
use s1c33::isa::Cond;

use crate::regs::*;
use crate::sym;

/// Emits USB 2.0 Bulk PIO/DMA transfer, VBUS/suspend polling, and USB IRQ dispatch routines.
pub fn emit_usb_bulk_dma(s: &mut Section) {
    usb_bulk_write(s);
    usb_bulk_read(s);
    usb_bulk_try_read_byte(s);
    usb_dma_in(s);
    usb_dma_out(s);
    usb_check_disconnect_abort(s);
    usb_dma_scan_arm(s);
    hw_usb_aux_84e_init(s);
    hw_usb_aux_84e_bit0_clr(s);
    hw_usb_aux_84e_bit0_set(s);
    usb_poll_vbus_attach(s);
    usb_check_suspend_poll(s);
    usb_wait_line_state_stable(s);
    usb_irq_dispatch(s);
    usb_dma_scan_block_done(s);
    scan_irq_clear_and_mask(s);
}

/// Synchronously transmits bytes over USB Bulk IN EP1 (`0x81`) via PIO.
///
/// ABI: `R6` = source buffer pointer, `R7` = byte count (`u16`); returns `R4 = 1` on
/// success or `0` if aborted by USB disconnect (`USB_CHECK_DISCONNECT_ABORT`).
/// Splits payload into `G_USB_MPS`-sized packets in `EP1_FIFO_DATA`, commits short
/// packets (`EP1_CTRL` bit 6), and polls `INT_STAT_EP1_IN` bit 5 per packet.
fn usb_bulk_write(s: &mut Section) {
    let next_packet = s.local();
    let abort_transfer = s.local();
    let last_packet = s.local();
    let fill_fifo = s.local();
    let fifo_write_loop = s.local();
    let commit_packet = s.local();
    let launch_packet = s.local();
    let wait_tx_done = s.local();
    let packet_done = s.local();
    s.label(sym::USB_BULK_WRITE);
    s.pushn(R3);
    s.sub_sp(1);
    s.mov(R1, R6);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.bset_flag(R0, usb_bit::EP1_CTRL_STALL);
    s.bset_f(R0, usb_reg::EP1_FIFO_CTRL, 2);
    s.bset_f(R0, usb_reg::INT_STAT_EP1_IN, 5);
    s.bset_f(R0, usb_reg::EP1_FIFO_CTRL, 1);
    s.ext_uh(R2, R7);
    s.ld_imm(R4, 1);
    s.st_sp_w(R4, 0);
    s.mov(R3, R4);
    s.bind(next_packet);
    s.load_u16_via(R4, R5, G_USB_MPS);
    s.cmp(R4, R2);
    s.br_d(Cond::Ult, fill_fifo, |s| s.mov(R7, R4));
    s.jp_d(last_packet, |s| s.mov(R7, R2));
    s.bind(abort_transfer);
    s.st_sp_w(R4, 0);
    s.jp_d(packet_done, |s| s.mov(R3, R4));
    s.bind(last_packet);
    s.ld_imm(R3, 0);
    s.bind(fill_fifo);
    s.ld_imm(R5, 0);
    s.cmp(R5, R7);
    s.br(Cond::Uge, commit_packet);
    s.mov(R6, R0);
    s.add_i(R6, 0x56);
    s.bind(fifo_write_loop);
    s.ld_ub_inc(R4, R1);
    s.st_b(R6, R4);
    s.mov(R4, R5);
    s.add_i(R4, 1);
    s.ext_uh(R5, R4);
    s.cmp(R5, R7);
    s.br(Cond::Ult, fifo_write_loop);
    s.bind(commit_packet);
    s.load_u16_via(R4, R5, G_USB_MPS);
    s.cmp(R4, R7);
    s.br_d(Cond::Ule, launch_packet, |s| s.mov(R4, R2));
    s.bset_f(R0, usb_reg::EP1_CTRL, 6);
    s.mov(R4, R2);
    s.bind(launch_packet);
    s.sub(R4, R7);
    s.ext_uh(R2, R4);
    s.bclr_flag(R0, usb_bit::EP1_CTRL_STALL);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP1_IN);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, packet_done);
    s.bind(wait_tx_done);
    s.call(sym::USB_CHECK_DISCONNECT_ABORT);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, abort_transfer, |s| s.ld_imm(R4, 0));
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP1_IN);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_tx_done);
    s.bind(packet_done);
    s.bset_flag(R0, usb_bit::EP1_CTRL_STALL);
    s.bset_f(R0, usb_reg::INT_STAT_EP1_IN, 5);
    s.cmp_i(R3, 1);
    s.br(Cond::Eq, next_packet);
    s.bclr_f(R0, usb_reg::EP1_FIFO_CTRL, 1);
    s.ld_sp_w(R4, 0);
    s.add_sp(1);
    s.popn(R3);
    s.ret();
}

/// Synchronously receives bytes over USB Bulk OUT EP2 (`0x02`) via PIO.
///
/// ABI: `R6` = destination buffer pointer, `R7` = byte count (`u16`); returns `R4 = 1`
/// on completion or `0` on disconnect abort (`USB_CHECK_DISCONNECT_ABORT`).
/// Divides length by `G_USB_MPS` (512 HS or 64 FS), arms EP2 (`USB_EP_OUT_ARM_IF_READY`),
/// waits on `INT_STAT_EP2_OUT` bit 4, drains `EP2_FIFO_DATA` per `EP2_RX_CNT_{HI,LO}`,
/// and stops early on short packets or flushes excess trailing bytes on the final packet.
fn usb_bulk_read(s: &mut Section) {
    let calc_fs_packets = s.local();
    let fs_has_remainder = s.local();
    let inc_packet_count = s.local();
    let set_keep_going = s.local();
    let start_rx_loop = s.local();
    let next_packet = s.local();
    let wait_rx_ready = s.local();
    let packet_received = s.local();
    let read_full_pkt_loop = s.local();
    let full_pkt_done = s.local();
    let abort_transfer = s.local();
    let read_last_packet = s.local();
    let read_exact_last_loop = s.local();
    let read_clamped_last = s.local();
    let read_clamped_last_loop = s.local();
    let flush_excess_fifo = s.local();
    let last_pkt_done = s.local();
    let dec_packet_count = s.local();
    let return_status = s.local();
    s.label(sym::USB_BULK_READ);
    s.pushn(R3);
    s.sub_sp(2);
    s.mov(R1, R6);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_imm(R4, 1);
    s.st_sp_w(R4, 4);
    s.load_u16_via(R5, R4, G_USB_MPS);
    s.cmp_i(R5, 0x200);
    s.br_d(Cond::Ne, calc_fs_packets, |s| s.ext_uh(R7, R7));
    s.mov(R2, R7);
    s.srl_i(R2, 9);
    s.mov(R4, R2);
    s.sll_i(R4, 9);
    s.sub(R7, R4);
    s.ext_uh(R3, R7);
    s.cmp_i(R3, 0);
    s.br_d(Cond::Ne, inc_packet_count, |s| s.mov(R4, R2));
    s.jp_d(set_keep_going, |s| s.mov(R3, R5));
    s.bind(calc_fs_packets);
    s.mov(R2, R7);
    s.srl_i(R2, 6);
    s.mov(R4, R2);
    s.sll_i(R4, 6);
    s.sub(R7, R4);
    s.ext_uh(R3, R7);
    s.cmp_i(R3, 0);
    s.br_d(Cond::Ne, fs_has_remainder, |s| s.ld_imm(R4, 1));
    s.ld_imm(R3, 0x40);
    s.jp(start_rx_loop);
    s.bind(fs_has_remainder);
    s.mov(R4, R2);
    s.bind(inc_packet_count);
    s.add_i(R4, 1);
    s.ext_uh(R2, R4);
    s.bind(set_keep_going);
    s.ld_imm(R4, 1);
    s.bind(start_rx_loop);
    s.st_sp_w(R4, 0);
    s.cmp_i(R2, 0);
    s.br(Cond::Eq, return_status);
    s.bind(next_packet);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP2_OUT);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, packet_received);
    s.bind(wait_rx_ready);
    s.call(sym::USB_EP_OUT_ARM_IF_READY);
    s.call(sym::USB_CHECK_DISCONNECT_ABORT);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, abort_transfer, |s| s.ld_imm(R4, 0));
    s.ld_f8(R4, R0, usb_reg::INT_STAT_EP2_OUT);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_rx_ready);
    s.bind(packet_received);
    s.bset_flag(R0, usb_bit::EP2_CTRL_STALL);
    s.ld_sp_w(R4, 0);
    s.cmp_i(R4, 1);
    s.br(Cond::Ne, return_status);
    s.bset_f(R0, usb_reg::INT_STAT_EP2_OUT, 4);
    s.bset_f(R0, usb_reg::INT_STAT_EP2_OUT, 2);
    s.ld_f8(R5, R0, usb_reg::EP2_RX_CNT_HI);
    s.ext_ub(R5, R5);
    s.sll_i(R5, 8);
    s.ld_f8(R4, R0, usb_reg::EP2_RX_CNT_LO);
    s.ext_ub(R4, R4);
    s.mov(R7, R4);
    s.cmp_i(R2, 1);
    s.br_d(Cond::Ule, read_last_packet, |s| s.or(R7, R5));
    s.bset_flag(R0, usb_bit::EP2_FIFO_ARM);
    s.cmp_i(R7, 0);
    s.br_d(Cond::Eq, full_pkt_done, |s| s.mov(R5, R7));
    s.mov(R6, R0);
    s.add_i(R6, 0x5E);
    s.bind(read_full_pkt_loop);
    s.ld_ub(R4, R6);
    s.st_b_inc(R1, R4);
    s.mov(R4, R5);
    s.sub_i(R4, 1);
    s.ext_uh(R5, R4);
    s.cmp_i(R5, 0);
    s.br(Cond::Ne, read_full_pkt_loop);
    s.bind(full_pkt_done);
    s.bclr_flag(R0, usb_bit::EP2_FIFO_ARM);
    s.cmp_i(R7, 64);
    s.br_d(Cond::Ne, return_status, |s| s.mov(R4, R2));
    s.jp_d(dec_packet_count, |s| s.sub_i(R4, 1));
    s.bind(abort_transfer);
    s.st_sp_w(R4, 4);
    s.st_sp_w(R4, 0);
    s.jp(packet_received);
    s.bind(read_last_packet);
    s.bset_flag(R0, usb_bit::EP2_FIFO_ARM);
    s.cmp(R7, R3);
    s.br_d(Cond::Ugt, read_clamped_last, |s| s.cmp_i(R3, 0));
    s.cmp_i(R7, 0);
    s.br_d(Cond::Eq, last_pkt_done, |s| s.mov(R5, R7));
    s.mov(R6, R0);
    s.add_i(R6, 0x5E);
    s.bind(read_exact_last_loop);
    s.ld_ub(R4, R6);
    s.st_b_inc(R1, R4);
    s.mov(R4, R5);
    s.sub_i(R4, 1);
    s.ext_uh(R5, R4);
    s.cmp_i(R5, 0);
    s.br(Cond::Ne, read_exact_last_loop);
    s.jp(last_pkt_done);
    s.bind(read_clamped_last);
    s.br_d(Cond::Eq, flush_excess_fifo, |s| s.mov(R5, R3));
    s.mov(R6, R0);
    s.add_i(R6, 0x5E);
    s.bind(read_clamped_last_loop);
    s.ld_ub(R4, R6);
    s.st_b_inc(R1, R4);
    s.mov(R4, R5);
    s.sub_i(R4, 1);
    s.ext_uh(R5, R4);
    s.cmp_i(R5, 0);
    s.br(Cond::Ne, read_clamped_last_loop);
    s.bind(flush_excess_fifo);
    s.bset_f(R0, usb_reg::EP2_FIFO_CTRL, 2);
    s.bind(last_pkt_done);
    s.bclr_flag(R0, usb_bit::EP2_FIFO_ARM);
    s.mov(R4, R2);
    s.sub_i(R4, 1);
    s.bind(dec_packet_count);
    s.ext_uh(R2, R4);
    s.cmp_i(R2, 0);
    s.br(Cond::Ne, next_packet);
    s.bind(return_status);
    s.ld_sp_w(R4, 4);
    s.add_sp(2);
    s.popn(R3);
    s.ret();
}

/// Non-blocking single-byte read from the USB Bulk OUT EP2 FIFO.
///
/// ABI: `R6` = destination byte pointer; returns `R4 = 1` if a byte was read into `*R6`,
/// or `0` if `EP2_FIFO_CTRL` bit 7 indicates the FIFO is empty.
fn usb_bulk_try_read_byte(s: &mut Section) {
    let exit = s.local();
    s.label(sym::USB_BULK_TRY_READ_BYTE);
    s.ld_imm(R7, 0);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R5, usb_reg::EP2_FIFO_CTRL);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp(R4, R7);
    s.br_d(Cond::Ne, exit, |s| s.mov(R4, R7));
    s.bset_flag(R5, usb_bit::EP2_FIFO_ARM);
    s.ld_f8(R4, R5, usb_reg::EP2_FIFO_DATA);
    s.st_b(R6, R4);
    s.bclr_flag(R5, usb_bit::EP2_FIFO_ARM);
    s.ld_imm(R7, 1);
    s.mov(R4, R7);
    s.bind(exit);
    s.ret();
}

/// Performs a blocking Bulk IN (EP1) DMA transfer from SDRAM/ASIC memory to USB.
///
/// ABI: `R6` = source `ASIC_DMA_ADDR`, `R7` = byte length (`u32`); returns `R4 = 1` on
/// completion or `0` on disconnect abort (`USB_CHECK_DISCONNECT_ABORT`).
/// Programs `DMA_LEN_{HI,MID,LO}`, `ASIC_DMA_{LEN,ADDR,CTRL}` (`0x40` IN direction),
/// sets `AUTO_SHORT_CTRL` bit 2 when `len % G_USB_MPS != 0`, triggers `DMA_GO` and
/// `ASIC_DMA_GO`, polls `INT_STAT_DMA` bit 1, and restores `INT_EN_DMA = 2`.
fn usb_dma_in(s: &mut Section) {
    let start_dma = s.local();
    let wait_dma_done = s.local();
    let check_dma_stat = s.local();
    let cleanup_dma = s.local();
    s.label(sym::USB_DMA_IN);
    s.pushn(R1);
    s.mov(R8, R7);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_imm(R1, 1);
    s.ld_imm(R4, 0);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.mov(R4, R7);
    s.srl_i(R4, 16);
    s.st_f8(R0, R4, usb_reg::DMA_LEN_HI);
    s.mov(R4, R7);
    s.srl_i(R4, 8);
    s.st_f8(R0, R4, usb_reg::DMA_LEN_MID);
    s.st_f8(R0, R7, usb_reg::DMA_LEN_LO);
    s.ld_addr(R7, ASIC_DMA_CTRL);
    s.st_f32(R7, R8, ASIC_DMA_LEN.from_base(ASIC_DMA_CTRL));
    s.bset_f(R0, usb_reg::INT_STAT_EP, 2);
    s.bset_f(R0, usb_reg::INT_STAT_DMA, 1);
    s.ld_i8(R5, !0x02);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.st_f32(R7, R6, ASIC_DMA_ADDR.from_base(ASIC_DMA_CTRL));
    s.ld_ub(R4, R7);
    s.and_i8(R4, !0x60);
    s.or_i(R4, 64);
    s.st_b(R7, R4);
    s.bset_f(R0, usb_reg::EP1_FIFO_CTRL, 2);
    s.bset_f(R0, usb_reg::EP1_DMA_EN, 7);
    s.load_u16_via(R7, R4, G_USB_MPS);
    s.call_d(sym::RT_UMOD32, |s| s.mov(R6, R8));
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, start_dma);
    s.bset_flag(R0, usb_bit::AUTO_SHORT_EN);
    s.bind(start_dma);
    s.bclr_flag(R0, usb_bit::EP1_CTRL_STALL);
    s.bset_flag(R0, usb_bit::DMA_GO);
    s.ld_addr(R5, ASIC_DMA_CTRL);
    s.bset_flag(R5, asic_bit::DMA_GO.from_base(ASIC_DMA_CTRL));
    s.ld_f8(R4, R0, usb_reg::INT_STAT_DMA);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, cleanup_dma);
    s.bind(wait_dma_done);
    s.call(sym::USB_CHECK_DISCONNECT_ABORT);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_dma_stat);
    s.jp_d(cleanup_dma, |s| s.ld_imm(R1, 0));
    s.bind(check_dma_stat);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_DMA);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_dma_done);
    s.bind(cleanup_dma);
    s.bclr_f(R0, usb_reg::EP1_DMA_EN, 7);
    s.bset_flag(R0, usb_bit::EP1_CTRL_STALL);
    s.bset_f(R0, usb_reg::INT_STAT_EP, 2);
    s.bset_f(R0, usb_reg::INT_STAT_DMA, 1);
    s.bclr_flag(R0, usb_bit::AUTO_SHORT_EN);
    s.ld_imm(R4, 2);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.ld_i8(R5, !0x02);
    s.ld_addr(R4, ASIC_IRQ_EN0);
    s.st_f8(R4, R5, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R1);
    s.popn(R1);
    s.ret();
}

/// Performs a blocking Bulk OUT (EP2) DMA transfer from USB to SDRAM/ASIC memory.
///
/// ABI: `R6` = destination `ASIC_DMA_ADDR`, `R7` = byte length (`u32`); returns `R4 = 1`
/// on completion or `0` on disconnect abort (`USB_CHECK_DISCONNECT_ABORT`).
/// Programs `DMA_LEN_{HI,MID,LO}`, `ASIC_DMA_{LEN,ADDR,CTRL}` (`0x20` OUT direction),
/// triggers `DMA_GO` and `ASIC_DMA_GO`, polls `INT_STAT_DMA` bit 0, and restores `INT_EN_DMA = 2`.
fn usb_dma_out(s: &mut Section) {
    let wait_dma_done = s.local();
    let check_dma_stat = s.local();
    let cleanup_dma = s.local();
    s.label(sym::USB_DMA_OUT);
    s.pushn(R1);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_imm(R1, 1);
    s.ld_imm(R4, 0);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.mov(R4, R7);
    s.srl_i(R4, 16);
    s.st_f8(R0, R4, usb_reg::DMA_LEN_HI);
    s.mov(R4, R7);
    s.srl_i(R4, 8);
    s.st_f8(R0, R4, usb_reg::DMA_LEN_MID);
    s.st_f8(R0, R7, usb_reg::DMA_LEN_LO);
    s.ld_addr(R8, ASIC_DMA_CTRL);
    s.st_f32(R8, R7, ASIC_DMA_LEN.from_base(ASIC_DMA_CTRL));
    s.bset_f(R0, usb_reg::INT_STAT_EP, 2);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_DMA);
    s.or(R4, R1);
    s.st_f8(R0, R4, usb_reg::INT_STAT_DMA);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.st_f32(R8, R6, ASIC_DMA_ADDR.from_base(ASIC_DMA_CTRL));
    s.ld_ub(R4, R8);
    s.and_i8(R4, !0x60);
    s.or_i(R4, 32);
    s.st_b(R8, R4);
    s.bset_f(R0, usb_reg::EP2_FIFO_CTRL, 2);
    s.bset_f(R0, usb_reg::EP2_DMA_EN, 7);
    s.bclr_flag(R0, usb_bit::EP2_CTRL_STALL);
    s.ld_f8(R4, R0, usb_reg::DMA_GO);
    s.or(R4, R1);
    s.st_f8(R0, R4, usb_reg::DMA_GO);
    s.ld_f8(R4, R8, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL));
    s.or(R4, R1);
    s.st_f8(R8, R4, ASIC_DMA_GO.from_base(ASIC_DMA_CTRL));
    s.ld_f8(R4, R0, usb_reg::INT_STAT_DMA);
    s.and(R4, R1);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, cleanup_dma);
    s.bind(wait_dma_done);
    s.call(sym::USB_CHECK_DISCONNECT_ABORT);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_dma_stat);
    s.jp_d(cleanup_dma, |s| s.ld_imm(R1, 0));
    s.bind(check_dma_stat);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_DMA);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_dma_done);
    s.bind(cleanup_dma);
    s.bclr_f(R0, usb_reg::EP2_DMA_EN, 7);
    s.bset_flag(R0, usb_bit::EP2_CTRL_STALL);
    s.bset_f(R0, usb_reg::INT_STAT_EP2_OUT, 2);
    s.bset_f(R0, usb_reg::INT_STAT_EP, 2);
    s.bset_f(R0, usb_reg::INT_STAT_DMA, 0);
    s.ld_imm(R4, 2);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.mov(R4, R1);
    s.popn(R1);
    s.ret();
}

/// Checks whether an active USB Bulk PIO/DMA transfer must abort due to link loss.
///
/// ABI: no arguments; returns `R4 = 1` to abort, `0` to continue.
/// Returns `1` if VBUS dropped (`INT_STAT_BUS` bit 7 + `USB_READ_VBUS_DEBOUNCED == 0`),
/// device left Configured state (`G_USB_STATE != 4`), or `INT_STAT_BUS` bit 4 is set.
fn usb_check_disconnect_abort(s: &mut Section) {
    let check_configured = s.local();
    let check_bus_abort_flag = s.local();
    let exit = s.local();
    s.label(sym::USB_CHECK_DISCONNECT_ABORT);
    s.pushn(R0);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.ld_imm(R0, 0);
    s.ld_f8(R4, R4, usb_reg::INT_STAT_BUS);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp(R4, R0);
    s.br(Cond::Eq, check_configured);
    s.call(sym::USB_READ_VBUS_DEBOUNCED);
    s.ext_ub(R4, R4);
    s.cmp(R4, R0);
    s.br(Cond::Ne, check_configured);
    s.ld_imm(R0, 1);
    s.bind(check_configured);
    s.call(sym::IRQ_DISABLE);
    s.load_u8(R4, G_USB_STATE);
    s.cmp_i(R4, 4);
    s.br(Cond::Eq, check_bus_abort_flag);
    s.ld_imm(R0, 1);
    s.bind(check_bus_abort_flag);
    s.call(sym::IRQ_ENABLE);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R4, usb_reg::INT_STAT_BUS);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, exit, |s| s.mov(R4, R0));
    s.ld_imm(R0, 1);
    s.mov(R4, R0);
    s.bind(exit);
    s.popn(R0);
    s.ret();
}

/// Arms streaming scan-data Bulk IN DMA from the ASIC SDRAM ring buffer to USB EP1.
///
/// ABI: no arguments, void return.
/// Programs `ASIC_TOT_BYTES`/`ASIC_TOT_BYTES4` from `G_TOTAL_BYTES`/`G_SCAN_BLK_COUNT`,
/// initializes ring-buffer pointers (`G_SCAN_BUF_ADDR`..`0x1FFBFE`), pulses `ASIC_BUF_CTRL`
/// and `ASIC_SH_CTRL2`, sets `ASIC_DMA_CTRL |= 0x60` and optional `AUTO_SHORT_CTRL` bit 2,
/// enables `ASIC_IRQ_EN1 |= 3`, clears `ASIC_IRQ_EN3`, and starts `DMA_GO` + `ASIC_DMA_GO`.
fn usb_dma_scan_arm(s: &mut Section) {
    let enable_irqs_and_go = s.local();
    s.label(sym::USB_DMA_SCAN_ARM);
    s.pushn(R0);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_addr(R6, G_SCAN_DMA_NEXT_ADDR);
    s.load_u32(R4, G_FULL_BLK_BYTES);
    s.st_w(R6, R4);
    s.load_u32_via(R5, R4, G_TOTAL_BYTES);
    s.store_u32(R4, ASIC_TOT_BYTES, R5);
    s.load_u8_via(R5, R4, G_SCAN_BLK_COUNT.lo_byte());
    s.store_u8(R4, ASIC_TOT_BYTES4, R5);
    s.bset_f(R0, usb_reg::INT_STAT_EP, 2);
    s.bset_f(R0, usb_reg::INT_STAT_DMA, 1);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST1.from_base(ASIC_IRQ_EN0));
    s.ld_i8(R4, !0x10);
    s.st_f8(R5, R4, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.sub_i(R5, 0xB00);
    s.load_u32(R4, G_SCAN_BUF_ADDR);
    s.st_w(R5, R4);
    s.st_w_d(R5, R4, 0x10);
    s.add_i(R5, 0xC0);
    s.st_w(R5, R4);
    s.ld_imm(R5, 0x1FFBFE);
    s.store_u32(R4, ASIC_BUF_END, R5);
    s.clr_bit(R5, asic_bit::BUF_EN);
    s.bset(R5, 0, 0);
    s.add_i(R5, 0x100);
    s.bclr(R5, 0, 7);
    s.bset(R5, 0, 7);
    s.sub_i(R5, 0x4F0);
    s.ld_ub(R4, R5);
    s.or_i(R4, 96);
    s.st_b(R5, R4);
    s.bset_f(R0, usb_reg::EP1_FIFO_CTRL, 2);
    s.bset_f(R0, usb_reg::EP1_DMA_EN, 7);
    s.load_u16_via(R7, R4, G_USB_MPS);
    s.ld_w(R6, R6);
    s.call(sym::RT_UMOD32);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, enable_irqs_and_go);
    s.bset_flag(R0, usb_bit::AUTO_SHORT_EN);
    s.bind(enable_irqs_and_go);
    s.bclr_flag(R0, usb_bit::EP1_CTRL_STALL);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_f8(R4, R5, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.or_i(R4, 3);
    s.st_f8(R5, R4, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.ld_imm(R4, 0);
    s.st_f8(R5, R4, ASIC_IRQ_EN3.from_base(ASIC_IRQ_EN0));
    s.bset_flag(R0, usb_bit::DMA_GO);
    s.sub_i(R5, 0xE00);
    s.bset(R5, 1, 0);
    s.popn(R0);
    s.ret();
}

/// Initializes USB speed/PHY auxiliary control pins in `ASIC_MOT_SEL_REG`/`84E`/`84F`.
///
/// ABI: no arguments, void return.
/// Clears bits 5 and 4 of `ASIC_MOT_SEL_REG`, bits 0 and 4 of `ASIC_MOT_AUX_84F`,
/// sets bit 0 and clears bit 4 of `ASIC_MOT_AUX_84E`.
fn hw_usb_aux_84e_init(s: &mut Section) {
    s.label(sym::HW_USB_AUX_84E_INIT);
    s.ld_addr(R5, ASIC_MOT_SEL_REG);
    s.bclr(R5, 0, 5);
    s.bclr(R5, 0, 4);
    s.add_i(R5, 14);
    s.bclr(R5, 0, 0);
    s.bclr(R5, 0, 4);
    s.sub_i(R5, 1);
    s.bset(R5, 0, 0);
    s.bclr(R5, 0, 4);
    s.ret();
}

/// Clears bit 0 of `ASIC_MOT_AUX_84E` (USB auxiliary control pin).
///
/// ABI: no arguments, void return.
fn hw_usb_aux_84e_bit0_clr(s: &mut Section) {
    s.label(sym::HW_USB_AUX_84E_BIT0_CLR);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bclr(R5, 0, 0);
    s.ret();
}

/// Sets bit 0 of `ASIC_MOT_AUX_84E` (USB auxiliary control pin).
///
/// ABI: no arguments, void return.
fn hw_usb_aux_84e_bit0_set(s: &mut Section) {
    s.label(sym::HW_USB_AUX_84E_BIT0_SET);
    s.ld_addr(R5, ASIC_MOT_AUX_84E);
    s.bset(R5, 0, 0);
    s.ret();
}

/// Polls USB VBUS attach and detach transitions and triggers enumeration or warm restart.
///
/// ABI: no arguments, void return (jumps to `WARM_RESTART_ENTRY` on VBUS detach).
/// Checks `INT_STAT_BUS` bit 7 and debounced `USB_READ_VBUS_DEBOUNCED` against
/// `G_USB_VBUS_STATE`: on attach, sets `G_USB_ENUM_PENDING = 1` and initializes USB
/// endpoints/IRQs; on detach, waits for `CLK_CTRL_22` bit 7 to clear, resets the PHY
/// (`HW_PHY_RESET_AND_SDRAM_TEST`), disables PHY pull-ups, masks IRQs, and warm-restarts.
fn usb_poll_vbus_attach(s: &mut Section) {
    let handle_vbus_detach_irq = s.local();
    let wait_clk_detach_irq = s.local();
    let handle_vbus_attach_irq = s.local();
    let poll_vbus_level = s.local();
    let init_attached_usb = s.local();
    let handle_vbus_detach_poll = s.local();
    let wait_clk_detach_poll = s.local();
    let disconnect_and_warm_restart = s.local();
    let exit = s.local();
    s.label(sym::USB_POLL_VBUS_ATTACH);
    s.pushn(R2);
    s.load_u32_via(R0, R2, G_USB_BASE_PTR);
    s.ld_f8(R4, R0, usb_reg::INT_STAT_BUS);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, poll_vbus_level);
    s.call(sym::USB_READ_VBUS_DEBOUNCED);
    s.call_d(sym::IRQ_DISABLE, |s| s.ext_ub(R1, R4));
    s.ld_w(R5, R2);
    s.bset(R5, 1, 7);
    s.call(sym::IRQ_ENABLE);
    s.cmp_i(R1, 0);
    s.br_d(Cond::Eq, handle_vbus_detach_irq, |s| s.ld_imm(R5, 0));
    s.load_u8(R4, G_USB_VBUS_STATE);
    s.cmp_i(R4, 1);
    s.br_d(Cond::Ne, handle_vbus_attach_irq, |s| s.ld_imm(R4, 1));
    s.ld_imm(R5, 0);
    s.bind(handle_vbus_detach_irq);
    s.store_u8(R4, G_USB_VBUS_STATE, R5);
    s.store_u8(R4, G_USB_CONN_ACTIVE, R5);
    s.bclr_f(R0, usb_reg::CLK_CTRL_22, 0);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.mov(R5, R4);
    s.add_i(R5, 0x22);
    s.ld_i8(R6, 0x80);
    s.bind(wait_clk_detach_irq);
    s.ld_ub(R4, R5);
    s.and(R4, R6);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_clk_detach_irq);
    s.jp(disconnect_and_warm_restart);
    s.bind(handle_vbus_attach_irq);
    s.store_u8(R5, G_USB_ENUM_PENDING, R4);
    s.store_u8(R4, G_USB_VBUS_STATE, R1);
    s.jp(init_attached_usb);
    s.bind(poll_vbus_level);
    s.call(sym::USB_READ_VBUS_DEBOUNCED);
    s.ext_ub(R1, R4);
    s.load_u8_via(R4, R5, G_USB_VBUS_STATE);
    s.cmp(R4, R1);
    s.br(Cond::Eq, exit);
    s.st_b(R5, R1);
    s.cmp_i(R1, 0);
    s.br_d(Cond::Eq, handle_vbus_detach_poll, |s| s.ld_imm(R5, 0));
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_ENUM_PENDING, R5);
    s.bind(init_attached_usb);
    s.call(sym::USB_INIT_ENDPOINTS);
    s.call(sym::USB_INIT_IRQS);
    s.jp(exit);
    s.bind(handle_vbus_detach_poll);
    s.store_u8(R4, G_USB_CONN_ACTIVE, R5);
    s.bclr_f(R0, usb_reg::CLK_CTRL_22, 0);
    s.load_u32(R4, G_USB_BASE_PTR);
    s.mov(R5, R4);
    s.add_i(R5, 0x22);
    s.ld_i8(R6, 0x80);
    s.bind(wait_clk_detach_poll);
    s.ld_ub(R4, R5);
    s.and(R4, R6);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_clk_detach_poll);
    s.bind(disconnect_and_warm_restart);
    s.call(sym::HW_PHY_RESET_AND_SDRAM_TEST);
    s.ld_imm(R4, 0x41);
    s.st_f8(R0, R4, usb_reg::TEST_CTRL_25);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 0);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 2);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 1);
    s.call(sym::IRQ_DISABLE);
    s.call_w(3, sym::WARM_RESTART_ENTRY);
    s.bind(exit);
    s.popn(R2);
    s.ret();
}

/// Polls USB line state while suspended to handle K-state resume or SE0 bus reset.
///
/// ABI: no arguments, void return.
/// Clears `INT_STAT_BUS` bit 6 and samples `USB_WAIT_LINE_STATE_STABLE`: on K-state (`2`),
/// calls `USB_RESUME_KSTATE`, drives PHY resume (`PHY_CTRL_23` bit 2), restores speed aux
/// pins and `DEV_CTRL_28` from `G_USB_DEV_ADDR`; on SE0 (`0`), resumes clocks and calls `USB_BUS_RESET`.
fn usb_check_suspend_poll(s: &mut Section) {
    let wait_resume_complete = s.local();
    let resume_fs_aux_clear = s.local();
    let restore_dev_addr = s.local();
    let resume_without_speed_flag = s.local();
    let check_se0_reset = s.local();
    let call_bus_reset = s.local();
    let exit = s.local();
    s.label(sym::USB_CHECK_SUSPEND_POLL);
    s.pushn(R1);
    s.ld_sym(R0, sym::IRQ_DISABLE, 0);
    s.call_reg(R0);
    s.load_u32_via(R4, R1, G_USB_BASE_PTR);
    s.bset_f(R4, usb_reg::INT_STAT_BUS, 6);
    s.call(sym::IRQ_ENABLE);
    s.call(sym::USB_WAIT_LINE_STATE_STABLE);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 2);
    s.br_d(Cond::Ne, check_se0_reset, |s| s.cmp_i(R4, 0));
    s.call(sym::USB_RESUME_KSTATE);
    s.ld_addr(R5, G_USB_CONN_ACTIVE);
    s.bclr(R5, 0, 3);
    s.load_u8(R4, G_USB_SPEED_FLAG);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, resume_without_speed_flag);
    s.call_reg(R0);
    s.ld_w(R5, R1);
    s.ld_imm(R4, 3);
    s.st_b_d(R5, R4, 1);
    s.ld_w(R5, R1);
    s.bset(R5, 0x23, 2);
    s.ld_w(R5, R1);
    s.bind(wait_resume_complete);
    s.ld_ub_d(R4, R5, 1);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, wait_resume_complete);
    s.load_u8(R4, G_SYS_STATUS);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, resume_fs_aux_clear);
    s.call(sym::HW_USB_AUX_84E_BIT4_SET);
    s.call(sym::HW_USB_AUX_84E_BIT0_SET);
    s.load_u32_via(R5, R6, G_USB_BASE_PTR);
    s.bclr_f(R5, usb_reg::LINK_STAT, 6);
    s.ld_w(R5, R6);
    s.ld_imm(R4, 0);
    s.st_b_d(R5, R4, 0x25);
    s.jp(restore_dev_addr);
    s.bind(resume_fs_aux_clear);
    s.call(sym::HW_USB_AUX_84E_BIT4_CLR);
    s.call(sym::HW_USB_AUX_84E_BIT0_CLR);
    s.bind(restore_dev_addr);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.load_u8(R4, G_USB_DEV_ADDR);
    s.st_f8(R5, R4, usb_reg::DEV_CTRL_28);
    s.call(sym::IRQ_ENABLE);
    s.jp(exit);
    s.bind(resume_without_speed_flag);
    s.call(sym::IRQ_DISABLE);
    s.load_u32_via(R5, R1, G_USB_BASE_PTR);
    s.ld_imm(R4, 3);
    s.st_f8(R5, R4, usb_reg::INT_STAT_BUS);
    s.call(sym::IRQ_ENABLE);
    s.ld_w(R5, R1);
    s.bset(R5, 0x23, 2);
    s.jp(exit);
    s.bind(check_se0_reset);
    s.br(Cond::Ne, exit);
    s.call(sym::USB_RESUME_KSTATE);
    s.ld_addr(R5, G_USB_CONN_ACTIVE);
    s.bclr(R5, 0, 3);
    s.load_u8(R4, G_USB_SPEED_FLAG);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, call_bus_reset, |s| s.ld_imm(R6, 1));
    s.ld_imm(R6, 0);
    s.bind(call_bus_reset);
    s.call(sym::USB_BUS_RESET);
    s.bind(exit);
    s.popn(R1);
    s.ret();
}

/// Debounces the 2-bit USB D+/D- line state from `LINK_STAT[1:0]`.
///
/// ABI: no arguments; returns `R4` = stable 2-bit line state (`0`=SE0, `1`=J, `2`=K, `3`=SE1).
/// Polls `LINK_STAT & 3` until 5 consecutive identical readings occur, returning early if
/// `INT_STAT_BUS` bit 7 (VBUS change) is asserted.
fn usb_wait_line_state_stable(s: &mut Section) {
    let sample_line_state = s.local();
    let inc_stable_count = s.local();
    let return_line_state = s.local();
    s.label(sym::USB_WAIT_LINE_STATE_STABLE);
    s.load_u32_via(R11, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R11, usb_reg::LINK_STAT);
    s.mov(R7, R4);
    s.and_i(R7, 3);
    s.ld_imm(R8, 0);
    s.mov(R9, R11);
    s.ld_i8(R13, 0x80);
    s.ld_imm(R12, 0x24);
    s.bind(sample_line_state);
    s.ld_f8(R4, R9, usb_reg::INT_STAT_BUS);
    s.and(R4, R13);
    s.ext_ub(R6, R4);
    s.cmp_i(R6, 0);
    s.br_d(Cond::Ne, return_line_state, |s| s.mov(R5, R11));
    s.add(R5, R12);
    s.ld_ub(R4, R5);
    s.and_i(R4, 3);
    s.cmp(R7, R4);
    s.br_d(Cond::Eq, inc_stable_count, |s| s.mov(R4, R8));
    s.ld_ub(R4, R5);
    s.mov(R7, R4);
    s.and_i(R7, 3);
    s.mov(R8, R6);
    s.mov(R4, R8);
    s.bind(inc_stable_count);
    s.add_i(R4, 1);
    s.ext_ub(R8, R4);
    s.cmp_i(R8, 4);
    s.br(Cond::Ule, sample_line_state);
    s.bind(return_line_state);
    s.mov(R4, R7);
    s.ret();
}

/// Top-level USB 2.0 device controller interrupt dispatcher (called from `IRQ_VEC16_USB_HANDLER`).
///
/// ABI: no arguments, void return.
/// Masks USB IRQs, latches and clears `INT_STAT_{MAIN,BUS,DMA,EP0}` (storing EP0 flags in
/// `G_USB_IRQ_FLAGS`), and dispatches DMA scan block completion (`USB_DMA_SCAN_BLOCK_DONE`),
/// bus reset (`USB_BUS_RESET` or `G_SCAN_STATE` bit 2), HS/FS speed detection (`G_USB_MPS` &
/// `G_SYS_STATUS` bit 3), bus resume, the EP0 transfer stage state machine (`G_EP0_STAGE`
/// `2`/`5`/`6`), and SETUP packet arrival (`USB_EP0_HANDLE_SETUP`), then re-enables IRQ masks.
fn usb_irq_dispatch(s: &mut Section) {
    let check_bus_reset = s.local();
    let do_bus_reset = s.local();
    let check_speed_detect = s.local();
    let abort_fs_wait_vbus = s.local();
    let set_hs_mps = s.local();
    let store_mps_and_check_speed = s.local();
    let check_vbus_during_fs_wait = s.local();
    let wait_fs_line_nonzero = s.local();
    let mark_full_speed = s.local();
    let mark_high_speed = s.local();
    let store_speed_status = s.local();
    let check_bus_resume = s.local();
    let check_phy_active = s.local();
    let check_stage_status_out = s.local();
    let stage_data_in = s.local();
    let stage_data_in_check_out = s.local();
    let stage_data_in_out_event = s.local();
    let stage_status_in = s.local();
    let stage_status_in_check_out = s.local();
    let stage_status_in_out_event = s.local();
    let stage_status_out = s.local();
    let stage_status_out_check_in = s.local();
    let stage_status_out_in_event = s.local();
    let ep0_set_stall_stage = s.local();
    let ep0_stall_now = s.local();
    let reload_main_stat = s.local();
    let mask_setup_bit = s.local();
    let check_setup_packet = s.local();
    let restore_irq_masks = s.local();
    s.label(sym::USB_IRQ_DISPATCH);
    s.pushn(R3);
    s.load_u32_via(R0, R4, G_USB_BASE_PTR);
    s.ld_imm(R4, 0);
    s.st_f8(R0, R4, usb_reg::INT_EN_MAIN);
    s.st_f8(R0, R4, usb_reg::INT_EN_BUS);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.st_f8(R0, R4, usb_reg::INT_EN_13);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP0);
    s.ld_ub(R4, R0);
    s.ext_ub(R3, R4);
    s.ld_f8(R7, R0, usb_reg::INT_STAT_BUS);
    s.ld_f8(R5, R0, usb_reg::INT_STAT_DMA);
    s.ext_ub(R5, R5);
    s.ld_f8(R6, R0, usb_reg::INT_STAT_EP0);
    s.store_u8(R4, G_USB_IRQ_FLAGS, R6);
    s.st_f8(R0, R6, usb_reg::INT_STAT_EP0);
    s.mov(R1, R7);
    s.and_i(R1, 127);
    s.st_f8(R0, R1, usb_reg::INT_STAT_BUS);
    s.st_f8(R0, R5, usb_reg::INT_STAT_DMA);
    s.and_i(R5, 2);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Eq, check_bus_reset, |s| s.mov(R4, R1));
    s.call(sym::USB_DMA_SCAN_BLOCK_DONE);
    s.mov(R4, R1);
    s.bind(check_bus_reset);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_speed_detect, |s| s.mov(R4, R1));
    s.load_u8_via(R4, R5, G_SCAN_STATE);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, do_bus_reset);
    s.bset(R5, 0, 2);
    s.jp_d(check_speed_detect, |s| s.mov(R4, R1));
    s.bind(do_bus_reset);
    s.call_d(sym::USB_BUS_RESET, |s| s.ld_imm(R6, 0));
    s.mov(R4, R1);
    s.bind(check_speed_detect);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, check_bus_resume, |s| s.mov(R4, R1));
    s.ld_f8(R4, R0, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.ld_imm(R5, 0x40);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, store_mps_and_check_speed);
    s.jp(set_hs_mps);
    s.bind(abort_fs_wait_vbus);
    s.add_i(R5, 0x25);
    s.ld_imm(R4, 0x41);
    s.st_b(R5, R4);
    s.sub_i(R5, 2);
    s.bclr(R5, 0, 0);
    s.bclr(R5, 0, 2);
    s.bclr(R5, 0, 1);
    s.jp(mark_full_speed);
    s.bind(set_hs_mps);
    s.ld_imm(R5, 0x200);
    s.bind(store_mps_and_check_speed);
    s.store_u16(R4, G_USB_MPS, R5);
    s.ld_f8(R4, R0, usb_reg::LINK_STAT);
    s.and_i(R4, 64);
    s.ld_addr(R2, G_USB_BASE_PTR);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_fs_line_nonzero);
    s.jp(mark_high_speed);
    s.bind(check_vbus_during_fs_wait);
    s.ld_w(R4, R2);
    s.ld_ub_d(R4, R4, 1);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, abort_fs_wait_vbus, |s| s.mov(R5, R0));
    s.bind(wait_fs_line_nonzero);
    s.call(sym::USB_WAIT_LINE_STATE_STABLE);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_vbus_during_fs_wait);
    s.bind(mark_full_speed);
    s.load_u8_via(R4, R5, G_SYS_STATUS);
    s.jp_d(store_speed_status, |s| s.and_i8(R4, !0x08));
    s.bind(mark_high_speed);
    s.load_u8_via(R4, R5, G_SYS_STATUS);
    s.or_i(R4, 8);
    s.bind(store_speed_status);
    s.st_b(R5, R4);
    s.bclr_f(R0, usb_reg::PHY_CTRL_23, 7);
    s.mov(R4, R1);
    s.bind(check_bus_resume);
    s.and_i(R4, 3);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, check_phy_active);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bclr_f(R5, usb_reg::PHY_CTRL_23, 7);
    s.bind(check_phy_active);
    s.ld_f8(R4, R0, usb_reg::PHY_CTRL_23);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, restore_irq_masks);
    s.load_u8(R4, G_EP0_STAGE);
    s.cmp_i(R4, 5);
    s.br_d(Cond::Eq, stage_status_in, |s| s.cmp_i(R4, 5));
    s.br_d(Cond::Gt, check_stage_status_out, |s| s.cmp_i(R4, 6));
    s.cmp_i(R4, 2);
    s.br_d(Cond::Eq, stage_data_in, |s| s.mov(R4, R3));
    s.jp_d(check_setup_packet, |s| s.and_i(R4, 1));
    s.bind(check_stage_status_out);
    s.br_d(Cond::Eq, stage_status_out, |s| s.mov(R4, R3));
    s.jp_dw(2, check_setup_packet, |s| s.and_i(R4, 1));
    s.bind(stage_data_in);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, stage_data_in_out_event, |s| s.mov(R4, R3));
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 40);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, stage_data_in_check_out);
    s.call(sym::USB_EP0_IN_CONTINUE);
    s.jp_d(mask_setup_bit, |s| s.mov(R4, R3));
    s.bind(stage_data_in_check_out);
    s.mov(R4, R3);
    s.bind(stage_data_in_out_event);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, mask_setup_bit, |s| s.mov(R4, R3));
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, reload_main_stat);
    s.call(sym::USB_EP0_OUT_COMPLETE);
    s.jp_d(mask_setup_bit, |s| s.mov(R4, R3));
    s.bind(stage_status_in);
    s.mov(R4, R3);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, stage_status_in_out_event, |s| s.mov(R4, R3));
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 32);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, stage_status_in_check_out);
    s.call(sym::USB_EP0_STATUS_STAGE_DONE);
    s.jp_d(mask_setup_bit, |s| s.mov(R4, R3));
    s.bind(stage_status_in_check_out);
    s.mov(R4, R3);
    s.bind(stage_status_in_out_event);
    s.and_i(R4, 1);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, mask_setup_bit, |s| s.mov(R4, R3));
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 4);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, mask_setup_bit, |s| s.mov(R4, R3));
    s.jp_d(ep0_stall_now, |s| s.ld_imm(R5, 7));
    s.bind(stage_status_out);
    s.mov(R5, R3);
    s.and_i(R5, 1);
    s.cmp_i(R5, 0);
    s.br_d(Cond::Ne, stage_status_out_in_event, |s| s.and_i(R4, 1));
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 16);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, stage_status_out_check_in, |s| s.mov(R4, R3));
    s.ld_f8(R4, R0, usb_reg::EP0_FIFO_CTRL);
    s.and_i8(R4, !0x7F);
    s.ext_ub(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, ep0_set_stall_stage);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.jp_d(mask_setup_bit, |s| s.mov(R4, R3));
    s.bind(stage_status_out_check_in);
    s.and_i(R4, 1);
    s.bind(stage_status_out_in_event);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, mask_setup_bit, |s| s.mov(R4, R3));
    s.load_u8(R4, G_USB_IRQ_FLAGS);
    s.and_i(R4, 8);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, mask_setup_bit, |s| s.mov(R4, R3));
    s.load_u32(R4, G_USB_EP0_TX_PTR);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Ne, ep0_stall_now, |s| s.ld_imm(R5, 7));
    s.ld_imm(R5, 2);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.ld_imm(R5, 1);
    s.store_u8(R4, G_USB_EP0_TX_ACTIVE, R5);
    s.bset_flag(R0, usb_bit::EP0_EN);
    s.call(sym::USB_EP0_ARM_STATUS_IN);
    s.jp_d(mask_setup_bit, |s| s.mov(R4, R3));
    s.bind(ep0_set_stall_stage);
    s.ld_imm(R5, 7);
    s.bind(ep0_stall_now);
    s.store_u8(R4, G_EP0_STAGE, R5);
    s.call(sym::USB_EP0_STALL);
    s.bind(reload_main_stat);
    s.mov(R4, R3);
    s.bind(mask_setup_bit);
    s.and_i(R4, 1);
    s.bind(check_setup_packet);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, restore_irq_masks);
    s.call(sym::USB_EP0_HANDLE_SETUP);
    s.bind(restore_irq_masks);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_imm(R4, 0x7F);
    s.st_f8(R5, R4, ASIC_IRQ_ST0.from_base(ASIC_IRQ_EN0));
    s.ld_ub(R4, R5);
    s.or_i8(R4, 0xC0);
    s.st_b(R5, R4);
    s.ld_i8(R4, 0xE1);
    s.st_f8(R0, R4, usb_reg::INT_EN_MAIN);
    s.ld_imm(R4, 0x27);
    s.st_f8(R0, R4, usb_reg::INT_EN_BUS);
    s.ld_imm(R4, 2);
    s.st_f8(R0, R4, usb_reg::INT_EN_DMA);
    s.ld_imm(R4, 14);
    s.st_f8(R0, R4, usb_reg::INT_EN_13);
    s.ld_imm(R4, 0);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP);
    s.ld_imm(R4, 0x3C);
    s.st_f8(R0, R4, usb_reg::INT_EN_EP0);
    s.popn(R3);
    s.ret();
}

/// Handles completion of one streaming scan DMA block and queues the next block.
///
/// ABI: no arguments, void return.
/// Clears USB DMA/EP status bits, waits for `ASIC_PACK_GO` bit 1 and `ASIC_DMA_GO` bit 1
/// to idle, then loads `G_LAST_BLK_BYTES` (if `G_REM_BLOCKS == 1`) or `G_FULL_BLK_BYTES`
/// into `ASIC_BLK_BYTES` (`len - 8`), updates `AUTO_SHORT_CTRL` bit 2 (`len % G_USB_MPS != 0`),
/// decrements `G_REM_BLOCKS`, and re-triggers `ASIC_DMA_GO` + `ASIC_PACK_GO` (or clears
/// `G_SCAN_FLAGS` bit 4 when finished), finally clearing `EP1_CTRL` bit 1.
fn usb_dma_scan_block_done(s: &mut Section) {
    let wait_packer_dma_idle = s.local();
    let check_full_block = s.local();
    let update_auto_short = s.local();
    let clear_auto_short = s.local();
    let write_auto_short = s.local();
    let advance_rem_blocks = s.local();
    let all_blocks_done = s.local();
    let store_final_reg = s.local();
    s.label(sym::USB_DMA_SCAN_BLOCK_DONE);
    s.load_u32_via(R5, R6, G_USB_BASE_PTR);
    s.bclr_flag(R5, usb_bit::AUTO_SHORT_EN);
    s.ld_w(R5, R6);
    s.bset(R5, 0x52, 1);
    s.ld_w(R5, R6);
    s.bset(R5, 2, 1);
    s.ld_w(R5, R6);
    s.bset(R5, 4, 2);
    s.ld_addr(R5, ASIC_PACK_GO);
    s.ld_addr(R6, ASIC_DMA_CTRL);
    s.bind(wait_packer_dma_idle);
    s.ld_ub(R4, R5);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_packer_dma_idle);
    s.ld_ub_d(R4, R6, 1);
    s.and_i(R4, 2);
    s.cmp_i(R4, 0);
    s.br(Cond::Ne, wait_packer_dma_idle);
    s.load_u32_via(R7, R4, G_REM_BLOCKS);
    s.cmp_i(R7, 1);
    s.br(Cond::Ne, check_full_block);
    s.load_u32_via(R6, R4, G_LAST_BLK_BYTES);
    s.mov(R5, R6);
    s.sub_i(R5, 8);
    s.ld_addr(R4, ASIC_BLK_CTRL);
    s.st_f32(R4, R5, ASIC_BLK_BYTES.from_base(ASIC_BLK_CTRL));
    s.add_i(R4, 0x20);
    s.st_w(R4, R7);
    s.jp(update_auto_short);
    s.bind(check_full_block);
    s.ld_w(R4, R4);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, advance_rem_blocks);
    s.load_u32_via(R6, R4, G_FULL_BLK_BYTES);
    s.mov(R5, R6);
    s.sub_i(R5, 8);
    s.ld_addr(R4, ASIC_BLK_CTRL);
    s.st_f32(R4, R5, ASIC_BLK_BYTES.from_base(ASIC_BLK_CTRL));
    s.ld_imm(R5, 1);
    s.add_i(R4, 0x20);
    s.st_w(R4, R5);
    s.bind(update_auto_short);
    s.load_u16_via(R7, R4, G_USB_MPS);
    s.call(sym::RT_UMOD32);
    s.cmp_i(R4, 0);
    s.br(Cond::Eq, clear_auto_short);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R5, usb_reg::AUTO_SHORT_CTRL);
    s.jp_d(write_auto_short, |s| s.or_i(R4, 4));
    s.bind(clear_auto_short);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.ld_f8(R4, R5, usb_reg::AUTO_SHORT_CTRL);
    s.and_i8(R4, !0x04);
    s.bind(write_auto_short);
    s.st_f8(R5, R4, usb_reg::AUTO_SHORT_CTRL);
    s.bind(advance_rem_blocks);
    s.load_u32_via(R4, R5, G_REM_BLOCKS);
    s.cmp_i(R4, 0);
    s.br_d(Cond::Eq, all_blocks_done, |s| s.sub_i(R4, 1));
    s.st_w(R5, R4);
    s.ld_addr(R5, ASIC_DMA_CTRL);
    s.bset_flag(R5, asic_bit::DMA_GO.from_base(ASIC_DMA_CTRL));
    s.add_i(R5, 0x8F0);
    s.ld_ub(R4, R5);
    s.jp_d(store_final_reg, |s| s.or_i(R4, 1));
    s.bind(all_blocks_done);
    s.load_u8_via(R4, R5, G_SCAN_FLAGS);
    s.and_i8(R4, !0x10);
    s.bind(store_final_reg);
    s.st_b(R5, R4);
    s.load_u32_via(R5, R4, G_USB_BASE_PTR);
    s.bclr_flag(R5, usb_bit::EP1_CTRL_STALL);
    s.ret();
}

/// Clears and masks scan-completion ASIC IRQs and clears `G_SCAN_FLAGS` bit 4.
///
/// ABI: no arguments, void return.
/// Clears `ASIC_IRQ_ST2` bit 4 and `ASIC_IRQ_ST1` bit 0, masks bits `[1:0]` of
/// `ASIC_IRQ_EN1` and `ASIC_IRQ_EN3`, loads `R5 = G_SCAN_FLAGS`, and falls through
/// into `HW_USB_AUX_84E_BIT4_CLR_R5` (`bclr [R5], 4; ret`).
fn scan_irq_clear_and_mask(s: &mut Section) {
    s.label(sym::SCAN_IRQ_CLEAR_AND_MASK);
    s.ld_addr(R5, ASIC_IRQ_EN0);
    s.ld_i8(R4, !0x10);
    s.st_f8(R5, R4, ASIC_IRQ_ST2.from_base(ASIC_IRQ_EN0));
    s.ld_i8(R4, !0x01);
    s.st_f8(R5, R4, ASIC_IRQ_ST1.from_base(ASIC_IRQ_EN0));
    s.ld_f8(R4, R5, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, ASIC_IRQ_EN1.from_base(ASIC_IRQ_EN0));
    s.ld_f8(R4, R5, ASIC_IRQ_EN3.from_base(ASIC_IRQ_EN0));
    s.and_i8(R4, !0x03);
    s.st_f8(R5, R4, ASIC_IRQ_EN3.from_base(ASIC_IRQ_EN0));
    s.ld_addr(R5, G_SCAN_FLAGS);
}
