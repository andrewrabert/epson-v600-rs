//! Deterministic, cycle-tracking Seiko Epson S1C33 PE Core CPU emulator.

use crate::isa::{AluOp, BitOp, Cond, Insn, MemSize, ShiftOp, SpecialReg};

/// Memory/MMIO bus interface for the S1C33 PE Core.
pub trait Bus {
    fn read8(&mut self, addr: u32, cycle: u64, pc: u32) -> u8;
    fn read16(&mut self, addr: u32, cycle: u64, pc: u32) -> u16;
    fn read32(&mut self, addr: u32, cycle: u64, pc: u32) -> u32;
    fn write8(&mut self, addr: u32, val: u8, cycle: u64, pc: u32);
    fn write16(&mut self, addr: u32, val: u16, cycle: u64, pc: u32);
    fn write32(&mut self, addr: u32, val: u32, cycle: u64, pc: u32);

    /// Fetch a 16-bit instruction word (does not count as an MMIO data read).
    fn fetch16(&mut self, addr: u32) -> u16 {
        self.read16(addr, 0, addr)
    }
}

/// S1C33 Processor Status Register (`%psr`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Psr {
    pub raw: u32,
}

impl Psr {
    #[inline]
    pub fn n(self) -> bool {
        (self.raw & (1 << 0)) != 0
    }
    #[inline]
    pub fn z(self) -> bool {
        (self.raw & (1 << 1)) != 0
    }
    #[inline]
    pub fn v(self) -> bool {
        (self.raw & (1 << 2)) != 0
    }
    #[inline]
    pub fn c(self) -> bool {
        (self.raw & (1 << 3)) != 0
    }
    #[inline]
    pub fn ie(self) -> bool {
        (self.raw & (1 << 4)) != 0
    }
    #[inline]
    pub fn il(self) -> u8 {
        ((self.raw >> 8) & 0xF) as u8
    }

    #[inline]
    pub fn set_bit(&mut self, bit: u8, val: bool) {
        if bit < 32 {
            if val {
                self.raw |= 1u32 << bit;
            } else {
                self.raw &= !(1u32 << bit);
            }
        }
    }

    #[inline]
    pub fn set_n(&mut self, v: bool) {
        self.set_bit(0, v);
    }
    #[inline]
    pub fn set_z(&mut self, v: bool) {
        self.set_bit(1, v);
    }
    #[inline]
    pub fn set_v(&mut self, v: bool) {
        self.set_bit(2, v);
    }
    #[inline]
    pub fn set_c(&mut self, v: bool) {
        self.set_bit(3, v);
    }
    #[inline]
    pub fn set_ie(&mut self, v: bool) {
        self.set_bit(4, v);
    }
    #[inline]
    pub fn set_il(&mut self, il: u8) {
        self.raw = (self.raw & !(0xFu32 << 8)) | (u32::from(il & 0xF) << 8);
    }

    #[inline]
    pub fn set_nz(&mut self, r: u32) {
        self.set_n((r as i32) < 0);
        self.set_z(r == 0);
    }

    #[inline]
    pub fn set_nzv0(&mut self, r: u32) {
        self.set_nz(r);
        self.set_v(false);
    }

    #[inline]
    pub fn set_add_flags(&mut self, a: u32, b: u32, r64: u64) {
        let r = r64 as u32;
        self.set_nz(r);
        self.set_c((r64 >> 32) != 0);
        self.set_v((((!(a ^ b)) & (a ^ r)) >> 31) != 0);
    }

    #[inline]
    pub fn set_sub_flags(&mut self, a: u32, b: u32, r64: u64) {
        let r = r64 as u32;
        self.set_nz(r);
        self.set_c((r64 >> 32) != 0);
        self.set_v((((a ^ b) & (a ^ r)) >> 31) != 0);
    }

    #[inline]
    pub fn eval_cond(self, cond: Cond) -> bool {
        let nv = self.n() ^ self.v();
        match cond {
            Cond::Gt => !nv && !self.z(),
            Cond::Ge => !nv,
            Cond::Lt => nv,
            Cond::Le => nv || self.z(),
            Cond::Ugt => !self.c() && !self.z(),
            Cond::Uge => !self.c(),
            Cond::Ult => self.c(),
            Cond::Ule => self.c() || self.z(),
            Cond::Eq => self.z(),
            Cond::Ne => !self.z(),
        }
    }
}

/// Reason a CPU execution step stopped or faulted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CpuFault {
    UndefinedInsn { pc: u32, word: u16 },
    Halted { pc: u32 },
    Break { pc: u32 },
}

/// Complete S1C33 PE Core architectural state + instrumentation.
#[derive(Debug, Clone)]
pub struct Cpu {
    pub r: [u32; 16],
    pub pc: u32,
    pub sp: u32,
    pub alr: u32,
    pub ahr: u32,
    pub ttbr: u32,
    pub idir: u32,
    pub dbbr: u32,
    pub psr: Psr,

    // EXT prefix accumulation (up to 2 consecutive prefixes)
    pub pending_ext: [u16; 2],
    pub pending_ext_count: u8,

    // Delayed branch slot tracking
    pub in_delay_slot: bool,
    pub delay_target: u32,

    // Deferred hardware trap (held across EXT or delay slot)
    pub deferred_trap: Option<(u8, u8)>,

    // Telemetry & invariants
    pub cycles: u64,
    pub insns: u64,
    pub min_sp: u32,
    pub fault: Option<CpuFault>,
    pub in_isr_depth: u32,
    pub isr_enter_cycle: u64,
    pub max_isr_cycles: u64,
    pub track_coverage: bool,
    /// Optional coverage bitmap covering `0x02000000..0x02010000` (halfword-indexed = 32768 bits).
    pub coverage_sram: Vec<u64>,
    /// Optional coverage bitmap covering `0x00000700..0x00001000` (halfword-indexed = 1152 bits).
    pub coverage_iram: Vec<u64>,
}

impl Default for Cpu {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpu {
    pub fn new() -> Self {
        Self {
            r: [0; 16],
            pc: 0,
            sp: 0,
            alr: 0,
            ahr: 0,
            ttbr: 0x0200_0000,
            idir: 0,
            dbbr: 0,
            psr: Psr::default(),
            pending_ext: [0; 2],
            pending_ext_count: 0,
            in_delay_slot: false,
            delay_target: 0,
            deferred_trap: None,
            cycles: 0,
            insns: 0,
            min_sp: u32::MAX,
            fault: None,
            in_isr_depth: 0,
            isr_enter_cycle: 0,
            max_isr_cycles: 0,
            track_coverage: false,
            coverage_sram: Vec::new(),
            coverage_iram: Vec::new(),
        }
    }

    pub fn enable_coverage(&mut self) {
        self.track_coverage = true;
        if self.coverage_sram.is_empty() {
            self.coverage_sram = vec![0u64; 32768 / 64];
        }
        if self.coverage_iram.is_empty() {
            self.coverage_iram = vec![0u64; 2048 / 64];
        }
    }

    pub fn reset_to_vector(&mut self, bus: &mut impl Bus, ttbr: u32) {
        *self = Self::new();
        self.ttbr = ttbr;
        self.pc = bus.read32(ttbr, 0, ttbr);
    }

    #[inline]
    fn record_pc(&mut self, pc: u32) {
        if !self.track_coverage {
            return;
        }
        if (0x0200_0000..0x0201_0000).contains(&pc) {
            let idx = ((pc - 0x0200_0000) >> 1) as usize;
            self.coverage_sram[idx >> 6] |= 1u64 << (idx & 63);
        } else if (0x0000_0700..0x0000_1700).contains(&pc) {
            let idx = ((pc - 0x0000_0700) >> 1) as usize;
            self.coverage_iram[idx >> 6] |= 1u64 << (idx & 63);
        }
    }

    #[inline]
    fn update_sp_watermark(&mut self) {
        if self.sp != 0 && self.sp < self.min_sp {
            self.min_sp = self.sp;
        }
    }

    #[inline]
    fn sign_ext(val: u32, bits: u32) -> i32 {
        let shift = 32 - bits;
        ((val << shift) as i32) >> shift
    }

    #[inline]
    fn ext_imm(&self, imm: u32, width: u32) -> u32 {
        let raw = imm & ((1u32 << width) - 1);
        match self.pending_ext_count {
            0 => raw,
            1 => (u32::from(self.pending_ext[0]) << width) | raw,
            _ => {
                (u32::from(self.pending_ext[0]) << (13 + width))
                    | (u32::from(self.pending_ext[1]) << width)
                    | raw
            }
        }
    }

    #[inline]
    fn ext_simm(&self, imm: u32, width: u32) -> i32 {
        let raw = imm & ((1u32 << width) - 1);
        match self.pending_ext_count {
            0 => Self::sign_ext(raw, width),
            1 => Self::sign_ext((u32::from(self.pending_ext[0]) << width) | raw, 13 + width),
            _ => {
                let total = 26 + width;
                let combined = (u64::from(self.pending_ext[0]) << (13 + width))
                    | (u64::from(self.pending_ext[1]) << width)
                    | u64::from(raw);
                if total >= 32 {
                    combined as i32
                } else {
                    Self::sign_ext(combined as u32, total)
                }
            }
        }
    }

    #[inline]
    fn ext_rb(&self) -> u32 {
        match self.pending_ext_count {
            0 => 0,
            1 => u32::from(self.pending_ext[0]),
            _ => (u32::from(self.pending_ext[0]) << 13) | u32::from(self.pending_ext[1]),
        }
    }

    #[inline]
    fn ext_pcrel(&self, sign8: u8) -> i32 {
        let raw = u32::from(sign8);
        match self.pending_ext_count {
            0 => Self::sign_ext(raw, 8),
            1 => Self::sign_ext((u32::from(self.pending_ext[0]) << 8) | raw, 21),
            _ => {
                // 31-bit signed word displacement:
                // bits[7:0]=sign8, bits[20:8]=ext1[12:0], bits[30:21]=ext0[12:3]
                let combined = raw
                    | (u32::from(self.pending_ext[1]) << 8)
                    | ((u32::from(self.pending_ext[0]) >> 3) << 21);
                Self::sign_ext(combined, 31)
            }
        }
    }

    #[inline]
    fn flush_ext(&mut self) {
        self.pending_ext_count = 0;
    }

    /// Assert a hardware/software interrupt (`vec_no` 16..=63 for external IRQs).
    pub fn trigger_irq(&mut self, bus: &mut impl Bus, vec_no: u8, level: u8) -> bool {
        if vec_no >= 16 && (!self.psr.ie() || level <= self.psr.il()) {
            return false;
        }
        if self.pending_ext_count > 0 || self.in_delay_slot {
            self.deferred_trap = Some((vec_no, level));
            return true;
        }
        self.take_trap(bus, vec_no, level);
        true
    }

    fn take_trap(&mut self, bus: &mut impl Bus, vec_no: u8, level: u8) {
        let vec_addr = self.ttbr.wrapping_add(u32::from(vec_no) * 4);
        let target = bus.read32(vec_addr, self.cycles, self.pc);
        self.sp = self.sp.wrapping_sub(4);
        bus.write32(self.sp, self.pc, self.cycles, self.pc);
        self.sp = self.sp.wrapping_sub(4);
        bus.write32(self.sp, self.psr.raw, self.cycles, self.pc);
        self.update_sp_watermark();
        self.pc = target;
        self.psr.set_ie(false);
        if vec_no >= 16 {
            self.psr.set_il(level);
        }
        if self.in_isr_depth == 0 {
            self.isr_enter_cycle = self.cycles;
        }
        self.in_isr_depth += 1;
        self.cycles += 6;
    }

    #[inline]
    fn do_alu(&mut self, op: AluOp, a: u32, b: u32, rd: usize) {
        match op {
            AluOp::Add => {
                let r64 = u64::from(a) + u64::from(b);
                self.r[rd] = r64 as u32;
                self.psr.set_add_flags(a, b, r64);
            }
            AluOp::Sub => {
                let r64 = u64::from(a).wrapping_sub(u64::from(b));
                self.r[rd] = r64 as u32;
                self.psr.set_sub_flags(a, b, r64);
            }
            AluOp::Cmp => {
                let r64 = u64::from(a).wrapping_sub(u64::from(b));
                self.psr.set_sub_flags(a, b, r64);
            }
            AluOp::Mov => {
                self.r[rd] = b;
            }
            AluOp::And => {
                let r = a & b;
                self.r[rd] = r;
                self.psr.set_nzv0(r);
            }
            AluOp::Or => {
                let r = a | b;
                self.r[rd] = r;
                self.psr.set_nzv0(r);
            }
            AluOp::Xor => {
                let r = a ^ b;
                self.r[rd] = r;
                self.psr.set_nzv0(r);
            }
            AluOp::Not => {
                let r = !b;
                self.r[rd] = r;
                self.psr.set_nzv0(r);
            }
        }
    }

    #[inline]
    fn do_shift(&mut self, op: ShiftOp, rd: usize, amt: u32) {
        let v = self.r[rd];
        let r = if amt == 0 {
            v
        } else {
            match op {
                ShiftOp::Srl => v >> amt,
                ShiftOp::Sll | ShiftOp::Sla => v << amt,
                ShiftOp::Sra => ((v as i32) >> amt) as u32,
                ShiftOp::Rr => v.rotate_right(amt),
                ShiftOp::Rl => v.rotate_left(amt),
            }
        };
        self.r[rd] = r;
        self.psr.set_nz(r);
    }

    /// Execute one 16-bit S1C33 instruction.
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<(), CpuFault> {
        if let Some(f) = self.fault {
            return Err(f);
        }

        let cur_pc = self.pc;
        self.record_pc(cur_pc);
        let word = bus.fetch16(cur_pc);
        self.pc = cur_pc.wrapping_add(2);
        let was_in_delay_slot = self.in_delay_slot;
        let saved_delay_target = self.delay_target;
        self.in_delay_slot = false;

        let insn = Insn::decode(word);
        let cyc = self.cycles;
        self.cycles += insn.base_cycles();
        self.insns += 1;

        match insn {
            Insn::Nop => self.flush_ext(),
            Insn::Slp | Insn::Halt => {
                self.flush_ext();
                self.fault = Some(CpuFault::Halted { pc: cur_pc });
                return Err(self.fault.unwrap());
            }
            Insn::Brk => {
                self.flush_ext();
                self.fault = Some(CpuFault::Break { pc: cur_pc });
                return Err(self.fault.unwrap());
            }
            Insn::Pushn(rd) => {
                self.flush_ext();
                for reg in (0..=rd).rev() {
                    self.sp = self.sp.wrapping_sub(4);
                    bus.write32(self.sp, self.r[usize::from(reg)], cyc, cur_pc);
                }
                self.update_sp_watermark();
            }
            Insn::Popn(rd) => {
                self.flush_ext();
                for reg in 0..=rd {
                    self.r[usize::from(reg)] = bus.read32(self.sp, cyc, cur_pc);
                    self.sp = self.sp.wrapping_add(4);
                }
            }
            Insn::Push(r) => {
                self.flush_ext();
                self.sp = self.sp.wrapping_sub(4);
                bus.write32(self.sp, self.r[usize::from(r)], cyc, cur_pc);
                self.update_sp_watermark();
            }
            Insn::Pop(r) => {
                self.flush_ext();
                self.r[usize::from(r)] = bus.read32(self.sp, cyc, cur_pc);
                self.sp = self.sp.wrapping_add(4);
            }
            Insn::Pushs(sx) => {
                self.flush_ext();
                if sx == 3 {
                    self.sp = self.sp.wrapping_sub(4);
                    bus.write32(self.sp, self.ahr, cyc, cur_pc);
                }
                self.sp = self.sp.wrapping_sub(4);
                bus.write32(self.sp, self.alr, cyc, cur_pc);
                self.update_sp_watermark();
            }
            Insn::Pops(sx) => {
                self.flush_ext();
                self.alr = bus.read32(self.sp, cyc, cur_pc);
                self.sp = self.sp.wrapping_add(4);
                if sx == 3 {
                    self.ahr = bus.read32(self.sp, cyc, cur_pc);
                    self.sp = self.sp.wrapping_add(4);
                }
            }
            Insn::Jpr { rb, delayed } => {
                self.flush_ext();
                let target = cur_pc.wrapping_add(self.r[usize::from(rb)]);
                if delayed {
                    self.in_delay_slot = true;
                    self.delay_target = target;
                } else {
                    self.pc = target;
                }
            }
            Insn::Int(imm2) => {
                self.flush_ext();
                self.take_trap(bus, 12 + imm2, 0);
            }
            Insn::Reti => {
                self.flush_ext();
                self.psr.raw = bus.read32(self.sp, cyc, cur_pc);
                self.sp = self.sp.wrapping_add(4);
                self.pc = bus.read32(self.sp, cyc, cur_pc);
                self.sp = self.sp.wrapping_add(4);
                if self.in_isr_depth > 0 {
                    self.in_isr_depth -= 1;
                    if self.in_isr_depth == 0 {
                        let dur = self.cycles.saturating_sub(self.isr_enter_cycle);
                        if dur > self.max_isr_cycles {
                            self.max_isr_cycles = dur;
                        }
                    }
                }
            }
            Insn::CallReg { rb, delayed } => {
                self.flush_ext();
                let target = self.r[usize::from(rb)];
                let ret_addr = self.pc.wrapping_add(if delayed { 2 } else { 0 });
                self.sp = self.sp.wrapping_sub(4);
                bus.write32(self.sp, ret_addr, cyc, cur_pc);
                self.update_sp_watermark();
                if delayed {
                    self.in_delay_slot = true;
                    self.delay_target = target;
                } else {
                    self.pc = target;
                }
            }
            Insn::Ret { delayed } => {
                self.flush_ext();
                let target = bus.read32(self.sp, cyc, cur_pc);
                self.sp = self.sp.wrapping_add(4);
                if delayed {
                    self.in_delay_slot = true;
                    self.delay_target = target;
                } else {
                    self.pc = target;
                }
            }
            Insn::JpReg { rb, delayed } => {
                self.flush_ext();
                let target = self.r[usize::from(rb)];
                if delayed {
                    self.in_delay_slot = true;
                    self.delay_target = target;
                } else {
                    self.pc = target;
                }
            }
            Insn::Jr { cond, sign8, delayed } => {
                let disp = self.ext_pcrel(sign8);
                self.flush_ext();
                if self.psr.eval_cond(cond) {
                    let target = (cur_pc as i32).wrapping_add(disp.wrapping_mul(2)) as u32;
                    if delayed {
                        self.in_delay_slot = true;
                        self.delay_target = target;
                    } else {
                        self.cycles += 1;
                        self.pc = target;
                    }
                }
            }
            Insn::CallRel { sign8, delayed } => {
                let disp = self.ext_pcrel(sign8);
                self.flush_ext();
                let target = (cur_pc as i32).wrapping_add(disp.wrapping_mul(2)) as u32;
                let ret_addr = self.pc.wrapping_add(if delayed { 2 } else { 0 });
                self.sp = self.sp.wrapping_sub(4);
                bus.write32(self.sp, ret_addr, cyc, cur_pc);
                self.update_sp_watermark();
                if delayed {
                    self.in_delay_slot = true;
                    self.delay_target = target;
                } else {
                    self.pc = target;
                }
            }
            Insn::JpRel { sign8, delayed } => {
                let disp = self.ext_pcrel(sign8);
                self.flush_ext();
                let target = (cur_pc as i32).wrapping_add(disp.wrapping_mul(2)) as u32;
                if delayed {
                    self.in_delay_slot = true;
                    self.delay_target = target;
                } else {
                    self.pc = target;
                }
            }
            Insn::LoadRb {
                size,
                rd,
                rb,
                post_inc,
            } => {
                let disp = self.ext_rb();
                self.flush_ext();
                let ea = self.r[usize::from(rb)].wrapping_add(disp);
                let val = match size {
                    MemSize::ByteSigned => (bus.read8(ea, cyc, cur_pc) as i8) as i32 as u32,
                    MemSize::ByteUnsigned => u32::from(bus.read8(ea, cyc, cur_pc)),
                    MemSize::HalfSigned => (bus.read16(ea, cyc, cur_pc) as i16) as i32 as u32,
                    MemSize::HalfUnsigned => u32::from(bus.read16(ea, cyc, cur_pc)),
                    MemSize::Word => bus.read32(ea, cyc, cur_pc),
                };
                self.r[usize::from(rd)] = val;
                if post_inc {
                    self.r[usize::from(rb)] = self.r[usize::from(rb)].wrapping_add(size.bytes());
                }
            }
            Insn::StoreRb {
                size,
                rb,
                rs,
                post_inc,
            } => {
                let disp = self.ext_rb();
                self.flush_ext();
                let ea = self.r[usize::from(rb)].wrapping_add(disp);
                let val = self.r[usize::from(rs)];
                match size {
                    MemSize::ByteSigned | MemSize::ByteUnsigned => bus.write8(ea, val as u8, cyc, cur_pc),
                    MemSize::HalfSigned | MemSize::HalfUnsigned => bus.write16(ea, val as u16, cyc, cur_pc),
                    MemSize::Word => bus.write32(ea, val, cyc, cur_pc),
                }
                if post_inc {
                    self.r[usize::from(rb)] = self.r[usize::from(rb)].wrapping_add(size.bytes());
                }
            }
            Insn::AluReg { op, rd, rs } => {
                let has_ext = self.pending_ext_count > 0 && !matches!(op, AluOp::Mov | AluOp::Not);
                if has_ext {
                    let imm = self.ext_rb();
                    self.flush_ext();
                    let a = self.r[usize::from(rs)];
                    self.do_alu(op, a, imm, usize::from(rd));
                } else {
                    self.flush_ext();
                    let a = self.r[usize::from(rd)];
                    let b = self.r[usize::from(rs)];
                    self.do_alu(op, a, b, usize::from(rd));
                }
            }
            Insn::ShiftImmHi { op, rd, imm5 } => {
                self.flush_ext();
                self.do_shift(op, usize::from(rd), u32::from(imm5));
            }
            Insn::LoadSp { size, rd, imm6 } => {
                let off = if self.pending_ext_count == 0 {
                    u32::from(imm6) * size.bytes()
                } else {
                    self.ext_imm(u32::from(imm6), 6)
                };
                self.flush_ext();
                let ea = self.sp.wrapping_add(off);
                let val = match size {
                    MemSize::ByteSigned => (bus.read8(ea, cyc, cur_pc) as i8) as i32 as u32,
                    MemSize::ByteUnsigned => u32::from(bus.read8(ea, cyc, cur_pc)),
                    MemSize::HalfSigned => (bus.read16(ea, cyc, cur_pc) as i16) as i32 as u32,
                    MemSize::HalfUnsigned => u32::from(bus.read16(ea, cyc, cur_pc)),
                    MemSize::Word => bus.read32(ea, cyc, cur_pc),
                };
                self.r[usize::from(rd)] = val;
            }
            Insn::StoreSp { size, rs, imm6 } => {
                let off = if self.pending_ext_count == 0 {
                    u32::from(imm6) * size.bytes()
                } else {
                    self.ext_imm(u32::from(imm6), 6)
                };
                self.flush_ext();
                let ea = self.sp.wrapping_add(off);
                let val = self.r[usize::from(rs)];
                match size {
                    MemSize::ByteSigned | MemSize::ByteUnsigned => bus.write8(ea, val as u8, cyc, cur_pc),
                    MemSize::HalfSigned | MemSize::HalfUnsigned => bus.write16(ea, val as u16, cyc, cur_pc),
                    MemSize::Word => bus.write32(ea, val, cyc, cur_pc),
                }
            }
            Insn::AluImm { op, rd, imm6 } => {
                let b = match op {
                    AluOp::Add | AluOp::Sub => self.ext_imm(u32::from(imm6), 6),
                    _ => self.ext_simm(u32::from(imm6), 6) as u32,
                };
                self.flush_ext();
                let a = self.r[usize::from(rd)];
                self.do_alu(op, a, b, usize::from(rd));
            }
            Insn::AddSp(imm10) => {
                self.flush_ext();
                self.sp = self.sp.wrapping_add(u32::from(imm10) * 4);
            }
            Insn::SubSp(imm10) => {
                self.flush_ext();
                self.sp = self.sp.wrapping_sub(u32::from(imm10) * 4);
                self.update_sp_watermark();
            }
            Insn::ShiftImm { op, rd, imm4 } => {
                self.flush_ext();
                // S1C33 PE Core supports imm4 0..=15 directly.
                self.do_shift(op, usize::from(rd), u32::from(imm4));
            }
            Insn::ShiftReg { op, rd, rs } => {
                self.flush_ext();
                let amt = self.r[usize::from(rs)] & 0x1F;
                self.do_shift(op, usize::from(rd), amt);
            }
            Insn::Swap { rd, rs } => {
                self.flush_ext();
                self.r[usize::from(rd)] = self.r[usize::from(rs)].swap_bytes();
            }
            Insn::Swaph { rd, rs } => {
                self.flush_ext();
                let v = self.r[usize::from(rs)];
                let lo = (v as u16).swap_bytes();
                let hi = ((v >> 16) as u16).swap_bytes();
                self.r[usize::from(rd)] = (u32::from(hi) << 16) | u32::from(lo);
            }
            Insn::LdToSpecial { sd, rs } => {
                self.flush_ext();
                let v = self.r[usize::from(rs)];
                match sd {
                    SpecialReg::Psr => self.psr.raw = v,
                    SpecialReg::Sp => {
                        self.sp = v;
                        self.update_sp_watermark();
                    }
                    SpecialReg::Alr => self.alr = v,
                    SpecialReg::Ahr => self.ahr = v,
                    SpecialReg::Ttbr => self.ttbr = v,
                    SpecialReg::Idir => self.idir = v,
                    SpecialReg::Dbbr => self.dbbr = v,
                    SpecialReg::Pc => self.pc = v,
                }
            }
            Insn::LdFromSpecial { rd, ss } => {
                self.flush_ext();
                self.r[usize::from(rd)] = match ss {
                    SpecialReg::Psr => self.psr.raw,
                    SpecialReg::Sp => self.sp,
                    SpecialReg::Alr => self.alr,
                    SpecialReg::Ahr => self.ahr,
                    SpecialReg::Ttbr => self.ttbr,
                    SpecialReg::Idir => self.idir,
                    SpecialReg::Dbbr => self.dbbr,
                    SpecialReg::Pc => cur_pc,
                };
            }
            Insn::ExtendReg { size, rd, rs } => {
                self.flush_ext();
                let v = self.r[usize::from(rs)];
                self.r[usize::from(rd)] = match size {
                    MemSize::ByteSigned => (v as i8) as i32 as u32,
                    MemSize::ByteUnsigned => v & 0xFF,
                    MemSize::HalfSigned => (v as i16) as i32 as u32,
                    MemSize::HalfUnsigned => v & 0xFFFF,
                    MemSize::Word => v,
                };
            }
            Insn::MltH { rd, rs } => {
                self.flush_ext();
                let a = i64::from(self.r[usize::from(rd)] as i16);
                let b = i64::from(self.r[usize::from(rs)] as i16);
                self.alr = (a * b) as u32;
            }
            Insn::MltuH { rd, rs } => {
                self.flush_ext();
                let a = u64::from(self.r[usize::from(rd)] & 0xFFFF);
                let b = u64::from(self.r[usize::from(rs)] & 0xFFFF);
                self.alr = (a * b) as u32;
            }
            Insn::MltW { rd, rs } => {
                self.flush_ext();
                let a = i64::from(self.r[usize::from(rd)] as i32);
                let b = i64::from(self.r[usize::from(rs)] as i32);
                let p = a * b;
                self.alr = p as u32;
                self.ahr = (p >> 32) as u32;
            }
            Insn::MltuW { rd, rs } => {
                self.flush_ext();
                let a = u64::from(self.r[usize::from(rd)]);
                let b = u64::from(self.r[usize::from(rs)]);
                let p = a * b;
                self.alr = p as u32;
                self.ahr = (p >> 32) as u32;
            }
            Insn::BitMem { op, rb, bit } => {
                let ea = self.r[usize::from(rb)].wrapping_add(self.ext_rb());
                self.flush_ext();
                let v = bus.read8(ea, cyc, cur_pc);
                let mask = 1u8 << bit;
                match op {
                    BitOp::Btst => self.psr.set_z((v & mask) == 0),
                    BitOp::Bclr => bus.write8(ea, v & !mask, cyc, cur_pc),
                    BitOp::Bset => bus.write8(ea, v | mask, cyc, cur_pc),
                    BitOp::Bnot => bus.write8(ea, v ^ mask, cyc, cur_pc),
                }
            }
            Insn::Adc { rd, rs } => {
                self.flush_ext();
                let a = self.r[usize::from(rd)];
                let b = self.r[usize::from(rs)];
                let carry = u64::from(self.psr.c());
                let r64 = u64::from(a) + u64::from(b) + carry;
                self.r[usize::from(rd)] = r64 as u32;
                self.psr.set_add_flags(a, b, r64);
            }
            Insn::Sbc { rd, rs } => {
                self.flush_ext();
                let a = self.r[usize::from(rd)];
                let b = self.r[usize::from(rs)];
                let borrow = u64::from(self.psr.c());
                let r64 = u64::from(a).wrapping_sub(u64::from(b)).wrapping_sub(borrow);
                self.r[usize::from(rd)] = r64 as u32;
                self.psr.set_sub_flags(a, b, r64);
            }
            Insn::PsrSet(bit) => {
                self.flush_ext();
                self.psr.set_bit(bit, true);
            }
            Insn::PsrClr(bit) => {
                self.flush_ext();
                self.psr.set_bit(bit, false);
            }
            Insn::Ext(imm13) => {
                if self.pending_ext_count < 2 {
                    self.pending_ext[usize::from(self.pending_ext_count)] = imm13;
                    self.pending_ext_count += 1;
                } else {
                    self.pending_ext[1] = imm13;
                }
            }
            Insn::LdCf
            | Insn::LdCoprocToReg { .. }
            | Insn::LdRegToCoproc { .. }
            | Insn::DoCoproc(_)
            | Insn::Retd => {
                self.flush_ext();
            }
            Insn::Undefined(w) => {
                self.flush_ext();
                self.fault = Some(CpuFault::UndefinedInsn { pc: cur_pc, word: w });
                return Err(self.fault.unwrap());
            }
        }

        if was_in_delay_slot {
            self.pc = saved_delay_target;
        }

        if self.pending_ext_count == 0
            && !self.in_delay_slot
            && let Some((vec_no, level)) = self.deferred_trap.take()
            && (vec_no < 16 || (self.psr.ie() && level > self.psr.il()))
        {
            self.take_trap(bus, vec_no, level);
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode_and_roundtrip_all_esfw_a1_code_instructions() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../blobs/esfwA1.bin");
        let data = std::fs::read(path).expect("read blobs/esfwA1.bin");
        assert_eq!(data.len(), 65_793);
        let img = &data[0x100..0x10100];

        // Code regions of esfwA1.bin:
        // 0x0400..0x0566 (boot + traps), 0x1000..0x1458 (relocated IRAM ISRs), 0x2000..0xD5B4 (main text)
        let ranges = [(0x0400usize, 0x0566usize), (0x1000, 0x1458), (0x2000, 0xD5B4)];
        let mut total = 0usize;
        let mut undef = 0usize;
        for (start, end) in ranges {
            for off in (start..end).step_by(2) {
                let w = u16::from_le_bytes([img[off], img[off + 1]]);
                if w == 0xFFFF {
                    continue;
                }
                let insn = Insn::decode(w);
                assert_eq!(
                    insn.encode(),
                    w,
                    "roundtrip mismatch at 0x{:08x}: word=0x{w:04x} insn={insn:?}",
                    0x0200_0000 + off
                );
                if matches!(insn, Insn::Undefined(_)) {
                    undef += 1;
                }
                total += 1;
            }
        }
        // Only embedded literal pool/alignment halfwords (if any) could be undefined;
        // verify virtually 100% decode cleanly.
        assert!(total > 20_000, "unexpectedly low instruction count: {total}");
        assert!(
            undef <= 8,
            "too many undefined halfwords in code regions: {undef}"
        );
    }
}
