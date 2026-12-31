//! Seiko Epson S1C33 PE Core 16-bit instruction set decoder, encoder,
//! disassembler, and cycle-cost model.

use std::fmt;

/// Special register numbers in S1C33 PE Core (`ld.w %sd, %rs` / `ld.w %rd, %ss`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SpecialReg {
    Psr = 0,
    Sp = 1,
    Alr = 2,
    Ahr = 3,
    Ttbr = 8,
    Idir = 10,
    Dbbr = 11,
    Pc = 15,
}

impl SpecialReg {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v & 0x0F {
            0 => Some(Self::Psr),
            1 => Some(Self::Sp),
            2 => Some(Self::Alr),
            3 => Some(Self::Ahr),
            8 => Some(Self::Ttbr),
            10 => Some(Self::Idir),
            11 => Some(Self::Dbbr),
            15 => Some(Self::Pc),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Psr => "%psr",
            Self::Sp => "%sp",
            Self::Alr => "%alr",
            Self::Ahr => "%ahr",
            Self::Ttbr => "%ttbr",
            Self::Idir => "%idir",
            Self::Dbbr => "%dbbr",
            Self::Pc => "%pc",
        }
    }
}

/// Conditional branch predicate (Class 0 `c0_op1 = 4..=13`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Cond {
    Gt = 4,
    Ge = 5,
    Lt = 6,
    Le = 7,
    Ugt = 8,
    Uge = 9,
    Ult = 10,
    Ule = 11,
    Eq = 12,
    Ne = 13,
}

impl Cond {
    pub fn from_op1(op1: u8) -> Option<Self> {
        match op1 {
            4 => Some(Self::Gt),
            5 => Some(Self::Ge),
            6 => Some(Self::Lt),
            7 => Some(Self::Le),
            8 => Some(Self::Ugt),
            9 => Some(Self::Uge),
            10 => Some(Self::Ult),
            11 => Some(Self::Ule),
            12 => Some(Self::Eq),
            13 => Some(Self::Ne),
            _ => None,
        }
    }

    pub fn suffix(self) -> &'static str {
        match self {
            Self::Gt => "gt",
            Self::Ge => "ge",
            Self::Lt => "lt",
            Self::Le => "le",
            Self::Ugt => "ugt",
            Self::Uge => "uge",
            Self::Ult => "ult",
            Self::Ule => "ule",
            Self::Eq => "eq",
            Self::Ne => "ne",
        }
    }
}

/// Memory access width and signedness.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemSize {
    ByteSigned,
    ByteUnsigned,
    HalfSigned,
    HalfUnsigned,
    Word,
}

impl MemSize {
    pub fn bytes(self) -> u32 {
        match self {
            Self::ByteSigned | Self::ByteUnsigned => 1,
            Self::HalfSigned | Self::HalfUnsigned => 2,
            Self::Word => 4,
        }
    }

    pub fn suffix(self) -> &'static str {
        match self {
            Self::ByteSigned => "b",
            Self::ByteUnsigned => "ub",
            Self::HalfSigned => "h",
            Self::HalfUnsigned => "uh",
            Self::Word => "w",
        }
    }
}

/// Register-register / immediate ALU operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AluOp {
    Add,
    Sub,
    Cmp,
    Mov,
    And,
    Or,
    Xor,
    Not,
}

impl AluOp {
    pub fn mnemonic(self) -> &'static str {
        match self {
            Self::Add => "add",
            Self::Sub => "sub",
            Self::Cmp => "cmp",
            Self::Mov => "ld.w",
            Self::And => "and",
            Self::Or => "or",
            Self::Xor => "xor",
            Self::Not => "not",
        }
    }
}

/// Shift / rotate operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShiftOp {
    Srl,
    Sll,
    Sra,
    Sla,
    Rr,
    Rl,
}

impl ShiftOp {
    pub fn mnemonic(self) -> &'static str {
        match self {
            Self::Srl => "srl",
            Self::Sll => "sll",
            Self::Sra => "sra",
            Self::Sla => "sla",
            Self::Rr => "rr",
            Self::Rl => "rl",
        }
    }
}

/// Bit manipulation operation on `[%rb + ext]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BitOp {
    Btst,
    Bclr,
    Bset,
    Bnot,
}

impl BitOp {
    pub fn mnemonic(self) -> &'static str {
        match self {
            Self::Btst => "btst",
            Self::Bclr => "bclr",
            Self::Bset => "bset",
            Self::Bnot => "bnot",
        }
    }
}

/// Decoded 16-bit S1C33 PE Core instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Insn {
    // Class 0 (1): system, stack, indirect branches
    Nop,
    Slp,
    Halt,
    Pushn(u8),
    Popn(u8),
    Jpr {
        rb: u8,
        delayed: bool,
    },
    Brk,
    Retd,
    Int(u8),
    Reti,
    CallReg {
        rb: u8,
        delayed: bool,
    },
    Ret {
        delayed: bool,
    },
    JpReg {
        rb: u8,
        delayed: bool,
    },

    // Class 0 (2): single push/pop, special push/pop, coproc flags
    Push(u8),
    Pop(u8),
    Pushs(u8),
    Pops(u8),
    LdCf,

    // Class 0 (3): PC-relative branches, call, jp (8-bit signed displacement, EXT-extensible)
    Jr {
        cond: Cond,
        sign8: u8,
        delayed: bool,
    },
    CallRel {
        sign8: u8,
        delayed: bool,
    },
    JpRel {
        sign8: u8,
        delayed: bool,
    },

    // Class 1: [%rb] / [%rb]+ load/store, reg-reg ALU, PE high shifts (16..31)
    LoadRb {
        size: MemSize,
        rd: u8,
        rb: u8,
        post_inc: bool,
    },
    StoreRb {
        size: MemSize,
        rb: u8,
        rs: u8,
        post_inc: bool,
    },
    AluReg {
        op: AluOp,
        rd: u8,
        rs: u8,
    },
    ShiftImmHi {
        op: ShiftOp,
        rd: u8,
        imm5: u8,
    }, // 16..=31

    // Class 2: [%sp + imm6] load/store
    LoadSp {
        size: MemSize,
        rd: u8,
        imm6: u8,
    },
    StoreSp {
        size: MemSize,
        rs: u8,
        imm6: u8,
    },

    // Class 3: immediate ALU / ld.w %rd, sign6
    AluImm {
        op: AluOp,
        rd: u8,
        imm6: u8,
    },

    // Class 4: SP adjust, shifts/rotates, swap
    AddSp(u16), // imm10 (scaled by 4)
    SubSp(u16), // imm10 (scaled by 4)
    ShiftImm {
        op: ShiftOp,
        rd: u8,
        imm4: u8,
    }, // 0..=15 on PE core
    ShiftReg {
        op: ShiftOp,
        rd: u8,
        rs: u8,
    },
    Swap {
        rd: u8,
        rs: u8,
    },
    Swaph {
        rd: u8,
        rs: u8,
    },

    // Class 5: special regs, sign/zero extend, multiply, bit ops, adc/sbc, psrset/psrclr
    LdToSpecial {
        sd: SpecialReg,
        rs: u8,
    },
    LdFromSpecial {
        rd: u8,
        ss: SpecialReg,
    },
    ExtendReg {
        size: MemSize,
        rd: u8,
        rs: u8,
    },
    MltH {
        rd: u8,
        rs: u8,
    },
    MltuH {
        rd: u8,
        rs: u8,
    },
    MltW {
        rd: u8,
        rs: u8,
    },
    MltuW {
        rd: u8,
        rs: u8,
    },
    BitMem {
        op: BitOp,
        rb: u8,
        bit: u8,
    },
    Adc {
        rd: u8,
        rs: u8,
    },
    Sbc {
        rd: u8,
        rs: u8,
    },
    LdCoprocToReg {
        rd: u8,
        imm4: u8,
    },
    LdRegToCoproc {
        imm4: u8,
        rs: u8,
    },
    DoCoproc(u8),
    PsrSet(u8),
    PsrClr(u8),

    // Class 6: EXT 13-bit immediate extension prefix
    Ext(u16),

    // Unknown / undefined 16-bit word
    Undefined(u16),
}

impl Insn {
    /// Decode a 16-bit S1C33 PE Core instruction word.
    pub fn decode(w: u16) -> Self {
        let cls = (w >> 13) & 0x7;
        let rx_lo = (w & 0xF) as u8;
        let rx_hi = ((w >> 4) & 0xF) as u8;
        let op1 = ((w >> 10) & 0x7) as u8;
        let op2 = ((w >> 8) & 0x3) as u8;

        match cls {
            0 => {
                let c0_op1 = ((w >> 9) & 0xF) as u8;
                let delayed = ((w >> 8) & 1) != 0;
                if c0_op1 >= 4 {
                    let sign8 = (w & 0xFF) as u8;
                    return match c0_op1 {
                        4..=13 => Self::Jr {
                            cond: Cond::from_op1(c0_op1).unwrap(),
                            sign8,
                            delayed,
                        },
                        14 => Self::CallRel { sign8, delayed },
                        15 => Self::JpRel { sign8, delayed },
                        _ => unreachable!(),
                    };
                }
                let c0_const = ((w >> 4) & 0x3) as u8;
                if c0_op1 == 0 && c0_const == 1 {
                    let c02_op2 = ((w >> 6) & 0x7) as u8;
                    return match c02_op2 {
                        0 => Self::Push(rx_lo),
                        1 => Self::Pop(rx_lo),
                        2 if rx_lo == 2 || rx_lo == 3 => Self::Pushs(rx_lo),
                        3 if rx_lo == 2 || rx_lo == 3 => Self::Pops(rx_lo),
                        7 if rx_lo == 0 => Self::LdCf,
                        _ => Self::Undefined(w),
                    };
                }
                if c0_const != 0 {
                    return Self::Undefined(w);
                }
                let c01_op2 = ((w >> 6) & 0x3) as u8;
                match (c0_op1, delayed, c01_op2) {
                    (0, false, 0) if rx_lo == 0 => Self::Nop,
                    (0, false, 1) if rx_lo == 0 => Self::Slp,
                    (0, false, 2) if rx_lo == 0 => Self::Halt,
                    (1, false, 0) => Self::Pushn(rx_lo),
                    (1, false, 1) => Self::Popn(rx_lo),
                    (1, d, 3) => Self::Jpr {
                        rb: rx_lo,
                        delayed: d,
                    },
                    (2, false, 0) if rx_lo == 0 => Self::Brk,
                    (2, false, 1) if rx_lo == 0 => Self::Retd,
                    (2, false, 2) if (rx_lo & 0xC) == 0 => Self::Int(rx_lo & 3),
                    (2, false, 3) if rx_lo == 0 => Self::Reti,
                    (3, d, 0) => Self::CallReg {
                        rb: rx_lo,
                        delayed: d,
                    },
                    (3, d, 1) if rx_lo == 0 => Self::Ret { delayed: d },
                    (3, d, 2) => Self::JpReg {
                        rb: rx_lo,
                        delayed: d,
                    },
                    _ => Self::Undefined(w),
                }
            }
            1 => match op2 {
                0 | 1 => {
                    let post_inc = op2 == 1;
                    match op1 {
                        0 => Self::LoadRb {
                            size: MemSize::ByteSigned,
                            rd: rx_lo,
                            rb: rx_hi,
                            post_inc,
                        },
                        1 => Self::LoadRb {
                            size: MemSize::ByteUnsigned,
                            rd: rx_lo,
                            rb: rx_hi,
                            post_inc,
                        },
                        2 => Self::LoadRb {
                            size: MemSize::HalfSigned,
                            rd: rx_lo,
                            rb: rx_hi,
                            post_inc,
                        },
                        3 => Self::LoadRb {
                            size: MemSize::HalfUnsigned,
                            rd: rx_lo,
                            rb: rx_hi,
                            post_inc,
                        },
                        4 => Self::LoadRb {
                            size: MemSize::Word,
                            rd: rx_lo,
                            rb: rx_hi,
                            post_inc,
                        },
                        5 => Self::StoreRb {
                            size: MemSize::ByteSigned,
                            rb: rx_hi,
                            rs: rx_lo,
                            post_inc,
                        },
                        6 => Self::StoreRb {
                            size: MemSize::HalfSigned,
                            rb: rx_hi,
                            rs: rx_lo,
                            post_inc,
                        },
                        7 => Self::StoreRb {
                            size: MemSize::Word,
                            rb: rx_hi,
                            rs: rx_lo,
                            post_inc,
                        },
                        _ => unreachable!(),
                    }
                }
                2 => {
                    let op = match op1 {
                        0 => AluOp::Add,
                        1 => AluOp::Sub,
                        2 => AluOp::Cmp,
                        3 => AluOp::Mov,
                        4 => AluOp::And,
                        5 => AluOp::Or,
                        6 => AluOp::Xor,
                        7 => AluOp::Not,
                        _ => unreachable!(),
                    };
                    Self::AluReg {
                        op,
                        rd: rx_lo,
                        rs: rx_hi,
                    }
                }
                3 => {
                    let imm5 = rx_hi + 16;
                    match op1 {
                        0 => Self::ShiftImmHi {
                            op: ShiftOp::Srl,
                            rd: rx_lo,
                            imm5,
                        },
                        1 => Self::ShiftImmHi {
                            op: ShiftOp::Sll,
                            rd: rx_lo,
                            imm5,
                        },
                        2 => Self::ShiftImmHi {
                            op: ShiftOp::Sra,
                            rd: rx_lo,
                            imm5,
                        },
                        3 => Self::ShiftImmHi {
                            op: ShiftOp::Sla,
                            rd: rx_lo,
                            imm5,
                        },
                        4 => Self::ShiftImmHi {
                            op: ShiftOp::Rr,
                            rd: rx_lo,
                            imm5,
                        },
                        5 => Self::ShiftImmHi {
                            op: ShiftOp::Rl,
                            rd: rx_lo,
                            imm5,
                        },
                        _ => Self::Undefined(w),
                    }
                }
                _ => unreachable!(),
            },
            2 => {
                let imm6 = ((w >> 4) & 0x3F) as u8;
                match op1 {
                    0 => Self::LoadSp {
                        size: MemSize::ByteSigned,
                        rd: rx_lo,
                        imm6,
                    },
                    1 => Self::LoadSp {
                        size: MemSize::ByteUnsigned,
                        rd: rx_lo,
                        imm6,
                    },
                    2 => Self::LoadSp {
                        size: MemSize::HalfSigned,
                        rd: rx_lo,
                        imm6,
                    },
                    3 => Self::LoadSp {
                        size: MemSize::HalfUnsigned,
                        rd: rx_lo,
                        imm6,
                    },
                    4 => Self::LoadSp {
                        size: MemSize::Word,
                        rd: rx_lo,
                        imm6,
                    },
                    5 => Self::StoreSp {
                        size: MemSize::ByteSigned,
                        rs: rx_lo,
                        imm6,
                    },
                    6 => Self::StoreSp {
                        size: MemSize::HalfSigned,
                        rs: rx_lo,
                        imm6,
                    },
                    7 => Self::StoreSp {
                        size: MemSize::Word,
                        rs: rx_lo,
                        imm6,
                    },
                    _ => unreachable!(),
                }
            }
            3 => {
                let imm6 = ((w >> 4) & 0x3F) as u8;
                let op = match op1 {
                    0 => AluOp::Add,
                    1 => AluOp::Sub,
                    2 => AluOp::Cmp,
                    3 => AluOp::Mov,
                    4 => AluOp::And,
                    5 => AluOp::Or,
                    6 => AluOp::Xor,
                    7 => AluOp::Not,
                    _ => unreachable!(),
                };
                Self::AluImm { op, rd: rx_lo, imm6 }
            }
            4 => match op1 {
                0 => Self::AddSp(w & 0x3FF),
                1 => Self::SubSp(w & 0x3FF),
                2..=7 => {
                    let sop = match op1 {
                        2 => ShiftOp::Srl,
                        3 => ShiftOp::Sll,
                        4 => ShiftOp::Sra,
                        5 => ShiftOp::Sla,
                        6 => ShiftOp::Rr,
                        7 => ShiftOp::Rl,
                        _ => unreachable!(),
                    };
                    match op2 {
                        0 => Self::ShiftImm {
                            op: sop,
                            rd: rx_lo,
                            imm4: rx_hi,
                        },
                        1 => Self::ShiftReg {
                            op: sop,
                            rd: rx_lo,
                            rs: rx_hi,
                        },
                        2 if op1 == 4 => Self::Swap { rd: rx_lo, rs: rx_hi },
                        2 if op1 == 6 => Self::Swaph { rd: rx_lo, rs: rx_hi },
                        _ => Self::Undefined(w),
                    }
                }
                _ => unreachable!(),
            },
            5 => match (op1, op2) {
                (0, 0) => match SpecialReg::from_u8(rx_lo) {
                    Some(sd) => Self::LdToSpecial { sd, rs: rx_hi },
                    None => Self::Undefined(w),
                },
                (1, 0) => match SpecialReg::from_u8(rx_hi) {
                    Some(ss) => Self::LdFromSpecial { rd: rx_lo, ss },
                    None => Self::Undefined(w),
                },
                (2, 0) if (rx_lo & 8) == 0 => Self::BitMem {
                    op: BitOp::Btst,
                    rb: rx_hi,
                    bit: rx_lo & 7,
                },
                (3, 0) if (rx_lo & 8) == 0 => Self::BitMem {
                    op: BitOp::Bclr,
                    rb: rx_hi,
                    bit: rx_lo & 7,
                },
                (4, 0) if (rx_lo & 8) == 0 => Self::BitMem {
                    op: BitOp::Bset,
                    rb: rx_hi,
                    bit: rx_lo & 7,
                },
                (5, 0) if (rx_lo & 8) == 0 => Self::BitMem {
                    op: BitOp::Bnot,
                    rb: rx_hi,
                    bit: rx_lo & 7,
                },
                (6, 0) => Self::Adc { rd: rx_lo, rs: rx_hi },
                (7, 0) => Self::Sbc { rd: rx_lo, rs: rx_hi },

                (0, 1) => Self::ExtendReg {
                    size: MemSize::ByteSigned,
                    rd: rx_lo,
                    rs: rx_hi,
                },
                (1, 1) => Self::ExtendReg {
                    size: MemSize::ByteUnsigned,
                    rd: rx_lo,
                    rs: rx_hi,
                },
                (2, 1) => Self::ExtendReg {
                    size: MemSize::HalfSigned,
                    rd: rx_lo,
                    rs: rx_hi,
                },
                (3, 1) => Self::ExtendReg {
                    size: MemSize::HalfUnsigned,
                    rd: rx_lo,
                    rs: rx_hi,
                },
                (4, 1) => Self::LdCoprocToReg {
                    rd: rx_lo,
                    imm4: rx_hi,
                },
                (5, 1) => Self::LdRegToCoproc {
                    imm4: rx_hi,
                    rs: rx_lo,
                },

                (0, 2) => Self::MltH { rd: rx_lo, rs: rx_hi },
                (1, 2) => Self::MltuH { rd: rx_lo, rs: rx_hi },
                (2, 2) => Self::MltW { rd: rx_lo, rs: rx_hi },
                (3, 2) => Self::MltuW { rd: rx_lo, rs: rx_hi },

                (7, 3) => {
                    let op3 = ((w >> 6) & 0x3) as u8;
                    match op3 {
                        0 => Self::DoCoproc((w & 0x3F) as u8),
                        1 if (w & 0x20) == 0 => Self::PsrSet((w & 0x1F) as u8),
                        2 if (w & 0x20) == 0 => Self::PsrClr((w & 0x1F) as u8),
                        _ => Self::Undefined(w),
                    }
                }
                _ => Self::Undefined(w),
            },
            6 => Self::Ext(w & 0x1FFF),
            _ => Self::Undefined(w),
        }
    }

    /// Encode this instruction back into a 16-bit S1C33 PE Core word.
    pub fn encode(self) -> u16 {
        match self {
            Self::Nop => 0x0000,
            Self::Slp => 0x0040,
            Self::Halt => 0x0080,
            Self::Pushn(rd) => 0x0200 | u16::from(rd & 0xF),
            Self::Popn(rd) => 0x0240 | u16::from(rd & 0xF),
            Self::Jpr { rb, delayed } => 0x02C0 | (u16::from(delayed) << 8) | u16::from(rb & 0xF),
            Self::Brk => 0x0400,
            Self::Retd => 0x0440,
            Self::Int(imm2) => 0x0480 | u16::from(imm2 & 3),
            Self::Reti => 0x04C0,
            Self::CallReg { rb, delayed } => 0x0600 | (u16::from(delayed) << 8) | u16::from(rb & 0xF),
            Self::Ret { delayed } => 0x0640 | (u16::from(delayed) << 8),
            Self::JpReg { rb, delayed } => 0x0680 | (u16::from(delayed) << 8) | u16::from(rb & 0xF),

            Self::Push(r) => 0x0010 | u16::from(r & 0xF),
            Self::Pop(r) => 0x0050 | u16::from(r & 0xF),
            Self::Pushs(sx) => 0x0090 | u16::from(sx & 0xF),
            Self::Pops(sx) => 0x00D0 | u16::from(sx & 0xF),
            Self::LdCf => 0x01D0,

            Self::Jr { cond, sign8, delayed } => {
                (u16::from(cond as u8) << 9) | (u16::from(delayed) << 8) | u16::from(sign8)
            }
            Self::CallRel { sign8, delayed } => (14 << 9) | (u16::from(delayed) << 8) | u16::from(sign8),
            Self::JpRel { sign8, delayed } => (15 << 9) | (u16::from(delayed) << 8) | u16::from(sign8),

            Self::LoadRb {
                size,
                rd,
                rb,
                post_inc,
            } => {
                let op1: u16 = match size {
                    MemSize::ByteSigned => 0,
                    MemSize::ByteUnsigned => 1,
                    MemSize::HalfSigned => 2,
                    MemSize::HalfUnsigned => 3,
                    MemSize::Word => 4,
                };
                (1 << 13)
                    | (op1 << 10)
                    | (u16::from(post_inc) << 8)
                    | (u16::from(rb & 0xF) << 4)
                    | u16::from(rd & 0xF)
            }
            Self::StoreRb {
                size,
                rb,
                rs,
                post_inc,
            } => {
                let op1: u16 = match size {
                    MemSize::ByteSigned | MemSize::ByteUnsigned => 5,
                    MemSize::HalfSigned | MemSize::HalfUnsigned => 6,
                    MemSize::Word => 7,
                };
                (1 << 13)
                    | (op1 << 10)
                    | (u16::from(post_inc) << 8)
                    | (u16::from(rb & 0xF) << 4)
                    | u16::from(rs & 0xF)
            }
            Self::AluReg { op, rd, rs } => {
                let op1: u16 = match op {
                    AluOp::Add => 0,
                    AluOp::Sub => 1,
                    AluOp::Cmp => 2,
                    AluOp::Mov => 3,
                    AluOp::And => 4,
                    AluOp::Or => 5,
                    AluOp::Xor => 6,
                    AluOp::Not => 7,
                };
                (1 << 13) | (op1 << 10) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::ShiftImmHi { op, rd, imm5 } => {
                let op1: u16 = match op {
                    ShiftOp::Srl => 0,
                    ShiftOp::Sll => 1,
                    ShiftOp::Sra => 2,
                    ShiftOp::Sla => 3,
                    ShiftOp::Rr => 4,
                    ShiftOp::Rl => 5,
                };
                (1 << 13)
                    | (op1 << 10)
                    | (3 << 8)
                    | (u16::from(imm5.saturating_sub(16) & 0xF) << 4)
                    | u16::from(rd & 0xF)
            }

            Self::LoadSp { size, rd, imm6 } => {
                let op1: u16 = match size {
                    MemSize::ByteSigned => 0,
                    MemSize::ByteUnsigned => 1,
                    MemSize::HalfSigned => 2,
                    MemSize::HalfUnsigned => 3,
                    MemSize::Word => 4,
                };
                (2 << 13) | (op1 << 10) | (u16::from(imm6 & 0x3F) << 4) | u16::from(rd & 0xF)
            }
            Self::StoreSp { size, rs, imm6 } => {
                let op1: u16 = match size {
                    MemSize::ByteSigned | MemSize::ByteUnsigned => 5,
                    MemSize::HalfSigned | MemSize::HalfUnsigned => 6,
                    MemSize::Word => 7,
                };
                (2 << 13) | (op1 << 10) | (u16::from(imm6 & 0x3F) << 4) | u16::from(rs & 0xF)
            }

            Self::AluImm { op, rd, imm6 } => {
                let op1: u16 = match op {
                    AluOp::Add => 0,
                    AluOp::Sub => 1,
                    AluOp::Cmp => 2,
                    AluOp::Mov => 3,
                    AluOp::And => 4,
                    AluOp::Or => 5,
                    AluOp::Xor => 6,
                    AluOp::Not => 7,
                };
                (3 << 13) | (op1 << 10) | (u16::from(imm6 & 0x3F) << 4) | u16::from(rd & 0xF)
            }

            Self::AddSp(imm10) => (4 << 13) | (imm10 & 0x3FF),
            Self::SubSp(imm10) => (4 << 13) | (1 << 10) | (imm10 & 0x3FF),
            Self::ShiftImm { op, rd, imm4 } => {
                let op1: u16 = match op {
                    ShiftOp::Srl => 2,
                    ShiftOp::Sll => 3,
                    ShiftOp::Sra => 4,
                    ShiftOp::Sla => 5,
                    ShiftOp::Rr => 6,
                    ShiftOp::Rl => 7,
                };
                (4 << 13) | (op1 << 10) | (u16::from(imm4 & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::ShiftReg { op, rd, rs } => {
                let op1: u16 = match op {
                    ShiftOp::Srl => 2,
                    ShiftOp::Sll => 3,
                    ShiftOp::Sra => 4,
                    ShiftOp::Sla => 5,
                    ShiftOp::Rr => 6,
                    ShiftOp::Rl => 7,
                };
                (4 << 13) | (op1 << 10) | (1 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::Swap { rd, rs } => {
                (4 << 13) | (4 << 10) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::Swaph { rd, rs } => {
                (4 << 13) | (6 << 10) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }

            Self::LdToSpecial { sd, rs } => (5 << 13) | (u16::from(rs & 0xF) << 4) | u16::from(sd as u8),
            Self::LdFromSpecial { rd, ss } => {
                (5 << 13) | (1 << 10) | (u16::from(ss as u8) << 4) | u16::from(rd & 0xF)
            }
            Self::ExtendReg { size, rd, rs } => {
                let op1: u16 = match size {
                    MemSize::ByteSigned => 0,
                    MemSize::ByteUnsigned => 1,
                    MemSize::HalfSigned => 2,
                    MemSize::HalfUnsigned => 3,
                    MemSize::Word => unreachable!(),
                };
                (5 << 13) | (op1 << 10) | (1 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::MltH { rd, rs } => (5 << 13) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF),
            Self::MltuH { rd, rs } => {
                (5 << 13) | (1 << 10) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::MltW { rd, rs } => {
                (5 << 13) | (2 << 10) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::MltuW { rd, rs } => {
                (5 << 13) | (3 << 10) | (2 << 8) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::BitMem { op, rb, bit } => {
                let op1: u16 = match op {
                    BitOp::Btst => 2,
                    BitOp::Bclr => 3,
                    BitOp::Bset => 4,
                    BitOp::Bnot => 5,
                };
                (5 << 13) | (op1 << 10) | (u16::from(rb & 0xF) << 4) | u16::from(bit & 7)
            }
            Self::Adc { rd, rs } => (5 << 13) | (6 << 10) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF),
            Self::Sbc { rd, rs } => (5 << 13) | (7 << 10) | (u16::from(rs & 0xF) << 4) | u16::from(rd & 0xF),
            Self::LdCoprocToReg { rd, imm4 } => {
                (5 << 13) | (4 << 10) | (1 << 8) | (u16::from(imm4 & 0xF) << 4) | u16::from(rd & 0xF)
            }
            Self::LdRegToCoproc { imm4, rs } => {
                (5 << 13) | (5 << 10) | (1 << 8) | (u16::from(imm4 & 0xF) << 4) | u16::from(rs & 0xF)
            }
            Self::DoCoproc(imm6) => (5 << 13) | (7 << 10) | (3 << 8) | u16::from(imm6 & 0x3F),
            Self::PsrSet(imm5) => (5 << 13) | (7 << 10) | (3 << 8) | (1 << 6) | u16::from(imm5 & 0x1F),
            Self::PsrClr(imm5) => (5 << 13) | (7 << 10) | (3 << 8) | (2 << 6) | u16::from(imm5 & 0x1F),
            Self::Ext(imm13) => (6 << 13) | (imm13 & 0x1FFF),
            Self::Undefined(w) => w,
        }
    }

    /// Approximate S1C33 PE Core base cycle count (zero-wait memory) for timing invariants.
    pub fn base_cycles(self) -> u64 {
        match self {
            Self::Pushn(rd) | Self::Popn(rd) => u64::from(rd) + 2,
            Self::CallReg { delayed, .. } | Self::CallRel { delayed, .. } => {
                if delayed {
                    2
                } else {
                    3
                }
            }
            Self::Ret { delayed } => {
                if delayed {
                    2
                } else {
                    3
                }
            }
            Self::Reti => 4,
            Self::JpReg { delayed, .. } | Self::JpRel { delayed, .. } | Self::Jpr { delayed, .. } => {
                if delayed {
                    1
                } else {
                    2
                }
            }
            Self::Jr { .. } => 1, // +1 when taken & non-delayed (added in Cpu::step)
            Self::MltH { .. } | Self::MltuH { .. } => 2,
            Self::MltW { .. } | Self::MltuW { .. } => 5,
            Self::BitMem { op: BitOp::Btst, .. } => 2,
            Self::BitMem { .. } => 3,
            Self::LoadRb { .. } | Self::StoreRb { .. } | Self::LoadSp { .. } | Self::StoreSp { .. } => 2,
            _ => 1,
        }
    }
}

impl fmt::Display for Insn {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Nop => write!(f, "nop"),
            Self::Slp => write!(f, "slp"),
            Self::Halt => write!(f, "halt"),
            Self::Pushn(r) => write!(f, "pushn %r{r}"),
            Self::Popn(r) => write!(f, "popn %r{r}"),
            Self::Jpr { rb, delayed } => write!(f, "jpr{} %r{rb}", if delayed { ".d" } else { "" }),
            Self::Brk => write!(f, "brk"),
            Self::Retd => write!(f, "retd"),
            Self::Int(v) => write!(f, "int {v}"),
            Self::Reti => write!(f, "reti"),
            Self::CallReg { rb, delayed } => write!(f, "call{} %r{rb}", if delayed { ".d" } else { "" }),
            Self::Ret { delayed } => write!(f, "ret{}", if delayed { ".d" } else { "" }),
            Self::JpReg { rb, delayed } => write!(f, "jp{} %r{rb}", if delayed { ".d" } else { "" }),
            Self::Push(r) => write!(f, "push %r{r}"),
            Self::Pop(r) => write!(f, "pop %r{r}"),
            Self::Pushs(sx) => write!(f, "pushs {}", if sx == 2 { "%alr" } else { "%ahr" }),
            Self::Pops(sx) => write!(f, "pops {}", if sx == 2 { "%alr" } else { "%ahr" }),
            Self::LdCf => write!(f, "ld.cf"),
            Self::Jr { cond, sign8, delayed } => {
                write!(
                    f,
                    "jr{}{} {}",
                    cond.suffix(),
                    if delayed { ".d" } else { "" },
                    sign8 as i8
                )
            }
            Self::CallRel { sign8, delayed } => {
                write!(f, "call{} {}", if delayed { ".d" } else { "" }, sign8 as i8)
            }
            Self::JpRel { sign8, delayed } => {
                write!(f, "jp{} {}", if delayed { ".d" } else { "" }, sign8 as i8)
            }
            Self::LoadRb {
                size,
                rd,
                rb,
                post_inc,
            } => {
                write!(
                    f,
                    "ld.{} %r{rd}, [%r{rb}]{}",
                    size.suffix(),
                    if post_inc { "+" } else { "" }
                )
            }
            Self::StoreRb {
                size,
                rb,
                rs,
                post_inc,
            } => {
                write!(
                    f,
                    "ld.{} [%r{rb}]{}, %r{rs}",
                    size.suffix(),
                    if post_inc { "+" } else { "" }
                )
            }
            Self::AluReg { op, rd, rs } => write!(f, "{} %r{rd}, %r{rs}", op.mnemonic()),
            Self::ShiftImmHi { op, rd, imm5 } => write!(f, "{} %r{rd}, {imm5}", op.mnemonic()),
            Self::LoadSp { size, rd, imm6 } => write!(
                f,
                "ld.{} %r{rd}, [%sp+0x{:x}]",
                size.suffix(),
                u32::from(imm6) * size.bytes()
            ),
            Self::StoreSp { size, rs, imm6 } => write!(
                f,
                "ld.{} [%sp+0x{:x}], %r{rs}",
                size.suffix(),
                u32::from(imm6) * size.bytes()
            ),
            Self::AluImm { op, rd, imm6 } => write!(f, "{} %r{rd}, 0x{imm6:x}", op.mnemonic()),
            Self::AddSp(imm10) => write!(f, "add %sp, 0x{:x}", u32::from(imm10) * 4),
            Self::SubSp(imm10) => write!(f, "sub %sp, 0x{:x}", u32::from(imm10) * 4),
            Self::ShiftImm { op, rd, imm4 } => write!(f, "{} %r{rd}, {imm4}", op.mnemonic()),
            Self::ShiftReg { op, rd, rs } => write!(f, "{} %r{rd}, %r{rs}", op.mnemonic()),
            Self::Swap { rd, rs } => write!(f, "swap %r{rd}, %r{rs}"),
            Self::Swaph { rd, rs } => write!(f, "swaph %r{rd}, %r{rs}"),
            Self::LdToSpecial { sd, rs } => write!(f, "ld.w {}, %r{rs}", sd.name()),
            Self::LdFromSpecial { rd, ss } => write!(f, "ld.w %r{rd}, {}", ss.name()),
            Self::ExtendReg { size, rd, rs } => write!(f, "ld.{} %r{rd}, %r{rs}", size.suffix()),
            Self::MltH { rd, rs } => write!(f, "mlt.h %r{rd}, %r{rs}"),
            Self::MltuH { rd, rs } => write!(f, "mltu.h %r{rd}, %r{rs}"),
            Self::MltW { rd, rs } => write!(f, "mlt.w %r{rd}, %r{rs}"),
            Self::MltuW { rd, rs } => write!(f, "mltu.w %r{rd}, %r{rs}"),
            Self::BitMem { op, rb, bit } => write!(f, "{} [%r{rb}], {bit}", op.mnemonic()),
            Self::Adc { rd, rs } => write!(f, "adc %r{rd}, %r{rs}"),
            Self::Sbc { rd, rs } => write!(f, "sbc %r{rd}, %r{rs}"),
            Self::LdCoprocToReg { rd, imm4 } => write!(f, "ld.c %r{rd}, {imm4}"),
            Self::LdRegToCoproc { imm4, rs } => write!(f, "ld.c {imm4}, %r{rs}"),
            Self::DoCoproc(v) => write!(f, "do.c {v}"),
            Self::PsrSet(v) => write!(f, "psrset {v}"),
            Self::PsrClr(v) => write!(f, "psrclr {v}"),
            Self::Ext(v) => write!(f, "ext 0x{v:04x}"),
            Self::Undefined(w) => write!(f, ".half 0x{w:04x}"),
        }
    }
}
