//! S1C33 PE Core typed assembler DSL, multi-section relaxing linker, and
//! `EDLA` firmware image packer.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::atomic::{AtomicU32, Ordering};

use crate::isa::{AluOp, BitOp, Cond, Insn, MemSize, ShiftOp, SpecialReg};

/// A general-purpose Seiko Epson S1C33 register (`%r0..%r15`).
///
/// Using a distinct newtype prevents accidentally swapping a register operand
/// with a displacement, bit index, or immediate constant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Reg(u8);

impl Reg {
    /// Construct a register from its 4-bit architectural index (`0..16`).
    pub const fn new(index: u8) -> Self {
        assert!(index < 16, "S1C33 register index must be in 0..16");
        Self(index)
    }

    /// 4-bit architectural register index (`0..16`).
    pub const fn index(self) -> u8 {
        self.0
    }
}

/// S1C33 general-purpose register constants (`%r0..%r15`) for readable Rust DSL firmware code.
pub mod reg {
    use super::Reg;

    pub const R0: Reg = Reg::new(0);
    pub const R1: Reg = Reg::new(1);
    pub const R2: Reg = Reg::new(2);
    pub const R3: Reg = Reg::new(3);
    pub const R4: Reg = Reg::new(4);
    pub const R5: Reg = Reg::new(5);
    pub const R6: Reg = Reg::new(6);
    pub const R7: Reg = Reg::new(7);
    pub const R8: Reg = Reg::new(8);
    pub const R9: Reg = Reg::new(9);
    pub const R10: Reg = Reg::new(10);
    pub const R11: Reg = Reg::new(11);
    pub const R12: Reg = Reg::new(12);
    pub const R13: Reg = Reg::new(13);
    pub const R14: Reg = Reg::new(14);
    pub const R15: Reg = Reg::new(15);
}

/// Opaque compile-time-checked handle for a function-local label allocated by [`Section::local`].
///
/// Unlike raw string labels, local labels cannot collide across functions and
/// cannot be misspelled at use sites.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Label(u32);

impl Label {
    fn symbol_name(self) -> String {
        format!("__local_{}", self.0)
    }
}

/// Compile-time-checked global symbol name for cross-function/cross-section references.
///
/// Prefer the narrower [`FnSym`], [`DataSym`], and [`CaseSym`] types in firmware
/// symbol tables so function calls, jump tables, and data loads are type-checked
/// at Rust compile time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GlobalSym(&'static str);

impl GlobalSym {
    /// Construct a named global symbol constant.
    pub const fn new(name: &'static str) -> Self {
        Self(name)
    }

    /// Underlying linker symbol name.
    pub const fn as_str(self) -> &'static str {
        self.0
    }
}

/// Compile-time-checked symbol for a callable function, ISR entry, or boot vector.
///
/// Accepted by `call*`, `jp*`/`br*`, `ld_sym*`, `JumpTable`, `label`, and `sym_addr32`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FnSym(&'static str);

impl FnSym {
    /// Construct a named function symbol constant.
    pub const fn new(name: &'static str) -> Self {
        Self(name)
    }

    /// Underlying linker symbol name.
    pub const fn as_str(self) -> &'static str {
        self.0
    }
}

/// Compile-time-checked symbol for a `.rodata` constant, descriptor, or lookup/jump table.
///
/// Accepted by `ld_sym*`, `label`, and `sym_addr32`, and rejected by `call*`, `br*`, `jp*`, and `JumpTable`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DataSym(&'static str);

impl DataSym {
    /// Construct a named data symbol constant.
    pub const fn new(name: &'static str) -> Self {
        Self(name)
    }

    /// Underlying linker symbol name.
    pub const fn as_str(self) -> &'static str {
        self.0
    }
}

/// Compile-time-checked symbol for an intra-function switch / jump-table target label.
///
/// Accepted by `br*`, `jp*`, `JumpTable`, and `label`, and rejected by `call*` and `ld_sym*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CaseSym(&'static str);

impl CaseSym {
    /// Construct a named switch/jump-table target symbol constant.
    pub const fn new(name: &'static str) -> Self {
        Self(name)
    }

    /// Underlying linker symbol name.
    pub const fn as_str(self) -> &'static str {
        self.0
    }
}

/// A symbol reference accepted by low-level linker emitters.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sym(String);

impl Sym {
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl From<GlobalSym> for Sym {
    fn from(s: GlobalSym) -> Self {
        Self(s.0.to_string())
    }
}

impl From<FnSym> for Sym {
    fn from(s: FnSym) -> Self {
        Self(s.0.to_string())
    }
}

impl From<DataSym> for Sym {
    fn from(s: DataSym) -> Self {
        Self(s.0.to_string())
    }
}

impl From<CaseSym> for Sym {
    fn from(s: CaseSym) -> Self {
        Self(s.0.to_string())
    }
}

impl From<&str> for Sym {
    fn from(s: &str) -> Self {
        Self(s.to_string())
    }
}

impl From<String> for Sym {
    fn from(s: String) -> Self {
        Self(s)
    }
}

impl From<Label> for Sym {
    fn from(label: Label) -> Self {
        Self(label.symbol_name())
    }
}

/// Marker trait for symbols valid as targets of `call*` instructions (excludes [`DataSym`], [`CaseSym`], [`Label`]).
pub trait CallTarget {
    fn into_sym(self) -> Sym;
}

impl CallTarget for FnSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl CallTarget for GlobalSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl CallTarget for &str {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl CallTarget for String {
    fn into_sym(self) -> Sym {
        self.into()
    }
}

/// Marker trait for symbols valid as targets of `br*` and `jp*` instructions (excludes [`DataSym`]).
pub trait BranchTarget {
    fn into_sym(self) -> Sym;
}

impl BranchTarget for Label {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl BranchTarget for CaseSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl BranchTarget for FnSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl BranchTarget for GlobalSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl BranchTarget for &str {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl BranchTarget for String {
    fn into_sym(self) -> Sym {
        self.into()
    }
}

/// Marker trait for symbols whose address can be materialized via `ld_sym*` (excludes [`CaseSym`], [`Label`]).
pub trait AddrSym {
    fn into_sym(self) -> Sym;
}

impl AddrSym for DataSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl AddrSym for FnSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl AddrSym for GlobalSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl AddrSym for &str {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl AddrSym for String {
    fn into_sym(self) -> Sym {
        self.into()
    }
}

/// Marker trait for symbols valid as entries of a [`JumpTable`] (excludes [`DataSym`]).
pub trait JumpTableTarget {
    fn into_sym(self) -> Sym;
}

impl JumpTableTarget for CaseSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl JumpTableTarget for FnSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl JumpTableTarget for Label {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl JumpTableTarget for GlobalSym {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl JumpTableTarget for &str {
    fn into_sym(self) -> Sym {
        self.into()
    }
}
impl JumpTableTarget for String {
    fn into_sym(self) -> Sym {
        self.into()
    }
}

// ============================================================================
// Typed MMIO/IRAM/SDRAM addresses, struct field displacements, and bitflags
// ============================================================================

/// Trait implemented by typed fixed-address descriptors ([`Addr8`], [`Addr16`], [`Addr32`], [`AddrBuf`]).
pub trait RegAddr: Copy {
    /// Raw 32-bit S1C33 physical address.
    fn addr(self) -> u32;
}

/// Fixed 32-bit address of an 8-bit MMIO register or IRAM/SDRAM byte global.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Addr8(pub u32);

impl Addr8 {
    pub const fn new(addr: u32) -> Self {
        Self(addr)
    }

    pub const fn addr(self) -> u32 {
        self.0
    }

    /// Construct a compile-time-validated bit flag (`0..8`) within this 8-bit register/global.
    pub const fn bit(self, bit: u8) -> BitAddr {
        BitAddr::new(self, bit)
    }

    /// Byte-offset address relative to this 8-bit address.
    pub const fn offset(self, delta: u32) -> Self {
        Self(self.0 + delta)
    }

    /// Compute the typed 8-bit displacement from `base` (panics if `self < base`).
    pub fn from_base(self, base: impl RegAddr) -> Field8 {
        let base_addr = base.addr();
        let disp = self.0.checked_sub(base_addr).unwrap_or_else(|| {
            panic!(
                "Addr8(0x{:08X}) is below base address 0x{:08X}",
                self.0, base_addr
            )
        });
        Field8(disp)
    }
}

impl RegAddr for Addr8 {
    fn addr(self) -> u32 {
        self.0
    }
}

/// Fixed 32-bit address of a 16-bit MMIO register or IRAM/SDRAM halfword global.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Addr16(pub u32);

impl Addr16 {
    pub const fn new(addr: u32) -> Self {
        Self(addr)
    }

    pub const fn addr(self) -> u32 {
        self.0
    }

    /// Low byte (`+0`) of this little-endian 16-bit register/global.
    pub const fn lo_byte(self) -> Addr8 {
        Addr8(self.0)
    }

    /// High byte (`+1`) of this little-endian 16-bit register/global.
    pub const fn hi_byte(self) -> Addr8 {
        Addr8(self.0 + 1)
    }

    /// Byte-offset address relative to this 16-bit address (e.g. consecutive `u16` slots).
    pub const fn offset(self, delta: u32) -> Self {
        Self(self.0 + delta)
    }

    /// Compute the typed 16-bit displacement from `base` (panics if `self < base`).
    pub fn from_base(self, base: impl RegAddr) -> Field16 {
        let base_addr = base.addr();
        let disp = self.0.checked_sub(base_addr).unwrap_or_else(|| {
            panic!(
                "Addr16(0x{:08X}) is below base address 0x{:08X}",
                self.0, base_addr
            )
        });
        Field16(disp)
    }
}

impl RegAddr for Addr16 {
    fn addr(self) -> u32 {
        self.0
    }
}

/// Fixed 32-bit address of a 32-bit MMIO register or IRAM/SDRAM word global.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Addr32(pub u32);

impl Addr32 {
    pub const fn new(addr: u32) -> Self {
        Self(addr)
    }

    pub const fn addr(self) -> u32 {
        self.0
    }

    /// Low byte (`+0`) of this little-endian 32-bit register/global.
    pub const fn lo_byte(self) -> Addr8 {
        Addr8(self.0)
    }

    /// Low halfword (`+0`) of this little-endian 32-bit register/global.
    pub const fn lo_half(self) -> Addr16 {
        Addr16(self.0)
    }

    /// Byte-offset address relative to this 32-bit address (e.g. consecutive `u32` slots).
    pub const fn offset(self, delta: u32) -> Self {
        Self(self.0 + delta)
    }

    /// Compute the typed 32-bit displacement from `base` (panics if `self < base`).
    pub fn from_base(self, base: impl RegAddr) -> Field32 {
        let base_addr = base.addr();
        let disp = self.0.checked_sub(base_addr).unwrap_or_else(|| {
            panic!(
                "Addr32(0x{:08X}) is below base address 0x{:08X}",
                self.0, base_addr
            )
        });
        Field32(disp)
    }
}

impl RegAddr for Addr32 {
    fn addr(self) -> u32 {
        self.0
    }
}

/// Fixed 32-bit base address of a multi-byte buffer, struct, or peripheral block.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AddrBuf(pub u32);

impl AddrBuf {
    pub const fn new(addr: u32) -> Self {
        Self(addr)
    }

    pub const fn addr(self) -> u32 {
        self.0
    }

    /// Typed 8-bit element at byte offset `off` from this buffer/struct base.
    pub const fn byte_at(self, off: u32) -> Addr8 {
        Addr8(self.0 + off)
    }

    /// Typed 16-bit element at byte offset `off` from this buffer/struct base.
    pub const fn half_at(self, off: u32) -> Addr16 {
        Addr16(self.0 + off)
    }

    /// Typed 32-bit element at byte offset `off` from this buffer/struct base.
    pub const fn word_at(self, off: u32) -> Addr32 {
        Addr32(self.0 + off)
    }

    /// Byte displacement from `base` (panics if `self < base`).
    pub fn offset_from(self, base: impl RegAddr) -> u32 {
        let base_addr = base.addr();
        self.0.checked_sub(base_addr).unwrap_or_else(|| {
            panic!(
                "AddrBuf(0x{:08X}) is below base address 0x{:08X}",
                self.0, base_addr
            )
        })
    }
}

impl RegAddr for AddrBuf {
    fn addr(self) -> u32 {
        self.0
    }
}

/// Byte displacement of an 8-bit register or struct field from a base pointer register.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Field8(pub u32);

impl Field8 {
    pub const fn new(disp: u32) -> Self {
        Self(disp)
    }

    pub const fn disp(self) -> u32 {
        self.0
    }

    /// Construct a compile-time-validated bit flag (`0..8`) at this byte displacement.
    pub const fn bit(self, bit: u8) -> BitDisp {
        BitDisp::new(self, bit)
    }
}

/// Byte displacement of a 16-bit register or struct field from a base pointer register.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Field16(pub u32);

impl Field16 {
    pub const fn new(disp: u32) -> Self {
        Self(disp)
    }

    pub const fn disp(self) -> u32 {
        self.0
    }
}

/// Byte displacement of a 32-bit register or struct field from a base pointer register.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Field32(pub u32);

impl Field32 {
    pub const fn new(disp: u32) -> Self {
        Self(disp)
    }

    pub const fn disp(self) -> u32 {
        self.0
    }
}

/// Compile-time-validated bit flag (`0..8`) inside an 8-bit register/global at a fixed address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BitAddr {
    pub reg: Addr8,
    pub bit: u8,
}

impl BitAddr {
    pub const fn new(reg: Addr8, bit: u8) -> Self {
        assert!(bit < 8, "S1C33 bit index must be in 0..8");
        Self { reg, bit }
    }

    pub const fn bit(self) -> u8 {
        self.bit
    }

    pub const fn mask(self) -> u8 {
        1u8 << self.bit
    }

    pub const fn mask_i32(self) -> i32 {
        1i32 << self.bit
    }

    /// Convert to a base-relative [`BitDisp`] given a base address `base`.
    pub fn from_base(self, base: impl RegAddr) -> BitDisp {
        BitDisp::new(self.reg.from_base(base), self.bit)
    }
}

/// Compile-time-validated bit flag (`0..8`) inside an 8-bit register at a displacement from a base pointer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BitDisp {
    pub field: Field8,
    pub bit: u8,
}

impl BitDisp {
    pub const fn new(field: Field8, bit: u8) -> Self {
        assert!(bit < 8, "S1C33 bit index must be in 0..8");
        Self { field, bit }
    }

    pub const fn disp(self) -> u32 {
        self.field.0
    }

    pub const fn bit(self) -> u8 {
        self.bit
    }

    pub const fn mask(self) -> u8 {
        1u8 << self.bit
    }

    pub const fn mask_i32(self) -> i32 {
        1i32 << self.bit
    }
}

/// Error returned while assembling or linking an S1C33 firmware image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LinkError {
    /// Two labels with the same name were defined in the image.
    DuplicateSymbol { name: String, section: &'static str },
    /// A branch, load-address, or relocation referenced an undefined symbol.
    UndefinedSymbol { name: String, section: &'static str },
    /// A section exceeded its maximum byte budget or 64 KiB SRAM bounds.
    SectionOverflow {
        section: &'static str,
        size: usize,
        lma: u32,
        max_len: usize,
    },
    /// A PC-relative branch targeted an odd (non-halfword-aligned) address.
    UnalignedBranch { from: u32, target: u32 },
    /// A branch displacement did not fit in its encoding or pinned word width.
    BranchOutOfRange {
        target: String,
        from: u32,
        words: usize,
        need_words: usize,
    },
    /// A delayed branch/call/return contained an illegal delay-slot instruction.
    InvalidDelaySlot { section: &'static str, detail: String },
    /// Branch relaxation failed to reach a fixed point within the pass budget.
    RelaxationDidNotConverge,
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DuplicateSymbol { name, section } => {
                write!(f, "duplicate symbol `{name}` in section {section}")
            }
            Self::UndefinedSymbol { name, section } => {
                write!(f, "undefined symbol `{name}` in section {section}")
            }
            Self::SectionOverflow {
                section,
                size,
                lma,
                max_len,
            } => write!(
                f,
                "section {section} overflow: size={size} bytes at LMA 0x{lma:08x} (max {max_len})"
            ),
            Self::UnalignedBranch { from, target } => {
                write!(f, "unaligned branch target 0x{target:08x} from 0x{from:08x}")
            }
            Self::BranchOutOfRange {
                target,
                from,
                words,
                need_words,
            } => write!(
                f,
                "branch to `{target}` at 0x{from:08x} requires {need_words} words, exceeds {words}"
            ),
            Self::InvalidDelaySlot { section, detail } => {
                write!(f, "invalid delay slot in section {section}: {detail}")
            }
            Self::RelaxationDidNotConverge => write!(f, "branch relaxation did not converge"),
        }
    }
}

impl std::error::Error for LinkError {}

/// A single assembly item before relaxation/linking.
#[derive(Debug, Clone)]
pub enum AsmItem {
    Label(String),
    Raw(Insn),
    LoadImm32 {
        rd: u8,
        val: u32,
        fixed_words: Option<u8>,
    },
    LoadSym {
        rd: u8,
        sym: String,
        addend: i32,
        fixed_words: Option<u8>,
    },
    AluImm32 {
        op: AluOp,
        rd: u8,
        val: u32,
        fixed_words: Option<u8>,
    },
    Branch {
        cond: Option<Cond>,
        target: String,
        is_call: bool,
        delayed: bool,
        fixed_words: Option<u8>,
    },
    LoadDisp {
        size: MemSize,
        rd: u8,
        rb: u8,
        disp: u32,
        fixed_words: Option<u8>,
    },
    StoreDisp {
        size: MemSize,
        rb: u8,
        rs: u8,
        disp: u32,
        fixed_words: Option<u8>,
    },
    LoadSpOff {
        size: MemSize,
        rd: u8,
        off: u32,
        fixed_words: Option<u8>,
    },
    StoreSpOff {
        size: MemSize,
        rs: u8,
        off: u32,
        fixed_words: Option<u8>,
    },
    BitDisp {
        op: BitOp,
        rb: u8,
        bit: u8,
        disp: u32,
        fixed_words: Option<u8>,
    },
    Align(usize),
    DataBytes(Vec<u8>),
    DataU16s(Vec<u16>),
    DataU32s(Vec<u32>),
    SymAddr32(String),
    SymAddr32Addend {
        sym: String,
        addend: i32,
    },
    /// Recorded error captured while assembling a delay slot, surfaced during link.
    DelaySlotError(String),
}

/// Builder for a sparse 32-bit address jump table in `.rodata`.
///
/// Unspecified slots default to `default_sym`, making dense opcode/selector
/// dispatch tables self-documenting instead of positional lists of filler labels.
#[derive(Debug, Clone)]
pub struct JumpTable {
    base: usize,
    entries: Vec<Sym>,
}

impl JumpTable {
    /// Create a 0-based jump table of `len` entries filled with `default_target`.
    pub fn new(len: usize, default_target: impl JumpTableTarget) -> Self {
        Self::with_base(0, len, default_target)
    }

    /// Create a jump table indexed by `key - base` of `len` entries filled with `default_target`.
    pub fn with_base(base: usize, len: usize, default_target: impl JumpTableTarget) -> Self {
        let default = default_target.into_sym();
        Self {
            base,
            entries: vec![default; len],
        }
    }

    /// Assign a single `key` (in `base..base + len`) to `target`.
    pub fn case(mut self, key: usize, target: impl JumpTableTarget) -> Self {
        let idx = key
            .checked_sub(self.base)
            .unwrap_or_else(|| panic!("jump table key 0x{key:X} below base 0x{:X}", self.base));
        assert!(
            idx < self.entries.len(),
            "jump table key 0x{key:X} (index {idx}) out of bounds (len {})",
            self.entries.len()
        );
        self.entries[idx] = target.into_sym();
        self
    }

    /// Assign a contiguous inclusive range of keys (`start..=end`) to `target`.
    pub fn range(mut self, start: usize, end: usize, target: impl JumpTableTarget) -> Self {
        let sym = target.into_sym();
        for key in start..=end {
            let idx = key
                .checked_sub(self.base)
                .unwrap_or_else(|| panic!("jump table key 0x{key:X} below base 0x{:X}", self.base));
            assert!(
                idx < self.entries.len(),
                "jump table key 0x{key:X} (index {idx}) out of bounds (len {})",
                self.entries.len()
            );
            self.entries[idx] = sym.clone();
        }
        self
    }

    /// Emit all 32-bit symbol entries into `section`.
    pub fn emit(self, section: &mut Section) {
        for sym in self.entries {
            section.sym_addr32(sym);
        }
    }
}

/// Builder for a single named section of S1C33 assembly/data.
#[derive(Debug, Clone, Default)]
pub struct Section {
    pub items: Vec<AsmItem>,
}

static NEXT_LOCAL_LABEL: AtomicU32 = AtomicU32::new(0);

impl Section {
    pub fn new() -> Self {
        Self::default()
    }

    /// Allocate a fresh function-local [`Label`] handle that can be passed to
    /// [`Section::bind`] and any branch instruction.
    pub fn local(&mut self) -> Label {
        let id = NEXT_LOCAL_LABEL.fetch_add(1, Ordering::Relaxed);
        Label(id)
    }

    /// Bind a previously allocated local [`Label`] at the current address.
    pub fn bind(&mut self, label: Label) {
        self.items.push(AsmItem::Label(label.symbol_name()));
    }

    /// Define a named global symbol at the current address.
    pub fn label(&mut self, sym: impl Into<Sym>) {
        self.items.push(AsmItem::Label(sym.into().0));
    }

    pub fn emit(&mut self, insn: Insn) {
        self.items.push(AsmItem::Raw(insn));
    }

    /// Execute `slot` and validate that it emitted a single S1C33-legal 16-bit
    /// delay-slot instruction (1 word, non-extended, non-control-flow).
    fn emit_delay_slot(&mut self, slot: impl FnOnce(&mut Self)) {
        let start = self.items.len();
        slot(self);
        let added = &self.items[start..];
        if added.len() != 1 {
            self.items.push(AsmItem::DelaySlotError(format!(
                "delay slot must emit exactly 1 instruction, emitted {}",
                added.len()
            )));
            return;
        }
        if let Err(msg) = validate_delay_slot_item(&added[0]) {
            self.items.push(AsmItem::DelaySlotError(msg));
        }
    }

    pub fn ld_imm(&mut self, rd: Reg, val: u32) {
        self.items.push(AsmItem::LoadImm32 {
            rd: rd.index(),
            val,
            fixed_words: None,
        });
    }

    /// Load an 8-bit constant sign-extended to 32 bits (`val as i8 as u32`).
    ///
    /// Matches S1C33's sign-extended `simm6`/`ext` encoding for byte masks and
    /// active-low register clears such as `ld_i8(R4, !0x01)` (`0xFFFF_FFFE`).
    pub fn ld_i8(&mut self, rd: Reg, val: u8) {
        self.ld_imm(rd, i32::from(val as i8) as u32);
    }

    /// Width-pinned `ld.w %rd, imm` matching a non-minimal `cc33` encoding.
    pub fn ld_imm_w(&mut self, words: u8, rd: Reg, val: u32) {
        self.items.push(AsmItem::LoadImm32 {
            rd: rd.index(),
            val,
            fixed_words: Some(words),
        });
    }

    pub fn ld_sym(&mut self, rd: Reg, sym: impl AddrSym, addend: i32) {
        self.items.push(AsmItem::LoadSym {
            rd: rd.index(),
            sym: sym.into_sym().0,
            addend,
            fixed_words: None,
        });
    }

    /// Width-pinned `ld.w %rd, sym+addend` matching a non-minimal `cc33` encoding.
    pub fn ld_sym_w(&mut self, words: u8, rd: Reg, sym: impl AddrSym, addend: i32) {
        self.items.push(AsmItem::LoadSym {
            rd: rd.index(),
            sym: sym.into_sym().0,
            addend,
            fixed_words: Some(words),
        });
    }

    pub fn alu_imm(&mut self, op: AluOp, rd: Reg, val: u32) {
        self.items.push(AsmItem::AluImm32 {
            op,
            rd: rd.index(),
            val,
            fixed_words: None,
        });
    }

    /// Width-pinned ALU immediate matching a non-minimal `cc33` encoding.
    pub fn alu_imm_w(&mut self, words: u8, op: AluOp, rd: Reg, val: u32) {
        self.items.push(AsmItem::AluImm32 {
            op,
            rd: rd.index(),
            val,
            fixed_words: Some(words),
        });
    }

    pub fn br(&mut self, cond: Cond, target: impl BranchTarget) {
        self.items.push(AsmItem::Branch {
            cond: Some(cond),
            target: target.into_sym().0,
            is_call: false,
            delayed: false,
            fixed_words: None,
        });
    }

    /// Delayed conditional branch with an explicit validated 1-word delay slot.
    pub fn br_d(&mut self, cond: Cond, target: impl BranchTarget, slot: impl FnOnce(&mut Self)) {
        self.items.push(AsmItem::Branch {
            cond: Some(cond),
            target: target.into_sym().0,
            is_call: false,
            delayed: true,
            fixed_words: None,
        });
        self.emit_delay_slot(slot);
    }

    /// Width-pinned conditional branch matching a non-minimal `cc33` encoding.
    pub fn br_w(&mut self, words: u8, cond: Cond, target: impl BranchTarget) {
        self.items.push(AsmItem::Branch {
            cond: Some(cond),
            target: target.into_sym().0,
            is_call: false,
            delayed: false,
            fixed_words: Some(words),
        });
    }

    /// Width-pinned delayed conditional branch matching a non-minimal `cc33` encoding.
    pub fn br_dw(&mut self, words: u8, cond: Cond, target: impl BranchTarget, slot: impl FnOnce(&mut Self)) {
        self.items.push(AsmItem::Branch {
            cond: Some(cond),
            target: target.into_sym().0,
            is_call: false,
            delayed: true,
            fixed_words: Some(words),
        });
        self.emit_delay_slot(slot);
    }

    pub fn jp(&mut self, target: impl BranchTarget) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: false,
            delayed: false,
            fixed_words: None,
        });
    }

    /// Delayed PC-relative jump with an explicit validated 1-word delay slot.
    pub fn jp_d(&mut self, target: impl BranchTarget, slot: impl FnOnce(&mut Self)) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: false,
            delayed: true,
            fixed_words: None,
        });
        self.emit_delay_slot(slot);
    }

    /// Width-pinned PC-relative jump matching a non-minimal `cc33` encoding.
    pub fn jp_w(&mut self, words: u8, target: impl BranchTarget) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: false,
            delayed: false,
            fixed_words: Some(words),
        });
    }

    /// Width-pinned delayed PC-relative jump matching a non-minimal `cc33` encoding.
    pub fn jp_dw(&mut self, words: u8, target: impl BranchTarget, slot: impl FnOnce(&mut Self)) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: false,
            delayed: true,
            fixed_words: Some(words),
        });
        self.emit_delay_slot(slot);
    }

    pub fn call(&mut self, target: impl CallTarget) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: true,
            delayed: false,
            fixed_words: None,
        });
    }

    /// Delayed PC-relative call with an explicit validated 1-word delay slot.
    pub fn call_d(&mut self, target: impl CallTarget, slot: impl FnOnce(&mut Self)) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: true,
            delayed: true,
            fixed_words: None,
        });
        self.emit_delay_slot(slot);
    }

    /// Width-pinned PC-relative call matching a non-minimal `cc33` encoding.
    pub fn call_w(&mut self, words: u8, target: impl CallTarget) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: true,
            delayed: false,
            fixed_words: Some(words),
        });
    }

    /// Width-pinned delayed PC-relative call matching a non-minimal `cc33` encoding.
    pub fn call_dw(&mut self, words: u8, target: impl CallTarget, slot: impl FnOnce(&mut Self)) {
        self.items.push(AsmItem::Branch {
            cond: None,
            target: target.into_sym().0,
            is_call: true,
            delayed: true,
            fixed_words: Some(words),
        });
        self.emit_delay_slot(slot);
    }

    pub fn ld_disp(&mut self, size: MemSize, rd: Reg, rb: Reg, disp: u32) {
        self.items.push(AsmItem::LoadDisp {
            size,
            rd: rd.index(),
            rb: rb.index(),
            disp,
            fixed_words: None,
        });
    }

    pub fn ld_disp_fixed(&mut self, words: u8, size: MemSize, rd: Reg, rb: Reg, disp: u32) {
        self.items.push(AsmItem::LoadDisp {
            size,
            rd: rd.index(),
            rb: rb.index(),
            disp,
            fixed_words: Some(words),
        });
    }

    pub fn st_disp(&mut self, size: MemSize, rb: Reg, rs: Reg, disp: u32) {
        self.items.push(AsmItem::StoreDisp {
            size,
            rb: rb.index(),
            rs: rs.index(),
            disp,
            fixed_words: None,
        });
    }

    pub fn st_disp_fixed(&mut self, words: u8, size: MemSize, rb: Reg, rs: Reg, disp: u32) {
        self.items.push(AsmItem::StoreDisp {
            size,
            rb: rb.index(),
            rs: rs.index(),
            disp,
            fixed_words: Some(words),
        });
    }

    pub fn ld_sp(&mut self, size: MemSize, rd: Reg, off: u32) {
        self.items.push(AsmItem::LoadSpOff {
            size,
            rd: rd.index(),
            off,
            fixed_words: None,
        });
    }

    pub fn ld_sp_fixed(&mut self, words: u8, size: MemSize, rd: Reg, off: u32) {
        self.items.push(AsmItem::LoadSpOff {
            size,
            rd: rd.index(),
            off,
            fixed_words: Some(words),
        });
    }

    pub fn st_sp(&mut self, size: MemSize, rs: Reg, off: u32) {
        self.items.push(AsmItem::StoreSpOff {
            size,
            rs: rs.index(),
            off,
            fixed_words: None,
        });
    }

    pub fn st_sp_fixed(&mut self, words: u8, size: MemSize, rs: Reg, off: u32) {
        self.items.push(AsmItem::StoreSpOff {
            size,
            rs: rs.index(),
            off,
            fixed_words: Some(words),
        });
    }

    pub fn bit_disp(&mut self, op: BitOp, rb: Reg, bit: u8, disp: u32) {
        self.items.push(AsmItem::BitDisp {
            op,
            rb: rb.index(),
            bit,
            disp,
            fixed_words: None,
        });
    }

    pub fn bit_disp_fixed(&mut self, words: u8, op: BitOp, rb: Reg, bit: u8, disp: u32) {
        self.items.push(AsmItem::BitDisp {
            op,
            rb: rb.index(),
            bit,
            disp,
            fixed_words: Some(words),
        });
    }

    // ---- Concise typed S1C33 instruction DSL ----

    pub fn nop(&mut self) {
        self.emit(Insn::Nop);
    }
    pub fn slp(&mut self) {
        self.emit(Insn::Slp);
    }
    pub fn halt(&mut self) {
        self.emit(Insn::Halt);
    }
    pub fn brk(&mut self) {
        self.emit(Insn::Brk);
    }
    pub fn ret(&mut self) {
        self.emit(Insn::Ret { delayed: false });
    }
    pub fn ret_d(&mut self, slot: impl FnOnce(&mut Self)) {
        self.emit(Insn::Ret { delayed: true });
        self.emit_delay_slot(slot);
    }
    pub fn reti(&mut self) {
        self.emit(Insn::Reti);
    }
    pub fn retd(&mut self) {
        self.emit(Insn::Retd);
    }
    pub fn int(&mut self, n: u8) {
        self.emit(Insn::Int(n));
    }
    pub fn call_reg(&mut self, rb: Reg) {
        self.emit(Insn::CallReg {
            rb: rb.index(),
            delayed: false,
        });
    }
    pub fn call_reg_d(&mut self, rb: Reg, slot: impl FnOnce(&mut Self)) {
        self.emit(Insn::CallReg {
            rb: rb.index(),
            delayed: true,
        });
        self.emit_delay_slot(slot);
    }
    pub fn jp_reg(&mut self, rb: Reg) {
        self.emit(Insn::JpReg {
            rb: rb.index(),
            delayed: false,
        });
    }
    pub fn jp_reg_d(&mut self, rb: Reg, slot: impl FnOnce(&mut Self)) {
        self.emit(Insn::JpReg {
            rb: rb.index(),
            delayed: true,
        });
        self.emit_delay_slot(slot);
    }
    pub fn jpr(&mut self, rb: Reg) {
        self.emit(Insn::Jpr {
            rb: rb.index(),
            delayed: false,
        });
    }
    pub fn jpr_d(&mut self, rb: Reg, slot: impl FnOnce(&mut Self)) {
        self.emit(Insn::Jpr {
            rb: rb.index(),
            delayed: true,
        });
        self.emit_delay_slot(slot);
    }
    pub fn push(&mut self, r: Reg) {
        self.emit(Insn::Push(r.index()));
    }
    pub fn pop(&mut self, r: Reg) {
        self.emit(Insn::Pop(r.index()));
    }
    pub fn pushn(&mut self, r: Reg) {
        self.emit(Insn::Pushn(r.index()));
    }
    pub fn popn(&mut self, r: Reg) {
        self.emit(Insn::Popn(r.index()));
    }
    pub fn pushs(&mut self, s: u8) {
        self.emit(Insn::Pushs(s));
    }
    pub fn pops(&mut self, s: u8) {
        self.emit(Insn::Pops(s));
    }
    pub fn ld_cf(&mut self) {
        self.emit(Insn::LdCf);
    }
    pub fn add_sp(&mut self, imm10: u16) {
        self.emit(Insn::AddSp(imm10));
    }
    pub fn sub_sp(&mut self, imm10: u16) {
        self.emit(Insn::SubSp(imm10));
    }
    pub fn psr_set(&mut self, imm5: u8) {
        self.emit(Insn::PsrSet(imm5));
    }
    pub fn psr_clr(&mut self, imm5: u8) {
        self.emit(Insn::PsrClr(imm5));
    }
    pub fn ld_to_sreg(&mut self, sd: SpecialReg, rs: Reg) {
        self.emit(Insn::LdToSpecial { sd, rs: rs.index() });
    }
    pub fn ld_from_sreg(&mut self, rd: Reg, ss: SpecialReg) {
        self.emit(Insn::LdFromSpecial { rd: rd.index(), ss });
    }

    pub fn add(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Add,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn sub(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Sub,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn cmp(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Cmp,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn mov(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Mov,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn and(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::And,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn or(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Or,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn xor(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Xor,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn not(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::AluReg {
            op: AluOp::Not,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn adc(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::Adc {
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn sbc(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::Sbc {
            rd: rd.index(),
            rs: rs.index(),
        });
    }

    pub fn add_i(&mut self, rd: Reg, val: u32) {
        self.alu_imm(AluOp::Add, rd, val);
    }
    pub fn sub_i(&mut self, rd: Reg, val: u32) {
        self.alu_imm(AluOp::Sub, rd, val);
    }
    pub fn cmp_i(&mut self, rd: Reg, val: i32) {
        self.alu_imm(AluOp::Cmp, rd, val as u32);
    }
    pub fn and_i(&mut self, rd: Reg, val: i32) {
        self.alu_imm(AluOp::And, rd, val as u32);
    }
    /// Bitwise AND with an 8-bit mask sign-extended to 32 bits (`mask as i8`).
    ///
    /// Use for compact active-low byte bit-clears such as `and_i8(R4, !0x30)`
    /// (`-49`), which preserves S1C33's exact `simm6`/`ext` encoding without
    /// writing negative decimal literals.
    pub fn and_i8(&mut self, rd: Reg, mask: u8) {
        self.and_i(rd, i32::from(mask as i8));
    }
    pub fn or_i(&mut self, rd: Reg, val: i32) {
        self.alu_imm(AluOp::Or, rd, val as u32);
    }
    /// Bitwise OR with an 8-bit mask sign-extended to 32 bits (`mask as i8`).
    pub fn or_i8(&mut self, rd: Reg, mask: u8) {
        self.or_i(rd, i32::from(mask as i8));
    }
    pub fn xor_i(&mut self, rd: Reg, val: i32) {
        self.alu_imm(AluOp::Xor, rd, val as u32);
    }
    /// Bitwise XOR with an 8-bit mask sign-extended to 32 bits (`mask as i8`).
    pub fn xor_i8(&mut self, rd: Reg, mask: u8) {
        self.xor_i(rd, i32::from(mask as i8));
    }
    pub fn not_i(&mut self, rd: Reg, val: i32) {
        self.alu_imm(AluOp::Not, rd, val as u32);
    }

    pub fn shift_i(&mut self, op: ShiftOp, rd: Reg, amt: u8) {
        if amt < 16 {
            self.emit(Insn::ShiftImm {
                op,
                rd: rd.index(),
                imm4: amt,
            });
        } else {
            self.emit(Insn::ShiftImmHi {
                op,
                rd: rd.index(),
                imm5: amt,
            });
        }
    }
    pub fn srl_i(&mut self, rd: Reg, amt: u8) {
        self.shift_i(ShiftOp::Srl, rd, amt);
    }
    pub fn sll_i(&mut self, rd: Reg, amt: u8) {
        self.shift_i(ShiftOp::Sll, rd, amt);
    }
    pub fn sra_i(&mut self, rd: Reg, amt: u8) {
        self.shift_i(ShiftOp::Sra, rd, amt);
    }
    pub fn sla_i(&mut self, rd: Reg, amt: u8) {
        self.shift_i(ShiftOp::Sla, rd, amt);
    }
    pub fn rr_i(&mut self, rd: Reg, amt: u8) {
        self.shift_i(ShiftOp::Rr, rd, amt);
    }
    pub fn rl_i(&mut self, rd: Reg, amt: u8) {
        self.shift_i(ShiftOp::Rl, rd, amt);
    }

    pub fn srl(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ShiftReg {
            op: ShiftOp::Srl,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn sll(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ShiftReg {
            op: ShiftOp::Sll,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn sra(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ShiftReg {
            op: ShiftOp::Sra,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn sla(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ShiftReg {
            op: ShiftOp::Sla,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn rr(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ShiftReg {
            op: ShiftOp::Rr,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn rl(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ShiftReg {
            op: ShiftOp::Rl,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn swap(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::Swap {
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn swaph(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::Swaph {
            rd: rd.index(),
            rs: rs.index(),
        });
    }

    pub fn ext_b(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ExtendReg {
            size: MemSize::ByteSigned,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn ext_ub(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ExtendReg {
            size: MemSize::ByteUnsigned,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn ext_h(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ExtendReg {
            size: MemSize::HalfSigned,
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn ext_uh(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::ExtendReg {
            size: MemSize::HalfUnsigned,
            rd: rd.index(),
            rs: rs.index(),
        });
    }

    pub fn mlt_h(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::MltH {
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn mltu_h(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::MltuH {
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn mlt_w(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::MltW {
            rd: rd.index(),
            rs: rs.index(),
        });
    }
    pub fn mltu_w(&mut self, rd: Reg, rs: Reg) {
        self.emit(Insn::MltuW {
            rd: rd.index(),
            rs: rs.index(),
        });
    }

    pub fn ld_b(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::ByteSigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: false,
        });
    }
    pub fn ld_ub(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::ByteUnsigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: false,
        });
    }
    pub fn ld_h(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::HalfSigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: false,
        });
    }
    pub fn ld_uh(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::HalfUnsigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: false,
        });
    }
    pub fn ld_w(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::Word,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: false,
        });
    }

    pub fn ld_b_inc(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::ByteSigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: true,
        });
    }
    pub fn ld_ub_inc(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::ByteUnsigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: true,
        });
    }
    pub fn ld_h_inc(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::HalfSigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: true,
        });
    }
    pub fn ld_uh_inc(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::HalfUnsigned,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: true,
        });
    }
    pub fn ld_w_inc(&mut self, rd: Reg, rb: Reg) {
        self.emit(Insn::LoadRb {
            size: MemSize::Word,
            rd: rd.index(),
            rb: rb.index(),
            post_inc: true,
        });
    }

    pub fn st_b(&mut self, rb: Reg, rs: Reg) {
        self.emit(Insn::StoreRb {
            size: MemSize::ByteSigned,
            rb: rb.index(),
            rs: rs.index(),
            post_inc: false,
        });
    }
    pub fn st_h(&mut self, rb: Reg, rs: Reg) {
        self.emit(Insn::StoreRb {
            size: MemSize::HalfSigned,
            rb: rb.index(),
            rs: rs.index(),
            post_inc: false,
        });
    }
    pub fn st_w(&mut self, rb: Reg, rs: Reg) {
        self.emit(Insn::StoreRb {
            size: MemSize::Word,
            rb: rb.index(),
            rs: rs.index(),
            post_inc: false,
        });
    }

    pub fn st_b_inc(&mut self, rb: Reg, rs: Reg) {
        self.emit(Insn::StoreRb {
            size: MemSize::ByteSigned,
            rb: rb.index(),
            rs: rs.index(),
            post_inc: true,
        });
    }
    pub fn st_h_inc(&mut self, rb: Reg, rs: Reg) {
        self.emit(Insn::StoreRb {
            size: MemSize::HalfSigned,
            rb: rb.index(),
            rs: rs.index(),
            post_inc: true,
        });
    }
    pub fn st_w_inc(&mut self, rb: Reg, rs: Reg) {
        self.emit(Insn::StoreRb {
            size: MemSize::Word,
            rb: rb.index(),
            rs: rs.index(),
            post_inc: true,
        });
    }

    pub fn ld_b_d(&mut self, rd: Reg, rb: Reg, disp: u32) {
        self.ld_disp(MemSize::ByteSigned, rd, rb, disp);
    }
    pub fn ld_ub_d(&mut self, rd: Reg, rb: Reg, disp: u32) {
        self.ld_disp(MemSize::ByteUnsigned, rd, rb, disp);
    }
    pub fn ld_h_d(&mut self, rd: Reg, rb: Reg, disp: u32) {
        self.ld_disp(MemSize::HalfSigned, rd, rb, disp);
    }
    pub fn ld_uh_d(&mut self, rd: Reg, rb: Reg, disp: u32) {
        self.ld_disp(MemSize::HalfUnsigned, rd, rb, disp);
    }
    pub fn ld_w_d(&mut self, rd: Reg, rb: Reg, disp: u32) {
        self.ld_disp(MemSize::Word, rd, rb, disp);
    }

    pub fn st_b_d(&mut self, rb: Reg, rs: Reg, disp: u32) {
        self.st_disp(MemSize::ByteSigned, rb, rs, disp);
    }
    pub fn st_h_d(&mut self, rb: Reg, rs: Reg, disp: u32) {
        self.st_disp(MemSize::HalfSigned, rb, rs, disp);
    }
    pub fn st_w_d(&mut self, rb: Reg, rs: Reg, disp: u32) {
        self.st_disp(MemSize::Word, rb, rs, disp);
    }

    pub fn ld_sp_b(&mut self, rd: Reg, off: u32) {
        self.ld_sp(MemSize::ByteSigned, rd, off);
    }
    pub fn ld_sp_ub(&mut self, rd: Reg, off: u32) {
        self.ld_sp(MemSize::ByteUnsigned, rd, off);
    }
    pub fn ld_sp_h(&mut self, rd: Reg, off: u32) {
        self.ld_sp(MemSize::HalfSigned, rd, off);
    }
    pub fn ld_sp_uh(&mut self, rd: Reg, off: u32) {
        self.ld_sp(MemSize::HalfUnsigned, rd, off);
    }
    pub fn ld_sp_w(&mut self, rd: Reg, off: u32) {
        self.ld_sp(MemSize::Word, rd, off);
    }

    pub fn st_sp_b(&mut self, rs: Reg, off: u32) {
        self.st_sp(MemSize::ByteSigned, rs, off);
    }
    pub fn st_sp_h(&mut self, rs: Reg, off: u32) {
        self.st_sp(MemSize::HalfSigned, rs, off);
    }
    pub fn st_sp_w(&mut self, rs: Reg, off: u32) {
        self.st_sp(MemSize::Word, rs, off);
    }

    pub fn btst(&mut self, rb: Reg, disp: u32, bit: u8) {
        self.bit_disp(BitOp::Btst, rb, bit, disp);
    }
    pub fn bclr(&mut self, rb: Reg, disp: u32, bit: u8) {
        self.bit_disp(BitOp::Bclr, rb, bit, disp);
    }
    pub fn bset(&mut self, rb: Reg, disp: u32, bit: u8) {
        self.bit_disp(BitOp::Bset, rb, bit, disp);
    }
    pub fn bnot(&mut self, rb: Reg, disp: u32, bit: u8) {
        self.bit_disp(BitOp::Bnot, rb, bit, disp);
    }

    // ---- Typed MMIO / IRAM / struct-field / bitflag emitters ----

    /// Load the 32-bit physical address of a typed MMIO register, global, or buffer into `rd`.
    pub fn ld_addr(&mut self, rd: Reg, addr: impl RegAddr) {
        self.ld_imm(rd, addr.addr());
    }

    /// Add the 32-bit physical address of a typed MMIO register, global, or buffer to `rd`.
    pub fn add_addr(&mut self, rd: Reg, addr: impl RegAddr) {
        self.add_i(rd, addr.addr());
    }

    /// Load an unsigned 8-bit register/global into `rd` using `rd` itself as the address register.
    pub fn load_u8(&mut self, rd: Reg, addr: Addr8) {
        self.ld_imm(rd, addr.0);
        self.ld_ub(rd, rd);
    }

    /// Load a signed 8-bit register/global into `rd` using `rd` itself as the address register.
    pub fn load_i8(&mut self, rd: Reg, addr: Addr8) {
        self.ld_imm(rd, addr.0);
        self.ld_b(rd, rd);
    }

    /// Load an unsigned 8-bit register/global into `rd` via address register `ptr` (leaving `ptr = addr`).
    pub fn load_u8_via(&mut self, rd: Reg, ptr: Reg, addr: Addr8) {
        self.ld_imm(ptr, addr.0);
        self.ld_ub(rd, ptr);
    }

    /// Load a signed 8-bit register/global into `rd` via address register `ptr` (leaving `ptr = addr`).
    pub fn load_i8_via(&mut self, rd: Reg, ptr: Reg, addr: Addr8) {
        self.ld_imm(ptr, addr.0);
        self.ld_b(rd, ptr);
    }

    /// Store the low 8 bits of `val` to an 8-bit register/global via address register `ptr`.
    pub fn store_u8(&mut self, ptr: Reg, addr: Addr8, val: Reg) {
        self.ld_imm(ptr, addr.0);
        self.st_b(ptr, val);
    }

    /// Load an unsigned 16-bit register/global into `rd` using `rd` itself as the address register.
    pub fn load_u16(&mut self, rd: Reg, addr: Addr16) {
        self.ld_imm(rd, addr.0);
        self.ld_uh(rd, rd);
    }

    /// Load a signed 16-bit register/global into `rd` using `rd` itself as the address register.
    pub fn load_i16(&mut self, rd: Reg, addr: Addr16) {
        self.ld_imm(rd, addr.0);
        self.ld_h(rd, rd);
    }

    /// Load an unsigned 16-bit register/global into `rd` via address register `ptr`.
    pub fn load_u16_via(&mut self, rd: Reg, ptr: Reg, addr: Addr16) {
        self.ld_imm(ptr, addr.0);
        self.ld_uh(rd, ptr);
    }

    /// Load a signed 16-bit register/global into `rd` via address register `ptr`.
    pub fn load_i16_via(&mut self, rd: Reg, ptr: Reg, addr: Addr16) {
        self.ld_imm(ptr, addr.0);
        self.ld_h(rd, ptr);
    }

    /// Store the low 16 bits of `val` to a 16-bit register/global via address register `ptr`.
    pub fn store_u16(&mut self, ptr: Reg, addr: Addr16, val: Reg) {
        self.ld_imm(ptr, addr.0);
        self.st_h(ptr, val);
    }

    /// Load a 32-bit register/global into `rd` using `rd` itself as the address register.
    pub fn load_u32(&mut self, rd: Reg, addr: Addr32) {
        self.ld_imm(rd, addr.0);
        self.ld_w(rd, rd);
    }

    /// Load a 32-bit register/global into `rd` via address register `ptr`.
    pub fn load_u32_via(&mut self, rd: Reg, ptr: Reg, addr: Addr32) {
        self.ld_imm(ptr, addr.0);
        self.ld_w(rd, ptr);
    }

    /// Store `val` to a 32-bit register/global via address register `ptr`.
    pub fn store_u32(&mut self, ptr: Reg, addr: Addr32, val: Reg) {
        self.ld_imm(ptr, addr.0);
        self.st_w(ptr, val);
    }

    /// Set a compile-time-validated bit flag at a fixed 8-bit address using `ptr` as address register.
    pub fn set_bit(&mut self, ptr: Reg, flag: BitAddr) {
        self.ld_imm(ptr, flag.reg.0);
        self.bset(ptr, 0, flag.bit);
    }

    /// Clear a compile-time-validated bit flag at a fixed 8-bit address using `ptr` as address register.
    pub fn clr_bit(&mut self, ptr: Reg, flag: BitAddr) {
        self.ld_imm(ptr, flag.reg.0);
        self.bclr(ptr, 0, flag.bit);
    }

    /// Test a compile-time-validated bit flag at a fixed 8-bit address using `ptr` as address register.
    pub fn tst_bit(&mut self, ptr: Reg, flag: BitAddr) {
        self.ld_imm(ptr, flag.reg.0);
        self.btst(ptr, 0, flag.bit);
    }

    /// Set a compile-time-validated bit flag at a base-relative byte displacement.
    pub fn bset_flag(&mut self, rb: Reg, flag: BitDisp) {
        self.bset(rb, flag.field.0, flag.bit);
    }

    /// Clear a compile-time-validated bit flag at a base-relative byte displacement.
    pub fn bclr_flag(&mut self, rb: Reg, flag: BitDisp) {
        self.bclr(rb, flag.field.0, flag.bit);
    }

    /// Test a compile-time-validated bit flag at a base-relative byte displacement.
    pub fn btst_flag(&mut self, rb: Reg, flag: BitDisp) {
        self.btst(rb, flag.field.0, flag.bit);
    }

    /// Set bit `bit` (`0..8`) of a typed 8-bit field at `rb + field`.
    pub fn bset_f(&mut self, rb: Reg, field: Field8, bit: u8) {
        debug_assert!(bit < 8, "S1C33 bit index must be in 0..8");
        self.bset(rb, field.0, bit);
    }

    /// Clear bit `bit` (`0..8`) of a typed 8-bit field at `rb + field`.
    pub fn bclr_f(&mut self, rb: Reg, field: Field8, bit: u8) {
        debug_assert!(bit < 8, "S1C33 bit index must be in 0..8");
        self.bclr(rb, field.0, bit);
    }

    /// Test bit `bit` (`0..8`) of a typed 8-bit field at `rb + field`.
    pub fn btst_f(&mut self, rb: Reg, field: Field8, bit: u8) {
        debug_assert!(bit < 8, "S1C33 bit index must be in 0..8");
        self.btst(rb, field.0, bit);
    }

    /// Load unsigned 8-bit field at `rb + field`.
    pub fn ld_f8(&mut self, rd: Reg, rb: Reg, field: Field8) {
        self.ld_ub_d(rd, rb, field.0);
    }

    /// Load signed 8-bit field at `rb + field`.
    pub fn ld_fi8(&mut self, rd: Reg, rb: Reg, field: Field8) {
        self.ld_b_d(rd, rb, field.0);
    }

    /// Store 8-bit field at `rb + field`.
    pub fn st_f8(&mut self, rb: Reg, rs: Reg, field: Field8) {
        self.st_b_d(rb, rs, field.0);
    }

    /// Load unsigned 16-bit field at `rb + field`.
    pub fn ld_f16(&mut self, rd: Reg, rb: Reg, field: Field16) {
        self.ld_uh_d(rd, rb, field.0);
    }

    /// Load signed 16-bit field at `rb + field`.
    pub fn ld_fi16(&mut self, rd: Reg, rb: Reg, field: Field16) {
        self.ld_h_d(rd, rb, field.0);
    }

    /// Store 16-bit field at `rb + field`.
    pub fn st_f16(&mut self, rb: Reg, rs: Reg, field: Field16) {
        self.st_h_d(rb, rs, field.0);
    }

    /// Load 32-bit field at `rb + field`.
    pub fn ld_f32(&mut self, rd: Reg, rb: Reg, field: Field32) {
        self.ld_w_d(rd, rb, field.0);
    }

    /// Store 32-bit field at `rb + field`.
    pub fn st_f32(&mut self, rb: Reg, rs: Reg, field: Field32) {
        self.st_w_d(rb, rs, field.0);
    }

    pub fn sym_addr32_addend(&mut self, sym: impl Into<Sym>, addend: i32) {
        self.items.push(AsmItem::SymAddr32Addend {
            sym: sym.into().0,
            addend,
        });
    }

    pub fn align(&mut self, align: usize) {
        self.items.push(AsmItem::Align(align));
    }

    pub fn bytes(&mut self, b: &[u8]) {
        self.items.push(AsmItem::DataBytes(b.to_vec()));
    }

    pub fn u16s(&mut self, v: &[u16]) {
        self.items.push(AsmItem::DataU16s(v.to_vec()));
    }

    pub fn u32s(&mut self, v: &[u32]) {
        self.items.push(AsmItem::DataU32s(v.to_vec()));
    }

    pub fn sym_addr32(&mut self, sym: impl Into<Sym>) {
        self.items.push(AsmItem::SymAddr32(sym.into().0));
    }
}

/// Verify that an [`AsmItem`] is a legal single-word S1C33 delay-slot instruction.
fn validate_delay_slot_item(item: &AsmItem) -> Result<(), String> {
    match item {
        AsmItem::Raw(insn) => match insn {
            Insn::Ext(_)
            | Insn::Jr { .. }
            | Insn::JpRel { .. }
            | Insn::CallRel { .. }
            | Insn::JpReg { .. }
            | Insn::Jpr { .. }
            | Insn::CallReg { .. }
            | Insn::Ret { .. }
            | Insn::Reti
            | Insn::Retd
            | Insn::Int(_)
            | Insn::Brk
            | Insn::Halt
            | Insn::Slp => Err(format!(
                "control-flow/ext instruction {insn:?} illegal in delay slot"
            )),
            _ => Ok(()),
        },
        AsmItem::LoadImm32 { val, fixed_words, .. } => {
            let n = encode_simm6_w(AluOp::Mov, 0, *val as i32, *fixed_words).len();
            if n == 1 {
                Ok(())
            } else {
                Err(format!(
                    "ld_imm 0x{val:08x} encodes to {n} words (requires ext prefix, illegal in delay slot)"
                ))
            }
        }
        AsmItem::AluImm32 {
            op, val, fixed_words, ..
        } => {
            let n = match op {
                AluOp::Add | AluOp::Sub => encode_uimm6_w(*op, 0, *val, *fixed_words).len(),
                _ => encode_simm6_w(*op, 0, *val as i32, *fixed_words).len(),
            };
            if n == 1 {
                Ok(())
            } else {
                Err(format!(
                    "alu_imm {op:?} 0x{val:08x} encodes to {n} words (requires ext prefix, illegal in delay slot)"
                ))
            }
        }
        AsmItem::LoadDisp {
            disp, fixed_words, ..
        }
        | AsmItem::StoreDisp {
            disp, fixed_words, ..
        }
        | AsmItem::BitDisp {
            disp, fixed_words, ..
        } => {
            let pref = encode_disp_prefix_w(*disp, *fixed_words).len();
            if pref == 0 {
                Ok(())
            } else {
                Err(format!(
                    "displaced memory/bit op with disp=0x{disp:x} requires ext prefix, illegal in delay slot"
                ))
            }
        }
        AsmItem::LoadSpOff {
            size,
            off,
            fixed_words,
            ..
        }
        | AsmItem::StoreSpOff {
            size,
            off,
            fixed_words,
            ..
        } => {
            let n = encode_sp_mem_w(*size, 0, *off, false, *fixed_words).len();
            if n == 1 {
                Ok(())
            } else {
                Err(format!(
                    "sp-relative op off=0x{off:x} encodes to {n} words (illegal in delay slot)"
                ))
            }
        }
        other => Err(format!("non-instruction item {other:?} illegal in delay slot")),
    }
}

/// Encode signed 32-bit immediate for Class 3 signed ops (`ld.w`, `cmp`, `and`, `or`, `xor`, `not`).
fn encode_simm6_w(op: AluOp, rd: u8, val: i32, fixed_words: Option<u8>) -> Vec<u16> {
    let u = val as u32;
    let w = fixed_words.unwrap_or(if (-32..=31).contains(&val) {
        1
    } else if (-262_144..=262_143).contains(&val) {
        2
    } else {
        3
    });
    match w {
        1 => vec![
            Insn::AluImm {
                op,
                rd,
                imm6: (u & 0x3F) as u8,
            }
            .encode(),
        ],
        2 => vec![
            Insn::Ext(((u >> 6) & 0x1FFF) as u16).encode(),
            Insn::AluImm {
                op,
                rd,
                imm6: (u & 0x3F) as u8,
            }
            .encode(),
        ],
        _ => vec![
            Insn::Ext(((u >> 19) & 0x1FFF) as u16).encode(),
            Insn::Ext(((u >> 6) & 0x1FFF) as u16).encode(),
            Insn::AluImm {
                op,
                rd,
                imm6: (u & 0x3F) as u8,
            }
            .encode(),
        ],
    }
}

/// Encode unsigned immediate for Class 3 unsigned ops (`add`, `sub`).
fn encode_uimm6_w(op: AluOp, rd: u8, val: u32, fixed_words: Option<u8>) -> Vec<u16> {
    let w = fixed_words.unwrap_or(if val < 64 {
        1
    } else if val < (1 << 19) {
        2
    } else {
        3
    });
    match w {
        1 => vec![
            Insn::AluImm {
                op,
                rd,
                imm6: (val & 0x3F) as u8,
            }
            .encode(),
        ],
        2 => vec![
            Insn::Ext(((val >> 6) & 0x1FFF) as u16).encode(),
            Insn::AluImm {
                op,
                rd,
                imm6: (val & 0x3F) as u8,
            }
            .encode(),
        ],
        _ => vec![
            Insn::Ext(((val >> 19) & 0x1FFF) as u16).encode(),
            Insn::Ext(((val >> 6) & 0x1FFF) as u16).encode(),
            Insn::AluImm {
                op,
                rd,
                imm6: (val & 0x3F) as u8,
            }
            .encode(),
        ],
    }
}

fn encode_disp_prefix_w(disp: u32, fixed_words: Option<u8>) -> Vec<u16> {
    let total = fixed_words.unwrap_or(if disp == 0 {
        1
    } else if disp < (1 << 13) {
        2
    } else {
        3
    });
    match total {
        1 => Vec::new(),
        2 => vec![Insn::Ext((disp & 0x1FFF) as u16).encode()],
        _ => vec![
            Insn::Ext(((disp >> 13) & 0x1FFF) as u16).encode(),
            Insn::Ext((disp & 0x1FFF) as u16).encode(),
        ],
    }
}

fn encode_sp_mem_w(size: MemSize, reg: u8, off: u32, is_store: bool, fixed_words: Option<u8>) -> Vec<u16> {
    let scale = size.bytes();
    let w = fixed_words.unwrap_or_else(|| {
        if off.is_multiple_of(scale) && (off / scale) < 64 {
            1
        } else if off < (1 << 19) {
            2
        } else {
            3
        }
    });
    match w {
        1 => {
            let imm6 = ((off / scale) & 0x3F) as u8;
            let insn = if is_store {
                Insn::StoreSp { size, rs: reg, imm6 }
            } else {
                Insn::LoadSp { size, rd: reg, imm6 }
            };
            vec![insn.encode()]
        }
        2 => {
            let insn = if is_store {
                Insn::StoreSp {
                    size,
                    rs: reg,
                    imm6: (off & 0x3F) as u8,
                }
            } else {
                Insn::LoadSp {
                    size,
                    rd: reg,
                    imm6: (off & 0x3F) as u8,
                }
            };
            vec![Insn::Ext(((off >> 6) & 0x1FFF) as u16).encode(), insn.encode()]
        }
        _ => {
            let insn = if is_store {
                Insn::StoreSp {
                    size,
                    rs: reg,
                    imm6: (off & 0x3F) as u8,
                }
            } else {
                Insn::LoadSp {
                    size,
                    rd: reg,
                    imm6: (off & 0x3F) as u8,
                }
            };
            vec![
                Insn::Ext(((off >> 19) & 0x1FFF) as u16).encode(),
                Insn::Ext(((off >> 6) & 0x1FFF) as u16).encode(),
                insn.encode(),
            ]
        }
    }
}

fn encode_branch(
    cond: Option<Cond>,
    is_call: bool,
    delayed: bool,
    branch_insn_pc: u32,
    target_pc: u32,
    target_name: &str,
    words: usize,
) -> Result<Vec<u16>, LinkError> {
    let delta_bytes = (target_pc as i64) - (branch_insn_pc as i64);
    if delta_bytes & 1 != 0 {
        return Err(LinkError::UnalignedBranch {
            from: branch_insn_pc,
            target: target_pc,
        });
    }
    let disp = delta_bytes >> 1;
    let make_tail = |sign8: u8| -> u16 {
        match (cond, is_call) {
            (Some(c), false) => Insn::Jr {
                cond: c,
                sign8,
                delayed,
            }
            .encode(),
            (None, true) => Insn::CallRel { sign8, delayed }.encode(),
            (None, false) => Insn::JpRel { sign8, delayed }.encode(),
            _ => unreachable!(),
        }
    };
    match words {
        1 => {
            if !(-128..=127).contains(&disp) {
                return Err(LinkError::BranchOutOfRange {
                    target: target_name.to_string(),
                    from: branch_insn_pc,
                    words: 1,
                    need_words: 2,
                });
            }
            Ok(vec![make_tail(disp as u8)])
        }
        2 => {
            if !(-(1 << 20)..=(1 << 20) - 1).contains(&disp) {
                return Err(LinkError::BranchOutOfRange {
                    target: target_name.to_string(),
                    from: branch_insn_pc,
                    words: 2,
                    need_words: 3,
                });
            }
            let u = disp as u32;
            Ok(vec![
                Insn::Ext(((u >> 8) & 0x1FFF) as u16).encode(),
                make_tail((u & 0xFF) as u8),
            ])
        }
        3 => {
            // 31-bit signed word displacement:
            // bits[7:0] = sign8, bits[20:8] = ext1[12:0], bits[30:21] = ext0[12:3]
            let u = disp as u32;
            let ext0 = (((u >> 21) & 0x3FF) << 3) as u16;
            let ext1 = ((u >> 8) & 0x1FFF) as u16;
            let sign8 = (u & 0xFF) as u8;
            Ok(vec![
                Insn::Ext(ext0).encode(),
                Insn::Ext(ext1).encode(),
                make_tail(sign8),
            ])
        }
        _ => unreachable!(),
    }
}

fn min_branch_words(item_pc: u32, target_pc: u32) -> usize {
    // Check 1-word (branch at item_pc)
    let d1 = ((target_pc as i64) - (item_pc as i64)) >> 1;
    if (-128..=127).contains(&d1) {
        return 1;
    }
    // Check 2-word (branch at item_pc + 2)
    let d2 = ((target_pc as i64) - ((item_pc + 2) as i64)) >> 1;
    if (-(1 << 20)..=(1 << 20) - 1).contains(&d2) {
        return 2;
    }
    3
}

/// Output of linking a complete S1C33 V600 firmware image.
#[derive(Debug, Clone)]
pub struct LinkedImage {
    /// Complete 65,793-byte `EDLA`-wrapped firmware file (256-byte header + 64 KiB SRAM + 1-byte trailer).
    pub edla: Vec<u8>,
    /// Raw 65,536-byte S1C33 SRAM image loaded at `0x0200_0000..0x0201_0000`.
    pub sram_64k: Vec<u8>,
    /// Resolved symbol addresses (VMA).
    pub symbols: BTreeMap<String, u32>,
    /// Number of bytes used in `.iram_isr` (copied from `0x0200_1000` -> `0x0000_0700`).
    pub iram_isr_bytes: usize,
    /// End offset of `.rodata` inside the 64 KiB SRAM window.
    pub total_used_bytes: usize,
}

/// Section placement specification for the linker.
struct PlacedSection<'a> {
    name: &'static str,
    vma: u32,
    lma: u32,
    max_len: usize,
    sec: &'a Section,
}

/// Linker layout configuration for GT-X820 / Epson V600 S1C33 firmware images.
#[derive(Debug, Clone, Copy)]
pub struct LinkConfig {
    /// Start address of `.text` in external SRAM (e.g. `0x0200_2000` for exact `esfwA1.bin`).
    pub text_vma: u32,
    /// Maximum byte length of `.iram_isr` at `0x0200_1000` (relocated to `0x0000_0700`).
    pub iram_max_len: usize,
    /// Optional fixed byte for the on-disk `EDLA` trailer at offset `0x10100`.
    ///
    /// Epson's on-disk `esfwA1.bin` stores `0xF7` in the trailer byte, whereas
    /// the host uploader (`1B 06`) overwrites the final byte on the wire with
    /// the wrapping 8-bit sum of the 64 KiB SRAM payload (`0xD8`). Passing
    /// `Some(0xF7)` reproduces `blobs/esfwA1.bin` byte-for-byte; `None` writes
    /// the 8-bit SRAM payload sum.
    pub edla_trailer: Option<u8>,
    /// Whether to honor explicit `*_w`/`*_dw` width pins (needed to reproduce
    /// Epson `cc33` non-minimal encodings in `esfwA1.bin`). Setting `false`
    /// relaxes every branch/immediate to its minimal S1C33 encoding.
    pub respect_width_pins: bool,
}

impl Default for LinkConfig {
    fn default() -> Self {
        Self {
            text_vma: 0x0200_1800,
            iram_max_len: 0x0800,
            edla_trailer: None,
            respect_width_pins: true,
        }
    }
}

impl LinkConfig {
    /// Exact memory map and `EDLA` container settings matching Epson `blobs/esfwA1.bin`.
    pub const fn esfw_a1_exact() -> Self {
        Self {
            text_vma: 0x0200_2000,
            iram_max_len: 0x1000,
            edla_trailer: Some(0xF7),
            respect_width_pins: true,
        }
    }
}

/// A width-pinned instruction whose minimal relaxed encoding already matches its pin.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RedundantPin {
    pub section: &'static str,
    pub nearest_symbol: String,
    pub pc: u32,
    pub pinned_words: u8,
    pub kind: &'static str,
}

/// A function whose `pushn`/`popn`, `push`/`pop`, or `sub_sp`/`add_sp` instructions appear unbalanced.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StackImbalance {
    pub section: &'static str,
    pub symbol: String,
    pub detail: String,
}

/// Static audit report produced by [`audit_v600_firmware`].
#[derive(Debug, Clone, Default)]
pub struct LinkAudit {
    /// Total number of `*_w`/`*_dw` width pins across all sections.
    pub total_width_pins: usize,
    /// Pins that are redundant (minimal encoding already equals the pinned width).
    pub redundant_width_pins: Vec<RedundantPin>,
    /// Global (non-local) symbols defined in any section that are never referenced anywhere.
    pub unreferenced_symbols: Vec<(&'static str, String)>,
    /// Functions with apparent stack push/pop or `sub_sp`/`add_sp` imbalance.
    pub stack_imbalances: Vec<StackImbalance>,
}

/// Epson `EDLA` firmware container header constants (256-byte header + 64 KiB SRAM + 1-byte trailer).
const EDLA_TOTAL_LEN: usize = 0x10101;
const EDLA_HEADER_LEN: usize = 0x0100;
const EDLA_SRAM_LEN: usize = 0x10000;
const EDLA_MAGIC: &[u8; 4] = b"EDLA";
const EDLA_OFF_HEADER_SIZE: usize = 0x40;
const EDLA_OFF_FORMAT_VERSION: usize = 0x44;
const EDLA_OFF_USB_VID: usize = 0x4A;
const EDLA_OFF_BLOCK_COUNT: usize = 0x4C;
const EDLA_OFF_TARGET_FLAGS: usize = 0x4E;
const EPSON_USB_VID: u16 = 0x04B8;

/// Pack a 64 KiB S1C33 SRAM image into the 65,793-byte Epson `EDLA` container format.
fn pack_edla_container(sram: &[u8], trailer_override: Option<u8>) -> Vec<u8> {
    debug_assert_eq!(sram.len(), EDLA_SRAM_LEN);
    let mut edla = vec![0u8; EDLA_TOTAL_LEN];
    edla[0..4].copy_from_slice(EDLA_MAGIC);
    edla[EDLA_OFF_HEADER_SIZE..EDLA_OFF_HEADER_SIZE + 2]
        .copy_from_slice(&(EDLA_HEADER_LEN as u16).to_le_bytes());
    edla[EDLA_OFF_FORMAT_VERSION..EDLA_OFF_FORMAT_VERSION + 4].copy_from_slice(&0x0100_0001u32.to_le_bytes());
    edla[EDLA_OFF_USB_VID..EDLA_OFF_USB_VID + 2].copy_from_slice(&EPSON_USB_VID.to_le_bytes());
    edla[EDLA_OFF_BLOCK_COUNT..EDLA_OFF_BLOCK_COUNT + 2].copy_from_slice(&0x0001u16.to_le_bytes());
    edla[EDLA_OFF_TARGET_FLAGS..EDLA_OFF_TARGET_FLAGS + 2].copy_from_slice(&0x0001u16.to_le_bytes());
    edla[EDLA_HEADER_LEN..EDLA_HEADER_LEN + EDLA_SRAM_LEN].copy_from_slice(sram);
    edla[EDLA_HEADER_LEN + EDLA_SRAM_LEN] =
        trailer_override.unwrap_or_else(|| sram.iter().fold(0u8, |acc, &b| acc.wrapping_add(b)));
    edla
}

/// Link `.vectors`, `.boot`, `.iram_isr`, `.text`, and `.rodata` into an exact
/// 65,536-byte S1C33 SRAM image and 65,793-byte `EDLA` firmware file.
pub fn link_v600_firmware(
    vectors: &Section,
    boot: &Section,
    iram_isr: &Section,
    text: &Section,
    rodata: &Section,
) -> Result<LinkedImage, LinkError> {
    link_v600_firmware_with_config(vectors, boot, iram_isr, text, rodata, LinkConfig::default())
}

/// Link a GT-X820 S1C33 firmware image with explicit section placement and container settings.
pub fn link_v600_firmware_with_config(
    vectors: &Section,
    boot: &Section,
    iram_isr: &Section,
    text: &Section,
    rodata: &Section,
    cfg: LinkConfig,
) -> Result<LinkedImage, LinkError> {
    let text_max = (0x0201_0000 - cfg.text_vma) as usize;
    let mut sections = [
        PlacedSection {
            name: ".vectors",
            vma: 0x0200_0000,
            lma: 0x0200_0000,
            max_len: 0x0400,
            sec: vectors,
        },
        PlacedSection {
            name: ".boot",
            vma: 0x0200_0400,
            lma: 0x0200_0400,
            max_len: 0x0C00,
            sec: boot,
        },
        PlacedSection {
            name: ".iram_isr",
            vma: 0x0000_0700,
            lma: 0x0200_1000,
            max_len: cfg.iram_max_len,
            sec: iram_isr,
        },
        PlacedSection {
            name: ".text",
            vma: cfg.text_vma,
            lma: cfg.text_vma,
            max_len: text_max,
            sec: text,
        },
        PlacedSection {
            name: ".rodata",
            vma: cfg.text_vma,
            lma: cfg.text_vma,
            max_len: text_max,
            sec: rodata,
        },
    ];

    // Surface any delay-slot validation errors recorded during section assembly.
    for ps in &sections {
        for item in &ps.sec.items {
            if let AsmItem::DelaySlotError(detail) = item {
                return Err(LinkError::InvalidDelaySlot {
                    section: ps.name,
                    detail: detail.clone(),
                });
            }
        }
    }

    let eff_pin =
        |fixed_words: Option<u8>| -> Option<u8> { if cfg.respect_width_pins { fixed_words } else { None } };

    // Per-section relaxed width table for Branch & LoadSym items (starts at fixed_words or 1, monotonically grows to 2 or 3).
    let mut br_widths: Vec<Vec<usize>> = sections
        .iter()
        .map(|ps| {
            ps.sec
                .items
                .iter()
                .map(|it| match it {
                    AsmItem::Branch { fixed_words, .. } | AsmItem::LoadSym { fixed_words, .. } => {
                        eff_pin(*fixed_words).map(usize::from).unwrap_or(1)
                    }
                    _ => 1usize,
                })
                .collect()
        })
        .collect();

    let mut symbols: BTreeMap<String, u32> = BTreeMap::new();
    let mut sec_sizes = [0usize; 5];

    let item_size_bytes = |item: &AsmItem, off: usize, br_w: usize| -> usize {
        match item {
            AsmItem::Label(_) | AsmItem::DelaySlotError(_) => 0,
            AsmItem::Raw(_) => 2,
            AsmItem::LoadImm32 { val, fixed_words, .. } => {
                encode_simm6_w(AluOp::Mov, 0, *val as i32, eff_pin(*fixed_words)).len() * 2
            }
            AsmItem::LoadSym { .. } => br_w * 2,
            AsmItem::AluImm32 {
                op, val, fixed_words, ..
            } => {
                let fw = eff_pin(*fixed_words);
                let n = match op {
                    AluOp::Add | AluOp::Sub => encode_uimm6_w(*op, 0, *val, fw).len(),
                    _ => encode_simm6_w(*op, 0, *val as i32, fw).len(),
                };
                n * 2
            }
            AsmItem::Branch { .. } => br_w * 2,
            AsmItem::LoadDisp {
                disp, fixed_words, ..
            }
            | AsmItem::StoreDisp {
                disp, fixed_words, ..
            }
            | AsmItem::BitDisp {
                disp, fixed_words, ..
            } => (encode_disp_prefix_w(*disp, eff_pin(*fixed_words)).len() + 1) * 2,
            AsmItem::LoadSpOff {
                size,
                off: so,
                fixed_words,
                ..
            }
            | AsmItem::StoreSpOff {
                size,
                off: so,
                fixed_words,
                ..
            } => encode_sp_mem_w(*size, 0, *so, false, eff_pin(*fixed_words)).len() * 2,
            AsmItem::Align(a) => {
                if *a > 1 {
                    let rem = off % *a;
                    if rem != 0 { *a - rem } else { 0 }
                } else {
                    0
                }
            }
            AsmItem::DataBytes(b) => b.len(),
            AsmItem::DataU16s(v) => v.len() * 2,
            AsmItem::DataU32s(v) => v.len() * 4,
            AsmItem::SymAddr32(_) | AsmItem::SymAddr32Addend { .. } => 4,
        }
    };

    // Fixed-point relaxation loop
    let mut converged = false;
    for _pass in 0..16 {
        symbols.clear();
        // Place .rodata right after .text (4-byte aligned)
        let ro_vma = (cfg.text_vma + sec_sizes[3] as u32 + 3) & !3;
        sections[4].vma = ro_vma;
        sections[4].lma = ro_vma;

        for (si, ps) in sections.iter().enumerate() {
            let mut off = 0usize;
            for (ii, item) in ps.sec.items.iter().enumerate() {
                if let AsmItem::Label(name) = item {
                    if symbols.insert(name.clone(), ps.vma + off as u32).is_some() {
                        return Err(LinkError::DuplicateSymbol {
                            name: name.clone(),
                            section: ps.name,
                        });
                    }
                } else {
                    off += item_size_bytes(item, off, br_widths[si][ii]);
                }
            }
            sec_sizes[si] = off;
        }

        // Check if any branch needs wider encoding or .rodata moved
        let mut changed = false;
        let next_ro_vma = (cfg.text_vma + sec_sizes[3] as u32 + 3) & !3;
        if next_ro_vma != sections[4].vma {
            changed = true;
        }
        for (si, ps) in sections.iter().enumerate() {
            let mut off = 0usize;
            for (ii, item) in ps.sec.items.iter().enumerate() {
                let old_w = br_widths[si][ii];
                match item {
                    AsmItem::Branch {
                        target, fixed_words, ..
                    } => {
                        let &t_pc = symbols.get(target).ok_or_else(|| LinkError::UndefinedSymbol {
                            name: target.clone(),
                            section: ps.name,
                        })?;
                        let need = min_branch_words(ps.vma + off as u32, t_pc);
                        if let Some(fw) = eff_pin(*fixed_words) {
                            if need > usize::from(fw) {
                                return Err(LinkError::BranchOutOfRange {
                                    target: target.clone(),
                                    from: ps.vma + off as u32,
                                    words: usize::from(fw),
                                    need_words: need,
                                });
                            }
                        } else if need > old_w {
                            br_widths[si][ii] = need;
                            changed = true;
                        }
                    }
                    AsmItem::LoadSym {
                        sym,
                        addend,
                        fixed_words,
                        ..
                    } => {
                        let &base = symbols.get(sym).ok_or_else(|| LinkError::UndefinedSymbol {
                            name: sym.clone(),
                            section: ps.name,
                        })?;
                        let u = base.wrapping_add(*addend as u32);
                        let need = encode_simm6_w(AluOp::Mov, 0, u as i32, None).len();
                        if eff_pin(*fixed_words).is_none() && need > old_w {
                            br_widths[si][ii] = need;
                            changed = true;
                        }
                    }
                    _ => {}
                }
                off += item_size_bytes(item, off, old_w);
            }
        }
        if !changed {
            converged = true;
            break;
        }
    }
    if !converged {
        return Err(LinkError::RelaxationDidNotConverge);
    }

    // Emit final 64 KiB SRAM image
    let mut sram = vec![0xFFu8; EDLA_SRAM_LEN];
    for (si, ps) in sections.iter().enumerate() {
        let lma_off = (ps.lma - 0x0200_0000) as usize;
        if sec_sizes[si] > ps.max_len || lma_off + sec_sizes[si] > EDLA_SRAM_LEN {
            return Err(LinkError::SectionOverflow {
                section: ps.name,
                size: sec_sizes[si],
                lma: ps.lma,
                max_len: ps.max_len,
            });
        }
        let mut out = Vec::with_capacity(sec_sizes[si]);
        for (ii, item) in ps.sec.items.iter().enumerate() {
            match item {
                AsmItem::Label(_) | AsmItem::DelaySlotError(_) => {}
                AsmItem::Raw(insn) => out.extend_from_slice(&insn.encode().to_le_bytes()),
                AsmItem::LoadImm32 { rd, val, fixed_words } => {
                    for w in encode_simm6_w(AluOp::Mov, *rd, *val as i32, eff_pin(*fixed_words)) {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::LoadSym { rd, sym, addend, .. } => {
                    let &base = symbols.get(sym).ok_or_else(|| LinkError::UndefinedSymbol {
                        name: sym.clone(),
                        section: ps.name,
                    })?;
                    let u = base.wrapping_add(*addend as u32);
                    let nwords = br_widths[si][ii] as u8;
                    let ws = encode_simm6_w(AluOp::Mov, *rd, u as i32, Some(nwords));
                    for w in ws {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::AluImm32 {
                    op,
                    rd,
                    val,
                    fixed_words,
                } => {
                    let fw = eff_pin(*fixed_words);
                    let ws = match op {
                        AluOp::Add | AluOp::Sub => encode_uimm6_w(*op, *rd, *val, fw),
                        _ => encode_simm6_w(*op, *rd, *val as i32, fw),
                    };
                    for w in ws {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::Branch {
                    cond,
                    target,
                    is_call,
                    delayed,
                    ..
                } => {
                    let &t_pc = symbols.get(target).ok_or_else(|| LinkError::UndefinedSymbol {
                        name: target.clone(),
                        section: ps.name,
                    })?;
                    let nwords = br_widths[si][ii];
                    let branch_insn_pc = ps.vma + out.len() as u32 + ((nwords - 1) * 2) as u32;
                    for w in encode_branch(*cond, *is_call, *delayed, branch_insn_pc, t_pc, target, nwords)? {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::LoadDisp {
                    size,
                    rd,
                    rb,
                    disp,
                    fixed_words,
                } => {
                    for w in encode_disp_prefix_w(*disp, eff_pin(*fixed_words)) {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                    let tail = Insn::LoadRb {
                        size: *size,
                        rd: *rd,
                        rb: *rb,
                        post_inc: false,
                    }
                    .encode();
                    out.extend_from_slice(&tail.to_le_bytes());
                }
                AsmItem::StoreDisp {
                    size,
                    rb,
                    rs,
                    disp,
                    fixed_words,
                } => {
                    for w in encode_disp_prefix_w(*disp, eff_pin(*fixed_words)) {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                    let tail = Insn::StoreRb {
                        size: *size,
                        rb: *rb,
                        rs: *rs,
                        post_inc: false,
                    }
                    .encode();
                    out.extend_from_slice(&tail.to_le_bytes());
                }
                AsmItem::LoadSpOff {
                    size,
                    rd,
                    off,
                    fixed_words,
                } => {
                    for w in encode_sp_mem_w(*size, *rd, *off, false, eff_pin(*fixed_words)) {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::StoreSpOff {
                    size,
                    rs,
                    off,
                    fixed_words,
                } => {
                    for w in encode_sp_mem_w(*size, *rs, *off, true, eff_pin(*fixed_words)) {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::BitDisp {
                    op,
                    rb,
                    bit,
                    disp,
                    fixed_words,
                } => {
                    for w in encode_disp_prefix_w(*disp, eff_pin(*fixed_words)) {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                    let tail = Insn::BitMem {
                        op: *op,
                        rb: *rb,
                        bit: *bit,
                    }
                    .encode();
                    out.extend_from_slice(&tail.to_le_bytes());
                }
                AsmItem::Align(a) => {
                    if *a > 1 {
                        while out.len() % *a != 0 {
                            out.push(0);
                        }
                    }
                }
                AsmItem::DataBytes(b) => out.extend_from_slice(b),
                AsmItem::DataU16s(v) => {
                    for &h in v {
                        out.extend_from_slice(&h.to_le_bytes());
                    }
                }
                AsmItem::DataU32s(v) => {
                    for &w in v {
                        out.extend_from_slice(&w.to_le_bytes());
                    }
                }
                AsmItem::SymAddr32(sym) => {
                    let &addr = symbols.get(sym).ok_or_else(|| LinkError::UndefinedSymbol {
                        name: sym.clone(),
                        section: ps.name,
                    })?;
                    out.extend_from_slice(&addr.to_le_bytes());
                }
                AsmItem::SymAddr32Addend { sym, addend } => {
                    let &addr = symbols.get(sym).ok_or_else(|| LinkError::UndefinedSymbol {
                        name: sym.clone(),
                        section: ps.name,
                    })?;
                    out.extend_from_slice(&addr.wrapping_add(*addend as u32).to_le_bytes());
                }
            }
        }
        assert_eq!(out.len(), sec_sizes[si], "section {} size mismatch", ps.name);
        sram[lma_off..lma_off + out.len()].copy_from_slice(&out);
    }

    let edla = pack_edla_container(&sram, cfg.edla_trailer);
    let total_used_bytes = (sections[4].lma - 0x0200_0000) as usize + sec_sizes[4];
    Ok(LinkedImage {
        edla,
        sram_64k: sram,
        symbols,
        iram_isr_bytes: sec_sizes[2],
        total_used_bytes,
    })
}

/// Link a GT-X820 firmware image and run static assembly audits:
/// - counts width pins (`*_w`/`*_dw`) and flags any redundant pin whose minimal encoding already matches
/// - reports defined global (non-local) symbols that are never referenced anywhere
/// - checks per-function `pushn`/`popn`, `push`/`pop`, and `sub_sp`/`add_sp` stack balance
pub fn audit_v600_firmware(
    vectors: &Section,
    boot: &Section,
    iram_isr: &Section,
    text: &Section,
    rodata: &Section,
    cfg: LinkConfig,
) -> Result<(LinkedImage, LinkAudit), LinkError> {
    let img = link_v600_firmware_with_config(vectors, boot, iram_isr, text, rodata, cfg)?;
    let mut audit = LinkAudit::default();

    let all_sections: [(&'static str, &Section); 5] = [
        (".vectors", vectors),
        (".boot", boot),
        (".iram_isr", iram_isr),
        (".text", text),
        (".rodata", rodata),
    ];

    // 1. Collect all referenced symbols across every section.
    let mut referenced = std::collections::BTreeSet::<String>::new();
    for &(_, sec) in &all_sections {
        for item in &sec.items {
            match item {
                AsmItem::LoadSym { sym, .. }
                | AsmItem::Branch { target: sym, .. }
                | AsmItem::SymAddr32(sym)
                | AsmItem::SymAddr32Addend { sym, .. } => {
                    referenced.insert(sym.clone());
                }
                _ => {}
            }
        }
    }

    for &(sec_name, sec) in &all_sections {
        for item in &sec.items {
            if let AsmItem::Label(name) = item
                && !name.starts_with("__local_")
                && !referenced.contains(name)
            {
                audit.unreferenced_symbols.push((sec_name, name.clone()));
            }
        }
    }

    // 2. Audit width pins at resolved PCs.
    let sec_vmas: [(&'static str, u32, &Section); 4] = [
        (".boot", 0x0200_0400, boot),
        (".iram_isr", 0x0000_0700, iram_isr),
        (".text", cfg.text_vma, text),
        (".rodata", 0, rodata),
    ];
    for &(sec_name, base_vma, sec) in &sec_vmas {
        let mut nearest = String::from("<start>");
        let mut off = 0usize;
        for item in &sec.items {
            if let AsmItem::Label(name) = item {
                if !name.starts_with("__local_") {
                    nearest = name.clone();
                }
                if let Some(&pc) = img.symbols.get(name)
                    && sec_name != ".rodata"
                {
                    off = (pc - base_vma) as usize;
                }
                continue;
            }
            let pc = base_vma.wrapping_add(off as u32);
            match item {
                AsmItem::Branch {
                    target, fixed_words, ..
                } => {
                    let t_pc = img.symbols[target];
                    let need = min_branch_words(pc, t_pc);
                    let actual_w = if let Some(fw) = fixed_words {
                        audit.total_width_pins += 1;
                        if usize::from(*fw) == need {
                            audit.redundant_width_pins.push(RedundantPin {
                                section: sec_name,
                                nearest_symbol: nearest.clone(),
                                pc,
                                pinned_words: *fw,
                                kind: "branch",
                            });
                        }
                        usize::from(*fw)
                    } else {
                        need
                    };
                    off += actual_w * 2;
                }
                AsmItem::LoadImm32 { val, fixed_words, .. } => {
                    let min_w = encode_simm6_w(AluOp::Mov, 0, *val as i32, None).len();
                    let actual_w = encode_simm6_w(AluOp::Mov, 0, *val as i32, *fixed_words).len();
                    if let Some(fw) = fixed_words {
                        audit.total_width_pins += 1;
                        if usize::from(*fw) == min_w {
                            audit.redundant_width_pins.push(RedundantPin {
                                section: sec_name,
                                nearest_symbol: nearest.clone(),
                                pc,
                                pinned_words: *fw,
                                kind: "ld_imm",
                            });
                        }
                    }
                    off += actual_w * 2;
                }
                AsmItem::LoadSym {
                    sym,
                    addend,
                    fixed_words,
                    ..
                } => {
                    let u = img.symbols[sym].wrapping_add(*addend as u32);
                    let min_w = encode_simm6_w(AluOp::Mov, 0, u as i32, None).len();
                    let actual_w = if let Some(fw) = fixed_words {
                        audit.total_width_pins += 1;
                        if usize::from(*fw) == min_w {
                            audit.redundant_width_pins.push(RedundantPin {
                                section: sec_name,
                                nearest_symbol: nearest.clone(),
                                pc,
                                pinned_words: *fw,
                                kind: "ld_sym",
                            });
                        }
                        usize::from(*fw)
                    } else {
                        min_w
                    };
                    off += actual_w * 2;
                }
                AsmItem::AluImm32 {
                    op, val, fixed_words, ..
                } => {
                    let min_w = match op {
                        AluOp::Add | AluOp::Sub => encode_uimm6_w(*op, 0, *val, None).len(),
                        _ => encode_simm6_w(*op, 0, *val as i32, None).len(),
                    };
                    let actual_w = match op {
                        AluOp::Add | AluOp::Sub => encode_uimm6_w(*op, 0, *val, *fixed_words).len(),
                        _ => encode_simm6_w(*op, 0, *val as i32, *fixed_words).len(),
                    };
                    if let Some(fw) = fixed_words {
                        audit.total_width_pins += 1;
                        if usize::from(*fw) == min_w {
                            audit.redundant_width_pins.push(RedundantPin {
                                section: sec_name,
                                nearest_symbol: nearest.clone(),
                                pc,
                                pinned_words: *fw,
                                kind: "alu_imm",
                            });
                        }
                    }
                    off += actual_w * 2;
                }
                AsmItem::LoadDisp {
                    disp, fixed_words, ..
                }
                | AsmItem::StoreDisp {
                    disp, fixed_words, ..
                }
                | AsmItem::BitDisp {
                    disp, fixed_words, ..
                } => {
                    let min_w = encode_disp_prefix_w(*disp, None).len() + 1;
                    let actual_w = encode_disp_prefix_w(*disp, *fixed_words).len() + 1;
                    if let Some(fw) = fixed_words {
                        audit.total_width_pins += 1;
                        if usize::from(*fw) == min_w {
                            audit.redundant_width_pins.push(RedundantPin {
                                section: sec_name,
                                nearest_symbol: nearest.clone(),
                                pc,
                                pinned_words: *fw,
                                kind: "disp",
                            });
                        }
                    }
                    off += actual_w * 2;
                }
                AsmItem::LoadSpOff {
                    size,
                    off: so,
                    fixed_words,
                    ..
                }
                | AsmItem::StoreSpOff {
                    size,
                    off: so,
                    fixed_words,
                    ..
                } => {
                    let min_w = encode_sp_mem_w(*size, 0, *so, false, None).len();
                    let actual_w = encode_sp_mem_w(*size, 0, *so, false, *fixed_words).len();
                    if let Some(fw) = fixed_words {
                        audit.total_width_pins += 1;
                        if usize::from(*fw) == min_w {
                            audit.redundant_width_pins.push(RedundantPin {
                                section: sec_name,
                                nearest_symbol: nearest.clone(),
                                pc,
                                pinned_words: *fw,
                                kind: "sp_mem",
                            });
                        }
                    }
                    off += actual_w * 2;
                }
                AsmItem::Raw(_) => off += 2,
                AsmItem::Align(a) if *a > 1 => {
                    let rem = off % *a;
                    if rem != 0 {
                        off += *a - rem;
                    }
                }
                AsmItem::DataBytes(b) => off += b.len(),
                AsmItem::DataU16s(v) => off += v.len() * 2,
                AsmItem::DataU32s(v) => off += v.len() * 4,
                AsmItem::SymAddr32(_) | AsmItem::SymAddr32Addend { .. } => off += 4,
                AsmItem::Label(_) | AsmItem::DelaySlotError(_) | AsmItem::Align(_) => {}
            }
        }
    }

    // 3. Static per-function stack-balance check on code sections.
    for &(sec_name, sec) in &[(".iram_isr", iram_isr), (".text", text)] {
        let mut cur_fn: Option<String> = None;
        let mut pushn_regs: Vec<u8> = Vec::new();
        let mut popn_regs: Vec<u8> = Vec::new();
        let mut sub_sp_total: i32 = 0;
        let mut add_sp_total: i32 = 0;
        let mut has_ret = false;

        let flush = |cur_fn: &Option<String>,
                     pushn_regs: &[u8],
                     popn_regs: &[u8],
                     sub_sp_total: i32,
                     add_sp_total: i32,
                     has_ret: bool,
                     out: &mut Vec<StackImbalance>| {
            let Some(sym) = cur_fn else { return };
            if !has_ret {
                return;
            }
            if pushn_regs.is_empty() && !popn_regs.is_empty() {
                out.push(StackImbalance {
                    section: sec_name,
                    symbol: sym.clone(),
                    detail: format!("popn without pushn ({popn_regs:?})"),
                });
            } else if !pushn_regs.is_empty() && popn_regs.is_empty() {
                out.push(StackImbalance {
                    section: sec_name,
                    symbol: sym.clone(),
                    detail: format!("pushn without popn ({pushn_regs:?})"),
                });
            } else if pushn_regs.len() == 1 && popn_regs.iter().any(|r| *r != pushn_regs[0]) {
                out.push(StackImbalance {
                    section: sec_name,
                    symbol: sym.clone(),
                    detail: format!("pushn({:?}) mismatched with popn({:?})", pushn_regs, popn_regs),
                });
            }
            if (sub_sp_total > 0) != (add_sp_total > 0) {
                out.push(StackImbalance {
                    section: sec_name,
                    symbol: sym.clone(),
                    detail: format!("sub_sp={sub_sp_total} vs add_sp={add_sp_total}"),
                });
            }
        };

        for item in &sec.items {
            match item {
                AsmItem::Label(name) if !name.starts_with("__local_") => {
                    // Only start a new function frame if the previous block ended with a ret/reti/jp
                    // or if this label is not an internal jump-table target.
                    let is_internal_jt_target = name.starts_with("dispatch_")
                        || name.starts_with("busy_")
                        || name.starts_with("cal_afe_")
                        || name.starts_with("afe_w_param_")
                        || name.starts_with("afe_r_param_")
                        || name.starts_with("ccd_mode_cfg_")
                        || name.starts_with("ccd_clk_trim_")
                        || name.starts_with("bt_rewind_step_")
                        || name.starts_with("bt_resume_step_")
                        || name.starts_with("step_mode_")
                        || name.starts_with("sram_read_")
                        || name.starts_with("sram_write_")
                        || name.starts_with("lamp_a2_")
                        || name.starts_with("usb_setup_");
                    if !is_internal_jt_target {
                        flush(
                            &cur_fn,
                            &pushn_regs,
                            &popn_regs,
                            sub_sp_total,
                            add_sp_total,
                            has_ret,
                            &mut audit.stack_imbalances,
                        );
                        cur_fn = Some(name.clone());
                        pushn_regs.clear();
                        popn_regs.clear();
                        sub_sp_total = 0;
                        add_sp_total = 0;
                        has_ret = false;
                    }
                }
                AsmItem::Raw(insn) => match insn {
                    Insn::Pushn(r) => pushn_regs.push(*r),
                    Insn::Popn(r) => popn_regs.push(*r),
                    Insn::SubSp(n) => sub_sp_total += i32::from(*n),
                    Insn::AddSp(n) => add_sp_total += i32::from(*n),
                    Insn::Ret { .. } | Insn::Reti => has_ret = true,
                    _ => {}
                },
                _ => {}
            }
        }
        flush(
            &cur_fn,
            &pushn_regs,
            &popn_regs,
            sub_sp_total,
            add_sp_total,
            has_ret,
            &mut audit.stack_imbalances,
        );
    }

    Ok((img, audit))
}

#[cfg(test)]
mod tests {
    use super::reg::*;
    use super::*;
    use crate::cpu::{Bus, Cpu};
    use crate::isa::SpecialReg;

    struct FlatRam {
        iram: Vec<u8>,
        sdram: Vec<u8>,
    }

    impl Bus for FlatRam {
        fn fetch16(&mut self, addr: u32) -> u16 {
            self.read16(addr, 0, addr)
        }
        fn read8(&mut self, addr: u32, _c: u64, _p: u32) -> u8 {
            if addr < 0x4000 {
                self.iram[addr as usize]
            } else if (0x0200_0000..0x0201_0000).contains(&addr) {
                self.sdram[(addr - 0x0200_0000) as usize]
            } else {
                0
            }
        }
        fn read16(&mut self, addr: u32, c: u64, p: u32) -> u16 {
            u16::from_le_bytes([self.read8(addr, c, p), self.read8(addr + 1, c, p)])
        }
        fn read32(&mut self, addr: u32, c: u64, p: u32) -> u32 {
            u32::from_le_bytes([
                self.read8(addr, c, p),
                self.read8(addr + 1, c, p),
                self.read8(addr + 2, c, p),
                self.read8(addr + 3, c, p),
            ])
        }
        fn write8(&mut self, addr: u32, val: u8, _c: u64, _p: u32) {
            if addr < 0x4000 {
                self.iram[addr as usize] = val;
            } else if (0x0200_0000..0x0201_0000).contains(&addr) {
                self.sdram[(addr - 0x0200_0000) as usize] = val;
            }
        }
        fn write16(&mut self, addr: u32, val: u16, c: u64, p: u32) {
            let b = val.to_le_bytes();
            self.write8(addr, b[0], c, p);
            self.write8(addr + 1, b[1], c, p);
        }
        fn write32(&mut self, addr: u32, val: u32, c: u64, p: u32) {
            let b = val.to_le_bytes();
            for (i, &byte) in b.iter().enumerate() {
                self.write8(addr + i as u32, byte, c, p);
            }
        }
    }

    #[test]
    fn assemble_link_and_execute_cross_section_call() {
        let mut vecs = Section::new();
        vecs.sym_addr32("reset");

        let mut boot = Section::new();
        boot.label("reset");
        boot.ld_imm(R15, 0x4000);
        boot.ld_to_sreg(SpecialReg::Sp, R15);
        boot.call_d("add_nums", |s| s.ld_imm(R5, 10));
        boot.halt();

        let mut text = Section::new();
        text.label("add_nums");
        let done = text.local();
        text.ld_imm(R4, 1000);
        text.add_i(R4, 224);
        text.br_d(Cond::Eq, done, |s| s.add(R4, R5));
        text.bind(done);
        text.ret();

        let img =
            link_v600_firmware(&vecs, &boot, &Section::new(), &text, &Section::new()).expect("link image");
        assert_eq!(img.edla.len(), 65_793);

        let mut ram = FlatRam {
            iram: vec![0; 0x4000],
            sdram: img.sram_64k,
        };
        let mut cpu = Cpu::new();
        cpu.reset_to_vector(&mut ram, 0x0200_0000);
        for _ in 0..100 {
            if cpu.step(&mut ram).is_err() {
                break;
            }
        }
        assert_eq!(cpu.r[4], 1234);
    }

    #[test]
    fn linker_rejects_duplicate_symbols() {
        let mut boot = Section::new();
        boot.label("dup");
        boot.nop();
        boot.label("dup");
        boot.nop();

        let err = link_v600_firmware(
            &Section::new(),
            &boot,
            &Section::new(),
            &Section::new(),
            &Section::new(),
        )
        .unwrap_err();
        assert_eq!(
            err,
            LinkError::DuplicateSymbol {
                name: "dup".into(),
                section: ".boot",
            }
        );
    }

    #[test]
    fn linker_rejects_invalid_delay_slots() {
        // Multi-word immediate (requires `ext`) in delay slot
        let mut boot = Section::new();
        boot.label("start");
        boot.jp_d("start", |s| s.ld_imm(R4, 0x1234));
        let err = link_v600_firmware(
            &Section::new(),
            &boot,
            &Section::new(),
            &Section::new(),
            &Section::new(),
        )
        .unwrap_err();
        assert!(matches!(
            err,
            LinkError::InvalidDelaySlot { section: ".boot", .. }
        ));

        // Control-flow instruction in delay slot
        let mut boot2 = Section::new();
        boot2.label("start");
        boot2.jp_d("start", |s| s.ret());
        let err2 = link_v600_firmware(
            &Section::new(),
            &boot2,
            &Section::new(),
            &Section::new(),
            &Section::new(),
        )
        .unwrap_err();
        assert!(matches!(
            err2,
            LinkError::InvalidDelaySlot { section: ".boot", .. }
        ));

        // Empty delay slot
        let mut boot3 = Section::new();
        boot3.label("start");
        boot3.jp_d("start", |_| {});
        let err3 = link_v600_firmware(
            &Section::new(),
            &boot3,
            &Section::new(),
            &Section::new(),
            &Section::new(),
        )
        .unwrap_err();
        assert!(matches!(
            err3,
            LinkError::InvalidDelaySlot { section: ".boot", .. }
        ));
    }

    #[test]
    fn jump_table_emits_exact_slots() {
        let mut boot = Section::new();
        boot.label("def");
        boot.nop();
        boot.label("op_a");
        boot.nop();
        boot.label("op_b");
        boot.nop();

        let mut rodata = Section::new();
        JumpTable::with_base(3, 5, "def")
            .case(3, "op_a")
            .range(5, 6, "op_b")
            .emit(&mut rodata);

        let img = link_v600_firmware(&Section::new(), &boot, &Section::new(), &Section::new(), &rodata)
            .expect("link");
        let ro_off = img.total_used_bytes - 20;
        let addrs: Vec<u32> = img.sram_64k[ro_off..ro_off + 20]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|&c| u32::from_le_bytes(c))
            .collect();
        assert_eq!(
            addrs,
            vec![
                img.symbols["op_a"],
                img.symbols["def"],
                img.symbols["op_b"],
                img.symbols["op_b"],
                img.symbols["def"],
            ]
        );
    }

    #[test]
    fn signed_byte_helpers_and_global_sym_audit() {
        const ENTRY: GlobalSym = GlobalSym::new("entry");
        const HELPER: GlobalSym = GlobalSym::new("helper");
        const DEAD: GlobalSym = GlobalSym::new("dead_fn");

        let mut vecs = Section::new();
        vecs.sym_addr32(ENTRY);

        let mut boot = Section::new();
        boot.label(ENTRY);
        boot.ld_i8(R4, !0x01); // 0xFFFF_FFFE -> 1 word simm6
        boot.and_i8(R4, !0x30); // -49 -> 2 words ext + and
        boot.or_i8(R4, 0x80); // -128 -> 2 words ext + or
        boot.call(HELPER);
        boot.halt();

        let mut text = Section::new();
        text.label(HELPER);
        text.pushn(R1);
        text.popn(R1);
        text.ret();
        text.label(DEAD);
        text.ret();

        let (_img, audit) = audit_v600_firmware(
            &vecs,
            &boot,
            &Section::new(),
            &text,
            &Section::new(),
            LinkConfig::default(),
        )
        .expect("audit");
        assert_eq!(audit.redundant_width_pins.len(), 0);
        assert_eq!(audit.stack_imbalances.len(), 0);
        assert_eq!(audit.unreferenced_symbols, vec![(".text", "dead_fn".to_string())]);
    }

    #[test]
    fn typed_symbols_and_register_bitflag_emitters() {
        const ENTRY: FnSym = FnSym::new("entry");
        const CALLEE: FnSym = FnSym::new("callee");
        const CASE_0: CaseSym = CaseSym::new("case_0");
        const JT: DataSym = DataSym::new("jt");

        const BASE_REG: Addr8 = Addr8::new(0x0037_FF00);
        const STAT_REG: Addr8 = Addr8::new(0x0037_FF14);
        const HALF_REG: Addr16 = Addr16::new(0x0037_FE00);
        const WORD_REG: Addr32 = Addr32::new(0x0000_0500);
        const STAT_BIT0: BitAddr = STAT_REG.bit(0);

        let mut typed = Section::new();
        typed.label(ENTRY);
        typed.load_u8(R4, BASE_REG);
        typed.store_u16(R5, HALF_REG, R4);
        typed.load_u32_via(R6, R5, WORD_REG);
        typed.set_bit(R5, STAT_BIT0);
        typed.ld_addr(R5, BASE_REG);
        typed.bclr_flag(R5, STAT_BIT0.from_base(BASE_REG));
        typed.ld_sym(R7, JT, 0);
        typed.call(CALLEE);
        typed.label(CASE_0);
        typed.halt();

        let mut raw = Section::new();
        raw.label("entry");
        raw.ld_imm(R4, 0x0037_FF00);
        raw.ld_ub(R4, R4);
        raw.ld_imm(R5, 0x0037_FE00);
        raw.st_h(R5, R4);
        raw.ld_imm(R5, 0x0000_0500);
        raw.ld_w(R6, R5);
        raw.ld_imm(R5, 0x0037_FF14);
        raw.bset(R5, 0, 0);
        raw.ld_imm(R5, 0x0037_FF00);
        raw.bclr(R5, 0x14, 0);
        raw.ld_sym(R7, "jt", 0);
        raw.call("callee");
        raw.label("case_0");
        raw.halt();

        let mut text = Section::new();
        text.label(CALLEE);
        text.ret();

        let mut rodata = Section::new();
        rodata.label(JT);
        JumpTable::new(1, CASE_0).emit(&mut rodata);

        let mut vecs = Section::new();
        vecs.sym_addr32(ENTRY);

        let img_typed =
            link_v600_firmware(&vecs, &typed, &Section::new(), &text, &rodata).expect("link typed");
        let img_raw = link_v600_firmware(&vecs, &raw, &Section::new(), &text, &rodata).expect("link raw");
        assert_eq!(img_typed.edla, img_raw.edla);
        assert_eq!(STAT_BIT0.mask(), 0x01);
        assert_eq!(STAT_BIT0.from_base(BASE_REG).disp(), 0x14);
    }
}
