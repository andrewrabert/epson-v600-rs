//! Exhaustive, compile-time-validated byte-range comparison map for `esfwA1.bin`.
//!
//! Every byte in `0..ESFW_A1_LEN` must be mapped to a named [`ByteRange`] and an
//! explicit [`CompareMode`]. Gaps, overlaps, out-of-bounds/empty ranges, and
//! duplicate names fail both at compile time (for [`ESFW_A1_RANGES`]) and at
//! runtime (for any custom range slice passed to [`compare_ranges`]).

use std::fmt;
use std::ops::Range;

/// Exact byte length of `blobs/esfwA1.bin` (256 B header + 64 KiB SRAM + 1 B trailer).
pub const ESFW_A1_LEN: usize = 0x10101;

/// How a byte range in the built firmware is compared against the oracle blob.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompareMode {
    /// Every byte in the range must match the oracle blob identically.
    Exact,
}

impl CompareMode {
    /// Canonical textual name of this comparison mode.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Exact => "exact",
        }
    }
}

impl fmt::Display for CompareMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// One half-open byte range `[start, end)` in `esfwA1.bin`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ByteRange {
    pub start: usize,
    pub end: usize,
    pub mode: CompareMode,
    pub name: &'static str,
}

impl ByteRange {
    /// Define a named byte range with an explicit comparison mode.
    pub const fn new(range: Range<usize>, mode: CompareMode, name: &'static str) -> Self {
        Self {
            start: range.start,
            end: range.end,
            mode,
            name,
        }
    }

    /// Byte length of this range.
    pub const fn len(&self) -> usize {
        self.end - self.start
    }

    /// Returns `true` if this range is empty (rejected by validation).
    pub const fn is_empty(&self) -> bool {
        self.start >= self.end
    }
}

/// Exhaustive partition of `blobs/esfwA1.bin` (`0x00000..0x10101`).
///
/// For payload bytes `[0x00100, 0x10100)`: `sram_addr = 0x0200_0000 + (file_offset - 0x00100)`.
pub const ESFW_A1_RANGES: &[ByteRange] = &[
    // EDLA container header (256 B)
    ByteRange::new(0x00000..0x00100, CompareMode::Exact, "edla_header"),
    // Exception & interrupt vector table: 72 x u32 function pointers (SRAM 0x0200_0000..0x0200_0120)
    ByteRange::new(0x00100..0x00220, CompareMode::Exact, "vectors"),
    ByteRange::new(0x00220..0x00500, CompareMode::Exact, "gap_vectors_to_boot"),
    // Cold/warm boot, IRAM BSS clear, .iram_isr copy & trap handlers (SRAM 0x0200_0400..0x0200_0566)
    ByteRange::new(0x00500..0x00666, CompareMode::Exact, "boot"),
    ByteRange::new(0x00666..0x01100, CompareMode::Exact, "gap_boot_to_iram_isr"),
    // Relocated zero-wait ISRs & hot loops (LMA 0x0200_1000..0x0200_1458, VMA 0x0000_0700..0x0000_0B58)
    ByteRange::new(0x01100..0x01558, CompareMode::Exact, "iram_isr"),
    ByteRange::new(0x01558..0x02100, CompareMode::Exact, "gap_iram_isr_to_text"),
    // Dead 29-instruction `ret` alignment sled at start of .text (SRAM 0x0200_2000..0x0200_203A)
    ByteRange::new(0x02100..0x0213A, CompareMode::Exact, "text_entry_ret_pad"),
    // Main S1C33 firmware code across 16 subsystem modules (SRAM 0x0200_203A..0x0200_D57C)
    ByteRange::new(0x0213A..0x0D67C, CompareMode::Exact, "text"),
    // .rodata: jump tables separated from pure hardware data tables (SRAM 0x0200_D57C..0x0200_F46C)
    ByteRange::new(0x0D67C..0x0D6B4, CompareMode::Exact, "rodata_jt_cal_lamp_pwm"),
    ByteRange::new(
        0x0D6B4..0x0D6D8,
        CompareMode::Exact,
        "rodata_fw_identity_and_bitmask",
    ),
    ByteRange::new(0x0D6D8..0x0DFA4, CompareMode::Exact, "rodata_jt_cmd_dispatch"),
    ByteRange::new(0x0DFA4..0x0E188, CompareMode::Exact, "rodata_hw_tables"),
    ByteRange::new(0x0E188..0x0ED8C, CompareMode::Exact, "rodata_homing_ramps"),
    ByteRange::new(0x0ED8C..0x0EE3C, CompareMode::Exact, "rodata_usb_descriptors"),
    ByteRange::new(0x0EE3C..0x0EE5C, CompareMode::Exact, "rodata_jt_ccd_clk_trim"),
    ByteRange::new(0x0EE5C..0x0F1AC, CompareMode::Exact, "rodata_tg_luts"),
    ByteRange::new(
        0x0F1AC..0x0F224,
        CompareMode::Exact,
        "rodata_jt_afe_ccd_backtrack",
    ),
    ByteRange::new(0x0F224..0x0F56C, CompareMode::Exact, "rodata_gamma_base_curves"),
    // Unused 0xFF tail padding to end of 64 KiB SRAM image (SRAM 0x0200_F46C..0x0201_0000)
    ByteRange::new(0x0F56C..0x10100, CompareMode::Exact, "gap_rodata_tail"),
    // On-disk EDLA trailer byte (0xF7 on disk; overwritten with 8-bit SRAM sum 0xD8 on `1B 06` upload)
    ByteRange::new(0x10100..0x10101, CompareMode::Exact, "edla_trailer"),
];

// Compile-time check: any gap, overlap, empty/OOB range, or duplicate name fails compilation.
const _: () = assert_valid_ranges(ESFW_A1_RANGES, ESFW_A1_LEN);

/// Validation error for an invalid or incomplete byte-range partition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeMapError {
    EmptyOrInvertedRange {
        name: &'static str,
        start: usize,
        end: usize,
    },
    OutOfBounds {
        name: &'static str,
        end: usize,
        total_len: usize,
    },
    DuplicateName {
        name: &'static str,
    },
    Overlap {
        first: &'static str,
        second: &'static str,
        start: usize,
        end: usize,
    },
    UncoveredRange {
        start: usize,
        end: usize,
    },
}

impl fmt::Display for RangeMapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyOrInvertedRange { name, start, end } => {
                write!(
                    f,
                    "range '{name}' is empty or inverted: 0x{start:05X}..0x{end:05X}"
                )
            }
            Self::OutOfBounds { name, end, total_len } => write!(
                f,
                "range '{name}' ends at 0x{end:05X}, exceeding file length 0x{total_len:05X}"
            ),
            Self::DuplicateName { name } => write!(f, "duplicate range name '{name}'"),
            Self::Overlap {
                first,
                second,
                start,
                end,
            } => write!(
                f,
                "ranges '{first}' and '{second}' overlap at 0x{start:05X}..0x{end:05X}"
            ),
            Self::UncoveredRange { start, end } => write!(
                f,
                "unmapped byte range 0x{start:05X}..0x{end:05X} ({} bytes)",
                end - start
            ),
        }
    }
}

impl std::error::Error for RangeMapError {}

const fn str_eq(a: &str, b: &str) -> bool {
    let a = a.as_bytes();
    let b = b.as_bytes();
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

/// Validate that `ranges` is an ordered, contiguous, non-overlapping partition
/// covering every byte in `0..total_len` with unique names.
pub const fn validate_ranges(ranges: &[ByteRange], total_len: usize) -> Result<(), RangeMapError> {
    let mut cursor = 0usize;
    let mut i = 0usize;

    while i < ranges.len() {
        let r = ranges[i];
        if r.start >= r.end {
            return Err(RangeMapError::EmptyOrInvertedRange {
                name: r.name,
                start: r.start,
                end: r.end,
            });
        }
        if r.end > total_len {
            return Err(RangeMapError::OutOfBounds {
                name: r.name,
                end: r.end,
                total_len,
            });
        }

        let mut j = 0usize;
        while j < i {
            if str_eq(ranges[j].name, r.name) {
                return Err(RangeMapError::DuplicateName { name: r.name });
            }
            j += 1;
        }

        if r.start < cursor {
            let prev = ranges[i - 1];
            let overlap_end = if prev.end < r.end { prev.end } else { r.end };
            return Err(RangeMapError::Overlap {
                first: prev.name,
                second: r.name,
                start: r.start,
                end: overlap_end,
            });
        }
        if r.start > cursor {
            return Err(RangeMapError::UncoveredRange {
                start: cursor,
                end: r.start,
            });
        }

        cursor = r.end;
        i += 1;
    }

    if cursor < total_len {
        return Err(RangeMapError::UncoveredRange {
            start: cursor,
            end: total_len,
        });
    }

    Ok(())
}

/// Compile-time assertion that `ranges` validly partitions `0..total_len`.
pub const fn assert_valid_ranges(ranges: &[ByteRange], total_len: usize) {
    match validate_ranges(ranges, total_len) {
        Ok(()) => {}
        Err(RangeMapError::EmptyOrInvertedRange { .. }) => {
            panic!("range map contains an empty or inverted range");
        }
        Err(RangeMapError::OutOfBounds { .. }) => {
            panic!("range map extends past total file length");
        }
        Err(RangeMapError::DuplicateName { .. }) => {
            panic!("range map contains a duplicate range name");
        }
        Err(RangeMapError::Overlap { .. }) => {
            panic!("range map contains overlapping or out-of-order ranges");
        }
        Err(RangeMapError::UncoveredRange { .. }) => {
            panic!("range map does not cover every byte of the file");
        }
    }
}

/// One range that failed comparison against the oracle blob.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RangeMismatch {
    pub name: &'static str,
    pub mode: CompareMode,
    pub start: usize,
    pub end: usize,
    pub diff_bytes: usize,
    pub first_offset: usize,
    pub built_byte: u8,
    pub oracle_byte: u8,
}

impl fmt::Display for RangeMismatch {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "range '{}' (0x{:05X}..0x{:05X}, mode={}): {} differing bytes, first at file 0x{:05X}",
            self.name, self.start, self.end, self.mode, self.diff_bytes, self.first_offset,
        )?;
        if (0x00100..0x10100).contains(&self.first_offset) {
            write!(f, " / SRAM 0x{:08X}", 0x0200_0000 + self.first_offset - 0x00100)?;
        }
        write!(
            f,
            " (built=0x{:02X}, oracle=0x{:02X})",
            self.built_byte, self.oracle_byte
        )
    }
}

/// Failure returned by [`compare_ranges`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CompareError {
    InvalidMap(RangeMapError),
    LengthMismatch { built_len: usize, oracle_len: usize },
    Mismatches(Vec<RangeMismatch>),
}

impl fmt::Display for CompareError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMap(err) => write!(f, "invalid range map: {err}"),
            Self::LengthMismatch {
                built_len,
                oracle_len,
            } => write!(
                f,
                "image length mismatch: built={built_len} bytes, oracle={oracle_len} bytes"
            ),
            Self::Mismatches(items) => {
                writeln!(f, "{} range(s) failed comparison:", items.len())?;
                for item in items {
                    writeln!(f, "  - {item}")?;
                }
                Ok(())
            }
        }
    }
}

impl std::error::Error for CompareError {}

/// Summary of a successful range-by-range comparison.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CompareReport {
    pub ranges_checked: usize,
    pub bytes_checked: usize,
}

/// Validate `ranges` covers all bytes of `oracle` and compare `built` against
/// `oracle` strictly according to each mapped range's [`CompareMode`].
pub fn compare_ranges(
    ranges: &[ByteRange],
    built: &[u8],
    oracle: &[u8],
) -> Result<CompareReport, CompareError> {
    if built.len() != oracle.len() {
        return Err(CompareError::LengthMismatch {
            built_len: built.len(),
            oracle_len: oracle.len(),
        });
    }
    validate_ranges(ranges, oracle.len()).map_err(CompareError::InvalidMap)?;

    let mut mismatches = Vec::new();
    let mut bytes_checked = 0usize;

    for range in ranges {
        let b = &built[range.start..range.end];
        let o = &oracle[range.start..range.end];
        match range.mode {
            CompareMode::Exact => {
                if b != o {
                    let first_rel = b.iter().zip(o.iter()).position(|(x, y)| x != y).unwrap();
                    let diff_bytes = b.iter().zip(o.iter()).filter(|(x, y)| x != y).count();
                    mismatches.push(RangeMismatch {
                        name: range.name,
                        mode: range.mode,
                        start: range.start,
                        end: range.end,
                        diff_bytes,
                        first_offset: range.start + first_rel,
                        built_byte: b[first_rel],
                        oracle_byte: o[first_rel],
                    });
                }
            }
        }
        bytes_checked += range.len();
    }

    if mismatches.is_empty() {
        Ok(CompareReport {
            ranges_checked: ranges.len(),
            bytes_checked,
        })
    } else {
        Err(CompareError::Mismatches(mismatches))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_uncovered_start_middle_and_tail() {
        assert_eq!(
            validate_ranges(&[ByteRange::new(0x04..0x10, CompareMode::Exact, "rest")], 0x10),
            Err(RangeMapError::UncoveredRange { start: 0, end: 0x04 })
        );
        assert_eq!(
            validate_ranges(
                &[
                    ByteRange::new(0x00..0x04, CompareMode::Exact, "a"),
                    ByteRange::new(0x08..0x10, CompareMode::Exact, "b"),
                ],
                0x10,
            ),
            Err(RangeMapError::UncoveredRange {
                start: 0x04,
                end: 0x08,
            })
        );
        assert_eq!(
            validate_ranges(&[ByteRange::new(0x00..0x08, CompareMode::Exact, "a")], 0x10),
            Err(RangeMapError::UncoveredRange {
                start: 0x08,
                end: 0x10,
            })
        );
        assert_eq!(
            validate_ranges(&[], 0x10),
            Err(RangeMapError::UncoveredRange { start: 0, end: 0x10 })
        );
    }

    #[test]
    fn rejects_overlap_bounds_empty_and_duplicate() {
        assert_eq!(
            validate_ranges(
                &[
                    ByteRange::new(0x00..0x0A, CompareMode::Exact, "a"),
                    ByteRange::new(0x08..0x10, CompareMode::Exact, "b"),
                ],
                0x10,
            ),
            Err(RangeMapError::Overlap {
                first: "a",
                second: "b",
                start: 0x08,
                end: 0x0A,
            })
        );
        assert_eq!(
            validate_ranges(&[ByteRange::new(0x00..0x12, CompareMode::Exact, "a")], 0x10),
            Err(RangeMapError::OutOfBounds {
                name: "a",
                end: 0x12,
                total_len: 0x10,
            })
        );
        assert_eq!(
            validate_ranges(&[ByteRange::new(0x04..0x04, CompareMode::Exact, "a")], 0x10),
            Err(RangeMapError::EmptyOrInvertedRange {
                name: "a",
                start: 0x04,
                end: 0x04,
            })
        );
        assert_eq!(
            validate_ranges(
                &[
                    ByteRange::new(0x00..0x08, CompareMode::Exact, "dup"),
                    ByteRange::new(0x08..0x10, CompareMode::Exact, "dup"),
                ],
                0x10,
            ),
            Err(RangeMapError::DuplicateName { name: "dup" })
        );
    }

    #[test]
    fn compares_each_range_and_reports_failing_range() {
        const MAP: &[ByteRange] = &[
            ByteRange::new(0..4, CompareMode::Exact, "header"),
            ByteRange::new(4..8, CompareMode::Exact, "payload"),
        ];
        let oracle = [1u8, 2, 3, 4, 5, 6, 7, 8];
        assert_eq!(
            compare_ranges(MAP, &oracle, &oracle),
            Ok(CompareReport {
                ranges_checked: 2,
                bytes_checked: 8,
            })
        );

        let mut built = oracle;
        built[6] = 0xFF;
        assert_eq!(
            compare_ranges(MAP, &built, &oracle),
            Err(CompareError::Mismatches(vec![RangeMismatch {
                name: "payload",
                mode: CompareMode::Exact,
                start: 4,
                end: 8,
                diff_bytes: 1,
                first_offset: 6,
                built_byte: 0xFF,
                oracle_byte: 7,
            }]))
        );
    }
}
