//! Byte-exact Seiko Epson S1C33 PE Core Rust firmware for the Epson Perfection
//! V600 Photo (`GT-X820`, USB `04b8:013a`).
//!
//! All firmware code, interrupt vectors, zero-wait relocated IRAM ISRs,
//! symbolic jump tables, and `.rodata` hardware tables are authored in pure
//! Rust via the typed [`s1c33::asm`] DSL and linked into a **65,793-byte
//! byte-for-bit identical** `EDLA` image matching `blobs/esfwA1.bin`.

pub mod boot;
pub mod compare;
pub mod iram_isr;
pub mod regs;
pub mod sym;
pub mod tables;
mod text;

use s1c33::asm::{
    LinkAudit, LinkConfig, LinkError, LinkedImage, Section, audit_v600_firmware,
    link_v600_firmware_with_config,
};

/// Build the `.boot` startup and trap handlers (`0x0200_0400..0x0200_0566`).
fn build_boot() -> Section {
    let mut s = Section::new();
    boot::emit_boot(&mut s);
    s
}

/// Build the `.iram_isr` zero-wait internal SRAM handlers (LMA `0x0200_1000`, VMA `0x0000_0700`).
fn build_iram_isr() -> Section {
    let mut s = Section::new();
    iram_isr::emit_iram_isr(&mut s);
    s
}

/// Assemble and link the complete GT-X820 S1C33 firmware image (`esfwA1.bin`).
pub fn build_firmware() -> Result<LinkedImage, LinkError> {
    let vecs = boot::build_vectors();
    let boot_sec = build_boot();
    let iram_sec = build_iram_isr();
    let text_sec = text::build_text();
    let rodata_sec = tables::build_rodata();
    link_v600_firmware_with_config(
        &vecs,
        &boot_sec,
        &iram_sec,
        &text_sec,
        &rodata_sec,
        LinkConfig::esfw_a1_exact(),
    )
}

/// Assemble, link, and statically audit the GT-X820 S1C33 firmware image.
pub fn audit_firmware() -> Result<(LinkedImage, LinkAudit), LinkError> {
    let vecs = boot::build_vectors();
    let boot_sec = build_boot();
    let iram_sec = build_iram_isr();
    let text_sec = text::build_text();
    let rodata_sec = tables::build_rodata();
    audit_v600_firmware(
        &vecs,
        &boot_sec,
        &iram_sec,
        &text_sec,
        &rodata_sec,
        LinkConfig::esfw_a1_exact(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::compare::{ESFW_A1_RANGES, compare_ranges};

    #[test]
    fn firmware_matches_esfw_a1_by_range() {
        let img = build_firmware().expect("build V600 S1C33 firmware");
        let oracle_path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../blobs/esfwA1.bin");
        let oracle = std::fs::read(oracle_path).expect("read blobs/esfwA1.bin");

        let report = compare_ranges(ESFW_A1_RANGES, &img.edla, &oracle)
            .unwrap_or_else(|e| panic!("firmware range comparison failed:\n{e}"));

        let upload_sum = img.sram_64k.iter().fold(0u8, |a, &b| a.wrapping_add(b));
        eprintln!(
            "Range-mapped V600 S1C33 firmware verified: {} ranges / {} bytes matched! (used={} B, iram_isr={} B, upload_sum=0x{:02X})",
            report.ranges_checked, report.bytes_checked, img.total_used_bytes, img.iram_isr_bytes, upload_sum,
        );
    }

    #[test]
    fn firmware_static_audit_passes() {
        let (img, audit) = audit_firmware().expect("audit V600 firmware");
        assert_eq!(
            audit.stack_imbalances,
            Vec::new(),
            "all firmware functions must have balanced stack frames"
        );
        assert_eq!(
            audit.total_width_pins, 35,
            "only strictly required cc33 width pins should remain"
        );
        assert!(
            audit.redundant_width_pins.len() <= 1,
            "unexpected redundant width pins: {:?}",
            audit.redundant_width_pins
        );
        // Only the 2 preserved dead stubs and 3 contiguous `.rodata` slices should be unreferenced.
        let expected_unreferenced = vec![
            (".text", "text_entry_ret_pad".to_string()),
            (".text", "hw_usb_aux_84e_bit4_clr_r5".to_string()),
            (".rodata", "HOMING_RAMP_FBF_REV_256".to_string()),
            (".rodata", "HOMING_RAMP_TPU_REV_256".to_string()),
            (".rodata", "TG_BANK1_TAIL_PAD".to_string()),
        ];
        assert_eq!(audit.unreferenced_symbols, expected_unreferenced);

        // Verify relaxed build (dropping cc33 width pins) also links cleanly.
        let relaxed_cfg = LinkConfig {
            respect_width_pins: false,
            ..LinkConfig::esfw_a1_exact()
        };
        let relaxed = link_v600_firmware_with_config(
            &boot::build_vectors(),
            &build_boot(),
            &build_iram_isr(),
            &text::build_text(),
            &tables::build_rodata(),
            relaxed_cfg,
        )
        .expect("relaxed build");
        assert!(relaxed.total_used_bytes < img.total_used_bytes);
        eprintln!(
            "Audit ok: exact={} B, relaxed={} B (cc33 non-minimal padding = {} B, pins={})",
            img.total_used_bytes,
            relaxed.total_used_bytes,
            img.total_used_bytes - relaxed.total_used_bytes,
            audit.total_width_pins,
        );
    }
}
