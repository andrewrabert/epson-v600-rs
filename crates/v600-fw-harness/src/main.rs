//! CLI runner for the offline S1C33 firmware differential test harness.
//!
//! Builds the clean-room S1C33 firmware (`v600-fw`), compares it lockstep
//! against `blobs/esfwA1.bin` across full FBF & TPU scans, and prints
//! binary budget, stack watermark, ISR cycle ceiling, and basic-block coverage.

use std::process::ExitCode;

use esint_v600::driver::{ColorMode, GammaConfig, ScanSource};
use v600_fw_harness::diff::{LockstepPair, make_scan_cfg, make_test_gamma_lut, run_driver_scan_matrix};
use v600_harness::types::SceneKind;

fn main() -> ExitCode {
    let oracle_path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../blobs/esfwA1.bin");
    let oracle_edla = match std::fs::read(oracle_path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("error reading oracle {oracle_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let cand_img = match v600_fw::build_firmware() {
        Ok(img) => img,
        Err(e) => {
            eprintln!("error building clean-room v600-fw: {e}");
            return ExitCode::FAILURE;
        }
    };

    println!(
        "v600-fw build: total_used={} / 65536 B ({:.1}%), iram_isr={} B, checksum=0x{:02X}",
        cand_img.total_used_bytes,
        (cand_img.total_used_bytes as f64 / 65536.0) * 100.0,
        cand_img.iram_isr_bytes,
        cand_img.edla[0x10100],
    );

    let mut pair = match LockstepPair::new(&oracle_edla, &cand_img.edla, true, SceneKind::ColorBarsAndGrid) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("boot error: {e}");
            return ExitCode::FAILURE;
        }
    };
    pair.enable_mmio_recording();
    if let Err(e) = pair
        .tx_expect_eq("1B 13 identity", &[&[0x1B, 0x13]], 28)
        .and_then(|_| pair.tx_expect_eq("1E A8 lamp ref", &[&[0x1E, 0xA8]], 13))
        .and_then(|_| pair.tx_expect_eq("1E 76 cal summary", &[&[0x1E, 0x76]], 0x3A))
        .and_then(|_| pair.tx_cmd_payload_eq("1E 93 preset 4", &[0x1E, 0x93], &[4], 16))
        .and_then(|_| pair.tx_expect_eq("1E 97 spacing", &[&[0x1E, 0x97]], 28))
        .and_then(|_| pair.tx_cmd_payload_eq("1E 11 mode 0 hi", &[0x1E, 0x11], &[0x80], 1))
        .and_then(|_| {
            pair.tx_cmd_payload_eq(
                "1E 31 afe",
                &[0x1E, 0x31],
                &[0x10, 0, 0x20, 0, 0x30, 0, 0, 0, 12, 15, 18, 0],
                1,
            )
        })
        .and_then(|_| pair.tx_cmd_payload_eq("1E 5A gamma", &[0x1E, 0x5A], &[2, 1, 2, 3], 1))
        .and_then(|_| pair.assert_gamma_ram_equal("1E 5A gamma"))
        .and_then(|_| pair.assert_afe_tg_regs_equal("1E 31 afe"))
        .and_then(|_| pair.assert_eeprom_equal("1E 97 eeprom"))
    {
        eprintln!("protocol diff failure: {e}");
        return ExitCode::FAILURE;
    }
    // Verify USB 2.0 EP0 Device & Config descriptor parity
    if let Err(e) = pair
        .oracle
        .usb_bus_reset(false)
        .and_then(|_| pair.candidate.usb_bus_reset(false))
        .and_then(|_| {
            let od = pair
                .oracle
                .usb_control_in([0x80, 0x06, 0x00, 0x01, 0, 0, 18, 0])?;
            let cd = pair
                .candidate
                .usb_control_in([0x80, 0x06, 0x00, 0x01, 0, 0, 18, 0])?;
            if od != cd {
                return Err(format!("USB EP0 Device descriptor mismatch: {od:?} != {cd:?}"));
            }
            let oc = pair
                .oracle
                .usb_control_in([0x80, 0x06, 0x00, 0x02, 0, 0, 32, 0])?;
            let cc = pair
                .candidate
                .usb_control_in([0x80, 0x06, 0x00, 0x02, 0, 0, 32, 0])?;
            if oc != cc {
                return Err(format!("USB EP0 Config descriptor mismatch: {oc:?} != {cc:?}"));
            }
            Ok(())
        })
    {
        eprintln!("USB EP0 diff failure: {e}");
        return ExitCode::FAILURE;
    }
    let shared = match pair.assert_mmio_width_parity("boot+id") {
        Ok(n) => n,
        Err(e) => {
            eprintln!("MMIO width error: {e}");
            return ExitCode::FAILURE;
        }
    };
    let metrics = match pair.assert_timing_and_safety_invariants("boot+id") {
        Ok(m) => m,
        Err(e) => {
            eprintln!("invariant failure: {e}");
            return ExitCode::FAILURE;
        }
    };

    let custom_gamma = GammaConfig {
        hw_mode: 3,
        user_luts: Some([
            make_test_gamma_lut(0.8),
            make_test_gamma_lut(1.0),
            make_test_gamma_lut(1.4),
        ]),
    };
    let cases = vec![
        (
            "fbf_400_rgb8",
            make_scan_cfg(
                ScanSource::Flatbed,
                400,
                400,
                0,
                0,
                64,
                24,
                ColorMode::Color,
                8,
                GammaConfig::default(),
            ),
        ),
        (
            "fbf_400_rgb8_custom_gamma",
            make_scan_cfg(
                ScanSource::Flatbed,
                400,
                400,
                0,
                0,
                64,
                20,
                ColorMode::Color,
                8,
                custom_gamma,
            ),
        ),
        (
            "fbf_600_gray16",
            make_scan_cfg(
                ScanSource::Flatbed,
                600,
                600,
                0,
                0,
                48,
                16,
                ColorMode::Gray,
                16,
                GammaConfig::default(),
            ),
        ),
        (
            "fbf_600_lineart",
            make_scan_cfg(
                ScanSource::Flatbed,
                600,
                600,
                0,
                0,
                64,
                16,
                ColorMode::Lineart,
                1,
                GammaConfig::default(),
            ),
        ),
        (
            "tpu_pos_800_rgb8",
            make_scan_cfg(
                ScanSource::TpuPositive,
                800,
                800,
                0,
                0,
                48,
                16,
                ColorMode::Color,
                8,
                GammaConfig::default(),
            ),
        ),
        (
            "tpu_ir_800_gray8",
            make_scan_cfg(
                ScanSource::TpuIr,
                800,
                800,
                0,
                0,
                48,
                16,
                ColorMode::Gray,
                8,
                GammaConfig::default(),
            ),
        ),
    ];
    if let Err(e) = run_driver_scan_matrix(&oracle_edla, &cand_img.edla, true, &cases) {
        eprintln!("scan matrix diff failure: {e}");
        return ExitCode::FAILURE;
    }

    println!(
        "PASS: all lockstep command, Gamma RAM, EEPROM, AFE, and cold-boot scan matrix checks identical!\n  shared_asic_addrs={shared}, cand_min_sp=0x{:04X}, cand_max_isr_cycles={}, cand_iram_pcs={}, oracle_sram_pcs={}, cand_sram_pcs={}",
        metrics.candidate_min_sp,
        metrics.candidate_max_isr_cycles,
        metrics.candidate_iram_pcs,
        metrics.oracle_sram_pcs,
        metrics.candidate_sram_pcs,
    );
    ExitCode::SUCCESS
}
