//! Complete GT-X820 / Epson Perfection V600 Photo S1C33 SoC, ASIC MMIO,
//! SDRAM, Gamma RAM, and IRAM global variable address map.
//!
//! Every register, IRAM/SDRAM global, peripheral field displacement, and status/control
//! bitflag is strongly typed via [`s1c33::asm`] ([`Addr8`], [`Addr16`], [`Addr32`],
//! [`AddrBuf`], [`Field8`], [`Field16`], [`Field32`], [`BitAddr`], [`BitDisp`]) so
//! mismatched access widths or out-of-range bit indices fail at Rust compile time.

use s1c33::asm::{Addr8, Addr16, Addr32, AddrBuf, BitAddr, BitDisp, Field8, Field16, Field32};

// ============================================================================
// Internal SRAM (IRAM) globals (`0x0000_0300..0x0000_06FF`)
// ============================================================================

/// General-purpose USB command / payload scratch buffer in IRAM.
pub const G_USB_IO_BUF: AddrBuf = AddrBuf::new(0x0000_0300);
pub const G_HM_MARK_SCRATCH: AddrBuf = AddrBuf::new(0x0000_0314);
/// 26-byte calibration summary buffer read by `1E 76` / `1E 53` / `1E 57`.
pub const G_CAL_SUMMARY_BUF: AddrBuf = AddrBuf::new(0x0000_0320);
pub const G_PARAM_BLK_EXT_A: AddrBuf = AddrBuf::new(0x0000_0350);
pub const G_PARAM_BLK_EXT_B: AddrBuf = AddrBuf::new(0x0000_03A8);

pub const G_CCD_PERIOD: Addr32 = Addr32::new(0x0000_0404);
pub const G_SHUTTER_R: Addr32 = Addr32::new(0x0000_0408);
pub const G_SHUTTER_G: Addr32 = Addr32::new(0x0000_040C);
pub const G_SHUTTER_B: Addr32 = Addr32::new(0x0000_0410);
/// Active calibration scan geometry struct (`x_start`, `x_len`, `lines`, etc.).
pub const G_CAL_SCAN_CFG: AddrBuf = AddrBuf::new(0x0000_0420);
/// Shading white/dark target table written by `1E 43`.
pub const G_SHADING_TARGETS: AddrBuf = AddrBuf::new(0x0000_0434);
pub const G_P4_GAIN_R: Addr8 = Addr8::new(0x0000_043C);
pub const G_P3_GAIN_R: Addr8 = Addr8::new(0x0000_044D);
pub const G_P2_VALID: Addr8 = Addr8::new(0x0000_045C);
pub const G_P2_GAIN_R: Addr8 = Addr8::new(0x0000_045D);
pub const G_P2_GAIN_G: Addr8 = Addr8::new(0x0000_045E);
pub const G_P2_GAIN_B: Addr8 = Addr8::new(0x0000_045F);
pub const G_P2_OFF_R: Addr8 = Addr8::new(0x0000_0460);
pub const G_P2_OFF_G: Addr8 = Addr8::new(0x0000_0461);
pub const G_P2_OFF_B: Addr8 = Addr8::new(0x0000_0462);
pub const G_P2_SHUTTER_R: Addr8 = Addr8::new(0x0000_0463);
pub const G_P2_SHUTTER_G: Addr8 = Addr8::new(0x0000_0464);
pub const G_P2_SHUTTER_B: Addr8 = Addr8::new(0x0000_0465);
pub const G_P2_EXPOSURE: Addr8 = Addr8::new(0x0000_0466);
pub const G_P2_WHITE_SUM: Addr16 = Addr16::new(0x0000_0468);
pub const G_P2_DARK_SUM: Addr16 = Addr16::new(0x0000_046C);
pub const G_P2_PERIOD: Addr32 = Addr32::new(0x0000_0470);
pub const G_P3_PERIOD: Addr32 = Addr32::new(0x0000_0474);
pub const G_P4_PERIOD: Addr32 = Addr32::new(0x0000_0478);
pub const G_P0_EXP: Addr32 = Addr32::new(0x0000_047C);
pub const G_A8_GAIN_R: Addr8 = Addr8::new(0x0000_0480);
pub const G_CAL_EXP_SEARCH: AddrBuf = AddrBuf::new(0x0000_0490);
pub const G_SCAN_MOT_LEAD: Addr16 = Addr16::new(0x0000_04A0);
pub const G_SCAN_MOT_LINES_LO: Addr16 = Addr16::new(0x0000_04A2);
pub const G_SCAN_MOT_STEPS: Addr32 = Addr32::new(0x0000_04A4);
pub const G_TOTAL_BYTES: Addr32 = Addr32::new(0x0000_04A8);
pub const G_SCAN_BLK_COUNT: Addr32 = Addr32::new(0x0000_04AC);
pub const G_SCAN_BUF_ADDR: Addr32 = Addr32::new(0x0000_04B0);
pub const G_FULL_BLK_BYTES: Addr32 = Addr32::new(0x0000_04B4);
pub const G_LAST_BLK_BYTES: Addr32 = Addr32::new(0x0000_04B8);
pub const G_SCAN_DMA_NEXT_ADDR: Addr32 = Addr32::new(0x0000_04BC);
pub const G_USB_DMA_TOTAL: Addr32 = Addr32::new(0x0000_04C0);
pub const G_USB_DMA_REMAIN: Addr32 = Addr32::new(0x0000_04C4);
pub const G_REM_BLOCKS: Addr32 = Addr32::new(0x0000_04C8);
pub const G_MOT_POS_START: Addr32 = Addr32::new(0x0000_04CC);
pub const G_MOT_FLAGS_SAVE: Addr8 = Addr8::new(0x0000_04D0);
pub const G_EP0_STAGE: Addr8 = Addr8::new(0x0000_04D1);
pub const G_USB_STATE: Addr8 = Addr8::new(0x0000_04D2);
pub const G_USB_IRQ_FLAGS: Addr8 = Addr8::new(0x0000_04D3);
pub const G_USB_EP0_TX_ACTIVE: Addr8 = Addr8::new(0x0000_04D5);
pub const G_USB_DEV_ADDR: Addr8 = Addr8::new(0x0000_04D6);
pub const G_USB_CFG_VAL: Addr8 = Addr8::new(0x0000_04D7);
pub const G_USB_ALT_IF: Addr8 = Addr8::new(0x0000_04D8);
pub const G_BTN_LATCH: Addr8 = Addr8::new(0x0000_04D9);
pub const G_USB_SUSPEND: Addr8 = Addr8::new(0x0000_04DA);
pub const G_MOTOR_STAGE3_FLAG: Addr8 = Addr8::new(0x0000_04DB);
pub const G_DIAG_9F_STATE: Addr8 = Addr8::new(0x0000_04DC);
pub const G_USB_REMOTE_WAKE: Addr8 = Addr8::new(0x0000_04DD);
pub const G_USB_TEST_MODE: Addr8 = Addr8::new(0x0000_04DE);
pub const G_USB_VBUS_STATE: Addr8 = Addr8::new(0x0000_04DF);
pub const G_USB_CFG_BUF: AddrBuf = AddrBuf::new(0x0000_04E0);
/// Pointer slot holding `ITC_BASE` (`0x0004_0000`).
pub const G_ITC_BASE_PTR: Addr32 = Addr32::new(0x0000_0500);
/// Pointer slot holding `USB_BASE` (`0x0031_0000`).
pub const G_USB_BASE_PTR: Addr32 = Addr32::new(0x0000_0504);
pub const G_USB_EP0_TX_PTR: Addr32 = Addr32::new(0x0000_0508);
pub const G_USB_EP0_RX_PTR: Addr32 = Addr32::new(0x0000_050C);
pub const G_USB_EP0_TX_LEN: Addr16 = Addr16::new(0x0000_0510);
pub const G_USB_EP0_RX_LEN: Addr16 = Addr16::new(0x0000_0512);
pub const G_USB_SETUP_REQ: Addr16 = Addr16::new(0x0000_0514);
pub const G_USB_SETUP_VAL: Addr16 = Addr16::new(0x0000_0516);
pub const G_USB_SETUP_IDX: Addr16 = Addr16::new(0x0000_0518);
pub const G_USB_SETUP_LEN: Addr16 = Addr16::new(0x0000_051A);
pub const G_USB_MPS: Addr16 = Addr16::new(0x0000_051C);
pub const G_OPT_STATUS: Addr8 = Addr8::new(0x0000_0520);
pub const G_SCAN_FLAGS: Addr8 = Addr8::new(0x0000_0524);
pub const G_SCAN_STATE: Addr8 = Addr8::new(0x0000_0528);
pub const G_SYS_STATUS: Addr8 = Addr8::new(0x0000_052C);
pub const G_VENDOR_FLAGS: Addr8 = Addr8::new(0x0000_0530);
pub const G_LED_BLINK_DIV: Addr8 = Addr8::new(0x0000_0531);
pub const G_USB_EP_HALT_MASK: Addr8 = Addr8::new(0x0000_0532);
pub const G_USB_CONN_ACTIVE: Addr8 = Addr8::new(0x0000_0533);
pub const G_USB_ENUM_PENDING: Addr8 = Addr8::new(0x0000_0534);
pub const G_CAL_OFF_R: Addr8 = Addr8::new(0x0000_0535);
pub const G_CAL_OFF_G: Addr8 = Addr8::new(0x0000_0536);
pub const G_CAL_OFF_B: Addr8 = Addr8::new(0x0000_0537);
pub const G_CAL_GAIN_R: Addr8 = Addr8::new(0x0000_0538);
pub const G_CAL_GAIN_G: Addr8 = Addr8::new(0x0000_0539);
pub const G_CAL_GAIN_B: Addr8 = Addr8::new(0x0000_053A);
pub const G_SLEEP_MODE: Addr8 = Addr8::new(0x0000_053B);
pub const G_FBF_CAL_VALID: Addr8 = Addr8::new(0x0000_053C);
pub const G_FBF_CAL_THRESH: Addr8 = Addr8::new(0x0000_053D);
pub const G_CAL_ITER_CNT: Addr8 = Addr8::new(0x0000_053E);
pub const G_RTC_FLAGS: Addr8 = Addr8::new(0x0000_0540);
pub const G_CAL_OFF_DONE_MASK: Addr8 = Addr8::new(0x0000_0541);
pub const G_CAL_GAIN_DONE_MASK: Addr8 = Addr8::new(0x0000_0542);
pub const G_CAL_FAST_GREEN_OK: Addr8 = Addr8::new(0x0000_0543);
pub const G_SENSOR_STATE: Addr8 = Addr8::new(0x0000_0544);
pub const G_TMR0_DIV: Addr8 = Addr8::new(0x0000_0545);
pub const G_CMD_DEFERRED_FLAG: Addr8 = Addr8::new(0x0000_0546);
pub const G_MOTOR_SEL: Addr8 = Addr8::new(0x0000_0548);
pub const G_BOOT_TASK_MASK: Addr8 = Addr8::new(0x0000_054C);
pub const G_ERR_FLAGS: Addr8 = Addr8::new(0x0000_0550);
pub const G_FAST_MODE_FLAG: Addr8 = Addr8::new(0x0000_0554);
pub const G_SCAN_MOT_CFG: AddrBuf = AddrBuf::new(0x0000_0558);
pub const G_SCAN_ACTIVE_CFG: Addr32 = Addr32::new(0x0000_0578);
pub const G_MOTOR_HOLD_STATE: Addr32 = Addr32::new(0x0000_057C);
pub const G_FBF_POS: Addr16 = Addr16::new(0x0000_0580);
pub const G_TPU_POS: Addr16 = Addr16::new(0x0000_0582);
pub const G_CAL_RUN_PARAMS: AddrBuf = AddrBuf::new(0x0000_0594);
pub const G_LAMP_TICK_SUB: Addr8 = Addr8::new(0x0000_05A0);
pub const G_ERR_PENDING: Addr8 = Addr8::new(0x0000_05A2);
pub const G_LAST_ERR_CODE: Addr8 = Addr8::new(0x0000_05A3);
pub const G_LAMP_CNT_FBF: Addr16 = Addr16::new(0x0000_05A6);
pub const G_LAMP_CNT_TPU: Addr16 = Addr16::new(0x0000_05A8);
pub const G_LAMP_CNT_IR: Addr16 = Addr16::new(0x0000_05AA);
pub const G_LAMP_CNT_SUB: Addr16 = Addr16::new(0x0000_05AC);
pub const G_PARAM_BLK42: AddrBuf = AddrBuf::new(0x0000_05B0);
pub const G_PARAM_BLK_TAIL: AddrBuf = AddrBuf::new(0x0000_05D0);
pub const G_AFE_OFF_R: Addr16 = Addr16::new(0x0000_05DC);
pub const G_AFE_GAIN_R: Addr8 = Addr8::new(0x0000_05E2);
pub const G_LAMP_STATE: Addr16 = Addr16::new(0x0000_05F0);
pub const G_CAL_PEAK_RGB: AddrBuf = AddrBuf::new(0x0000_05F4);
/// Two-byte received wire command header (`[0x1B | 0x1E, opcode]`).
pub const G_CMD_RX_HDR: AddrBuf = AddrBuf::new(0x0000_05F8);
pub const G_GAMMA_CURVE_SEL: AddrBuf = AddrBuf::new(0x0000_05FC);
/// Per-channel (R, G, B) `u16` gamma curve slope codes `[10|15|20|25|30]` populated by `gamma_build_bank0`.
pub const G_GAMMA_SLOPE_RGB: AddrBuf = AddrBuf::new(0x0000_0600);
pub const G_BREATHE_LED_DIR: Addr8 = Addr8::new(0x0000_0606);
pub const G_BREATHE_LED_VAL: Addr8 = Addr8::new(0x0000_0607);
pub const G_USB_SPEED_FLAG: Addr8 = Addr8::new(0x0000_0608);
pub const G_TPU_HOME_DEB: Addr16 = Addr16::new(0x0000_060A);
pub const G_IDLE_TICKS: Addr16 = Addr16::new(0x0000_060C);
pub const G_MOTOR_HOLD_BITS: Addr16 = Addr16::new(0x0000_060E);
pub const G_HOME_OFF_STEP: Addr16 = Addr16::new(0x0000_0612);
pub const G_FBF_HOME_OFF: Addr16 = Addr16::new(0x0000_0614);
pub const G_FBF_HOME_MARK_A: Addr16 = Addr16::new(0x0000_0616);
pub const G_FBF_HOME_MARK_B: Addr16 = Addr16::new(0x0000_0618);
pub const G_FBF_HOME_MARK_C: Addr16 = Addr16::new(0x0000_061A);
pub const G_TPU_FID_BASE: Addr16 = Addr16::new(0x0000_061C);
pub const G_TPU_HOME_OFF: Addr16 = Addr16::new(0x0000_061E);
pub const G_TIMER1_CB: Addr32 = Addr32::new(0x0000_0630);
/// EuP auto-sleep context (`+0`: armed, `+4`: magic, `+8`: limit, `+12`: elapsed).
pub const G_EUP_SLEEP_CTX: AddrBuf = AddrBuf::new(0x0000_0634);
pub const G_SLEEP_MAGIC: Addr16 = Addr16::new(0x0000_0638);
pub const G_SLEEP_LIMIT: Addr32 = Addr32::new(0x0000_063C);
pub const G_SLEEP_ELAPSED: Addr32 = Addr32::new(0x0000_0640);

// ============================================================================
// S1C33 SoC peripherals (ITC, BCU, USB 2.0 Device Controller)
// ============================================================================

pub const ITC_BASE: AddrBuf = AddrBuf::new(0x0004_0000);
pub const BCU_CFG_812D: Addr8 = Addr8::new(0x0004_812D);
pub const BCU_CTRL: Addr32 = Addr32::new(0x0004_8134);
pub const USB_BASE: AddrBuf = AddrBuf::new(0x0031_0000);

// ============================================================================
// GT-X820 ASIC MMIO (`0x0037_F080..0x0037_FF14`)
// ============================================================================

// Clocking, lamp PWM, EEPROM, AFE SPI, and CCD X-window GPIO
pub const ASIC_GPIO_80: Addr8 = Addr8::new(0x0037_F080);
pub const ASIC_CLK_88: Addr16 = Addr16::new(0x0037_F088);
pub const ASIC_CLK_8A: Addr16 = Addr16::new(0x0037_F08A);
pub const ASIC_CLK_8C: Addr16 = Addr16::new(0x0037_F08C);
pub const ASIC_LAMP_PWM0: Addr32 = Addr32::new(0x0037_F090);
pub const ASIC_LAMP_PWM0_END: Addr32 = Addr32::new(0x0037_F094);
pub const ASIC_LAMP_PWM0_PER: Addr16 = Addr16::new(0x0037_F098);
pub const ASIC_LAMP_PWM0_DUTY: Addr16 = Addr16::new(0x0037_F09A);
pub const ASIC_LAMP_PWM1: Addr32 = Addr32::new(0x0037_F0A0);
pub const ASIC_LAMP_PWM1_END: Addr32 = Addr32::new(0x0037_F0A4);
pub const ASIC_LAMP_PWM1_PER: Addr16 = Addr16::new(0x0037_F0A8);
pub const ASIC_LAMP_PWM1_DUTY: Addr16 = Addr16::new(0x0037_F0AA);
pub const ASIC_GPIO_BD: Addr8 = Addr8::new(0x0037_F0BD);
pub const ASIC_GPIO_BE: Addr8 = Addr8::new(0x0037_F0BE);
pub const ASIC_GPIO_BF: Addr8 = Addr8::new(0x0037_F0BF);
pub const ASIC_LAMP_CTRL: Addr8 = Addr8::new(0x0037_F0C0);
pub const ASIC_GPIO_C1: Addr8 = Addr8::new(0x0037_F0C1);
pub const ASIC_GPIO_C2: Addr8 = Addr8::new(0x0037_F0C2);
pub const ASIC_GPIO_C3: Addr8 = Addr8::new(0x0037_F0C3);
pub const ASIC_GPIO_C4: Addr8 = Addr8::new(0x0037_F0C4);
pub const ASIC_GPIO_C5: Addr8 = Addr8::new(0x0037_F0C5);
pub const ASIC_CCD_XSTART: Addr16 = Addr16::new(0x0037_F0C6);
pub const ASIC_CCD_XEND: Addr16 = Addr16::new(0x0037_F0C8);
pub const ASIC_GPIO_CC: Addr8 = Addr8::new(0x0037_F0CC);
pub const ASIC_GPIO_CD: Addr8 = Addr8::new(0x0037_F0CD);
pub const ASIC_EEPROM_CTRL: Addr8 = Addr8::new(0x0037_F0D0);
pub const ASIC_EEPROM_STAT: Addr8 = Addr8::new(0x0037_F0D1);
pub const ASIC_GPIO_D4: Addr8 = Addr8::new(0x0037_F0D4);
pub const ASIC_GPIO_D5: Addr8 = Addr8::new(0x0037_F0D5);
pub const ASIC_GPIO_DC: Addr8 = Addr8::new(0x0037_F0DC);
pub const ASIC_GPIO_DD: Addr8 = Addr8::new(0x0037_F0DD);
pub const ASIC_AFE_ADDR: Addr8 = Addr8::new(0x0037_F0E0);
pub const ASIC_AFE_CTRL: Addr8 = Addr8::new(0x0037_F0E1);
pub const ASIC_AFE_DATA: Addr16 = Addr16::new(0x0037_F0E2);
pub const ASIC_GPIO_E4: Addr8 = Addr8::new(0x0037_F0E4);
pub const ASIC_EUP_STRAP: Addr8 = Addr8::new(0x0037_F0E8);
pub const ASIC_GPIO_EC: Addr8 = Addr8::new(0x0037_F0EC);
pub const ASIC_GPIO_EF: Addr8 = Addr8::new(0x0037_F0EF);
pub const ASIC_GPIO_F8: Addr32 = Addr32::new(0x0037_F0F8);

// DMA, ring buffer, and shading/gamma pipeline
pub const ASIC_DMA_CTRL: Addr8 = Addr8::new(0x0037_F100);
pub const ASIC_DMA_GO: Addr8 = Addr8::new(0x0037_F101);
pub const ASIC_DMA_LEN: Addr32 = Addr32::new(0x0037_F104);
pub const ASIC_DMA_ADDR: Addr32 = Addr32::new(0x0037_F108);
pub const ASIC_SYS_CFG300: AddrBuf = AddrBuf::new(0x0037_F300);
pub const ASIC_SYS_CFG302: Addr8 = Addr8::new(0x0037_F302);
pub const ASIC_BUF_WR: Addr32 = Addr32::new(0x0037_F400);
pub const ASIC_BUF_WR_HI: Addr16 = Addr16::new(0x0037_F402);
pub const ASIC_BUF_RD: Addr32 = Addr32::new(0x0037_F410);
pub const ASIC_BUF_RD_HI: Addr16 = Addr16::new(0x0037_F412);
pub const ASIC_BUF_START: Addr32 = Addr32::new(0x0037_F4C0);
pub const ASIC_BUF_START_HI: Addr16 = Addr16::new(0x0037_F4C2);
pub const ASIC_BUF_END: Addr32 = Addr32::new(0x0037_F4D0);
pub const ASIC_BUF_END_HI: Addr16 = Addr16::new(0x0037_F4D2);
pub const ASIC_BUF_CTRL: Addr8 = Addr8::new(0x0037_F4F0);
pub const ASIC_BUF_STAT: Addr8 = Addr8::new(0x0037_F4F1);
pub const ASIC_SH_ADDR: Addr32 = Addr32::new(0x0037_F500);
pub const ASIC_SH_LEN: Addr32 = Addr32::new(0x0037_F510);
pub const ASIC_SH_AUX_5D0: Addr8 = Addr8::new(0x0037_F5D0);
pub const ASIC_SH_AUX_5E0: Addr8 = Addr8::new(0x0037_F5E0);
pub const ASIC_SH_AUX_5E2: Addr8 = Addr8::new(0x0037_F5E2);
pub const ASIC_SH_CTRL2: Addr8 = Addr8::new(0x0037_F5F0);
pub const ASIC_SH_AUX_5F2: Addr8 = Addr8::new(0x0037_F5F2);
pub const ASIC_SH_WMIN_R: Addr16 = Addr16::new(0x0037_F600);
pub const ASIC_SH_WMIN_G: Addr16 = Addr16::new(0x0037_F602);
pub const ASIC_SH_WMIN_B: Addr16 = Addr16::new(0x0037_F604);
pub const ASIC_SH_PICE_R: Addr16 = Addr16::new(0x0037_F608);
pub const ASIC_SH_PICE_G: Addr16 = Addr16::new(0x0037_F60A);
pub const ASIC_SH_PICE_B: Addr16 = Addr16::new(0x0037_F60C);
pub const ASIC_SH_DMIN_0: Addr16 = Addr16::new(0x0037_F610);
pub const ASIC_SH_GAIN_R: Addr16 = Addr16::new(0x0037_F620);
pub const ASIC_SH_GAIN_G: Addr16 = Addr16::new(0x0037_F622);
pub const ASIC_SH_GAIN_B: Addr16 = Addr16::new(0x0037_F624);
pub const ASIC_SH_PGAIN_R: Addr16 = Addr16::new(0x0037_F628);
pub const ASIC_SH_PGAIN_G: Addr16 = Addr16::new(0x0037_F62A);
pub const ASIC_SH_PGAIN_B: Addr16 = Addr16::new(0x0037_F62C);
pub const ASIC_SCAN_WIDTH: Addr32 = Addr32::new(0x0037_F630);
pub const ASIC_SH_MODE: Addr8 = Addr8::new(0x0037_F640);
pub const ASIC_GAMMA_CTRL: Addr8 = Addr8::new(0x0037_F650);
pub const ASIC_GAMMA_CTRL1: Addr8 = Addr8::new(0x0037_F651);
pub const ASIC_SCAN_FMT: Addr8 = Addr8::new(0x0037_F660);
pub const ASIC_MOTOR_RATIO: Addr16 = Addr16::new(0x0037_F670);
pub const ASIC_SH_SHIFT: Addr8 = Addr8::new(0x0037_F680);
pub const ASIC_SH_BITS: Addr8 = Addr8::new(0x0037_F690);
pub const ASIC_SH_BITS1: Addr8 = Addr8::new(0x0037_F691);
pub const ASIC_SCAN_GO: Addr8 = Addr8::new(0x0037_F6F0);

// Stepper motors, packer, LEDs, buttons, power, timers, and IRQ controller
pub const ASIC_TPU_HOME: Addr8 = Addr8::new(0x0037_F722);
pub const ASIC_MOT_ACCEL: Addr16 = Addr16::new(0x0037_F800);
pub const ASIC_MOT_DECEL: Addr16 = Addr16::new(0x0037_F802);
pub const ASIC_MOT_STEPS: Addr32 = Addr32::new(0x0037_F804);
pub const ASIC_MOT_LEAD: Addr16 = Addr16::new(0x0037_F808);
pub const ASIC_MOT_RAMP: Addr32 = Addr32::new(0x0037_F810);
pub const ASIC_MOT_RLEN: Addr16 = Addr16::new(0x0037_F814);
pub const ASIC_MOT_HOME_OF: Addr16 = Addr16::new(0x0037_F818);
pub const ASIC_MOT_CTRL: Addr16 = Addr16::new(0x0037_F820);
pub const ASIC_MOT_CTRL1: Addr8 = Addr8::new(0x0037_F821);
pub const ASIC_FBF_HOME: Addr8 = Addr8::new(0x0037_F822);
pub const ASIC_MOT_PHASE_I: Addr8 = Addr8::new(0x0037_F824);
pub const ASIC_MOT_DRIVE: Addr16 = Addr16::new(0x0037_F826);
pub const ASIC_LINE_PERIOD: Addr32 = Addr32::new(0x0037_F830);
pub const ASIC_MOT_LINES: Addr32 = Addr32::new(0x0037_F834);
pub const ASIC_MOT_SYNC: Addr8 = Addr8::new(0x0037_F840);
pub const ASIC_MOT_SEL_REG: Addr8 = Addr8::new(0x0037_F841);
pub const ASIC_FBF_POS32: Addr32 = Addr32::new(0x0037_F844);
pub const ASIC_LAMP_AUX48: Addr8 = Addr8::new(0x0037_F848);
pub const ASIC_MOT_AUX_84E: Addr8 = Addr8::new(0x0037_F84E);
pub const ASIC_MOT_AUX_84F: Addr8 = Addr8::new(0x0037_F84F);
pub const ASIC_BREATHE_EN: Addr8 = Addr8::new(0x0037_F850);
pub const ASIC_BREATHE_PWM: Addr8 = Addr8::new(0x0037_F851);
pub const ASIC_BREATHE_MAX: Addr8 = Addr8::new(0x0037_F852);
pub const ASIC_LAMP_AUX5E: Addr8 = Addr8::new(0x0037_F85E);
pub const ASIC_LAMP_AUX5F: Addr8 = Addr8::new(0x0037_F85F);
pub const ASIC_MOT_AUX_87F: Addr8 = Addr8::new(0x0037_F87F);
pub const ASIC_MOT_PHASE_T: AddrBuf = AddrBuf::new(0x0037_F880);
pub const ASIC_MOT_PHASE_T_10: Addr16 = Addr16::new(0x0037_F890);
pub const ASIC_BLK_CTRL: Addr32 = Addr32::new(0x0037_F990);
pub const ASIC_BLK_BYTES: Addr32 = Addr32::new(0x0037_F9A0);
pub const ASIC_BLK_TRAILER: Addr32 = Addr32::new(0x0037_F9B0);
pub const ASIC_TOT_BYTES: Addr32 = Addr32::new(0x0037_F9C0);
pub const ASIC_TOT_BYTES4: Addr8 = Addr8::new(0x0037_F9C4);
pub const ASIC_PACK_GO: Addr8 = Addr8::new(0x0037_F9F0);
pub const ASIC_AUX_FC02: Addr8 = Addr8::new(0x0037_FC02);
pub const ASIC_AUX_FCF2: Addr8 = Addr8::new(0x0037_FCF2);
pub const ASIC_LED_PORT: Addr8 = Addr8::new(0x0037_FD00);
pub const ASIC_BTN_PORT: Addr8 = Addr8::new(0x0037_FD01);
pub const ASIC_LAMP_FD04: Addr8 = Addr8::new(0x0037_FD04);
pub const ASIC_LAMP_FD06: Addr8 = Addr8::new(0x0037_FD06);
pub const ASIC_LAMP_FD07: Addr8 = Addr8::new(0x0037_FD07);
pub const ASIC_PWR_FD08: Addr8 = Addr8::new(0x0037_FD08);
pub const ASIC_BTN_PORT9: Addr8 = Addr8::new(0x0037_FD09);
pub const ASIC_PWR_FD0C: Addr8 = Addr8::new(0x0037_FD0C);
pub const ASIC_PWR_FD0E: Addr8 = Addr8::new(0x0037_FD0E);
pub const ASIC_AUX_FDC0: Addr8 = Addr8::new(0x0037_FDC0);
pub const ASIC_TMR0_RELOAD: Addr16 = Addr16::new(0x0037_FE00);
pub const ASIC_TMR1_RELOAD: Addr16 = Addr16::new(0x0037_FE10);
pub const ASIC_DELAY_LOAD: Addr16 = Addr16::new(0x0037_FE14);
pub const ASIC_DELAY_CNT: Addr16 = Addr16::new(0x0037_FE16);
pub const ASIC_TMR_PRESC: Addr8 = Addr8::new(0x0037_FE20);
pub const ASIC_TMR_CTRL: Addr8 = Addr8::new(0x0037_FE21);
pub const ASIC_TMR_CTRL2: Addr8 = Addr8::new(0x0037_FE22);
pub const ASIC_IRQ_EN0: Addr8 = Addr8::new(0x0037_FF00);
pub const ASIC_IRQ_EN1: Addr8 = Addr8::new(0x0037_FF01);
pub const ASIC_IRQ_EN2: Addr8 = Addr8::new(0x0037_FF02);
pub const ASIC_IRQ_EN3: Addr8 = Addr8::new(0x0037_FF03);
pub const ASIC_IRQ_EN4: Addr8 = Addr8::new(0x0037_FF04);
pub const ASIC_IRQ_EN5: Addr8 = Addr8::new(0x0037_FF05);
pub const ASIC_IRQ_EN6: Addr8 = Addr8::new(0x0037_FF06);
pub const ASIC_IRQ_ST0: Addr8 = Addr8::new(0x0037_FF10);
pub const ASIC_IRQ_ST1: Addr8 = Addr8::new(0x0037_FF11);
pub const ASIC_IRQ_ST2: Addr8 = Addr8::new(0x0037_FF12);
pub const ASIC_IRQ_ST3: Addr8 = Addr8::new(0x0037_FF13);
pub const ASIC_IRQ_ST4: Addr8 = Addr8::new(0x0037_FF14);

// ============================================================================
// Hardware Gamma LUT RAM & External SDRAM Buffers
// ============================================================================

pub const GAMMA_BANK0_BASE: AddrBuf = AddrBuf::new(0x0038_0000);
pub const GAMMA_BANK1_BASE: AddrBuf = AddrBuf::new(0x0038_8000);
pub const SDRAM_FW_BASE: AddrBuf = AddrBuf::new(0x0200_0000);
pub const SDRAM_RAMP_BASE: AddrBuf = AddrBuf::new(0x0201_0000);
pub const SDRAM_SH_BASE: AddrBuf = AddrBuf::new(0x0201_1000);
pub const SDRAM_CAL_SH_8B: AddrBuf = AddrBuf::new(0x0201_6100);
pub const SDRAM_FAST_SCAN_BUF: AddrBuf = AddrBuf::new(0x0201_8000);
pub const SDRAM_CAL_SH_16B: AddrBuf = AddrBuf::new(0x0201_8980);
pub const SDRAM_D5_SUB2_BUF: AddrBuf = AddrBuf::new(0x0201_BC00);
pub const SDRAM_CAL_RAW_SH: AddrBuf = AddrBuf::new(0x0201_DA80);
pub const SDRAM_D4_SUB1_BUF: AddrBuf = AddrBuf::new(0x021E_8F80);
pub const SDRAM_HM_RAW_CAL: AddrBuf = AddrBuf::new(0x021F_2400);
pub const SDRAM_D4_SUB2_BUF: AddrBuf = AddrBuf::new(0x021F_45C0);
pub const SDRAM_HM_BIN_CAL: AddrBuf = AddrBuf::new(0x021F_9000);
pub const SDRAM_UGAMMA_R: AddrBuf = AddrBuf::new(0x021F_FC00);
pub const SDRAM_UGAMMA_G: AddrBuf = AddrBuf::new(0x021F_FD00);
pub const SDRAM_UGAMMA_B: AddrBuf = AddrBuf::new(0x021F_FE00);
pub const SDRAM_CAL_XSTART: Addr16 = Addr16::new(0x021F_FFE0);
pub const SDRAM_CAL_XWIDTH: Addr16 = Addr16::new(0x021F_FFE2);
pub const SDRAM_CAL_OB_R: Addr16 = Addr16::new(0x021F_FFF0);
pub const SDRAM_CAL_OB_G: Addr16 = Addr16::new(0x021F_FFF2);
pub const SDRAM_CAL_OB_B: Addr16 = Addr16::new(0x021F_FFF4);
pub const SDRAM_CAL_RANGE: Addr16 = Addr16::new(0x021F_FFF6);
pub const SDRAM_CAL_DK_R: Addr16 = Addr16::new(0x021F_FFF8);
pub const SDRAM_CAL_DK_G: Addr16 = Addr16::new(0x021F_FFFA);
pub const SDRAM_CAL_DK_B: Addr16 = Addr16::new(0x021F_FFFC);

// ============================================================================
// Structured Peripheral Register Offsets, Struct Layouts & Typed Bitflags
// ============================================================================

/// S1C33 Interrupt Controller (`ITC_BASE = 0x0004_0000`) typed register offsets
/// and W1C factor-clear bitflags for external ASIC interrupt channels `vec[16..19]`.
pub mod itc {
    use super::{BitDisp, Field8};

    /// Priority/enable register for `vec[16]` (USB/DMA IRQ).
    pub const PRIO_VEC16: Field8 = Field8::new(0x260);
    /// W1C factor clear register for `vec[16]` (bit 0).
    pub const CLR_VEC16: Field8 = Field8::new(0x261);
    /// Priority/enable register for `vec[17]` (scan buffer backtrack IRQ).
    pub const PRIO_VEC17: Field8 = Field8::new(0x262);
    /// W1C factor clear register for `vec[17]` (bit 0).
    pub const CLR_VEC17: Field8 = Field8::new(0x263);
    /// Priority/enable register for `vec[18]` (scan/motor completion IRQ).
    pub const PRIO_VEC18: Field8 = Field8::new(0x264);
    /// W1C factor clear register for `vec[18]` (bit 0).
    pub const CLR_VEC18: Field8 = Field8::new(0x265);
    /// Priority/enable register for `vec[19]` (timers & home sensors IRQ).
    pub const PRIO_VEC19: Field8 = Field8::new(0x266);
    /// W1C factor clear register for `vec[19]` (bit 0).
    pub const CLR_VEC19: Field8 = Field8::new(0x267);

    pub const VEC16_CLR: BitDisp = CLR_VEC16.bit(0);
    pub const VEC17_CLR: BitDisp = CLR_VEC17.bit(0);
    pub const VEC18_CLR: BitDisp = CLR_VEC18.bit(0);
    pub const VEC19_CLR: BitDisp = CLR_VEC19.bit(0);
}

/// Epson USB 2.0 High-Speed / Full-Speed Device Controller (`USB_BASE = 0x0031_0000`)
/// typed 8-bit register offsets.
pub mod usb_reg {
    use super::Field8;

    // Interrupt status (W1C) registers
    pub const INT_STAT_MAIN: Field8 = Field8::new(0x00);
    pub const INT_STAT_BUS: Field8 = Field8::new(0x01);
    pub const INT_STAT_DMA: Field8 = Field8::new(0x02);
    pub const INT_STAT_03: Field8 = Field8::new(0x03);
    pub const INT_STAT_EP: Field8 = Field8::new(0x04);
    pub const INT_STAT_05: Field8 = Field8::new(0x05);
    pub const INT_STAT_06: Field8 = Field8::new(0x06);
    pub const INT_STAT_EP0: Field8 = Field8::new(0x08);
    pub const INT_STAT_EP1_IN: Field8 = Field8::new(0x09);
    pub const INT_STAT_EP2_OUT: Field8 = Field8::new(0x0A);
    pub const INT_STAT_EP3: Field8 = Field8::new(0x0B);

    // Interrupt enable registers
    pub const INT_EN_MAIN: Field8 = Field8::new(0x10);
    pub const INT_EN_BUS: Field8 = Field8::new(0x11);
    pub const INT_EN_DMA: Field8 = Field8::new(0x12);
    pub const INT_EN_13: Field8 = Field8::new(0x13);
    pub const INT_EN_EP: Field8 = Field8::new(0x14);
    pub const INT_EN_16: Field8 = Field8::new(0x16);
    pub const INT_EN_17: Field8 = Field8::new(0x17);
    pub const INT_EN_EP0: Field8 = Field8::new(0x18);
    pub const INT_EN_EP1_IN: Field8 = Field8::new(0x19);
    pub const INT_EN_EP2_OUT: Field8 = Field8::new(0x1A);
    pub const INT_EN_EP3: Field8 = Field8::new(0x1B);

    // Device address, speed, power, and link control
    pub const DEV_ADDR_1D: Field8 = Field8::new(0x1D);
    pub const DEV_CTRL_1E: Field8 = Field8::new(0x1E);
    pub const DEV_CTRL_1F: Field8 = Field8::new(0x1F);
    pub const PWR_CTRL_20: Field8 = Field8::new(0x20);
    pub const CLK_CTRL_22: Field8 = Field8::new(0x22);
    pub const PHY_CTRL_23: Field8 = Field8::new(0x23);
    /// Link status: bit 7 = VBUS present, bit 6 = Full-Speed (1) vs High-Speed (0).
    pub const LINK_STAT: Field8 = Field8::new(0x24);
    pub const TEST_CTRL_25: Field8 = Field8::new(0x25);
    pub const DEV_ADDR: Field8 = Field8::new(0x26);
    pub const DEV_CTRL_28: Field8 = Field8::new(0x28);
    /// Short-packet / auto-commit control (bit 2 = `0x04` auto short-packet).
    pub const AUTO_SHORT_CTRL: Field8 = Field8::new(0x29);

    // 8-byte USB SETUP packet buffer (`bmRequestType..wLength`)
    pub const SETUP_REQ_TYPE: Field8 = Field8::new(0x30);
    pub const SETUP_REQ: Field8 = Field8::new(0x31);
    pub const SETUP_VAL_LO: Field8 = Field8::new(0x32);
    pub const SETUP_VAL_HI: Field8 = Field8::new(0x33);
    pub const SETUP_IDX_LO: Field8 = Field8::new(0x34);
    pub const SETUP_IDX_HI: Field8 = Field8::new(0x35);
    pub const SETUP_LEN_LO: Field8 = Field8::new(0x36);
    pub const SETUP_LEN_HI: Field8 = Field8::new(0x37);

    // Endpoint 0 control/FIFO registers
    pub const EP0_CFG: Field8 = Field8::new(0x40);
    pub const EP0_CTRL: Field8 = Field8::new(0x42);
    pub const EP0_CTRL_HI: Field8 = Field8::new(0x43);
    pub const EP0_FIFO_DATA: Field8 = Field8::new(0x46);
    pub const EP0_FIFO_CTRL: Field8 = Field8::new(0x47);

    // Endpoint 1 (Bulk IN, 0x81) registers
    pub const EP1_CFG: Field8 = Field8::new(0x50);
    pub const EP1_DMA_EN: Field8 = Field8::new(0x51);
    pub const EP1_CTRL: Field8 = Field8::new(0x52);
    pub const EP1_CTRL_HI: Field8 = Field8::new(0x53);
    pub const EP1_FIFO_DATA: Field8 = Field8::new(0x56);
    pub const EP1_FIFO_CTRL: Field8 = Field8::new(0x57);

    // Endpoint 2 (Bulk OUT, 0x02) registers
    pub const EP2_CFG: Field8 = Field8::new(0x58);
    pub const EP2_DMA_EN: Field8 = Field8::new(0x59);
    pub const EP2_CTRL: Field8 = Field8::new(0x5A);
    pub const EP2_CTRL_HI: Field8 = Field8::new(0x5B);
    pub const EP2_RX_CNT_HI: Field8 = Field8::new(0x5C);
    pub const EP2_RX_CNT_LO: Field8 = Field8::new(0x5D);
    pub const EP2_FIFO_DATA: Field8 = Field8::new(0x5E);
    pub const EP2_FIFO_CTRL: Field8 = Field8::new(0x5F);

    // Endpoint 3 (USB 2.0 HS Test_Packet) registers
    pub const EP3_CFG: Field8 = Field8::new(0x60);
    pub const EP3_DMA_EN: Field8 = Field8::new(0x61);
    pub const EP3_CTRL: Field8 = Field8::new(0x62);
    pub const EP3_CTRL_HI: Field8 = Field8::new(0x63);
    pub const EP3_FIFO_DATA: Field8 = Field8::new(0x66);
    pub const EP3_FIFO_CTRL: Field8 = Field8::new(0x67);

    // USB DMA engine registers
    pub const DMA_CFG_81: Field8 = Field8::new(0x81);
    pub const DMA_CFG_82: Field8 = Field8::new(0x82);
    pub const DMA_EP_SEL_84: Field8 = Field8::new(0x84);
    pub const DMA_EP_SEL_85: Field8 = Field8::new(0x85);
    /// USB DMA start/GO register (bit 0 = GO).
    pub const DMA_GO: Field8 = Field8::new(0x88);
    /// 24-bit big-endian USB DMA byte count (`[MSB, MID, LSB]`).
    pub const DMA_LEN_HI: Field8 = Field8::new(0x8A);
    pub const DMA_LEN_MID: Field8 = Field8::new(0x8B);
    pub const DMA_LEN_LO: Field8 = Field8::new(0x8C);
}

/// Typed bitflags for frequently accessed USB 2.0 device controller control/status bits.
pub mod usb_bit {
    use super::{BitDisp, usb_reg};

    pub const EP0_EN: BitDisp = usb_reg::EP0_CFG.bit(7);
    pub const EP0_FIFO_COMMIT: BitDisp = usb_reg::EP0_FIFO_CTRL.bit(1);
    pub const EP1_CTRL_STALL: BitDisp = usb_reg::EP1_CTRL.bit(1);
    pub const EP2_CTRL_STALL: BitDisp = usb_reg::EP2_CTRL.bit(1);
    pub const EP2_FIFO_ARM: BitDisp = usb_reg::EP2_FIFO_CTRL.bit(0);
    pub const AUTO_SHORT_EN: BitDisp = usb_reg::AUTO_SHORT_CTRL.bit(2);
    pub const DMA_GO: BitDisp = usb_reg::DMA_GO.bit(0);
}

/// Typed bitflags in `ASIC_EEPROM_CTRL` (`0x0037_F0D0`) and `ASIC_EEPROM_STAT` (`0x0037_F0D1`)
/// for the bit-banged 93Cxx Microwire serial EEPROM.
pub mod eeprom_bit {
    use super::{ASIC_EEPROM_CTRL, ASIC_EEPROM_STAT, BitAddr};

    /// Serial clock (`SK`, bit 0 of `ASIC_EEPROM_CTRL`).
    pub const SK: BitAddr = ASIC_EEPROM_CTRL.bit(0);
    /// Data input (`DI`, bit 1 of `ASIC_EEPROM_CTRL`).
    pub const DI: BitAddr = ASIC_EEPROM_CTRL.bit(1);
    /// Chip select (`CS`, bit 5 of `ASIC_EEPROM_CTRL`).
    pub const CS: BitAddr = ASIC_EEPROM_CTRL.bit(5);
    /// Data output (`DO`, bit 0 of `ASIC_EEPROM_STAT`).
    pub const DO: BitAddr = ASIC_EEPROM_STAT.bit(0);
}

/// Typed bitflags in `G_SYS_STATUS` (`0x0000_052C`).
pub mod sys_status {
    use super::{BitAddr, G_SYS_STATUS};

    /// USB suspend-pending flag (bit 3).
    pub const SUSPEND_PENDING: BitAddr = G_SYS_STATUS.bit(3);
    /// Scanner ready/online flag (bit 4).
    pub const READY: BitAddr = G_SYS_STATUS.bit(4);
    /// Motor / scanner busy flag (bit 6).
    pub const BUSY: BitAddr = G_SYS_STATUS.bit(6);
    /// Latched fatal error flag (bit 7).
    pub const FATAL_ERR: BitAddr = G_SYS_STATUS.bit(7);
}

/// Typed bitflags in `G_SCAN_FLAGS` (`0x0000_0524`).
pub mod scan_flags {
    use super::{BitAddr, G_SCAN_FLAGS};

    /// Home sensor verified after move (bit 0).
    pub const HOME_OK: BitAddr = G_SCAN_FLAGS.bit(0);
    /// Status LED blink toggle latch (bit 2).
    pub const LED_BLINK: BitAddr = G_SCAN_FLAGS.bit(2);
    /// Calibration/parameter block ready flag (bit 3).
    pub const CAL_READY: BitAddr = G_SCAN_FLAGS.bit(3);
    /// Active scan USB DMA transfer flag (bit 4).
    pub const DMA_ACTIVE: BitAddr = G_SCAN_FLAGS.bit(4);
    /// Ring-buffer backtrack IRQ latched (bit 6).
    pub const BACKTRACK_HIT: BitAddr = G_SCAN_FLAGS.bit(6);
}

/// Typed bitflags in `G_ERR_FLAGS` (`0x0000_0550`).
pub mod err_flags {
    use super::{BitAddr, G_ERR_FLAGS};

    /// Homing error flag (bit 1).
    pub const HOME_ERR: BitAddr = G_ERR_FLAGS.bit(1);
    /// TPU error/missing flag (bit 2).
    pub const TPU_ERR: BitAddr = G_ERR_FLAGS.bit(2);
    /// AFE init/selftest error flag (bit 3).
    pub const AFE_ERR: BitAddr = G_ERR_FLAGS.bit(3);
    /// Lamp warmup/brightness error flag (bit 4).
    pub const LAMP_ERR: BitAddr = G_ERR_FLAGS.bit(4);
}

/// Typed bitflags in `G_BOOT_TASK_MASK` (`0x0000_054C`).
pub mod boot_task {
    use super::{BitAddr, G_BOOT_TASK_MASK};

    /// Post-home calibration task pending (bit 1).
    pub const POST_HOME_CAL: BitAddr = G_BOOT_TASK_MASK.bit(1);
    /// Deferred enter-sleep request (bit 4).
    pub const ENTER_SLEEP: BitAddr = G_BOOT_TASK_MASK.bit(4);
}

/// Typed bitflags for frequently accessed GT-X820 ASIC MMIO control bits.
pub mod asic_bit {
    use super::{
        ASIC_AUX_FCF2, ASIC_BUF_CTRL, ASIC_DMA_CTRL, ASIC_DMA_GO, ASIC_GAMMA_CTRL, ASIC_MOT_SYNC,
        ASIC_SCAN_GO, ASIC_TMR_CTRL, BitAddr,
    };

    /// ASIC DMA direction/enable bit (bit 7 of `ASIC_DMA_CTRL`).
    pub const DMA_CTRL_BIT7: BitAddr = ASIC_DMA_CTRL.bit(7);
    /// ASIC DMA GO trigger (bit 0 of `ASIC_DMA_GO`).
    pub const DMA_GO: BitAddr = ASIC_DMA_GO.bit(0);
    /// Ring buffer enable (bit 0 of `ASIC_BUF_CTRL`).
    pub const BUF_EN: BitAddr = ASIC_BUF_CTRL.bit(0);
    /// Ring buffer reset pulse (bit 7 of `ASIC_BUF_CTRL`).
    pub const BUF_RST: BitAddr = ASIC_BUF_CTRL.bit(7);
    /// Hardware gamma LUT RAM CPU-access enable (bit 3 of `ASIC_GAMMA_CTRL`).
    pub const GAMMA_LUT_ACCESS: BitAddr = ASIC_GAMMA_CTRL.bit(3);
    /// Hardware gamma pipeline enable (bit 7 of `ASIC_GAMMA_CTRL`).
    pub const GAMMA_EN: BitAddr = ASIC_GAMMA_CTRL.bit(7);
    /// Scan line capture start (bit 0 of `ASIC_SCAN_GO`).
    pub const SCAN_GO: BitAddr = ASIC_SCAN_GO.bit(0);
    /// AFE line-sync clock enable (bit 0 of `ASIC_MOT_SYNC`).
    pub const MOT_SYNC_AFE: BitAddr = ASIC_MOT_SYNC.bit(0);
    /// Motor-to-CCD scan sync enable (bit 1 of `ASIC_MOT_SYNC`).
    pub const MOT_SYNC_SCAN: BitAddr = ASIC_MOT_SYNC.bit(1);
    /// ASIC Timer 0 enable (bit 0 of `ASIC_TMR_CTRL`).
    pub const TMR0_EN: BitAddr = ASIC_TMR_CTRL.bit(0);
    /// Auxiliary reset pulse bit (bit 0 of `ASIC_AUX_FCF2`).
    pub const AUX_FCF2_RST: BitAddr = ASIC_AUX_FCF2.bit(0);
}

/// Typed field displacements within `G_CAL_SCAN_CFG` (`0x0000_0420`).
pub mod cal_scan_cfg {
    use super::{Field8, Field16, Field32};

    pub const HORIZ_DIV: Field8 = Field8::new(1);
    pub const X_START: Field16 = Field16::new(4);
    pub const X_LEN: Field16 = Field16::new(6);
    pub const PIXELS_PER_LINE: Field16 = Field16::new(8);
    pub const LINES: Field16 = Field16::new(10);
    pub const BYTES_PER_LINE: Field32 = Field32::new(12);
}

/// Typed field displacements within `G_EUP_SLEEP_CTX` (`0x0000_0634`).
pub mod eup_ctx {
    use super::{Field8, Field16, Field32};

    pub const ARMED: Field8 = Field8::new(0);
    pub const STRAP_AND_ENABLE: Field8 = Field8::new(4);
    pub const ENABLED: Field8 = Field8::new(5);
    pub const MAGIC: Field16 = Field16::new(4);
    pub const LIMIT: Field32 = Field32::new(8);
    pub const ELAPSED: Field32 = Field32::new(12);
}

/// Wire command prefixes and commonly tested opcodes (`0x1B` / `0x1E`).
pub mod cmd {
    pub const PREFIX_1B: i32 = 0x1B;
    pub const PREFIX_1E: i32 = 0x1E;

    pub const OP_1B_STATUS: i32 = 0x03;
    pub const OP_1B_IDENTITY: i32 = 0x13;
    pub const OP_1B_RESET: i32 = 0x40;

    pub const OP_1E_HOME: i32 = 0x45;
    pub const OP_1E_READ_PARAM_BLK: i32 = 0x53;
    pub const OP_1E_ERR_FLAGS: i32 = 0x65;
    pub const OP_1E_BUTTON: i32 = 0x85;
}
