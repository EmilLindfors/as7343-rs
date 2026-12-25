//! AS7343 Register Address Map
//!
//! This module provides a complete overview of all AS7343 registers with their
//! addresses, access modes, and bank requirements.
//!
//! # Register Bank Architecture
//!
//! The AS7343 uses a bank-switched register map:
//! - **Bank 0** (REG_BANK=0 in CFG0): Registers 0x80+ plus some in 0x65-0x6B range
//! - **Bank 1** (REG_BANK=1 in CFG0): Registers 0x58-0x66 (identification and GPIO)
//!
//! The driver handles bank switching automatically.
//!
//! # Data Register Layout
//!
//! The 18 data registers (DATA_0 through DATA_17) hold spectral measurements.
//! Each is 16-bit (low byte first). The mapping depends on SMUX configuration.

/// Complete register address enumeration for AS7343.
///
/// This enum provides a type-safe way to reference any register address.
/// All addresses are from the AS7343 datasheet (June 2023 revision).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Register {
    // ========================================================================
    // Bank 1 Registers (0x58-0x6B) — Require REG_BANK=1 in CFG0
    // ========================================================================
    /// AUXID (0x58) — Auxiliary device identification [3:0]
    AuxId = 0x58,

    /// REVID (0x59) — Silicon revision [2:0]
    RevId = 0x59,

    /// ID (0x5A) — Device identification (should read 0x81)
    Id = 0x5A,

    /// CFG10 (0x65) — Flicker detection persistence [2:0]
    Cfg10 = 0x65,

    /// CFG12 (0x66) — Spectral threshold channel select [2:0]
    Cfg12 = 0x66,

    /// GPIO (0x6B) — GPIO configuration and status
    /// [D4: GPIO_INV, D3: GPIO_IN_EN, D2: GPIO_OUT, D1: GPIO_IN]
    Gpio = 0x6B,

    // ========================================================================
    // Bank 0 Registers (0x80+) — Require REG_BANK=0 in CFG0
    // ========================================================================

    // --- Core Enable/Timing ---
    /// ENABLE (0x80) — Master enable register
    /// [D6: FDEN, D4: SMUXEN, D3: WEN, D1: SP_EN, D0: PON]
    Enable = 0x80,

    /// ATIME (0x81) — Integration time step count (0-255)
    /// Integration = (ATIME+1) × (ASTEP+1) × 2.78µs
    Atime = 0x81,

    /// WTIME (0x83) — Wait time between measurements
    Wtime = 0x83,

    /// SP_TH_L_LSB (0x84) — Spectral threshold low, LSB
    SpThLLsb = 0x84,
    /// SP_TH_L_MSB (0x85) — Spectral threshold low, MSB
    SpThLMsb = 0x85,
    /// SP_TH_H_LSB (0x86) — Spectral threshold high, LSB
    SpThHLsb = 0x86,
    /// SP_TH_H_MSB (0x87) — Spectral threshold high, MSB
    SpThHMsb = 0x87,

    // --- Status Registers ---
    /// STATUS2 (0x90) — Saturation and data validity
    /// [D7: AVALID, D4: ASAT_DIG, D3: ASAT_ANA, D1: FDSAT_ANA, D0: FDSAT_DIG]
    Status2 = 0x90,

    /// STATUS3 (0x91) — Spectral threshold interrupt status
    /// [D5: INT_SP_H, D4: INT_SP_L]
    Status3 = 0x91,

    /// STATUS (0x93) — Main interrupt status (write to clear)
    /// [D7: ASAT, D3: AINT, D2: FINT, D0: SINT]
    Status = 0x93,

    /// ASTATUS (0x94) — Auto-gain status
    /// [D7: ASAT_STATUS, D3:0: AGAIN_STATUS]
    Astatus = 0x94,

    // --- Spectral Data Registers (18 × 16-bit) ---
    /// DATA_0_L (0x95) — Data channel 0, low byte
    Data0L = 0x95,
    /// DATA_0_H (0x96) — Data channel 0, high byte
    Data0H = 0x96,
    /// DATA_1_L (0x97)
    Data1L = 0x97,
    /// DATA_1_H (0x98)
    Data1H = 0x98,
    /// DATA_2_L (0x99)
    Data2L = 0x99,
    /// DATA_2_H (0x9A)
    Data2H = 0x9A,
    /// DATA_3_L (0x9B)
    Data3L = 0x9B,
    /// DATA_3_H (0x9C)
    Data3H = 0x9C,
    /// DATA_4_L (0x9D)
    Data4L = 0x9D,
    /// DATA_4_H (0x9E)
    Data4H = 0x9E,
    /// DATA_5_L (0x9F)
    Data5L = 0x9F,
    /// DATA_5_H (0xA0)
    Data5H = 0xA0,
    /// DATA_6_L (0xA1)
    Data6L = 0xA1,
    /// DATA_6_H (0xA2)
    Data6H = 0xA2,
    /// DATA_7_L (0xA3)
    Data7L = 0xA3,
    /// DATA_7_H (0xA4)
    Data7H = 0xA4,
    /// DATA_8_L (0xA5)
    Data8L = 0xA5,
    /// DATA_8_H (0xA6)
    Data8H = 0xA6,
    /// DATA_9_L (0xA7)
    Data9L = 0xA7,
    /// DATA_9_H (0xA8)
    Data9H = 0xA8,
    /// DATA_10_L (0xA9)
    Data10L = 0xA9,
    /// DATA_10_H (0xAA)
    Data10H = 0xAA,
    /// DATA_11_L (0xAB)
    Data11L = 0xAB,
    /// DATA_11_H (0xAC)
    Data11H = 0xAC,
    /// DATA_12_L (0xAD)
    Data12L = 0xAD,
    /// DATA_12_H (0xAE)
    Data12H = 0xAE,
    /// DATA_13_L (0xAF)
    Data13L = 0xAF,
    /// DATA_13_H (0xB0)
    Data13H = 0xB0,
    /// DATA_14_L (0xB1)
    Data14L = 0xB1,
    /// DATA_14_H (0xB2)
    Data14H = 0xB2,
    /// DATA_15_L (0xB3)
    Data15L = 0xB3,
    /// DATA_15_H (0xB4)
    Data15H = 0xB4,
    /// DATA_16_L (0xB5)
    Data16L = 0xB5,
    /// DATA_16_H (0xB6)
    Data16H = 0xB6,
    /// DATA_17_L (0xB7)
    Data17L = 0xB7,
    /// DATA_17_H (0xB8)
    Data17H = 0xB8,

    // --- More Status Registers ---
    /// STATUS5 (0xBB) — System interrupt details
    /// [D4: SINT_FD, D3: SINT_SMUX]
    Status5 = 0xBB,

    /// STATUS4 (0xBC) — FIFO, temperature, and timing status
    /// [D7: FIFO_OV, D5: OVTEMP, D4: FD_TRIG, D3: SP_TRIG, D2: SAI_ACT, D0: INT_BUSY]
    Status4 = 0xBC,

    // --- Configuration Registers ---
    /// CFG0 (0xBF) — Bank select and power configuration
    /// [D5: LOW_POWER, D4: REG_BANK, D2: WLONG]
    Cfg0 = 0xBF,

    /// CFG1 (0xC6) — Gain control
    /// [D4:0: AGAIN — 0=0.5x to 12=2048x]
    Cfg1 = 0xC6,

    /// CFG3 (0xC7) — Sleep after interrupt
    /// [D4: SAI]
    Cfg3 = 0xC7,

    /// CFG8 (0xC9) — FIFO threshold
    /// [D7:6: FIFO_TH — 0=64, 1=32, 2=16, 3=8 entries]
    Cfg8 = 0xC9,

    /// CFG9 (0xCA) — System interrupt configuration
    /// [D6: SIEN_FD, D4: SIEN_SMUX]
    Cfg9 = 0xCA,

    /// LED (0xCD) — LED current control
    /// [D7: LED_ACT, D6:0: LED_DRIVE (4-258mA in 2mA steps)]
    Led = 0xCD,

    /// PERS (0xCF) — Interrupt persistence filter
    /// [D3:0: APERS — consecutive cycles required]
    Pers = 0xCF,

    /// ASTEP_L (0xD4) — Integration step duration, low byte
    AstepL = 0xD4,
    /// ASTEP_H (0xD5) — Integration step duration, high byte
    AstepH = 0xD5,

    /// CFG20 (0xD6) — Flicker detection configuration
    /// [D7: FD_FIFO_8b, D6: auto_SMUX]
    Cfg20 = 0xD6,

    /// AGC_GAIN_MAX (0xD7) — Auto-gain ceiling
    /// [D7:4: AGC_FD_GAIN_MAX]
    AgcGainMax = 0xD7,

    /// AZ_CONFIG (0xDE) — Auto-zero configuration
    /// [D7:0: AZ_NTH_ITERATION]
    AzConfig = 0xDE,

    /// FD_CFG0 / FIFO_CFG0 (0xDF) — Flicker data to FIFO
    /// [D7: FIFO_WRITE_FD, D6:0: reserved (0x41)]
    FdCfg0 = 0xDF,

    /// FD_TIME_1 (0xE0) — Flicker detection timing, low byte
    FdTime1 = 0xE0,

    /// FD_TIME_2 (0xE2) — Flicker detection timing/gain
    /// [D7:3: FD_GAIN, D2:0: FD_TIME[10:8]]
    FdTime2 = 0xE2,

    /// FD_STATUS (0xE3) — Flicker detection status
    /// [D5: FD_VALID, D4: FD_SAT, D3: FD_120Hz_VALID, D2: FD_100Hz_VALID, D1: FD_120Hz, D0: FD_100Hz]
    FdStatus = 0xE3,

    /// CFG6 (0xF5) — SMUX command
    /// [D4:3: SMUX_CMD — 0=ROM_INIT, 1=READ, 2=WRITE]
    Cfg6 = 0xF5,

    /// INTENAB (0xF9) — Interrupt enable
    /// [D7: ASIEN, D3: SP_IEN, D2: FIEN, D0: SIEN]
    Intenab = 0xF9,

    /// CONTROL (0xFA) — Control functions
    /// [D4: SW_RESET, D3: SP_MAN_AZ, D2: FIFO_CLR, D0: CLEAR_SAI_ACT]
    Control = 0xFA,

    /// FIFO_MAP (0xFC) — FIFO channel mapping
    /// [D6:1: CH5-CH0 write enable, D0: ASTATUS write enable]
    FifoMap = 0xFC,

    /// FIFO_LVL (0xFD) — FIFO level (read-only)
    /// [D7:0: Number of 2-byte entries in FIFO]
    FifoLvl = 0xFD,

    /// FDATA_L (0xFE) — FIFO data port, low byte
    FdataL = 0xFE,
    /// FDATA_H (0xFF) — FIFO data port, high byte
    FdataH = 0xFF,
}

impl Register {
    /// Returns the raw address as a u8.
    #[inline]
    pub const fn addr(self) -> u8 {
        self as u8
    }

    /// Returns which bank this register belongs to.
    pub const fn bank(self) -> RegBank {
        match self as u8 {
            // Bank 1: 0x58-0x6B (identification and GPIO)
            0x58..=0x6B => RegBank::Bank1,
            // Bank 0: everything else (0x80+)
            _ => RegBank::Bank0,
        }
    }

    /// Returns true if this register requires bank 1.
    #[inline]
    pub const fn requires_bank1(self) -> bool {
        matches!(self as u8, 0x58..=0x6B)
    }
}

/// Data register indices for direct access.
///
/// These correspond to DATA_0 through DATA_17 (addresses 0x95-0xB8).
/// Each index represents a 16-bit value split across two consecutive addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DataChannel {
    Ch0 = 0,
    Ch1 = 1,
    Ch2 = 2,
    Ch3 = 3,
    Ch4 = 4,
    Ch5 = 5,
    Ch6 = 6,
    Ch7 = 7,
    Ch8 = 8,
    Ch9 = 9,
    Ch10 = 10,
    Ch11 = 11,
    Ch12 = 12,
    Ch13 = 13,
    Ch14 = 14,
    Ch15 = 15,
    Ch16 = 16,
    Ch17 = 17,
}

impl DataChannel {
    /// Base address of DATA_0_L
    pub const DATA_BASE: u8 = 0x95;

    /// Returns the low byte address for this data channel.
    #[inline]
    pub const fn addr_low(self) -> u8 {
        Self::DATA_BASE + (self as u8) * 2
    }

    /// Returns the high byte address for this data channel.
    #[inline]
    pub const fn addr_high(self) -> u8 {
        Self::DATA_BASE + (self as u8) * 2 + 1
    }
}

// ============================================================================
// 16-bit Register Constants
// ============================================================================

/// ASTEP register (0xD4-0xD5) — Integration step duration (16-bit).
///
/// Integration time = (ATIME + 1) × (ASTEP + 1) × 2.78µs
///
/// # Example
/// ```
/// use as7343::regs::addresses::AstepReg;
///
/// // Get register addresses
/// assert_eq!(AstepReg::ADDR_L, 0xD4);
/// assert_eq!(AstepReg::ADDR_H, 0xD5);
///
/// // Calculate integration time (ATIME=29, ASTEP=599 → ~50ms)
/// let us = AstepReg::integration_time_us(29, 599);
/// assert_eq!(us, 50040);
/// ```
pub struct AstepReg;

impl AstepReg {
    /// Low byte address (0xD4)
    pub const ADDR_L: u8 = 0xD4;
    /// High byte address (0xD5)
    pub const ADDR_H: u8 = 0xD5;

    /// Default value from datasheet (599 → ~50ms with ATIME=29)
    pub const DEFAULT: u16 = 599;

    /// Maximum value (65535)
    pub const MAX: u16 = 0xFFFF;

    /// Time per step in microseconds (2.78µs)
    pub const STEP_US: f32 = 2.78;

    /// Calculate integration time in milliseconds.
    ///
    /// Formula: (atime + 1) × (astep + 1) × 2.78µs
    #[inline]
    pub const fn integration_time_us(atime: u8, astep: u16) -> u32 {
        // Use integer math: 278 * value / 100 to avoid float
        let cycles = (atime as u32 + 1) * (astep as u32 + 1);
        (cycles * 278) / 100
    }
}

/// SP_TH_L register (0x84-0x85) — Spectral threshold low (16-bit).
pub struct SpThL;

impl SpThL {
    /// LSB address (0x84)
    pub const ADDR_LSB: u8 = 0x84;
    /// MSB address (0x85)
    pub const ADDR_MSB: u8 = 0x85;
}

/// SP_TH_H register (0x86-0x87) — Spectral threshold high (16-bit).
pub struct SpThH;

impl SpThH {
    /// LSB address (0x86)
    pub const ADDR_LSB: u8 = 0x86;
    /// MSB address (0x87)
    pub const ADDR_MSB: u8 = 0x87;
}

/// FDATA register (0xFE-0xFF) — FIFO data port (16-bit).
///
/// Reading from this register pair retrieves the next 16-bit value from the FIFO.
/// The FIFO auto-increments on read.
pub struct Fdata;

impl Fdata {
    /// Low byte address (0xFE)
    pub const ADDR_L: u8 = 0xFE;
    /// High byte address (0xFF)
    pub const ADDR_H: u8 = 0xFF;
}

// Gain is defined in core::config and re-exported here for backwards compatibility
pub use crate::core::config::Gain;

/// SMUX command values for CFG6 register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SmuxCmd {
    /// Initialize SMUX from ROM default
    RomInit = 0,
    /// Read SMUX configuration
    Read = 1,
    /// Write SMUX configuration
    Write = 2,
}

impl SmuxCmd {
    /// Returns the raw value shifted to bits [4:3].
    #[inline]
    pub const fn to_byte(self) -> u8 {
        (self as u8) << 3
    }
}

/// FIFO threshold values for CFG8 register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FifoThreshold {
    /// Interrupt when 64+ entries (128 bytes) in FIFO
    Entries64 = 0,
    /// Interrupt when 32+ entries (64 bytes) in FIFO
    Entries32 = 1,
    /// Interrupt when 16+ entries (32 bytes) in FIFO
    Entries16 = 2,
    /// Interrupt when 8+ entries (16 bytes) in FIFO
    Entries8 = 3,
}

impl FifoThreshold {
    /// Returns the threshold entry count.
    pub const fn entries(self) -> u8 {
        match self {
            FifoThreshold::Entries64 => 64,
            FifoThreshold::Entries32 => 32,
            FifoThreshold::Entries16 => 16,
            FifoThreshold::Entries8 => 8,
        }
    }

    /// Returns the raw value shifted to bits [7:6].
    #[inline]
    pub const fn to_byte(self) -> u8 {
        (self as u8) << 6
    }
}

/// Which register bank a register lives in.
///
/// The AS7343 overlaps two address ranges behind a bank select bit:
/// - Bank 0: registers 0x80 and above (main config, status, data)
/// - Bank 1: registers 0x58–0x66 (ID, AUXID, REVID, CFG12, GPIO)
///
/// The driver switches banks automatically before each access
/// and restores bank 0 afterwards (since that's where most
/// registers live).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum RegBank {
    Bank0 = 0x00,
    Bank1 = 0x10,
}

impl RegBank {
    /// Returns the raw value shifted to bits [7:6].
    #[inline]
    pub const fn to_byte(self) -> u8 {
        self as u8
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_register_addresses() {
        assert_eq!(Register::Enable.addr(), 0x80);
        assert_eq!(Register::Atime.addr(), 0x81);
        assert_eq!(Register::Status.addr(), 0x93);
        assert_eq!(Register::Id.addr(), 0x5A);
        assert_eq!(Register::Cfg0.addr(), 0xBF);
        assert_eq!(Register::FifoMap.addr(), 0xFC);
        assert_eq!(Register::FifoLvl.addr(), 0xFD);
    }

    #[test]
    fn test_bank_determination() {
        // Bank 1 registers
        assert!(Register::Id.requires_bank1());
        assert!(Register::AuxId.requires_bank1());
        assert!(Register::RevId.requires_bank1());
        assert!(Register::Cfg12.requires_bank1());
        assert!(Register::Gpio.requires_bank1());
        assert!(Register::Cfg10.requires_bank1());

        // Bank 0 registers
        assert!(!Register::Enable.requires_bank1());
        assert!(!Register::Status.requires_bank1());
        assert!(!Register::FifoMap.requires_bank1());
        assert!(!Register::Cfg0.requires_bank1());
    }

    #[test]
    fn test_data_channel_addresses() {
        assert_eq!(DataChannel::Ch0.addr_low(), 0x95);
        assert_eq!(DataChannel::Ch0.addr_high(), 0x96);
        assert_eq!(DataChannel::Ch5.addr_low(), 0x9F);
        assert_eq!(DataChannel::Ch17.addr_low(), 0xB7);
        assert_eq!(DataChannel::Ch17.addr_high(), 0xB8);
    }

    #[test]
    fn test_gain_multipliers() {
        assert_eq!(Gain::X0_5.multiplier(), 0.5);
        assert_eq!(Gain::X1.multiplier(), 1.0);
        assert_eq!(Gain::X256.multiplier(), 256.0);
        assert_eq!(Gain::X2048.multiplier(), 2048.0);
    }

    #[test]
    fn test_fifo_threshold() {
        assert_eq!(FifoThreshold::Entries64.entries(), 64);
        assert_eq!(FifoThreshold::Entries64.to_byte(), 0x00);
        assert_eq!(FifoThreshold::Entries32.to_byte(), 0x40);
        assert_eq!(FifoThreshold::Entries16.to_byte(), 0x80);
        assert_eq!(FifoThreshold::Entries8.to_byte(), 0xC0);
    }

    #[test]
    fn test_astep_addresses() {
        assert_eq!(AstepReg::ADDR_L, 0xD4);
        assert_eq!(AstepReg::ADDR_H, 0xD5);
        assert_eq!(AstepReg::DEFAULT, 599);
    }

    #[test]
    fn test_astep_integration_time() {
        // Default: ATIME=29, ASTEP=599 → ~50ms
        let us = AstepReg::integration_time_us(29, 599);
        // (29+1) * (599+1) * 2.78 = 30 * 600 * 2.78 = 50,040µs
        assert_eq!(us, 50040);
    }

    #[test]
    fn test_16bit_register_addresses() {
        // Spectral thresholds
        assert_eq!(SpThL::ADDR_LSB, 0x84);
        assert_eq!(SpThL::ADDR_MSB, 0x85);
        assert_eq!(SpThH::ADDR_LSB, 0x86);
        assert_eq!(SpThH::ADDR_MSB, 0x87);

        // FIFO data port
        assert_eq!(Fdata::ADDR_L, 0xFE);
        assert_eq!(Fdata::ADDR_H, 0xFF);
    }
}
