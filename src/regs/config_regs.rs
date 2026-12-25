//! Additional configuration register structs for AS7343
//!
//! These registers cover gain, sleep-after-interrupt, system interrupt config,
//! auto-SMUX, persistence filter, auto-zero, and spectral thresholds.

use crate::impl_register_byte_bank0;
use crate::impl_register_word_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};

/// CFG1 register (0xC6) — Gain control
///
/// Bits 4:0 = AGAIN — spectral engine gain setting (0=0.5x to 12=2048x)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Cfg1 {
    /// AGAIN value (raw 0-12)
    pub again: u8,
}

impl Cfg1 {
    /// Create from a gain raw value (bits 4:0)
    pub const fn new(again: u8) -> Self {
        Self {
            again: again & 0x1F,
        }
    }

    pub fn from_byte(b: u8) -> Self {
        Self { again: b & 0x1F }
    }

    pub fn to_byte(&self) -> u8 {
        self.again & 0x1F
    }
}

impl_register_byte_bank0!(Cfg1, Register::Cfg1, rw);

/// CFG3 register (0xC7) — Sleep After Interrupt configuration
///
/// Bit 4 = SAI — when set, the sensor enters sleep after an interrupt fires.
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Cfg3 {
    /// Sleep After Interrupt enable
    pub sai: bool,
}

impl Cfg3 {
    pub fn from_byte(b: u8) -> Self {
        Self {
            sai: b & (1 << 4) != 0,
        }
    }

    pub fn to_byte(&self) -> u8 {
        (self.sai as u8) << 4
    }
}

impl_register_byte_bank0!(Cfg3, Register::Cfg3, rw);

/// CFG9 register (0xCA) — System interrupt configuration
///
/// - Bit 6: SIEN_FD — Flicker detection system interrupt enable
/// - Bit 4: SIEN_SMUX — SMUX completion system interrupt enable
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Cfg9 {
    /// Flicker detection system interrupt enable
    pub sien_fd: bool,
    /// SMUX completion system interrupt enable
    pub sien_smux: bool,
}

impl Cfg9 {
    pub fn from_byte(b: u8) -> Self {
        Self {
            sien_fd: b & (1 << 6) != 0,
            sien_smux: b & (1 << 4) != 0,
        }
    }

    pub fn to_byte(&self) -> u8 {
        ((self.sien_fd as u8) << 6) | ((self.sien_smux as u8) << 4)
    }
}

impl_register_byte_bank0!(Cfg9, Register::Cfg9, rw);

/// CFG20 register (0xD6) — Auto-SMUX and flicker FIFO configuration
///
/// - Bits 6:5: auto_SMUX — auto-SMUX mode (0=off/6ch, 2=12ch, 3=18ch)
/// - Bit 7: FD_FIFO_8b — flicker data 8-bit mode
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Cfg20 {
    /// Auto-SMUX mode raw value (bits 6:5)
    pub auto_smux: u8,
    /// Flicker data 8-bit FIFO mode
    pub fd_fifo_8b: bool,
}

impl Cfg20 {
    /// Create with a specific auto-SMUX mode raw value
    pub const fn with_auto_smux(mode: u8) -> Self {
        Self {
            auto_smux: mode & 0x03,
            fd_fifo_8b: false,
        }
    }

    pub fn from_byte(b: u8) -> Self {
        Self {
            auto_smux: (b >> 5) & 0x03,
            fd_fifo_8b: b & (1 << 7) != 0,
        }
    }

    pub fn to_byte(&self) -> u8 {
        ((self.fd_fifo_8b as u8) << 7) | ((self.auto_smux & 0x03) << 5)
    }
}

impl_register_byte_bank0!(Cfg20, Register::Cfg20, rw);

/// PERS register (0xCF) — Interrupt persistence filter
///
/// Bits 3:0 = APERS — number of consecutive threshold violations required
/// before an AINT interrupt is generated.
///
/// - 0: Every spectral cycle generates an interrupt
/// - 1-15: Require N consecutive cycles exceeding threshold
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Pers {
    /// Persistence filter value (0-15)
    pub apers: u8,
}

impl Pers {
    /// Create with a specific persistence count
    pub const fn new(apers: u8) -> Self {
        Self {
            apers: apers & 0x0F,
        }
    }

    pub fn from_byte(b: u8) -> Self {
        Self { apers: b & 0x0F }
    }

    pub fn to_byte(&self) -> u8 {
        self.apers & 0x0F
    }
}

impl_register_byte_bank0!(Pers, Register::Pers, rw);

/// AZ_CONFIG register (0xDE) — Auto-zero configuration
///
/// Bits 7:0 = AZ_NTH_ITERATION — how often auto-zero is performed.
///
/// - 0: Auto-zero runs before every measurement cycle (never skips)
/// - N>0: Auto-zero runs once every N-th iteration
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct AzConfig {
    /// Auto-zero frequency (0 = every cycle, N = every Nth cycle)
    pub az_nth_iteration: u8,
}

impl AzConfig {
    /// Create with a specific auto-zero frequency
    pub const fn new(nth: u8) -> Self {
        Self {
            az_nth_iteration: nth,
        }
    }

    pub fn from_byte(b: u8) -> Self {
        Self {
            az_nth_iteration: b,
        }
    }

    pub fn to_byte(&self) -> u8 {
        self.az_nth_iteration
    }
}

impl_register_byte_bank0!(AzConfig, Register::AzConfig, rw);

/// SP_TH_L register (0x84-0x85) — Spectral low threshold (16-bit)
///
/// When the selected ADC channel value drops below this threshold
/// (and persistence is met), an AINT interrupt is generated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct SpThresholdLow(pub u16);

impl SpThresholdLow {
    /// Create a new low threshold
    pub const fn new(threshold: u16) -> Self {
        Self(threshold)
    }

    pub fn from_le_bytes(b: [u8; 2]) -> Self {
        Self(u16::from_le_bytes(b))
    }

    pub fn to_le_bytes(&self) -> [u8; 2] {
        self.0.to_le_bytes()
    }
}

impl_register_word_bank0!(SpThresholdLow, Register::SpThLLsb, rw);

/// SP_TH_H register (0x86-0x87) — Spectral high threshold (16-bit)
///
/// When the selected ADC channel value exceeds this threshold
/// (and persistence is met), an AINT interrupt is generated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct SpThresholdHigh(pub u16);

impl SpThresholdHigh {
    /// Create a new high threshold
    pub const fn new(threshold: u16) -> Self {
        Self(threshold)
    }

    pub fn from_le_bytes(b: [u8; 2]) -> Self {
        Self(u16::from_le_bytes(b))
    }

    pub fn to_le_bytes(&self) -> [u8; 2] {
        self.0.to_le_bytes()
    }
}

impl_register_word_bank0!(SpThresholdHigh, Register::SpThHLsb, rw);

/// FD_TIME_1 register (0xE0) — Flicker detection timing, low byte
///
/// Lower 8 bits of the 11-bit FD_TIME value.
/// FD integration time = (FD_TIME + 1) × 2.78µs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FdTime1(pub u8);

impl FdTime1 {
    pub fn from_byte(b: u8) -> Self {
        Self(b)
    }

    pub fn to_byte(&self) -> u8 {
        self.0
    }
}

impl_register_byte_bank0!(FdTime1, Register::FdTime1, rw);

/// FD_TIME_2 register (0xE2) — Flicker detection gain and timing high bits
///
/// - Bits 7:3 = FD_GAIN (4-bit gain value, same encoding as AGAIN)
/// - Bits 2:0 = FD_TIME\[10:8\] (upper 3 bits of 11-bit FD_TIME)
///
/// **Note:** Legacy code had a bug writing FD_GAIN to FD_CFG0 (0xDF) instead
/// of this register. The correct location per the datasheet is here (0xE2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FdTime2 {
    /// FD_GAIN raw value (0-12), same encoding as AGAIN
    pub fd_gain: u8,
    /// Upper 3 bits of the 11-bit FD_TIME value (bits 10:8)
    pub fd_time_high: u8,
}

impl FdTime2 {
    pub fn from_byte(b: u8) -> Self {
        Self {
            fd_gain: (b >> 3) & 0x0F,
            fd_time_high: b & 0x07,
        }
    }

    pub fn to_byte(&self) -> u8 {
        ((self.fd_gain & 0x0F) << 3) | (self.fd_time_high & 0x07)
    }
}

impl_register_byte_bank0!(FdTime2, Register::FdTime2, rw);

/// AGC_GAIN_MAX register (0xD7) — Auto-gain ceiling
///
/// - Bits 7:4 = AGC_FD_GAIN_MAX — maximum gain for flicker detection AGC
/// - Bits 3:0 = AGC_AGAIN_MAX — maximum gain for spectral engine AGC
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct AgcGainMax {
    /// Maximum gain for flicker detection AGC (raw 0-12)
    pub agc_fd_gain_max: u8,
    /// Maximum gain for spectral engine AGC (raw 0-12)
    pub agc_again_max: u8,
}

impl AgcGainMax {
    pub fn from_byte(b: u8) -> Self {
        Self {
            agc_fd_gain_max: (b >> 4) & 0x0F,
            agc_again_max: b & 0x0F,
        }
    }

    pub fn to_byte(&self) -> u8 {
        ((self.agc_fd_gain_max & 0x0F) << 4) | (self.agc_again_max & 0x0F)
    }
}

impl_register_byte_bank0!(AgcGainMax, Register::AgcGainMax, rw);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_cfg1_gain() {
        let cfg = Cfg1::new(9); // X256
        assert_eq!(cfg.to_byte(), 9);
        let decoded = Cfg1::from_byte(0x09);
        assert_eq!(decoded.again, 9);
    }

    #[test]
    fn test_cfg3_sai() {
        let cfg = Cfg3 { sai: true };
        assert_eq!(cfg.to_byte(), 0x10);
        let decoded = Cfg3::from_byte(0x10);
        assert!(decoded.sai);
    }

    #[test]
    fn test_cfg20_auto_smux() {
        // 18-channel mode: auto_smux=3, bits 6:5 = 0b11 = 0x60
        let cfg = Cfg20::with_auto_smux(3);
        assert_eq!(cfg.to_byte(), 0x60);
        let decoded = Cfg20::from_byte(0x60);
        assert_eq!(decoded.auto_smux, 3);
        assert!(!decoded.fd_fifo_8b);
    }

    #[test]
    fn test_pers() {
        let pers = Pers::new(5);
        assert_eq!(pers.to_byte(), 5);
        let decoded = Pers::from_byte(0x05);
        assert_eq!(decoded.apers, 5);
    }

    #[test]
    fn test_az_config() {
        let az = AzConfig::new(0);
        assert_eq!(az.to_byte(), 0);
        let az = AzConfig::new(255);
        assert_eq!(az.to_byte(), 255);
    }

    #[test]
    fn test_sp_threshold_low() {
        let th = SpThresholdLow::new(1000);
        let bytes = th.to_le_bytes();
        assert_eq!(bytes, [0xE8, 0x03]);
        let decoded = SpThresholdLow::from_le_bytes(bytes);
        assert_eq!(decoded.0, 1000);
    }

    #[test]
    fn test_sp_threshold_high() {
        let th = SpThresholdHigh::new(50000);
        let bytes = th.to_le_bytes();
        let decoded = SpThresholdHigh::from_le_bytes(bytes);
        assert_eq!(decoded.0, 50000);
    }

    #[test]
    fn test_fd_time1() {
        let fd = FdTime1(0xAB);
        assert_eq!(fd.to_byte(), 0xAB);
        let decoded = FdTime1::from_byte(0xAB);
        assert_eq!(decoded.0, 0xAB);
    }

    #[test]
    fn test_fd_time2_roundtrip() {
        // FD_GAIN=7 (X64), FD_TIME_HIGH=5
        let fd = FdTime2 {
            fd_gain: 7,
            fd_time_high: 5,
        };
        let byte = fd.to_byte();
        assert_eq!(byte, (7 << 3) | 5);
        let decoded = FdTime2::from_byte(byte);
        assert_eq!(decoded.fd_gain, 7);
        assert_eq!(decoded.fd_time_high, 5);
    }

    #[test]
    fn test_agc_gain_max() {
        let agc = AgcGainMax {
            agc_fd_gain_max: 9,
            agc_again_max: 7,
        };
        assert_eq!(agc.to_byte(), (9 << 4) | 7);
        let decoded = AgcGainMax::from_byte(agc.to_byte());
        assert_eq!(decoded.agc_fd_gain_max, 9);
        assert_eq!(decoded.agc_again_max, 7);
    }
}
