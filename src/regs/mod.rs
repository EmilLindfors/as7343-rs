//! AS7343 Register Definitions
//!
//! This module contains accurate register definitions based on the AS7343 datasheet.
//! It provides type-safe bitfield structures for all status and configuration registers.
//!
//! # Module Organization
//!
//! - [`addresses`] — Complete register address map with `Register` enum
//! - [`adc_timing`] — ATIME, WTIME, ASTEP timing registers
//! - [`control`] — CONTROL register (reset, FIFO clear)
//! - [`enable`] — ENABLE register (power, measurement enables)
//! - [`fifo`] — FIFO configuration and status registers
//! - [`interrupt_enable`] — INTENAB register
//! - [`led`] — LED current control register
//! - [`status`] — STATUS, STATUS2-5, FD_STATUS registers

pub mod adc_timing;
pub mod addresses;
pub mod config_regs;
pub mod control;
pub mod enable;
pub mod fifo;
pub mod interrupt_enable;
pub mod led;
pub mod reg_macros;
pub mod status;

use crate::impl_register_byte_bank1;

// Re-export address types for convenient access
pub use addresses::{DataChannel, Register};
pub use control::Control;
pub use fifo::{FifoCfg0, FifoChannel, FifoLevel, FifoMap, FifoThreshold};
pub use interrupt_enable::InterruptEnable;
pub use status::{FdStatus, Status, Status2, Status3, Status4, Status5};
pub use config_regs::{
    AgcGainMax, AzConfig, Cfg1, Cfg20, Cfg3, Cfg9, FdTime1, FdTime2, Pers, SpThresholdHigh,
    SpThresholdLow,
};

// ========================================================================
// Bank 1 registers (0x58–0x66, require REG_BANK=1)
// ========================================================================

/// AUXID register (0x58) — auxiliary device identification
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct AuxId(pub u8); // bits 3:0 only

impl AuxId {
    pub fn from_byte(b: u8) -> Self {
        Self(b & 0x0F)
    }
    pub fn to_byte(&self) -> u8 {
        self.0 & 0x0F
    }
}

impl_register_byte_bank1!(AuxId, Register::AuxId, read);

/// REVID register (0x59) — silicon revision
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct RevId(pub u8); // bits 2:0 only

impl RevId {
    pub fn from_byte(b: u8) -> Self {
        Self(b & 0x07)
    }
    pub fn to_byte(&self) -> u8 {
        self.0 & 0x07
    }
}
impl_register_byte_bank1!(RevId, Register::RevId, read);

/// ID register (0x5A) — device identification, should read 0x81
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct DeviceId(pub u8);

impl DeviceId {
    pub const EXPECTED: u8 = 0x81;
    pub fn from_byte(b: u8) -> Self {
        Self(b)
    }
    pub fn to_byte(&self) -> u8 {
        self.0
    }
    pub fn is_valid(&self) -> bool {
        self.0 == Self::EXPECTED
    }
}
impl_register_byte_bank1!(DeviceId, Register::Id, read);

/// CFG10 register (0x65) — Flicker detection persistence
///
/// Bits 2:0 = FD_PERS — number of consecutive flicker detection
/// measurements that must detect the same frequency before the
/// result is reported as valid. (0-7)
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Cfg10 {
    /// Flicker detection persistence (0-7)
    pub fd_pers: u8,
}

impl Cfg10 {
    pub fn from_byte(b: u8) -> Self {
        Self {
            fd_pers: b & 0x07,
        }
    }
    pub fn to_byte(&self) -> u8 {
        self.fd_pers & 0x07
    }
}
impl_register_byte_bank1!(Cfg10, Register::Cfg10, rw);

/// CFG12 register (0x66) — spectral threshold channel select
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Cfg12 {
    /// Bits 2:0: SP_TH_CH — which ADC channel is compared
    /// against spectral thresholds SP_TH_L and SP_TH_H
    pub threshold_channel: u8,
}

impl Cfg12 {
    pub fn from_byte(b: u8) -> Self {
        Self {
            threshold_channel: b & 0x07,
        }
    }
    pub fn to_byte(&self) -> u8 {
        self.threshold_channel & 0x07
    }
}
impl_register_byte_bank1!(Cfg12, Register::Cfg12, rw);

/// GPIO pin mode
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub enum GpioMode {
    /// GPIO configured as output (default)
    #[default]
    Output,
    /// GPIO configured as input
    Input,
}

/// GPIO register (0x6B) — GPIO configuration and status
///
/// Bit layout (per datasheet p.25):
/// - Bit 3: GPIO_INV — invert output (RW)
/// - Bit 2: GPIO_IN_EN — input enable (RW)
/// - Bit 1: GPIO_OUT — output state (RW)
/// - Bit 0: GPIO_IN — input status (read-only)
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Gpio {
    /// GPIO output invert (when in output mode)
    pub invert: bool,
    /// GPIO mode (input or output)
    pub mode: GpioMode,
    /// GPIO output state (when in output mode)
    pub output: bool,
    /// GPIO input state (read-only, when in input mode)
    pub input: bool,
}

impl Default for Gpio {
    fn default() -> Self {
        Self {
            invert: false,
            mode: GpioMode::Output,
            output: false,
            input: false,
        }
    }
}

impl Gpio {
    /// Create a GPIO configuration for output mode.
    pub fn output(state: bool, invert: bool) -> Self {
        Self {
            invert,
            mode: GpioMode::Output,
            output: state,
            input: false,
        }
    }

    /// Create a GPIO configuration for input mode.
    pub fn input() -> Self {
        Self {
            invert: false,
            mode: GpioMode::Input,
            output: false,
            input: false,
        }
    }

    pub fn from_byte(byte: u8) -> Self {
        let gpio_in_en = (byte >> 2) & 0x01 != 0;
        Self {
            invert: byte & 0x08 != 0,
            mode: if gpio_in_en {
                GpioMode::Input
            } else {
                GpioMode::Output
            },
            output: byte & 0x02 != 0,
            input: byte & 0x01 != 0,
        }
    }

    pub fn to_byte(&self) -> u8 {
        let gpio_in_en = match self.mode {
            GpioMode::Input => 1,
            GpioMode::Output => 0,
        };
        (self.invert as u8) << 3 | gpio_in_en << 2 | (self.output as u8) << 1 | (self.input as u8)
    }
}

impl_register_byte_bank1!(Gpio, Register::Gpio, rw);

// src/register.rs

/// A register that can be written to the sensor.
///
/// Implementations define address, byte width, and encoding.
/// The driver uses this to generate the correct I²C transaction
/// generically — no per-register command builders needed.
pub trait WritableRegister: Sized {
    const ADDRESS: Register;
    const WIDTH: Width;

    /// Encode into bytes for I²C transmission.
    /// For 1-byte registers, only `buf[0]` is used.
    /// For 2-byte registers, `buf[0]` = low byte (written first per datasheet).
    fn encode(&self, buf: &mut [u8; 2]) -> usize;
}

/// A register that can be read from the sensor.
pub trait ReadableRegister: Sized {
    const ADDRESS: Register;
    const WIDTH: Width;

    /// Decode from raw bytes received over I²C.
    /// For 2-byte registers, `bytes[0]` = low byte (read first to trigger latch).
    fn decode(bytes: &[u8]) -> Option<Self>;
}

/// Register width, determines I²C transaction shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Width {
    /// Single byte register
    Byte,
    /// 16-bit register pair with hardware latching.
    /// Low byte at ADDRESS, high byte at ADDRESS+1.
    /// Read: low first (triggers latch), then high.
    /// Write: low first, then high immediately after.
    Word,
}

impl Width {
    pub const fn byte_len(self) -> usize {
        match self {
            Width::Byte => 1,
            Width::Word => 2,
        }
    }
}
