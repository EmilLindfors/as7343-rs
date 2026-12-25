//! CONTROL register (0xFA) — Software reset and FIFO control
//!
//! This register provides control functions for the AS7343 sensor including
//! software reset, FIFO clearing, SAI clearing, and auto-zero iteration control.

use crate::impl_register_byte_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};

/// CONTROL register (0xFA) — Control functions.
///
/// Bit layout:
/// - Bit 3: SW_RESET — Software reset (self-clearing)
/// - Bit 2: SP_MAN_AZ — Spectral manual auto-zero
/// - Bit 1: FIFO_CLR — Clear FIFO (self-clearing)
/// - Bit 0: CLEAR_SAI — Clear Sleep After Interrupt state
///
/// Most bits are write-only and self-clearing. Reading returns 0 for
/// self-clearing bits.
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Control {
    /// Software reset — resets all registers to power-on defaults.
    /// Self-clearing; read returns 0.
    pub sw_reset: bool,
    /// Spectral manual auto-zero — triggers one auto-zero cycle.
    /// Self-clearing; read returns 0.
    pub sp_man_az: bool,
    /// FIFO clear — clears the FIFO buffer and resets the read/write pointers.
    /// Self-clearing; read returns 0.
    pub fifo_clr: bool,
    /// Clear SAI — clears the Sleep After Interrupt state.
    /// Must be written to exit SAI sleep mode.
    pub clear_sai: bool,
}

impl Control {
    /// Create a FIFO clear command.
    ///
    /// Use this before starting measurement to ensure FIFO contains no stale data.
    pub const fn fifo_clear() -> Self {
        Self {
            sw_reset: false,
            sp_man_az: false,
            fifo_clr: true,
            clear_sai: false,
        }
    }

    /// Create a software reset command.
    ///
    /// This resets all registers to power-on defaults. Wait at least 300µs
    /// after reset before accessing the sensor.
    pub const fn software_reset() -> Self {
        Self {
            sw_reset: true,
            sp_man_az: false,
            fifo_clr: false,
            clear_sai: false,
        }
    }

    /// Create a clear SAI command.
    ///
    /// Use this to wake the sensor from Sleep After Interrupt state.
    pub const fn clear_sleep_after_interrupt() -> Self {
        Self {
            sw_reset: false,
            sp_man_az: false,
            fifo_clr: false,
            clear_sai: true,
        }
    }

    /// Create a manual auto-zero trigger command.
    pub const fn manual_auto_zero() -> Self {
        Self {
            sw_reset: false,
            sp_man_az: true,
            fifo_clr: false,
            clear_sai: false,
        }
    }

    pub fn from_byte(byte: u8) -> Self {
        Self {
            sw_reset: byte & (1 << 3) != 0,
            sp_man_az: byte & (1 << 2) != 0,
            fifo_clr: byte & (1 << 1) != 0,
            clear_sai: byte & 1 != 0,
        }
    }

    pub fn to_byte(&self) -> u8 {
        ((self.sw_reset as u8) << 3)
            | ((self.sp_man_az as u8) << 2)
            | ((self.fifo_clr as u8) << 1)
            | (self.clear_sai as u8)
    }
}

impl_register_byte_bank0!(Control, Register::Control, rw);
