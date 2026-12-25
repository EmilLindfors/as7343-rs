use crate::impl_register_byte_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};

/// LED register (0xCD) — external LED control and current.
///
/// Controls the internal current source connected to the LDR pin.
/// The LED is typically used for active illumination during spectral
/// measurements (reflectance mode).
///
/// Note: The LED draws significant current at high drive settings.
/// 258 mA is the absolute maximum — check your LED's ratings.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Led {
    /// Bit 7: LED_ACT — connects current source to LDR pin
    pub active: bool,
    /// Bits 6:0: LED_DRIVE — driving current
    pub current: LedCurrent,
}

impl Led {
    pub const OFF: Self = Self {
        active: false,
        current: LedCurrent::MA_12,
    };

    pub const fn on(current: LedCurrent) -> Self {
        Self {
            active: true,
            current,
        }
    }

    pub fn to_byte(self) -> u8 {
        ((self.active as u8) << 7) | self.current.raw()
    }

    pub fn from_byte(byte: u8) -> Self {
        Self {
            active: byte & (1 << 7) != 0,
            current: LedCurrent::from_raw(byte & 0x7F),
        }
    }
}

/// LED driving current, 4–258 mA in 2 mA steps.
///
/// The AS7343 has an internal current source for driving an external
/// LED connected to the LDR pin. This newtype stores the current in
/// milliamps and handles the register encoding internally.
///
/// The 7-bit register value maps linearly: raw 0 = 4 mA, raw 1 = 6 mA, etc.
/// Formula: current_mA = 4 + (raw * 2), or equivalently raw = (current_mA - 4) / 2
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct LedCurrent(u16); // milliamps

impl LedCurrent {
    pub const MIN_MA: u16 = 4;
    pub const MAX_MA: u16 = 258;
    pub const STEP_MA: u16 = 2;

    // Common presets
    pub const MA_4: Self = Self(4);
    pub const MA_10: Self = Self(10);
    pub const MA_12: Self = Self(12); // default per datasheet
    pub const MA_20: Self = Self(20);
    pub const MA_50: Self = Self(50);
    pub const MA_100: Self = Self(100);
    pub const MA_150: Self = Self(150);
    pub const MA_258: Self = Self(258);

    /// Create from milliamps. Rounds down to nearest valid step.
    /// Clamps to 4–258 mA range.
    ///
    /// ```
    /// # use as7343::LedCurrent;
    /// let current = LedCurrent::from_ma(25);
    /// assert_eq!(current.milliamps(), 24); // rounded down to even
    ///
    /// let current = LedCurrent::from_ma(300);
    /// assert_eq!(current.milliamps(), 258); // clamped to max
    /// ```
    pub const fn from_ma(ma: u16) -> Self {
        let clamped = if ma < Self::MIN_MA {
            Self::MIN_MA
        } else if ma > Self::MAX_MA {
            Self::MAX_MA
        } else {
            ma
        };
        // Round down to nearest 2 mA step: ensure (value - 4) is even
        let aligned = Self::MIN_MA + ((clamped - Self::MIN_MA) / Self::STEP_MA) * Self::STEP_MA;
        Self(aligned)
    }

    /// Create from the raw 7-bit register value (bits 6:0 of LED register).
    pub const fn from_raw(raw: u8) -> Self {
        Self(Self::MIN_MA + (raw as u16 & 0x7F) * Self::STEP_MA)
    }

    /// The 7-bit value written to bits 6:0 of the LED register.
    pub const fn raw(self) -> u8 {
        ((self.0 - Self::MIN_MA) / Self::STEP_MA) as u8
    }

    /// Current in milliamps.
    pub const fn milliamps(self) -> u16 {
        self.0
    }
}

impl Default for LedCurrent {
    /// Default per datasheet: 12 mA (raw = 0b000_0100)
    fn default() -> Self {
        Self::MA_12
    }
}

impl_register_byte_bank0!(Led, Register::Led, rw);
