use crate::impl_register_byte_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};
/// INTENAB register (0xF9) — controls which events fire the INT pin
///
/// This is the gate between internal sensor events and the physical
/// interrupt line. An event can occur internally without generating
/// an interrupt if its enable bit is cleared here.
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct InterruptEnable {
    /// Bit 7: Spectral and Flicker Detect Saturation Interrupt Enable
    /// When asserted permits saturation interrupts to be generated.
    pub asien: bool,

    /// Bit 3: Spectral interrupt enable.
    /// When asserted permits interrupts to be generated, subject to the spectral thresholds and persistence filter. Bit is mirrored in the ENABLE register.
    pub sp_ien: bool,

    /// Bit 2: FIFO buffer interrupt enable.
    /// When asserted permits interrupt to be generated
    /// when FIFO_LVL exceeds the FIFO threshold
    /// condition.
    pub f_ien: bool,

    /// Bit 0: System interrupt enable.
    /// When asserted permits system interrupts to be generated. Indicates that flicker detection status has changed or SMUX operation has finished.
    pub sien: bool,
}

impl InterruptEnable {
    /// Create a new InterruptEnable instance with all bits cleared.
    pub const fn new() -> Self {
        Self {
            asien: false,
            sp_ien: false,
            f_ien: false,
            sien: false,
        }
    }

    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            asien: byte & (1 << 7) != 0,
            sp_ien: byte & (1 << 3) != 0,
            f_ien: byte & (1 << 2) != 0,
            sien: byte & (1 << 0) != 0,
        }
    }

    /// Encode into register byte value
    pub fn to_byte(&self) -> u8 {
        let mut byte = 0;
        byte |= (self.asien as u8) << 7;  // bit 7
        byte |= (self.sp_ien as u8) << 3; // bit 3
        byte |= (self.f_ien as u8) << 2;  // bit 2
        byte |= (self.sien as u8) << 0;   // bit 0
        byte
    }

    /// Create a new InterruptEnable instance with all bits set.
    pub const fn all() -> Self {
        Self {
            asien: true,
            sp_ien: true,
            f_ien: true,
            sien: true,
        }
    }
}

impl_register_byte_bank0!(InterruptEnable, Register::Intenab, rw);
