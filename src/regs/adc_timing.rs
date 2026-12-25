use crate::regs::{ReadableRegister, Register, Width, WritableRegister};
use crate::{impl_register_byte_bank0, impl_register_word_bank0};
/// ATIME register (0x81) — integration step count
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Atime(pub u8);

impl Atime {
    pub fn from_byte(b: u8) -> Self {
        Self(b)
    }
    pub fn to_byte(&self) -> u8 {
        self.0
    }
    /// Effective multiplier: ATIME + 1
    pub fn effective(&self) -> u16 {
        self.0 as u16 + 1
    }
}
impl_register_byte_bank0!(Atime, Register::Atime, rw);

/// WTIME register (0x83) — wait time between measurements
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Wtime(pub u8);

impl Wtime {
    pub fn from_byte(b: u8) -> Self {
        Self(b)
    }
    pub fn to_byte(&self) -> u8 {
        self.0
    }

    /// Wait time in milliseconds.
    /// Formula: (WTIME + 1) × 2.78 ms (or ×33.4 ms if WLONG=1)
    pub fn wait_time_ms(&self, wlong: bool) -> f32 {
        let base = (self.0 as f32 + 1.0) * 2.78;
        if wlong {
            base * 12.0
        } else {
            base
        }
    }
}
impl_register_byte_bank0!(Wtime, Register::Wtime, rw);

// --- ASTEP (16-bit latched) ---

/// ASTEP register (0xD4–0xD5) — integration step duration
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Astep(pub u16);

impl Astep {
    pub fn from_le_bytes(b: [u8; 2]) -> Self {
        Self(u16::from_le_bytes(b))
    }
    pub fn to_le_bytes(&self) -> [u8; 2] {
        self.0.to_le_bytes()
    }
    /// Effective multiplier: ASTEP + 1
    pub fn effective(&self) -> u32 {
        self.0 as u32 + 1
    }
}
impl_register_word_bank0!(Astep, Register::AstepL, rw);
