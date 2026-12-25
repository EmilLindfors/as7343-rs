use crate::impl_register_byte_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};

#[derive(Debug, Clone, Copy, Default)]
pub struct Enable {
    /// Power ON - enables internal oscillator
    pub pon: bool,
    /// Spectral measurement enable
    pub sp_en: bool,
    /// Wait enable - delay between measurements
    pub wen: bool,
    /// SMUX enable - starts SMUX command
    pub smux_en: bool,
    /// Flicker detection enable
    pub fden: bool,
}

impl Enable {
    pub fn to_byte(&self) -> u8 {
        (self.fden as u8) << 6
            | (self.smux_en as u8) << 4
            | (self.wen as u8) << 3
            | (self.sp_en as u8) << 1
            | (self.pon as u8)
    }

    pub fn from_byte(byte: u8) -> Self {
        Self {
            pon: byte & 0x01 != 0,
            sp_en: byte & 0x02 != 0,
            wen: byte & 0x08 != 0,
            smux_en: byte & 0x10 != 0,
            fden: byte & 0x40 != 0,
        }
    }
}
impl_register_byte_bank0!(Enable, Register::Enable, rw);
