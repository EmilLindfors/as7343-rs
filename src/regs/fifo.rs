use crate::impl_register_byte_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};

// ========================================================================
// FIFO_MAP register (0xFC) — which channels get pushed to FIFO
// ========================================================================

/// FIFO_MAP register (0xFC) — controls which data is written to the FIFO
/// after each measurement cycle.
///
/// Each ADC channel contributes 2 bytes (16-bit result) per sample.
/// ASTATUS contributes 1 byte (saturation + gain status).
///
/// The total bytes per sample determines how many complete measurements
/// fit in the 256-byte FIFO buffer.
///
/// Note: If flicker detection is enabled (FDEN=1 in ENABLE), the CH5
/// bit is ignored — use FIFO_CFG0 instead for flicker data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FifoMap {
    /// Bit 0: Write ASTATUS byte (1 byte: saturation flag + AGAIN_STATUS)
    pub astatus: bool,
    /// Bit 1: Write CH0 data (2 bytes)
    pub ch0: bool,
    /// Bit 2: Write CH1 data (2 bytes)
    pub ch1: bool,
    /// Bit 3: Write CH2 data (2 bytes)
    pub ch2: bool,
    /// Bit 4: Write CH3 data (2 bytes)
    pub ch3: bool,
    /// Bit 5: Write CH4 data (2 bytes)
    pub ch4: bool,
    /// Bit 6: Write CH5 data (2 bytes) — ignored when flicker detection enabled
    pub ch5: bool,
}

impl FifoMap {
    pub const EMPTY: Self = Self {
        astatus: false,
        ch0: false,
        ch1: false,
        ch2: false,
        ch3: false,
        ch4: false,
        ch5: false,
    };

    /// All 6 ADC channels, no ASTATUS.
    pub const fn all_channels() -> Self {
        Self {
            astatus: false,
            ch0: true,
            ch1: true,
            ch2: true,
            ch3: true,
            ch4: true,
            ch5: true,
        }
    }

    /// All 6 ADC channels plus ASTATUS byte.
    pub const fn all_channels_with_status() -> Self {
        Self {
            astatus: true,
            ch0: true,
            ch1: true,
            ch2: true,
            ch3: true,
            ch4: true,
            ch5: true,
        }
    }

    /// Single channel (useful for high-speed single-wavelength monitoring).
    pub const fn single(channel: FifoChannel) -> Self {
        let mut map = Self::EMPTY;
        match channel {
            FifoChannel::Ch0 => map.ch0 = true,
            FifoChannel::Ch1 => map.ch1 = true,
            FifoChannel::Ch2 => map.ch2 = true,
            FifoChannel::Ch3 => map.ch3 = true,
            FifoChannel::Ch4 => map.ch4 = true,
            FifoChannel::Ch5 => map.ch5 = true,
        }
        map
    }

    /// Number of enabled ADC channels (0–6).
    pub const fn channel_count(&self) -> usize {
        self.ch0 as usize
            + self.ch1 as usize
            + self.ch2 as usize
            + self.ch3 as usize
            + self.ch4 as usize
            + self.ch5 as usize
    }

    /// Bytes written to FIFO per measurement cycle.
    ///
    /// Each channel = 2 bytes (16-bit ADC result, little-endian).
    /// ASTATUS = 1 byte (bit 7 = ASAT_STATUS, bits 3:0 = AGAIN_STATUS).
    ///
    /// This value determines:
    /// - How many complete samples fit in the 256-byte FIFO
    /// - What threshold to set for the FINT interrupt
    /// - How to parse the raw FIFO byte stream
    pub const fn bytes_per_sample(&self) -> usize {
        let mut size = 0;
        if self.astatus {
            size += 1;
        }
        size += self.channel_count() * 2;
        size
    }

    /// Maximum complete samples that fit in the 256-byte FIFO.
    ///
    /// Returns `None` if no channels are enabled (bytes_per_sample = 0).
    pub const fn max_samples(&self) -> Option<usize> {
        let bps = self.bytes_per_sample();
        if bps == 0 {
            return None;
        }
        Some(256 / bps)
    }

    /// Suggested FIFO threshold for the FINT interrupt.
    ///
    /// FIFO_LVL counts in 2-byte entries, not bytes. So the threshold
    /// should be set in entry units that correspond to at least
    /// `min_samples` complete measurements.
    ///
    /// Returns the entry count to write to CFG8.
    pub const fn threshold_for_samples(&self, min_samples: usize) -> u8 {
        let bytes_needed = min_samples * self.bytes_per_sample();
        // FIFO_LVL counts 2-byte entries
        let entries = (bytes_needed + 1) / 2;
        if entries > 128 {
            128
        } else {
            entries as u8
        }
    }

    pub fn to_byte(&self) -> u8 {
        (self.astatus as u8)
            | ((self.ch0 as u8) << 1)
            | ((self.ch1 as u8) << 2)
            | ((self.ch2 as u8) << 3)
            | ((self.ch3 as u8) << 4)
            | ((self.ch4 as u8) << 5)
            | ((self.ch5 as u8) << 6)
    }

    pub fn from_byte(byte: u8) -> Self {
        Self {
            astatus: byte & (1 << 0) != 0,
            ch0: byte & (1 << 1) != 0,
            ch1: byte & (1 << 2) != 0,
            ch2: byte & (1 << 3) != 0,
            ch3: byte & (1 << 4) != 0,
            ch4: byte & (1 << 5) != 0,
            ch5: byte & (1 << 6) != 0,
        }
    }

    /// Check if a specific channel is enabled.
    pub const fn channel_enabled(&self, ch: FifoChannel) -> bool {
        match ch {
            FifoChannel::Ch0 => self.ch0,
            FifoChannel::Ch1 => self.ch1,
            FifoChannel::Ch2 => self.ch2,
            FifoChannel::Ch3 => self.ch3,
            FifoChannel::Ch4 => self.ch4,
            FifoChannel::Ch5 => self.ch5,
        }
    }
}

impl_register_byte_bank0!(FifoMap, Register::FifoMap, rw);

// ========================================================================
// FIFO channel identifier
// ========================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub enum FifoChannel {
    Ch0 = 0,
    Ch1 = 1,
    Ch2 = 2,
    Ch3 = 3,
    Ch4 = 4,
    Ch5 = 5,
}

// ========================================================================
// FIFO_CFG0 register (0xDF) — flicker detection data to FIFO
// ========================================================================

/// FIFO_CFG0 register (0xDF) — controls flicker detection data in FIFO.
///
/// Bit 7: FIFO_WRITE_FD — if set, flicker raw data (1 byte) is written
/// to the FIFO per sample. Only effective when flicker detection is
/// enabled (FDEN=1 in ENABLE register).
///
/// **CRITICAL**: Bits 6:0 are reserved with value 0b100_0001 (0x41).
/// These must NOT be changed. All writes to this register must
/// preserve the reserved bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FifoCfg0 {
    /// Bit 7: Write flicker detection raw data to FIFO (1 byte per sample).
    pub write_flicker: bool,
}

/// Reserved bits that must be preserved in FIFO_CFG0.
const FIFO_CFG0_RESERVED: u8 = 0b0100_0001;

impl FifoCfg0 {
    pub fn to_byte(&self) -> u8 {
        FIFO_CFG0_RESERVED | ((self.write_flicker as u8) << 7)
    }

    pub fn from_byte(byte: u8) -> Self {
        Self {
            write_flicker: byte & (1 << 7) != 0,
        }
    }
}

impl Default for FifoCfg0 {
    fn default() -> Self {
        Self {
            write_flicker: false,
        }
    }
}

impl_register_byte_bank0!(FifoCfg0, Register::FdCfg0, rw);

// ========================================================================
// FIFO_LVL register (0xFD) — read-only FIFO level
// ========================================================================

/// FIFO_LVL register (0xFD) — number of 2-byte entries available.
///
/// Range: 0–128 (FIFO RAM is 256 bytes / 2 bytes per entry).
///
/// Important: this counts in *entries* (2 bytes each), not in bytes
/// and not in complete samples. A sample with 6 channels = 12 bytes =
/// 6 entries. So FIFO_LVL=6 means one complete 6-channel sample is ready.
///
/// When FIFO_LVL=0 and you try to read FDATA, the device returns 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FifoLevel(pub u8);

impl FifoLevel {
    /// Number of 2-byte entries waiting in the FIFO.
    pub const fn entries(self) -> u8 {
        self.0
    }

    /// Total bytes available in the FIFO.
    pub const fn bytes(self) -> usize {
        self.0 as usize * 2
    }

    /// Number of complete samples available, given a FIFO map config.
    pub const fn complete_samples(self, map: &FifoMap) -> usize {
        let bps = map.bytes_per_sample();
        if bps == 0 {
            return 0;
        }
        self.bytes() / bps
    }

    /// Is the FIFO empty?
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Is the FIFO full (128 entries = 256 bytes)?
    pub const fn is_full(self) -> bool {
        self.0 >= 128
    }

    pub fn from_byte(b: u8) -> Self {
        Self(b)
    }
    pub fn to_byte(&self) -> u8 {
        self.0
    }
}

// Read-only — no WritableRegister impl
impl_register_byte_bank0!(FifoLevel, Register::FifoLvl, read);

// ========================================================================
// CFG8 register (0xC9) — FIFO threshold configuration
// ========================================================================

/// CFG8 register (0xC9) — FIFO buffer threshold.
///
/// The FIFO interrupt (FINT) is triggered when FIFO_LVL exceeds this threshold.
/// The threshold is stored in bits 7:6, representing 4 possible levels:
///
/// | Value | Threshold (entries) |
/// |-------|---------------------|
/// | 0     | 16 entries (32 bytes) |
/// | 1     | 32 entries (64 bytes) |
/// | 2     | 64 entries (128 bytes) |
/// | 3     | 96 entries (192 bytes) |
///
/// Note: FIFO_LVL counts in 2-byte entries (max 128 = 256 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FifoThreshold(pub u8);

impl FifoThreshold {
    /// 16 entries (32 bytes) threshold
    pub const ENTRIES_16: Self = Self(0);
    /// 32 entries (64 bytes) threshold
    pub const ENTRIES_32: Self = Self(1);
    /// 64 entries (128 bytes) threshold
    pub const ENTRIES_64: Self = Self(2);
    /// 96 entries (192 bytes) threshold
    pub const ENTRIES_96: Self = Self(3);

    /// Create from raw 2-bit value (0-3)
    pub const fn new(value: u8) -> Self {
        Self(value & 0x03)
    }

    /// Get the threshold in 2-byte entries.
    pub const fn entries(&self) -> u8 {
        match self.0 & 0x03 {
            0 => 16,
            1 => 32,
            2 => 64,
            _ => 96,
        }
    }

    /// Get the threshold in bytes.
    pub const fn bytes(&self) -> usize {
        self.entries() as usize * 2
    }

    pub fn from_byte(b: u8) -> Self {
        // Threshold is in bits 7:6
        Self((b >> 6) & 0x03)
    }

    pub fn to_byte(&self) -> u8 {
        // Threshold goes in bits 7:6
        (self.0 & 0x03) << 6
    }
}

impl Default for FifoThreshold {
    fn default() -> Self {
        Self::ENTRIES_16
    }
}

impl_register_byte_bank0!(FifoThreshold, Register::Cfg8, rw);
