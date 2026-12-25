use crate::regs::fifo::{FifoCfg0, FifoMap};
// ========================================================================
// FIFO data port (0xFE–0xFF) — NOT a register, handled specially
// ========================================================================

/// The FIFO data read port address.
///
/// This is NOT a normal register. Reading from 0xFE returns sequential
/// FIFO data. The internal read pointer auto-increments and wraps
/// between 0xFE and 0xFF, so a burst read of N bytes drains N bytes
/// from the FIFO.
///
/// This cannot implement ReadableRegister because:
/// - The read length is variable (depends on FIFO_LVL)
/// - The "register" is a streaming port, not a fixed-value location
/// - Each read consumes data (destructive read)
pub const FDATA_ADDR: u8 = 0xFE;

// ========================================================================
// FIFO sample parser — zero-copy iteration over raw FIFO bytes
// ========================================================================

/// A single parsed FIFO sample.
///
/// The layout depends on FIFO_MAP configuration:
/// - ASTATUS byte (if enabled): 1 byte
///   - Bit 7: ASAT_STATUS (saturation occurred)
///   - Bits 3:0: AGAIN_STATUS (auto-gain status)
/// - CH0–CH5 data (if enabled): 2 bytes each, little-endian
/// - Flicker data (if FIFO_CFG0.FIFO_WRITE_FD=1): 1 byte
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FifoSample {
    /// ASTATUS byte, if FIFO_MAP.astatus was enabled.
    pub astatus: Option<AstatusField>,
    /// Channel values, in order CH0–CH5. Only enabled channels are present.
    /// Index i corresponds to the (i+1)th enabled channel in FIFO_MAP order.
    pub channels: heapless::Vec<u16, 6>,
    /// Flicker detection raw value, if FIFO_CFG0.write_flicker was enabled.
    pub flicker: Option<u8>,
}

/// Parsed ASTATUS field from FIFO.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct AstatusField {
    /// Bit 7: analog saturation occurred during this measurement.
    pub saturated: bool,
    /// Bits 3:0: auto-gain status for this measurement.
    pub again_status: u8,
}

impl AstatusField {
    pub fn from_byte(b: u8) -> Self {
        Self {
            saturated: b & (1 << 7) != 0,
            again_status: b & 0x0F,
        }
    }
}

/// Complete FIFO configuration: what data goes in, and when to interrupt.
///
/// This is the compound type that spans FIFO_MAP, FIFO_CFG0, and CFG8.
/// It knows how to calculate thresholds and parse the resulting byte stream.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FifoConfig {
    /// Which ADC channels and ASTATUS to write.
    pub map: FifoMap,
    /// Whether to include flicker detection data.
    pub flicker: FifoCfg0,
    /// FIFO threshold in 2-byte entries (written to CFG8).
    /// FINT interrupt fires when FIFO_LVL exceeds this value.
    pub threshold: u8,
}

impl FifoConfig {
    /// Standard configuration: all 6 channels, no flicker, interrupt after
    /// `min_samples` complete measurements accumulate.
    pub fn standard(min_samples: usize) -> Self {
        let map = FifoMap::all_channels();
        Self {
            threshold: map.threshold_for_samples(min_samples),
            map,
            flicker: FifoCfg0::default(),
        }
    }

    /// All channels plus ASTATUS for saturation detection.
    pub fn with_status(min_samples: usize) -> Self {
        let map = FifoMap::all_channels_with_status();
        Self {
            threshold: map.threshold_for_samples(min_samples),
            map,
            flicker: FifoCfg0::default(),
        }
    }

    /// Total bytes per sample including flicker if enabled.
    pub fn bytes_per_sample(&self) -> usize {
        let mut size = self.map.bytes_per_sample();
        if self.flicker.write_flicker {
            size += 1;
        }
        size
    }

    /// Parse a raw FIFO byte buffer into an iterator of samples.
    ///
    /// This is zero-copy — it walks the byte slice without allocating.
    /// The iterator yields one `FifoSample` per complete measurement
    /// cycle found in the buffer. Incomplete trailing bytes are ignored.
    pub fn parse<'a>(&self, raw: &'a [u8]) -> FifoParser<'a> {
        FifoParser {
            data: raw,
            offset: 0,
            map: self.map,
            include_flicker: self.flicker.write_flicker,
            sample_size: self.bytes_per_sample(),
        }
    }
}

/// Zero-copy iterator over FIFO data.
///
/// Parses raw bytes according to the FIFO_MAP configuration that was
/// active when the data was captured. Each call to `next()` advances
/// through one complete sample's worth of bytes.
pub struct FifoParser<'a> {
    data: &'a [u8],
    offset: usize,
    map: FifoMap,
    include_flicker: bool,
    sample_size: usize,
}

impl<'a> Iterator for FifoParser<'a> {
    type Item = FifoSample;

    fn next(&mut self) -> Option<FifoSample> {
        // Not enough bytes for a complete sample?
        if self.offset + self.sample_size > self.data.len() {
            return None;
        }

        let mut pos = self.offset;

        // ASTATUS comes first if enabled (1 byte)
        let astatus = if self.map.astatus {
            let field = AstatusField::from_byte(self.data[pos]);
            pos += 1;
            Some(field)
        } else {
            None
        };

        // Channel data in order CH0–CH5, 2 bytes each (little-endian)
        let mut channels = heapless::Vec::new();
        for ch in [
            self.map.ch0,
            self.map.ch1,
            self.map.ch2,
            self.map.ch3,
            self.map.ch4,
            self.map.ch5,
        ] {
            if ch {
                let lo = self.data[pos] as u16;
                let hi = self.data[pos + 1] as u16;
                let _ = channels.push(lo | (hi << 8));
                pos += 2;
            }
        }

        // Flicker data if enabled (1 byte)
        let flicker = if self.include_flicker {
            let val = self.data[pos];
            pos += 1;
            Some(val)
        } else {
            None
        };

        self.offset = pos;

        Some(FifoSample {
            astatus,
            channels,
            flicker,
        })
    }
}

impl<'a> FifoParser<'a> {
    /// Number of complete samples remaining.
    pub fn remaining(&self) -> usize {
        if self.sample_size == 0 {
            return 0;
        }
        (self.data.len() - self.offset) / self.sample_size
    }

    /// Bytes not yet consumed (includes any incomplete trailing sample).
    pub fn remaining_bytes(&self) -> usize {
        self.data.len() - self.offset
    }
}
