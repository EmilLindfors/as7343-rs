//! Spectral measurement data structures
//!
//! # Data flow
//!
//! ```text
//! I2C buffer [u8; 37]
//!   → &SpectralDataRaw          (transmute_ref!, zero-cost overlay)
//!     → ChannelData             (named channels as RawCounts, remapped from cycle order)
//!       → [PermilleOfBasic; 14] (integer-normalized, no FPU needed)
//! ```
//!
//! [`SpectralDataRaw`] maps directly to the AS7343 register layout and can be
//! obtained at zero cost via `transmute_ref!` on the I2C read buffer. For most
//! use cases, convert to [`ChannelData`] which provides named channel access
//! with [`RawCounts`] newtypes that prevent accidental misuse of bare ADC values.

use super::config::Gain;

/// ASTATUS register (0x94) bitfield
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct AStatus {
    /// Gain used for this measurement
    pub gain: Gain,
    /// Saturation occurred
    pub saturated: bool,
}

impl AStatus {
    /// Parse from raw ASTATUS byte
    pub fn from_byte(byte: u8) -> Self {
        Self {
            gain: Gain::from_raw(byte & 0x0F).unwrap_or_default(),
            saturated: byte & 0x80 != 0,
        }
    }
}

/// Spectral channel identifiers
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub enum Channel {
    /// F1 - 405nm (violet)
    F1,
    /// F2 - 425nm (violet-blue)
    F2,
    /// FZ - 450nm (blue) - CIE Z
    Fz,
    /// F3 - 475nm (blue)
    F3,
    /// F4 - 515nm (cyan-green)
    F4,
    /// FY - 555nm (green-yellow) - CIE Y
    Fy,
    /// F5 - 550nm (green)
    F5,
    /// FXL - 600nm (orange) - CIE X large
    Fxl,
    /// F6 - 640nm (red)
    F6,
    /// F7 - 690nm (deep red)
    F7,
    /// F8 - 745nm (near-IR edge)
    F8,
    /// NIR - 855nm (near-infrared)
    Nir,
    /// VIS/Clear - broadband visible
    Clear,
    /// Flicker detection
    Flicker,
}

impl Channel {
    /// Get the peak wavelength in nanometers
    pub fn peak_wavelength_nm(self) -> Option<u16> {
        match self {
            Self::F1 => Some(405),
            Self::F2 => Some(425),
            Self::Fz => Some(450),
            Self::F3 => Some(475),
            Self::F4 => Some(515),
            Self::Fy => Some(555),
            Self::F5 => Some(550),
            Self::Fxl => Some(600),
            Self::F6 => Some(640),
            Self::F7 => Some(690),
            Self::F8 => Some(745),
            Self::Nir => Some(855),
            Self::Clear | Self::Flicker => None,
        }
    }

    /// Get array index for this channel in canonical order.
    ///
    /// Canonical order: F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker
    #[inline]
    pub fn index(self) -> usize {
        match self {
            Self::F1 => 0,
            Self::F2 => 1,
            Self::Fz => 2,
            Self::F3 => 3,
            Self::F4 => 4,
            Self::F5 => 5,
            Self::Fy => 6,
            Self::Fxl => 7,
            Self::F6 => 8,
            Self::F7 => 9,
            Self::F8 => 10,
            Self::Nir => 11,
            Self::Clear => 12,
            Self::Flicker => 13,
        }
    }
}
use zerocopy::byteorder::little_endian::U16 as LeU16;
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

// ════════════════════════════════════════════════════════════════════════════
// Hardware layer: zero-copy register overlay
// ════════════════════════════════════════════════════════════════════════════

/// Raw spectral data mapped directly to the AS7343 register layout.
///
/// This struct is a zerocopy overlay on the 37-byte I2C burst read starting
/// at `ASTATUS`: 1 byte status + 18 × little-endian u16 ADC values.
///
/// ```ignore
/// let mut buf = [0u8; 37];
/// i2c.write_read(addr, &[ASTATUS], &mut buf)?;
/// let raw: &SpectralDataRaw = transmute_ref!(&buf);
/// let channels = raw.to_channel_data();
/// ```
///
/// No parsing, no allocation, no copies. The reference points directly
/// at the I2C buffer memory.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy)]
#[repr(C, packed)]
pub struct SpectralDataRaw {
    /// ASTATUS register — contains gain readback and saturation flag
    pub astatus: u8,
    /// 18 ADC data registers in hardware order (DATA_0 through DATA_17).
    ///
    /// In 18-channel auto-SMUX mode these map to three measurement cycles:
    /// - Cycle 1 (0–5):   FZ, FY, FXL, NIR, VIS, FD
    /// - Cycle 2 (6–11):  F2, F3, F4,  F6,  VIS, FD
    /// - Cycle 3 (12–17): F1, F7, F8,  F5,  VIS, FD
    pub channels: [LeU16; 18],
}

// Compile-time proof that layout matches the register read size
const _: () = assert!(core::mem::size_of::<SpectralDataRaw>() == 37);
const _: () = assert!(core::mem::align_of::<SpectralDataRaw>() == 1);

impl SpectralDataRaw {
    /// Parse ASTATUS into gain and saturation info.
    #[inline]
    pub fn status(&self) -> AStatus {
        AStatus::from_byte(self.astatus)
    }

    /// Read a single channel by data register index (0–17).
    #[inline]
    pub fn channel(&self, index: usize) -> Option<u16> {
        self.channels.get(index).map(|v| v.get())
    }

    /// Convert to named [`ChannelData`] with cycle-to-channel remapping.
    pub fn to_channel_data(&self) -> ChannelData {
        ChannelData::from_raw(self)
    }

    /// Per-cycle VIS (clear) readings before averaging.
    ///
    /// Useful for checking measurement stability across the three SMUX cycles.
    pub fn clear_per_cycle(&self) -> [u16; 3] {
        [
            self.channels[4].get(),
            self.channels[10].get(),
            self.channels[16].get(),
        ]
    }

    /// Per-cycle flicker detection readings before averaging.
    pub fn flicker_per_cycle(&self) -> [u16; 3] {
        [
            self.channels[5].get(),
            self.channels[11].get(),
            self.channels[17].get(),
        ]
    }
}

#[cfg(feature = "defmt-03")]
impl defmt::Format for SpectralDataRaw {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(
            f,
            "SpectralDataRaw {{ astatus: {=u8:#04x}, ch[0..4]: [{=u16}, {=u16}, {=u16}, {=u16}] }}",
            self.astatus,
            self.channels[0].get(),
            self.channels[1].get(),
            self.channels[2].get(),
            self.channels[3].get(),
        )
    }
}

// ════════════════════════════════════════════════════════════════════════════
// RawCounts — semantic wrapper for ADC output
// ════════════════════════════════════════════════════════════════════════════

/// Raw ADC counts from a single spectral channel.
///
/// Wraps the bare `u16` to prevent accidental misuse — you can't silently
/// mix raw counts with array indices, normalized values, or counts from
/// a different gain setting.
///
/// # Processing methods
///
/// - [`subtract_dark`](Self::subtract_dark) — dark-frame correction with underflow protection
/// - [`permille_of`](Self::permille_of) — integer normalization against a basic count (no FPU)
/// - [`is_near_saturation`](Self::is_near_saturation) — per-channel saturation check
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default, Hash)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct RawCounts(u16);

impl RawCounts {
    pub const ZERO: Self = Self(0);
    pub const MAX: Self = Self(u16::MAX);

    /// 95% of ADC range — readings above this are unreliable
    const SATURATION_THRESHOLD: u16 = 62_258;

    #[inline]
    pub const fn new(value: u16) -> Self {
        Self(value)
    }

    #[inline]
    pub const fn value(self) -> u16 {
        self.0
    }

    /// Within 95% of ADC maximum.
    ///
    /// Supplements the hardware `ASTATUS` saturation flag, which is
    /// aggregate across all channels. This checks a single channel.
    #[inline]
    pub const fn is_near_saturation(self) -> bool {
        self.0 > Self::SATURATION_THRESHOLD
    }

    /// Channel read exactly zero — dead photodiode or sensor fully covered.
    #[inline]
    pub const fn is_zero(self) -> bool {
        self.0 == 0
    }

    /// Subtract a dark-frame reading. Saturates at zero — photon counts
    /// cannot be negative.
    #[inline]
    pub const fn subtract_dark(self, dark: Self) -> Self {
        Self(self.0.saturating_sub(dark.0))
    }

    /// Normalize against a basic-count reference.
    ///
    /// Returns parts-per-thousand: 1000 = reference level, >1000 = brighter,
    /// <1000 = dimmer. Pure integer arithmetic, no FPU.
    ///
    /// Intermediate uses `u32` (max 65 535 × 1000 = 65.5M, fits `u32`).
    #[inline]
    pub const fn permille_of(self, basic: Self) -> PermilleOfBasic {
        if basic.0 == 0 {
            return PermilleOfBasic(0);
        }
        PermilleOfBasic((self.0 as u32 * 1000 / basic.0 as u32) as u16)
    }
}

// ════════════════════════════════════════════════════════════════════════════
// PermilleOfBasic — integer-normalized spectral value
// ════════════════════════════════════════════════════════════════════════════

/// Spectral value normalized to parts-per-thousand of its basic count.
///
/// After normalization all channels are on the same scale — inter-channel
/// responsivity differences are removed. No floating point involved.
///
/// | Value | Meaning                          |
/// |------:|----------------------------------|
/// |     0 | No signal (or uncalibrated)       |
/// |   500 | Half the reference intensity      |
/// |  1000 | Exactly at reference              |
/// |  1500 | 50% brighter than reference       |
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default, Hash)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct PermilleOfBasic(u16);

impl PermilleOfBasic {
    pub const ZERO: Self = Self(0);
    pub const REFERENCE: Self = Self(1000);

    #[inline]
    pub const fn value(self) -> u16 {
        self.0
    }

    /// Within ±10% of the reference level.
    #[inline]
    pub const fn is_near_reference(self) -> bool {
        self.0 >= 900 && self.0 <= 1100
    }
}

// ════════════════════════════════════════════════════════════════════════════
// Channel constants
// ════════════════════════════════════════════════════════════════════════════

/// Number of spectral channels (excludes Clear and Flicker).
pub const SPECTRAL_CHANNEL_COUNT: usize = 12;

/// Total named channels including Clear and Flicker.
pub const TOTAL_CHANNEL_COUNT: usize = 14;

/// Peak wavelength in nm for each spectral channel, in canonical order.
///
/// Canonical order: F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR
pub const WAVELENGTHS_NM: [u16; SPECTRAL_CHANNEL_COUNT] =
    [405, 425, 450, 475, 515, 550, 555, 600, 640, 690, 745, 855];

// ════════════════════════════════════════════════════════════════════════════
// ChannelData — named channel access with RawCounts
// ════════════════════════════════════════════════════════════════════════════

/// Named spectral channel data with [`RawCounts`] wrappers.
///
/// This is the primary high-level data structure for spectral measurements.
/// Each field provides access to a named channel with type-safe [`RawCounts`]
/// values that prevent accidental misuse of raw ADC values.
///
/// # Channel Order
///
/// Channels are arranged by wavelength (ascending):
/// - F1 (405nm) through F8 (745nm) — spectral bands
/// - FZ, FY, FXL — CIE color matching channels
/// - NIR (855nm) — near-infrared
/// - Clear — broadband visible
/// - Flicker — flicker detection
///
/// # Example
///
/// ```ignore
/// let data = sensor.read_all_channels()?;
///
/// // Access via named fields
/// let blue = data.fz.value();  // 450nm
/// let green = data.fy.value(); // 555nm
///
/// // Check for saturation
/// if data.f1.is_near_saturation() {
///     // Reduce gain
/// }
///
/// // Get as array for iteration
/// let values = data.as_u16_array();
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct ChannelData {
    /// F1 - 405nm (violet)
    pub f1: RawCounts,
    /// F2 - 425nm (violet-blue)
    pub f2: RawCounts,
    /// FZ - 450nm (blue) - CIE Z
    pub fz: RawCounts,
    /// F3 - 475nm (blue)
    pub f3: RawCounts,
    /// F4 - 515nm (cyan-green)
    pub f4: RawCounts,
    /// F5 - 550nm (green)
    pub f5: RawCounts,
    /// FY - 555nm (green-yellow) - CIE Y
    pub fy: RawCounts,
    /// FXL - 600nm (orange) - CIE X large
    pub fxl: RawCounts,
    /// F6 - 640nm (red)
    pub f6: RawCounts,
    /// F7 - 690nm (deep red)
    pub f7: RawCounts,
    /// F8 - 745nm (near-IR edge)
    pub f8: RawCounts,
    /// NIR - 855nm (near-infrared)
    pub nir: RawCounts,
    /// Clear - broadband visible
    pub clear: RawCounts,
    /// Flicker detection channel
    pub flicker: RawCounts,
    /// Gain setting used for this measurement
    pub gain: Gain,
    /// Hardware saturation flag (any channel saturated)
    pub saturated: bool,
}

impl ChannelData {
    /// Construct from raw [`SpectralDataRaw`] with SMUX cycle remapping.
    ///
    /// The AS7343 in 18-channel auto-SMUX mode reads data in 3 cycles:
    /// - Cycle 1 (indices 0-5):   FZ, FY, FXL, NIR, Clear, Flicker
    /// - Cycle 2 (indices 6-11):  F2, F3, F4,  F6,  Clear, Flicker
    /// - Cycle 3 (indices 12-17): F1, F7, F8,  F5,  Clear, Flicker
    ///
    /// Clear and Flicker are averaged across all 3 cycles for noise reduction.
    pub fn from_raw(raw: &SpectralDataRaw) -> Self {
        let status = raw.status();
        let mut hw = [0u16; 18];
        let mut i = 0;
        while i < 18 {
            hw[i] = raw.channels[i].get();
            i += 1;
        }
        Self::from_hw_order(&hw, status.gain, status.saturated)
    }

    /// Remap 18 raw ADC values in hardware (SMUX-cycle) order into named
    /// canonical channels.
    ///
    /// Cycle layout (see [`from_raw`](Self::from_raw)):
    /// - Cycle 1 (0-5):   FZ, FY, FXL, NIR, Clear, Flicker
    /// - Cycle 2 (6-11):  F2, F3, F4,  F6,  Clear, Flicker
    /// - Cycle 3 (12-17): F1, F7, F8,  F5,  Clear, Flicker
    ///
    /// Clear and Flicker are averaged across all 3 cycles for noise reduction.
    /// This is the single source of truth for the cycle→name mapping.
    pub fn from_hw_order(hw: &[u16; 18], gain: Gain, saturated: bool) -> Self {
        // Average Clear (4/10/16) and Flicker (5/11/17) across the 3 cycles.
        let clear = ((hw[4] as u32 + hw[10] as u32 + hw[16] as u32) / 3) as u16;
        let flicker = ((hw[5] as u32 + hw[11] as u32 + hw[17] as u32) / 3) as u16;

        Self {
            f1: RawCounts::new(hw[12]),
            f2: RawCounts::new(hw[6]),
            fz: RawCounts::new(hw[0]),
            f3: RawCounts::new(hw[7]),
            f4: RawCounts::new(hw[8]),
            f5: RawCounts::new(hw[15]),
            fy: RawCounts::new(hw[1]),
            fxl: RawCounts::new(hw[2]),
            f6: RawCounts::new(hw[9]),
            f7: RawCounts::new(hw[13]),
            f8: RawCounts::new(hw[14]),
            nir: RawCounts::new(hw[3]),
            clear: RawCounts::new(clear),
            flicker: RawCounts::new(flicker),
            gain,
            saturated,
        }
    }

    /// Get channel data as array in canonical order.
    ///
    /// Order: F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker
    #[inline]
    pub fn as_array(&self) -> [RawCounts; TOTAL_CHANNEL_COUNT] {
        [
            self.f1,
            self.f2,
            self.fz,
            self.f3,
            self.f4,
            self.f5,
            self.fy,
            self.fxl,
            self.f6,
            self.f7,
            self.f8,
            self.nir,
            self.clear,
            self.flicker,
        ]
    }

    /// Build from a canonical-order array of channel values.
    ///
    /// Inverse of [`as_array`](Self::as_array). The canonical order interleaves
    /// the CIE channels (FZ/FY/FXL) between the spectral bands, so values are
    /// mapped by name, not positionally.
    ///
    /// Order: F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker
    #[inline]
    pub fn from_array(
        channels: [RawCounts; TOTAL_CHANNEL_COUNT],
        gain: Gain,
        saturated: bool,
    ) -> Self {
        Self {
            f1: channels[0],
            f2: channels[1],
            fz: channels[2],
            f3: channels[3],
            f4: channels[4],
            f5: channels[5],
            fy: channels[6],
            fxl: channels[7],
            f6: channels[8],
            f7: channels[9],
            f8: channels[10],
            nir: channels[11],
            clear: channels[12],
            flicker: channels[13],
            gain,
            saturated,
        }
    }

    /// Get channel data as u16 array in canonical order.
    ///
    /// Order: F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker
    #[inline]
    pub fn as_u16_array(&self) -> [u16; TOTAL_CHANNEL_COUNT] {
        [
            self.f1.value(),
            self.f2.value(),
            self.fz.value(),
            self.f3.value(),
            self.f4.value(),
            self.f5.value(),
            self.fy.value(),
            self.fxl.value(),
            self.f6.value(),
            self.f7.value(),
            self.f8.value(),
            self.nir.value(),
            self.clear.value(),
            self.flicker.value(),
        ]
    }

    /// Get spectral channels only (excludes Clear and Flicker), ordered by wavelength.
    ///
    /// Order: F1 (405nm), F2 (425nm), FZ (450nm), F3 (475nm), F4 (515nm),
    ///        F5 (550nm), FY (555nm), FXL (600nm), F6 (640nm), F7 (690nm),
    ///        F8 (745nm), NIR (855nm)
    #[inline]
    pub fn spectral_ordered(&self) -> [u16; SPECTRAL_CHANNEL_COUNT] {
        [
            self.f1.value(),
            self.f2.value(),
            self.fz.value(),
            self.f3.value(),
            self.f4.value(),
            self.f5.value(),
            self.fy.value(),
            self.fxl.value(),
            self.f6.value(),
            self.f7.value(),
            self.f8.value(),
            self.nir.value(),
        ]
    }

    /// Get a specific channel by enum.
    #[inline]
    pub fn get(&self, channel: Channel) -> RawCounts {
        match channel {
            Channel::F1 => self.f1,
            Channel::F2 => self.f2,
            Channel::Fz => self.fz,
            Channel::F3 => self.f3,
            Channel::F4 => self.f4,
            Channel::F5 => self.f5,
            Channel::Fy => self.fy,
            Channel::Fxl => self.fxl,
            Channel::F6 => self.f6,
            Channel::F7 => self.f7,
            Channel::F8 => self.f8,
            Channel::Nir => self.nir,
            Channel::Clear => self.clear,
            Channel::Flicker => self.flicker,
        }
    }

    /// Check if any spectral channel is near saturation.
    pub fn any_near_saturation(&self) -> bool {
        self.as_array().iter().any(|c| c.is_near_saturation())
    }

    /// Check if any spectral channel reads zero.
    pub fn any_zero(&self) -> bool {
        self.as_array().iter().any(|c| c.is_zero())
    }
}

// ════════════════════════════════════════════════════════════════════════════
// BasicCounts — per-channel responsivity reference
// ════════════════════════════════════════════════════════════════════════════

/// Per-channel basic counts for inter-channel responsivity normalization.
///
/// Each photodiode has different quantum efficiency — under flat white light,
/// raw counts vary wildly between channels. Basic counts are the expected
/// response under a standardized test condition (defined gain, integration
/// time, illuminant, irradiance). Dividing by them puts all channels on the
/// same scale.
///
/// # Sources
///
/// 1. **Datasheet typical** — [`DATASHEET_TYPICAL`](Self::DATASHEET_TYPICAL).
///    ±35% accuracy across manufacturing variation.
/// 2. **Per-chip calibration** — [`from_measurement`](Self::from_measurement)
///    with a known reference source. Required for precision work.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct BasicCounts([RawCounts; TOTAL_CHANNEL_COUNT]);

impl BasicCounts {
    /// Construct from individual channel values.
    ///
    /// Order: F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker
    pub const fn new(values: [u16; TOTAL_CHANNEL_COUNT]) -> Self {
        // const fn can't use iterators, so unroll
        Self([
            RawCounts::new(values[0]),
            RawCounts::new(values[1]),
            RawCounts::new(values[2]),
            RawCounts::new(values[3]),
            RawCounts::new(values[4]),
            RawCounts::new(values[5]),
            RawCounts::new(values[6]),
            RawCounts::new(values[7]),
            RawCounts::new(values[8]),
            RawCounts::new(values[9]),
            RawCounts::new(values[10]),
            RawCounts::new(values[11]),
            RawCounts::new(values[12]),
            RawCounts::new(values[13]),
        ])
    }

    /// Datasheet typical values at standard test condition:
    /// AGAIN=256x, ATIME=29, ASTEP=599, Ee=155 mW/m².
    pub const DATASHEET_TYPICAL: Self = Self::new([
        5749,  // F1  405nm
        1756,  // F2  425nm
        2169,  // FZ  450nm
        770,   // F3  475nm
        3141,  // F4  515nm
        1574,  // F5  550nm
        3747,  // FY  555nm
        4776,  // FXL 600nm
        3336,  // F6  640nm
        5435,  // F7  690nm
        864,   // F8  745nm
        10581, // NIR 855nm
        999,   // Clear
        4311,  // Flicker (at FD_GAIN=64x)
    ]);

    /// Datasheet minimum values (lower bound of manufacturing variation).
    pub const DATASHEET_MIN: Self = Self::new([
        4311, 1299, 1592, 540, 2359, 1181, 2814, 3583, 2505, 4077, 648, 7939, 750, 2911,
    ]);

    /// Datasheet maximum values (upper bound of manufacturing variation).
    pub const DATASHEET_MAX: Self = Self::new([
        7760, 2370, 2930, 1040, 4239, 2126, 5060, 6448, 4504, 7337, 1166, 14284, 1349, 5929,
    ]);

    /// Check if all channels fall within the datasheet min/max range.
    ///
    /// Useful for validating that a per-chip calibration measurement
    /// is within the expected manufacturing tolerance (~±35%).
    pub fn within_datasheet_range(&self) -> bool {
        let min = Self::DATASHEET_MIN.as_array();
        let max = Self::DATASHEET_MAX.as_array();
        self.0
            .iter()
            .zip(min.iter().zip(max.iter()))
            .all(|(val, (lo, hi))| val.value() >= lo.value() && val.value() <= hi.value())
    }

    /// Build from a reference measurement (per-chip calibration).
    ///
    /// Expose the sensor to a known broadband source at the datasheet test
    /// condition, average 10–20 readings, and pass the result here.
    pub fn from_measurement(data: &ChannelData) -> Self {
        Self(data.as_array())
    }

    /// Inner array, same order as [`ChannelData::as_array`].
    #[inline]
    pub fn as_array(&self) -> &[RawCounts; TOTAL_CHANNEL_COUNT] {
        &self.0
    }

    /// Get the basic count for a specific channel.
    #[inline]
    pub fn get(&self, channel: Channel) -> RawCounts {
        self.0[channel.index()]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_raw_counts_basic() {
        let counts = RawCounts::new(1000);
        assert_eq!(counts.value(), 1000);
        assert!(!counts.is_near_saturation());
        assert!(!counts.is_zero());
    }

    #[test]
    fn test_raw_counts_saturation() {
        let high = RawCounts::new(63000);
        assert!(high.is_near_saturation());

        let low = RawCounts::new(1000);
        assert!(!low.is_near_saturation());
    }

    #[test]
    fn test_raw_counts_subtract_dark() {
        let reading = RawCounts::new(1000);
        let dark = RawCounts::new(100);
        let corrected = reading.subtract_dark(dark);
        assert_eq!(corrected.value(), 900);

        // Test underflow protection
        let small_reading = RawCounts::new(50);
        let corrected = small_reading.subtract_dark(dark);
        assert_eq!(corrected.value(), 0);
    }

    #[test]
    fn test_raw_counts_permille() {
        let reading = RawCounts::new(500);
        let basic = RawCounts::new(1000);
        let permille = reading.permille_of(basic);
        assert_eq!(permille.value(), 500);

        let reading = RawCounts::new(1500);
        let permille = reading.permille_of(basic);
        assert_eq!(permille.value(), 1500);
    }

    #[test]
    fn test_channel_data_from_raw() {
        // Create mock SpectralDataRaw with known values
        let mut buf = [0u8; 37];
        buf[0] = 0x09; // ASTATUS: Gain X256, not saturated

        // Set some known channel values
        // Cycle 1: FZ=100, FY=200, FXL=300, NIR=400, Clear=500, Flicker=600
        buf[1] = 100;
        buf[2] = 0; // FZ
        buf[3] = 200;
        buf[4] = 0; // FY
        buf[5] = 44;
        buf[6] = 1; // FXL = 300
        buf[7] = 144;
        buf[8] = 1; // NIR = 400
        buf[9] = 244;
        buf[10] = 1; // Clear = 500
        buf[11] = 88;
        buf[12] = 2; // Flicker = 600

        // Cycle 2: F2=110, F3=120, F4=130, F6=140, Clear=500, Flicker=600
        buf[13] = 110;
        buf[14] = 0;
        buf[15] = 120;
        buf[16] = 0;
        buf[17] = 130;
        buf[18] = 0;
        buf[19] = 140;
        buf[20] = 0;
        buf[21] = 244;
        buf[22] = 1; // Clear = 500
        buf[23] = 88;
        buf[24] = 2; // Flicker = 600

        // Cycle 3: F1=150, F7=160, F8=170, F5=180, Clear=500, Flicker=600
        buf[25] = 150;
        buf[26] = 0;
        buf[27] = 160;
        buf[28] = 0;
        buf[29] = 170;
        buf[30] = 0;
        buf[31] = 180;
        buf[32] = 0;
        buf[33] = 244;
        buf[34] = 1; // Clear = 500
        buf[35] = 88;
        buf[36] = 2; // Flicker = 600

        let raw: &SpectralDataRaw = zerocopy::transmute_ref!(&buf);
        let data = raw.to_channel_data();

        assert_eq!(data.fz.value(), 100);
        assert_eq!(data.fy.value(), 200);
        assert_eq!(data.f1.value(), 150);
        assert_eq!(data.f2.value(), 110);
        assert_eq!(data.clear.value(), 500); // Averaged
        assert_eq!(data.flicker.value(), 600); // Averaged
        assert_eq!(data.gain, Gain::X256);
        assert!(!data.saturated);
    }

    #[test]
    fn test_channel_data_as_array() {
        let data = ChannelData {
            f1: RawCounts::new(1),
            f2: RawCounts::new(2),
            fz: RawCounts::new(3),
            f3: RawCounts::new(4),
            f4: RawCounts::new(5),
            f5: RawCounts::new(6),
            fy: RawCounts::new(7),
            fxl: RawCounts::new(8),
            f6: RawCounts::new(9),
            f7: RawCounts::new(10),
            f8: RawCounts::new(11),
            nir: RawCounts::new(12),
            clear: RawCounts::new(13),
            flicker: RawCounts::new(14),
            gain: Gain::X256,
            saturated: false,
        };

        let arr = data.as_u16_array();
        assert_eq!(arr, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14]);

        let spectral = data.spectral_ordered();
        assert_eq!(spectral, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
    }
}
