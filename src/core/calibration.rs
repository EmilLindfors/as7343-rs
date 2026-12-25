//! Integer (no-FPU) calibration for the AS7343 spectral sensor.
//!
//! Improves measurement accuracy with two corrections, both expressed in pure
//! integer arithmetic so the driver stays usable on FPU-less targets:
//!
//! - **Dark correction** — subtract per-channel dark current / offset
//!   (sensor covered, no light), via [`RawCounts::subtract_dark`].
//! - **White reference normalization** — divide by a per-channel reference
//!   captured under a known white illuminant, via [`RawCounts::permille_of`].
//!   This removes inter-channel responsivity differences, putting every
//!   channel on the same parts-per-thousand scale ([`PermilleOfBasic`]).
//!
//! The white reference is stored as [`BasicCounts`] — the same per-channel
//! responsivity reference the rest of the crate already uses — so calibration
//! reuses the existing primitives rather than introducing a parallel model.
//!
//! # Workflow
//!
//! 1. **Dark capture** — cover the sensor, average several readings.
//! 2. **White capture** — expose to a known white reference (e.g. D65), average.
//! 3. **Build** — [`Calibration::from_dark_white`] dark-corrects the white
//!    reference into [`BasicCounts`].
//! 4. **Apply** — [`Calibration::apply`] corrects subsequent measurements.
//!
//! The driver provides `calibrate_dark` / `calibrate_white` capture helpers and
//! a `build_calibration` convenience on the `Active` state; see the blocking and
//! async driver modules.

use crate::core::config::Gain;
use crate::core::data::{
    BasicCounts, Channel, ChannelData, PermilleOfBasic, RawCounts, TOTAL_CHANNEL_COUNT,
};

/// Calibration coefficients for the AS7343, in canonical channel order
/// (F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker).
///
/// Holds per-channel dark offsets and a dark-corrected white reference, plus
/// the register provenance (gain/ATIME/ASTEP) the calibration was taken at.
/// Coefficients are only valid at the timing/gain they were captured with.
///
/// `gain`/`atime`/`astep` are stored as raw register values so the type maps
/// directly onto its persisted byte layout (see `CalibrationPacket`) with no
/// fallible conversion in the persist path. Use [`gain`](Self::gain) for the
/// typed enum.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Calibration {
    dark: [RawCounts; TOTAL_CHANNEL_COUNT],
    white: BasicCounts,
    gain: u8,
    atime: u8,
    astep: u16,
    valid: bool,
}

impl Calibration {
    /// An empty, invalid calibration: zero dark offsets, zero white reference.
    ///
    /// [`apply`](Self::apply) on an empty calibration yields all-zero output,
    /// because a zero white reference normalizes to zero permille.
    pub fn empty() -> Self {
        Self {
            dark: [RawCounts::ZERO; TOTAL_CHANNEL_COUNT],
            white: BasicCounts::new([0; TOTAL_CHANNEL_COUNT]),
            gain: 0,
            atime: 0,
            astep: 0,
            valid: false,
        }
    }

    /// Build calibration from averaged dark and white captures.
    ///
    /// Dark offsets are taken directly from `dark`. The white reference is each
    /// channel of `white` minus the matching dark offset (saturating at zero),
    /// stored as [`BasicCounts`]. Gain provenance is taken from `white.gain`;
    /// `atime`/`astep` are supplied by the caller (a [`ChannelData`] carries
    /// neither) so the resulting record is self-describing.
    pub fn from_dark_white(
        dark: &ChannelData,
        white: &ChannelData,
        atime: u8,
        astep: u16,
    ) -> Self {
        let dark_arr = dark.as_array();
        let white_arr = white.as_array();

        let mut corrected = [0u16; TOTAL_CHANNEL_COUNT];
        let mut i = 0;
        while i < TOTAL_CHANNEL_COUNT {
            corrected[i] = white_arr[i].subtract_dark(dark_arr[i]).value();
            i += 1;
        }

        Self {
            dark: dark_arr,
            white: BasicCounts::new(corrected),
            gain: white.gain.raw(),
            atime,
            astep,
            valid: true,
        }
    }

    /// Construct from individual components (e.g. deserialized coefficients).
    pub fn from_parts(
        dark: [RawCounts; TOTAL_CHANNEL_COUNT],
        white: BasicCounts,
        gain: u8,
        atime: u8,
        astep: u16,
        valid: bool,
    ) -> Self {
        Self {
            dark,
            white,
            gain,
            atime,
            astep,
            valid,
        }
    }

    /// Apply calibration to a raw measurement.
    ///
    /// Per channel: subtract the dark offset, then normalize against the white
    /// reference to parts-per-thousand. An invalid/empty calibration yields
    /// all-zero output (zero white reference → zero permille).
    pub fn apply(&self, raw: &ChannelData) -> CalibratedChannels {
        let raw_arr = raw.as_array();
        let white_arr = self.white.as_array();

        let mut out = [PermilleOfBasic::ZERO; TOTAL_CHANNEL_COUNT];
        let mut i = 0;
        while i < TOTAL_CHANNEL_COUNT {
            out[i] = raw_arr[i].subtract_dark(self.dark[i]).permille_of(white_arr[i]);
            i += 1;
        }
        CalibratedChannels(out)
    }

    /// Whether this calibration is valid (built from real captures).
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.valid
    }

    /// Mark this calibration invalid (e.g. after a gain/timing change).
    #[inline]
    pub fn invalidate(&mut self) {
        self.valid = false;
    }

    /// Gain the calibration was captured at, as a typed [`Gain`] if the stored
    /// raw value is a valid discriminant.
    #[inline]
    pub fn gain(&self) -> Option<Gain> {
        Gain::from_raw(self.gain)
    }

    /// Raw gain register value the calibration was captured at.
    #[inline]
    pub fn gain_raw(&self) -> u8 {
        self.gain
    }

    /// ATIME the calibration was captured at.
    #[inline]
    pub fn atime(&self) -> u8 {
        self.atime
    }

    /// ASTEP the calibration was captured at.
    #[inline]
    pub fn astep(&self) -> u16 {
        self.astep
    }

    /// Per-channel dark offsets, in canonical order.
    #[inline]
    pub fn dark(&self) -> &[RawCounts; TOTAL_CHANNEL_COUNT] {
        &self.dark
    }

    /// Dark-corrected white reference.
    #[inline]
    pub fn white(&self) -> &BasicCounts {
        &self.white
    }
}

impl Default for Calibration {
    fn default() -> Self {
        Self::empty()
    }
}

/// A calibrated measurement: 14 channels normalized to parts-per-thousand of
/// their white reference, in canonical order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct CalibratedChannels([PermilleOfBasic; TOTAL_CHANNEL_COUNT]);

impl CalibratedChannels {
    /// Normalized values in canonical order.
    #[inline]
    pub fn as_array(&self) -> &[PermilleOfBasic; TOTAL_CHANNEL_COUNT] {
        &self.0
    }

    /// Normalized value for a specific channel.
    #[inline]
    pub fn get(&self, channel: Channel) -> PermilleOfBasic {
        self.0[channel.index()]
    }

    /// Red estimate — mean of F7 (690nm) and F8 (745nm), in permille.
    pub fn red(&self) -> u16 {
        avg2(self.get(Channel::F7), self.get(Channel::F8))
    }

    /// Green estimate — mean of F4 (515nm) and F5 (550nm), in permille.
    pub fn green(&self) -> u16 {
        avg2(self.get(Channel::F4), self.get(Channel::F5))
    }

    /// Blue estimate — mean of F2 (425nm) and F3 (475nm), in permille.
    pub fn blue(&self) -> u16 {
        avg2(self.get(Channel::F2), self.get(Channel::F3))
    }

    /// Total visible — sum of F1..=F8, in permille (accumulated in `u32`).
    pub fn total_visible(&self) -> u32 {
        const VISIBLE: [Channel; 8] = [
            Channel::F1,
            Channel::F2,
            Channel::F3,
            Channel::F4,
            Channel::F5,
            Channel::F6,
            Channel::F7,
            Channel::F8,
        ];
        VISIBLE
            .iter()
            .map(|&c| self.get(c).value() as u32)
            .sum()
    }
}

/// Mean of two permille values, rounded down, computed in `u32`.
#[inline]
fn avg2(a: PermilleOfBasic, b: PermilleOfBasic) -> u16 {
    ((a.value() as u32 + b.value() as u32) / 2) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a `ChannelData` from a canonical-order array (F1..Flicker).
    fn channel_data(values: [u16; TOTAL_CHANNEL_COUNT], gain: Gain) -> ChannelData {
        ChannelData::from_array(values.map(RawCounts::new), gain, false)
    }

    #[test]
    fn empty_is_invalid_and_yields_zero() {
        let cal = Calibration::empty();
        assert!(!cal.is_valid());
        let raw = channel_data([1234; TOTAL_CHANNEL_COUNT], Gain::X256);
        let out = cal.apply(&raw);
        assert!(out.as_array().iter().all(|p| p.value() == 0));
    }

    #[test]
    fn from_dark_white_stores_dark_offsets() {
        let dark = channel_data([100; TOTAL_CHANNEL_COUNT], Gain::X256);
        let white = channel_data([1100; TOTAL_CHANNEL_COUNT], Gain::X256);
        let cal = Calibration::from_dark_white(&dark, &white, 29, 599);

        assert!(cal.is_valid());
        assert_eq!(*cal.dark(), dark.as_array());
    }

    #[test]
    fn white_reference_is_dark_corrected_and_saturates() {
        // White below dark on one channel must saturate to zero, not wrap.
        let mut dark_vals = [100u16; TOTAL_CHANNEL_COUNT];
        dark_vals[3] = 2000; // dark > white on F3
        let dark = channel_data(dark_vals, Gain::X256);
        let white = channel_data([1100; TOTAL_CHANNEL_COUNT], Gain::X256);

        let cal = Calibration::from_dark_white(&dark, &white, 29, 599);
        let white_ref = cal.white().as_array();

        assert_eq!(white_ref[0].value(), 1000); // 1100 - 100
        assert_eq!(white_ref[3].value(), 0); // 1100 - 2000 saturates
    }

    #[test]
    fn apply_normalizes_to_permille() {
        let dark = channel_data([0; TOTAL_CHANNEL_COUNT], Gain::X256);
        let white = channel_data([1000; TOTAL_CHANNEL_COUNT], Gain::X256);
        let cal = Calibration::from_dark_white(&dark, &white, 29, 599);

        // Half reference, exactly reference, 1.5x reference.
        assert_eq!(cal.apply(&channel_data([500; TOTAL_CHANNEL_COUNT], Gain::X256)).get(Channel::F1).value(), 500);
        assert_eq!(cal.apply(&channel_data([1000; TOTAL_CHANNEL_COUNT], Gain::X256)).get(Channel::F1).value(), 1000);
        assert_eq!(cal.apply(&channel_data([1500; TOTAL_CHANNEL_COUNT], Gain::X256)).get(Channel::F1).value(), 1500);
    }

    #[test]
    fn apply_subtracts_dark_before_normalizing() {
        let dark = channel_data([100; TOTAL_CHANNEL_COUNT], Gain::X256);
        // white_ref = 1100 - 100 = 1000 per channel.
        let white = channel_data([1100; TOTAL_CHANNEL_COUNT], Gain::X256);
        let cal = Calibration::from_dark_white(&dark, &white, 29, 599);

        // raw 600 -> (600-100)=500 over ref 1000 -> 500 permille.
        let out = cal.apply(&channel_data([600; TOTAL_CHANNEL_COUNT], Gain::X256));
        assert_eq!(out.get(Channel::F1).value(), 500);
    }

    #[test]
    fn apply_respects_canonical_channel_order() {
        // Distinct value per channel (canonical order), flat reference.
        let dark = channel_data([0; TOTAL_CHANNEL_COUNT], Gain::X256);
        let white = channel_data([1000; TOTAL_CHANNEL_COUNT], Gain::X256);
        let cal = Calibration::from_dark_white(&dark, &white, 29, 599);

        let mut raw_vals = [0u16; TOTAL_CHANNEL_COUNT];
        raw_vals[5] = 500; // F5
        raw_vals[6] = 1500; // FY
        let out = cal.apply(&channel_data(raw_vals, Gain::X256));

        assert_eq!(out.get(Channel::F5).value(), 500);
        assert_eq!(out.get(Channel::Fy).value(), 1500);
        assert_ne!(out.get(Channel::Fy), out.get(Channel::F5));
    }

    #[test]
    fn color_helpers_average_correct_channels() {
        let dark = channel_data([0; TOTAL_CHANNEL_COUNT], Gain::X256);
        let white = channel_data([1000; TOTAL_CHANNEL_COUNT], Gain::X256);
        let cal = Calibration::from_dark_white(&dark, &white, 29, 599);

        // Canonical order indices: F2=1,F3=3,F4=4,F5=5,F7=9,F8=10.
        let mut raw_vals = [0u16; TOTAL_CHANNEL_COUNT];
        raw_vals[1] = 200; // F2 (blue)
        raw_vals[3] = 400; // F3 (blue)
        raw_vals[4] = 600; // F4 (green)
        raw_vals[5] = 800; // F5 (green)
        raw_vals[9] = 1000; // F7 (red)
        raw_vals[10] = 1200; // F8 (red)
        let out = cal.apply(&channel_data(raw_vals, Gain::X256));

        assert_eq!(out.blue(), 300); // (200+400)/2
        assert_eq!(out.green(), 700); // (600+800)/2
        assert_eq!(out.red(), 1100); // (1000+1200)/2
        assert_eq!(out.total_visible(), 200 + 400 + 600 + 800 + 1000 + 1200);
    }

    #[test]
    fn metadata_roundtrips() {
        let dark = channel_data([10; TOTAL_CHANNEL_COUNT], Gain::X128);
        let white = channel_data([2000; TOTAL_CHANNEL_COUNT], Gain::X128);
        let cal = Calibration::from_dark_white(&dark, &white, 42, 1234);

        assert_eq!(cal.gain(), Some(Gain::X128));
        assert_eq!(cal.gain_raw(), Gain::X128.raw());
        assert_eq!(cal.atime(), 42);
        assert_eq!(cal.astep(), 1234);
    }

    #[test]
    fn from_parts_preserves_fields() {
        let dark = [RawCounts::new(7); TOTAL_CHANNEL_COUNT];
        let white = BasicCounts::new([700; TOTAL_CHANNEL_COUNT]);
        let cal = Calibration::from_parts(dark, white, Gain::X256.raw(), 29, 599, true);

        assert!(cal.is_valid());
        assert_eq!(*cal.dark(), dark);
        assert_eq!(cal.white().as_array()[0].value(), 700);
        assert_eq!(cal.gain(), Some(Gain::X256));
    }
}
