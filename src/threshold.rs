//! Hardware threshold alarm types for the AS7343
//!
//! The AS7343 can monitor a selected ADC channel against configurable
//! low and high thresholds, generating an AINT interrupt when the value
//! crosses a threshold boundary for a configurable number of consecutive cycles.

use crate::core::data::ChannelData;

/// Which ADC channel to monitor against the spectral thresholds.
///
/// Maps to the SP_TH_CH field (bits 2:0) of the CFG12 register.
/// These correspond to the six per-cycle ADC channels. In auto-SMUX mode,
/// the same ADC channel reads different spectral channels in each cycle:
///
/// | ADC | Cycle 1     | Cycle 2     | Cycle 3     |
/// |-----|-------------|-------------|-------------|
/// | 0   | FZ (450nm)  | F2 (425nm)  | F1 (405nm)  |
/// | 1   | FY (555nm)  | F3 (465nm)  | F5 (515nm)  |
/// | 2   | FXL (600nm) | F4 (480nm)  | F7 (590nm)  |
/// | 3   | NIR (855nm) | F6 (550nm)  | F8 (645nm)  |
/// | 4   | 2×VIS       | VIS_TL      | VIS_BR      |
/// | 5   | FD          | FD          | FD          |
///
/// The threshold comparator runs after each cycle, so if you monitor
/// ADC channel 0, it will be compared against FZ in cycle 1, F2 in
/// cycle 2, and F1 in cycle 3. For consistent threshold monitoring
/// of a single spectral band, use `Channels6` SMUX mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
#[repr(u8)]
pub enum ThresholdChannel {
    /// ADC channel 0 (FZ/F2/F1 depending on cycle)
    Adc0 = 0,
    /// ADC channel 1 (FY/F3/F5 depending on cycle)
    Adc1 = 1,
    /// ADC channel 2 (FXL/F4/F7 depending on cycle)
    Adc2 = 2,
    /// ADC channel 3 (NIR/F6/F8 depending on cycle)
    Adc3 = 3,
    /// ADC channel 4 (2×VIS/VIS_TL/VIS_BR depending on cycle)
    Adc4 = 4,
    /// ADC channel 5 (FD — same in all cycles)
    Adc5 = 5,
}

impl ThresholdChannel {
    /// Raw register value for CFG12 SP_TH_CH field
    pub const fn raw(self) -> u8 {
        self as u8
    }
}

/// Direction of a threshold crossing event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub enum ThresholdDirection {
    /// Value exceeded the high threshold
    AboveHigh,
    /// Value dropped below the low threshold
    BelowLow,
    /// Both thresholds crossed (possible in edge cases)
    Both,
}

/// Configuration for the hardware threshold alarm system.
///
/// This configures the AS7343's built-in threshold comparator, which monitors
/// a single ADC channel against low and high thresholds. When the threshold
/// is crossed for `persistence` consecutive cycles, an AINT interrupt fires.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct ThresholdConfig {
    /// Which ADC channel to monitor
    pub channel: ThresholdChannel,
    /// Low threshold — values below this trigger AINT (if persistence is met)
    pub low_threshold: u16,
    /// High threshold — values above this trigger AINT (if persistence is met)
    pub high_threshold: u16,
    /// Number of consecutive threshold violations required (APERS, 0-15).
    /// 0 = every measurement cycle generates an interrupt.
    pub persistence: u8,
    /// If true, the sensor enters sleep mode after the interrupt fires.
    /// Use `Control::clear_sleep_after_interrupt()` to wake it up.
    pub sleep_after_interrupt: bool,
}

impl Default for ThresholdConfig {
    fn default() -> Self {
        Self {
            channel: ThresholdChannel::Adc0,
            low_threshold: 0,
            high_threshold: u16::MAX,
            persistence: 0,
            sleep_after_interrupt: false,
        }
    }
}

/// A threshold alarm event containing the crossing direction and measurement data.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct ThresholdEvent {
    /// Which threshold boundary was crossed
    pub direction: ThresholdDirection,
    /// Full spectral measurement data captured at the time of the event
    pub data: ChannelData,
}
