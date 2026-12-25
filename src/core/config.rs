//! Sensor configuration types

/// Integration time step size in microseconds
pub const ASTEP_US: f32 = 2.78;

/// ASTEP value used when deriving timing from a target frame/integration time.
///
/// The datasheet default (599 → one step ≈ 1.67 ms) gives good step resolution
/// while keeping ATIME in a useful range for budgets up to ~427 ms per cycle.
pub const DEFAULT_ASTEP: u16 = 599;

/// Spectral engine gain settings (AGAIN)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
#[repr(u8)]
pub enum Gain {
    /// 0.5x gain
    X0_5 = 0,
    /// 1x gain
    X1 = 1,
    /// 2x gain
    X2 = 2,
    /// 4x gain
    X4 = 3,
    /// 8x gain
    X8 = 4,
    /// 16x gain
    X16 = 5,
    /// 32x gain
    X32 = 6,
    /// 64x gain
    X64 = 7,
    /// 128x gain
    X128 = 8,
    /// 256x gain (default)
    #[default]
    X256 = 9,
    /// 512x gain
    X512 = 10,
    /// 1024x gain
    X1024 = 11,
    /// 2048x gain
    X2048 = 12,
}

impl Gain {
    /// Convert from raw register value
    pub fn from_raw(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::X0_5),
            1 => Some(Self::X1),
            2 => Some(Self::X2),
            3 => Some(Self::X4),
            4 => Some(Self::X8),
            5 => Some(Self::X16),
            6 => Some(Self::X32),
            7 => Some(Self::X64),
            8 => Some(Self::X128),
            9 => Some(Self::X256),
            10 => Some(Self::X512),
            11 => Some(Self::X1024),
            12 => Some(Self::X2048),
            _ => None,
        }
    }

    /// Returns the raw register value (0–12).
    #[inline]
    pub const fn raw(self) -> u8 {
        self as u8
    }

    /// Get the multiplier value for calculations
    pub fn multiplier(self) -> f32 {
        match self {
            Self::X0_5 => 0.5,
            Self::X1 => 1.0,
            Self::X2 => 2.0,
            Self::X4 => 4.0,
            Self::X8 => 8.0,
            Self::X16 => 16.0,
            Self::X32 => 32.0,
            Self::X64 => 64.0,
            Self::X128 => 128.0,
            Self::X256 => 256.0,
            Self::X512 => 512.0,
            Self::X1024 => 1024.0,
            Self::X2048 => 2048.0,
        }
    }
}

/// Auto-SMUX channel readout mode
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
#[repr(u8)]
pub enum SmuxMode {
    /// 6 channels: FZ, FY, FXL, NIR, 2×VIS, FD
    #[default]
    Channels6 = 0,
    /// 12 channels (2 cycles)
    Channels12 = 2,
    /// 18 channels (3 cycles) - all channels
    Channels18 = 3,
}

impl SmuxMode {
    /// Number of measurement cycles required
    pub fn cycles(self) -> u8 {
        match self {
            Self::Channels6 => 1,
            Self::Channels12 => 2,
            Self::Channels18 => 3,
        }
    }

    /// Convert from raw CFG20 auto_SMUX bits (2-bit value)
    pub fn from_raw(value: u8) -> Option<Self> {
        match value & 0x03 {
            0 => Some(Self::Channels6),
            2 => Some(Self::Channels12),
            3 => Some(Self::Channels18),
            _ => None,
        }
    }
}

/// Flicker detection configuration
///
/// Controls the dedicated flicker detection engine's integration timing,
/// gain, and persistence filter. The flicker engine runs independently
/// of the spectral engine and detects 100Hz/120Hz mains flicker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FlickerConfig {
    /// Flicker detection gain (same Gain enum as spectral engine)
    pub gain: Gain,
    /// 11-bit flicker detection integration time (0-2047)
    ///
    /// FD integration time = (fd_time + 1) × 2.78µs
    pub fd_time: u16,
    /// Flicker detection persistence (0-7)
    ///
    /// Number of consecutive FD measurements that must agree
    /// before the result is reported as valid.
    pub persistence: u8,
}

impl FlickerConfig {
    /// Preset for 100Hz mains flicker detection (50Hz countries).
    pub const fn preset_100hz() -> Self {
        Self {
            gain: Gain::X16,
            fd_time: 359,
            persistence: 2,
        }
    }

    /// Preset for 120Hz mains flicker detection (60Hz countries).
    pub const fn preset_120hz() -> Self {
        Self {
            gain: Gain::X16,
            fd_time: 299,
            persistence: 2,
        }
    }
}

impl Default for FlickerConfig {
    fn default() -> Self {
        Self {
            gain: Gain::X256,
            fd_time: 0x167,
            persistence: 2,
        }
    }
}

/// Sensor configuration
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Config {
    /// Spectral engine gain
    pub gain: Gain,
    /// Integration time multiplier (ATIME)
    pub atime: u8,
    /// Integration time step (ASTEP) - 0 to 65534
    pub astep: u16,
    /// Auto-SMUX mode for channel cycling
    pub smux_mode: SmuxMode,
    /// Wait time between measurements (WTIME)
    pub wtime: u8,
    /// Enable wait between measurements
    pub wait_enabled: bool,
    /// Enable flicker detection
    pub flicker_enabled: bool,
    /// Flicker detection configuration
    pub flicker_config: FlickerConfig,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            gain: Gain::X256,
            atime: 29,                       // Default from datasheet
            astep: 599,                      // ~1.67ms step, total ~50ms with atime=29
            smux_mode: SmuxMode::Channels18, // Read all channels
            wtime: 0,
            wait_enabled: false,
            flicker_enabled: false,
            flicker_config: FlickerConfig::default(),
        }
    }
}

impl Config {
    /// Calculate integration time in milliseconds
    pub fn integration_time_ms(&self) -> f32 {
        let atime = self.atime as f32 + 1.0;
        let astep = self.astep as f32 + 1.0;
        (atime * astep * ASTEP_US) / 1000.0
    }

    /// Calculate the full-scale ADC value
    pub fn full_scale(&self) -> u32 {
        let value = (self.atime as u32 + 1) * (self.astep as u32 + 1);
        value.min(65535)
    }

    /// Total frame time across all SMUX cycles, in milliseconds.
    ///
    /// One frame reads every active channel, which costs one integration window
    /// per SMUX cycle (1/2/3 cycles for 6/12/18-channel modes). This is
    /// [`Self::integration_time_ms`] multiplied by the cycle count.
    pub fn frame_time_ms(&self) -> f32 {
        self.integration_time_ms() * self.smux_mode.cycles() as f32
    }

    /// Set the *per-cycle* integration time in milliseconds (approximate).
    ///
    /// Holds ASTEP at [`DEFAULT_ASTEP`] and solves ATIME for the request. The
    /// per-cycle window saturates at ~427 ms (ATIME = 255); longer requests are
    /// clamped. Use [`Self::set_frame_time_ms`] to budget the whole frame across
    /// SMUX cycles instead.
    pub fn set_integration_time_ms(&mut self, ms: f32) {
        self.astep = DEFAULT_ASTEP;
        let step_us = ASTEP_US * (self.astep as f32 + 1.0);
        // ATIME + 1 (the number of steps) is bounded to [1, 256].
        let steps = (ms * 1000.0 / step_us + 0.5).clamp(1.0, 256.0) as u16;
        self.atime = (steps - 1) as u8;
    }

    /// Derive ATIME/ASTEP so the *total* frame time (per-cycle integration ×
    /// SMUX cycle count) is approximately `ms`, given the current SMUX mode.
    ///
    /// This is the SMUX-aware budget: fewer channels spend the budget on a
    /// longer per-cycle window (more dynamic range), more channels split it
    /// across cycles. Re-deriving after a SMUX change keeps the frame rate
    /// roughly constant.
    pub fn set_frame_time_ms(&mut self, ms: f32) {
        let cycles = self.smux_mode.cycles().max(1) as f32;
        self.set_integration_time_ms(ms / cycles);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_config_integration_time() {
        let config = Config::default();
        let integration_time = config.integration_time_ms();

        // Default config: (29+1) * (599+1) * 2.78µs ≈ 50ms
        assert!((integration_time - 50.0).abs() < 1.0);
    }

    #[test]
    fn test_set_integration_time_roundtrips() {
        let mut config = Config::default();
        config.set_integration_time_ms(50.0);
        assert_eq!(config.astep, DEFAULT_ASTEP);
        assert!((config.integration_time_ms() - 50.0).abs() < 2.0);
    }

    #[test]
    fn test_set_integration_time_clamps_long_request() {
        let mut config = Config::default();
        // Far beyond the ~427 ms/cycle ceiling — must clamp, not overflow ATIME.
        config.set_integration_time_ms(10_000.0);
        assert_eq!(config.atime, 255);
    }

    #[test]
    fn test_frame_time_budget_is_smux_aware() {
        // Same 150 ms total budget yields a longer per-cycle window (and so a
        // higher full-scale ceiling) the fewer channels we read.
        let mut six = Config { smux_mode: SmuxMode::Channels6, ..Config::default() };
        let mut eighteen = Config { smux_mode: SmuxMode::Channels18, ..Config::default() };
        six.set_frame_time_ms(150.0);
        eighteen.set_frame_time_ms(150.0);

        // Total frame time lands near the budget for both.
        assert!((six.frame_time_ms() - 150.0).abs() < 4.0);
        assert!((eighteen.frame_time_ms() - 150.0).abs() < 4.0);

        // 6ch spends it on one long window; 18ch splits across three.
        assert!(six.atime > eighteen.atime);
        assert!(six.full_scale() > eighteen.full_scale());
    }
}
