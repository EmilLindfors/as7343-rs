//! I/O-free core types for the AS7343 spectral sensor.
//!
//! This module holds the pure data and configuration types shared by both the
//! blocking and async drivers — no I2C, no async runtime, just the value types
//! the drivers read from and write to the hardware.
//!
//! ## Module Organization
//!
//! - `config` - Sensor configuration types (Gain, SmuxMode, Config)
//! - `data` - Spectral measurement data structures
//! - `calibration` - Integer (no-FPU) dark/white calibration
//!
//! ## Usage
//!
//! ```ignore
//! use as7343::core::{Config, Gain};
//!
//! let config = Config { gain: Gain::X64, ..Config::default() };
//! ```

pub mod calibration;
pub mod config;
pub mod data;

pub use calibration::{Calibration, CalibratedChannels};
pub use config::{Config, FlickerConfig, Gain, SmuxMode, ASTEP_US};
pub use data::{
    AStatus, BasicCounts, Channel, ChannelData, PermilleOfBasic, RawCounts,
    SpectralDataRaw, SPECTRAL_CHANNEL_COUNT, TOTAL_CHANNEL_COUNT, WAVELENGTHS_NM,
};

/// Default I2C address for the AS7343 sensor.
pub const I2C_ADDRESS: u8 = 0x39;
