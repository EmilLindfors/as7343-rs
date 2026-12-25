//! AS7343 14-channel multi-spectral sensor driver
//!
//! This is a platform-agnostic Rust driver for the AS7343 spectral sensor from ams-OSRAM,
//! supporting both blocking and async I2C operations.
//!
//! # Architecture
//!
//! The driver uses a typestate pattern to enforce correct usage at compile time:
//!
//! - `Uninit` - Before initialization
//! - `Sleep` - PON=0, ultra-low power
//! - `Idle` - PON=1, SP_EN=0, oscillator running
//! - `Active` - PON=1, SP_EN=1, measuring
//!
//! # Features
//!
//! - `blocking` - Blocking I2C driver (embedded-hal 1.0)
//! - `async` - Async I2C driver (embedded-hal-async)
//! - `embassy-interrupt` - Embassy Signal-based interrupt support
//! - `embassy-time` - Embassy time-based measurement and timeout support
//! - `embassy-streaming` - FIFO streaming with Embassy channels
//! - `defmt-03` - Debug formatting for embedded targets
//! - `wire` - COBS-framed wire format for USB/serial transmission
//!
//! # Example
//!
//! ```ignore
//! use as7343::{As7343, Channel, Gain};
//!
//! let sensor = As7343::new(i2c);
//! let mut sensor = sensor.init().await?;
//!
//! // One-shot measurement
//! let (data, sensor) = sensor.measure_once().await?;
//! let blue = data.get(Channel::Fz).value(); // 450nm
//! ```

#![no_std]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![warn(missing_docs)]
#![allow(async_fn_in_trait)]

// Internal logging (defmt when enabled, no-ops otherwise)
#[macro_use]
mod logging;

// Shared driver primitives: typestate markers + the `Error` type.
#[cfg(any(feature = "blocking", feature = "async"))]
mod driver;

// Shared blocking/async driver method bodies (emitted into both drivers).
#[cfg(any(feature = "blocking", feature = "async"))]
#[macro_use]
mod driver_macros;

// Re-export register definitions
pub mod regs;

// Core state machine and data types
pub mod core;

// FIFO data port and parser
pub mod fifo_data_port;

// Hardware threshold alarm types
pub mod threshold;

// Blocking driver with typestate pattern
#[cfg(feature = "blocking")]
#[cfg_attr(docsrs, doc(cfg(feature = "blocking")))]
pub mod blocking;

// Async driver with typestate pattern
#[cfg(feature = "async")]
#[cfg_attr(docsrs, doc(cfg(feature = "async")))]
pub mod asynch;

// Wire format for USB/serial transmission (COBS + zerocopy)
#[cfg(feature = "wire")]
#[cfg_attr(docsrs, doc(cfg(feature = "wire")))]
pub mod wire;

// Re-export commonly used types at crate root
pub use crate::core::{Config, FlickerConfig, ASTEP_US, I2C_ADDRESS};
pub use crate::core::{
    AStatus, BasicCounts, Calibration, CalibratedChannels, Channel, ChannelData, Gain,
    PermilleOfBasic, RawCounts, SmuxMode, SpectralDataRaw, SPECTRAL_CHANNEL_COUNT,
    TOTAL_CHANNEL_COUNT, WAVELENGTHS_NM,
};
pub use crate::regs::{
    addresses::{AstepReg, DataChannel, Fdata, Register, SmuxCmd, SpThH, SpThL},
    DeviceId, ReadableRegister, Width, WritableRegister,
};

// Typestate markers and the driver `Error` are shared across both drivers.
#[cfg(any(feature = "blocking", feature = "async"))]
pub use crate::driver::{Active, Error, Idle, Sleep, Uninit};

// The `As7343` struct is per-driver (sync and async method impls can't share one
// type — see `driver`). When async is enabled, re-export it at root (backwards
// compatible); when only blocking is enabled, re-export the blocking one.
#[cfg(feature = "async")]
pub use crate::asynch::As7343;
#[cfg(all(feature = "blocking", not(feature = "async")))]
pub use crate::blocking::As7343;

pub use crate::fifo_data_port::{AstatusField, FifoConfig, FifoParser, FifoSample, FDATA_ADDR};
pub use crate::regs::enable::Enable;
pub use crate::regs::fifo::{FifoCfg0, FifoChannel, FifoLevel, FifoMap, FifoThreshold};
pub use crate::regs::led::{Led, LedCurrent};
pub use crate::regs::status::{FdStatus, Status, Status2, Status3, Status4, Status5};
pub use crate::regs::InterruptEnable;
pub use crate::regs::config_regs::{
    AgcGainMax, AzConfig, Cfg1, Cfg20, Cfg3, Cfg9, FdTime1, FdTime2, Pers, SpThresholdHigh,
    SpThresholdLow,
};
pub use crate::regs::Cfg10;
pub use crate::regs::{Gpio, GpioMode};
pub use crate::threshold::{ThresholdChannel, ThresholdConfig, ThresholdDirection, ThresholdEvent};

#[cfg(feature = "wire")]
pub use crate::wire::{
    AckPacket, CalibrationPacket, CommandPacket, CompactPacket, DbCommandPacket, DiagPacket,
    FrameAccumulator, PacketType, ParsedPacket, SensorConfig, SpectralPacket, StatusPacket,
    WireError, MAX_ENCODED_SIZE,
};
#[cfg(feature = "wire")]
pub use crate::wire::{decode_packet, encode_packet, parse_packet};
