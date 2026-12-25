//! Blocking AS7343 driver with typestate pattern
//!
//! This module provides a blocking driver for the AS7343 spectral sensor that uses
//! the typestate pattern to enforce correct usage at compile time.
//!
//! # State Machine
//!
//! ```text
//! Uninit ──init()──► Idle ──start()──► Active
//!                    ▲  ▲                 │
//!                    │  └───stop()────────┘
//!                    │  │
//!                    │  └──sleep()──► Sleep
//!                    │  ◄──wake()───┘
//! ```
//!
//! # Example
//!
//! ```ignore
//! let sensor = As7343::new(i2c);
//! let sensor = sensor.init()?;
//!
//! // Configure in Idle state
//! sensor.set_gain(Gain::X128)?;
//!
//! // One-shot measurement
//! let (data, sensor) = sensor.measure_once()?;
//! ```

use crate::core::calibration::Calibration;
use crate::core::data::{ChannelData, RawCounts, SpectralDataRaw, TOTAL_CHANNEL_COUNT};
use crate::core::config::{FlickerConfig, Gain, SmuxMode};
use crate::core::I2C_ADDRESS;
use crate::logging;
use crate::fifo_data_port::{FifoConfig, FDATA_ADDR};
use crate::regs::adc_timing::{Astep, Atime, Wtime};
use crate::regs::addresses::{RegBank, Register};
use crate::regs::config_regs::{
    AgcGainMax, AzConfig, Cfg1, Cfg20, Cfg3, Cfg9, FdTime1, FdTime2, Pers, SpThresholdHigh,
    SpThresholdLow,
};
use crate::regs::control::Control;
use crate::regs::enable::Enable;
use crate::regs::fifo::{FifoLevel, FifoThreshold};
use crate::regs::led::Led;
use crate::regs::status::{FdStatus, Status, Status2, Status3, Status4};
use crate::regs::{
    Cfg10, Cfg12, DeviceId, Gpio, InterruptEnable, ReadableRegister, Width, WritableRegister,
};
use crate::threshold::ThresholdConfig;
use crate::Config;
use core::marker::PhantomData;
use embedded_hal::i2c::I2c;

// Typestate markers and the `Error` type are shared with the async driver via
// `crate::driver` (the `As7343` struct can't be — see that module). Re-exported
// here so existing `as7343::blocking::{Idle, Error, …}` paths keep resolving.
pub use crate::driver::{Active, Error, Idle, Sleep, Uninit};
use crate::driver::{ASTATUS_ADDR, SPECTRAL_BURST_LEN};

// ============================================================================
// Driver struct
// ============================================================================

/// Blocking AS7343 driver, parameterized by hardware state.
///
/// The type parameter `State` tracks the sensor's state at compile time:
/// - `Uninit` - Before initialization
/// - `Sleep` - PON=0, ultra-low power
/// - `Idle` - Ready for configuration
/// - `Active` - Measurement in progress
///
/// State transitions are enforced by the type system, making invalid
/// operations (like reading data before starting measurement) compile-time errors.
pub struct As7343<I2C, State = Uninit> {
    i2c: I2C,
    config: Config,
    address: u8,
    current_bank: RegBank,
    _state: PhantomData<State>,
}

// ============================================================================
// Common methods (all states)
// ============================================================================

// Shared with the async driver — see `driver_macros::impl_common`.
impl_common!(sync);

// ============================================================================
// Uninit state - constructor and initialization
// ============================================================================

// Shared with the async driver — see `driver_macros::impl_uninit`.
impl_uninit!(sync);

// ============================================================================
// Idle state - configuration and start measurement
// ============================================================================

// Shared with the async driver — see `driver_macros::impl_idle_config`.
impl_idle_config!(sync);

// ============================================================================
// Sleep state - ultra-low-power mode
// ============================================================================

// Shared with the async driver — see `driver_macros::impl_sleep`.
impl_sleep!(sync);

// ============================================================================
// Active state - measurement and data reading
// ============================================================================

// Shared with the async driver — see `driver_macros::impl_active`.
impl_active!(sync);
