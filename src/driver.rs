//! Driver primitives shared by the blocking and async adapters.
//!
//! The typestate markers and the [`Error`] type carry **no methods**, so unlike
//! the `As7343` struct they can be one definition shared by both drivers. (The
//! struct cannot: a single type can't host both the sync and async inherent
//! method impls — a type implementing both `embedded_hal::i2c::I2c` and
//! `embedded_hal_async::i2c::I2c` would get duplicate `set_gain`/etc. definitions,
//! E0592. So `blocking::As7343` and `asynch::As7343` stay distinct types, each
//! re-exporting these markers.)
//!
//! Sharing them also makes the markers driver-agnostic: `Idle`/`Active`/… are one
//! type regardless of which driver (or feature set) you use, so a function generic
//! over sensor state works against either driver.

// ============================================================================
// Typestate markers
// ============================================================================

/// State marker: Before power-on-reset completes or after power removed
pub struct Uninit;

/// State marker: PON=0, ultra-low power (~1µA)
pub struct Sleep;

/// State marker: PON=1, SP_EN=0, oscillator running (~70µA)
pub struct Idle;

/// State marker: PON=1, SP_EN=1, actively measuring (~800µA)
pub struct Active;

// ============================================================================
// Burst-read constants (shared by both drivers via `impl_active`)
// ============================================================================

/// ASTATUS register address (start of the spectral burst read).
pub(crate) const ASTATUS_ADDR: u8 = 0x94;

/// Length of the spectral burst read: ASTATUS (1) + DATA_0..DATA_17 (36) = 37 bytes.
pub(crate) const SPECTRAL_BURST_LEN: usize = 37;

// ============================================================================
// Error type
// ============================================================================

/// AS7343 driver error type, parameterized by the underlying I2C error `E`.
#[derive(Debug)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub enum Error<E> {
    /// I2C bus error
    I2c(E),
    /// Device ID mismatch (expected 0x81)
    InvalidDeviceId(u8),
    /// ADC saturation detected
    Saturation,
    /// Operation timed out.
    ///
    /// Only the async interrupt/timeout paths produce this, so the variant exists
    /// only when those are compiled in.
    #[cfg(all(feature = "embassy-interrupt", feature = "embassy-time"))]
    Timeout,
}

impl<E: core::fmt::Debug> core::fmt::Display for Error<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::I2c(e) => write!(f, "I2C error: {:?}", e),
            Error::InvalidDeviceId(id) => {
                write!(f, "invalid device ID: expected 0x81, got {:#04x}", id)
            }
            Error::Saturation => write!(f, "ADC saturation detected"),
            #[cfg(all(feature = "embassy-interrupt", feature = "embassy-time"))]
            Error::Timeout => write!(f, "operation timed out"),
        }
    }
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}
