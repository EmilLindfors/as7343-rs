//! Internal logging macros gated behind the `defmt-03` feature.
//!
//! When `defmt-03` is enabled these expand to `defmt::trace!` / `defmt::info!` etc.
//! When disabled they compile to nothing — zero cost.
//!
//! The warn-level macro is named `log_warn` to avoid conflict with the
//! built-in `#[warn(...)]` attribute.

/// Trace-level log (very verbose: bank switches, register I/O).
#[cfg(feature = "defmt-03")]
macro_rules! trace {
    ($($arg:tt)*) => { defmt::trace!($($arg)*) };
}

#[cfg(not(feature = "defmt-03"))]
macro_rules! trace {
    ($($arg:tt)*) => { () };
}

/// Debug-level log (per-measurement details).
#[cfg(feature = "defmt-03")]
macro_rules! debug {
    ($($arg:tt)*) => { defmt::debug!($($arg)*) };
}

#[cfg(not(feature = "defmt-03"))]
macro_rules! debug {
    ($($arg:tt)*) => { () };
}

/// Info-level log (state transitions, configuration).
#[cfg(feature = "defmt-03")]
macro_rules! info {
    ($($arg:tt)*) => { defmt::info!($($arg)*) };
}

#[cfg(not(feature = "defmt-03"))]
macro_rules! info {
    ($($arg:tt)*) => { () };
}

/// Warn-level log (saturation, FIFO overflow, timing errors).
///
/// Named `log_warn` to avoid conflict with the `#[warn]` built-in attribute.
#[cfg(feature = "defmt-03")]
macro_rules! log_warn {
    ($($arg:tt)*) => { defmt::warn!($($arg)*) };
}

#[cfg(not(feature = "defmt-03"))]
macro_rules! log_warn {
    ($($arg:tt)*) => { () };
}

/// Error-level log (device ID mismatch, unrecoverable).
#[cfg(feature = "defmt-03")]
macro_rules! log_error {
    ($($arg:tt)*) => { defmt::error!($($arg)*) };
}

#[cfg(not(feature = "defmt-03"))]
macro_rules! log_error {
    ($($arg:tt)*) => { () };
}

pub(crate) use {debug, info, log_error, log_warn, trace};
