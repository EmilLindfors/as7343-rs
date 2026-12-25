//! Async AS7343 driver with typestate pattern
//!
//! This module provides an async driver for the AS7343 spectral sensor that uses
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
//! let sensor = sensor.init().await?;
//!
//! // Configure in Idle state
//! sensor.configure_fifo(&config).await?;
//! sensor.clear_fifo().await?;
//!
//! // Start measurement
//! let mut sensor = sensor.start().await?;
//!
//! // Read data in Active state
//! let n = sensor.drain_fifo(&mut buf).await?;
//!
//! // Stop measurement
//! let sensor = sensor.stop().await?;
//! ```

use crate::core::calibration::Calibration;
use crate::core::data::{ChannelData, RawCounts, SpectralDataRaw, TOTAL_CHANNEL_COUNT};
use crate::core::config::{FlickerConfig, Gain, SmuxMode};
use crate::core::I2C_ADDRESS;
use crate::logging;
use crate::fifo_data_port::{FifoConfig, FDATA_ADDR};
#[cfg(all(feature = "embassy-interrupt", feature = "embassy-time"))]
use crate::fifo_data_port::FifoSample;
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
#[cfg(feature = "embassy-interrupt")]
use crate::threshold::{ThresholdDirection, ThresholdEvent};
use crate::Config;
use core::marker::PhantomData;
use embedded_hal_async::i2c::I2c;

#[cfg(feature = "embassy-time")]
use embassy_time::{with_timeout, Duration};

#[cfg(feature = "embassy-interrupt")]
use embedded_hal_async::digital::Wait;

// Typestate markers and the `Error` type are shared with the blocking driver via
// `crate::driver` (the `As7343` struct can't be — see that module). Re-exported
// here so existing `as7343::asynch::{Idle, Error, …}` paths keep resolving.
pub use crate::driver::{Active, Error, Idle, Sleep, Uninit};
use crate::driver::{ASTATUS_ADDR, SPECTRAL_BURST_LEN};

// ============================================================================
// Driver struct
// ============================================================================

/// Async AS7343 driver, parameterized by hardware state.
///
/// The type parameter `State` tracks the sensor's state at compile time:
/// - `Uninit` - Before initialization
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

// Shared with the blocking driver — see `driver_macros::impl_common`.
impl_common!(async);

// ============================================================================
// Uninit state - constructor and initialization
// ============================================================================

// Shared with the blocking driver — see `driver_macros::impl_uninit`.
impl_uninit!(async);

// ============================================================================
// Idle state - configuration and start measurement
// ============================================================================

// Shared with the blocking driver — see `driver_macros::impl_idle_config`.
impl_idle_config!(async);


// ============================================================================
// Sleep state - ultra-low-power mode
// ============================================================================

// Shared with the blocking driver — see `driver_macros::impl_sleep`.
impl_sleep!(async);

// ============================================================================
// Active state - measurement and data reading
// ============================================================================

// Shared with the blocking driver — see `driver_macros::impl_active`.
impl_active!(async);

// ============================================================================
// Interrupt-based methods (requires embassy-interrupt feature)
// ============================================================================

#[cfg(feature = "embassy-interrupt")]
impl<I, E> As7343<I, Active>
where
    I: I2c<Error = E>,
{
    /// Wait for the sensor's INT pin to assert, then read and clear status.
    ///
    /// This is the most efficient way to wait for measurement completion
    /// as the MCU can sleep while waiting for the interrupt.
    ///
    /// # Arguments
    ///
    /// * `int_pin` - GPIO pin connected to the sensor's INT output
    ///
    /// # Returns
    ///
    /// The STATUS register value indicating which interrupt(s) fired.
    pub async fn wait_for_interrupt(&mut self, int_pin: &mut impl Wait) -> Result<Status, E> {
        // Wait for INT pin to go low (active low)
        int_pin.wait_for_low().await.ok();

        // Read status to determine interrupt source
        let status: Status = self.read_register().await?;
        logging::trace!(
            "INT: asat={} aint={} fint={} sint={}",
            status.asat,
            status.aint,
            status.fint,
            status.sint
        );
        if status.asat {
            logging::log_warn!("saturation interrupt (ASAT)");
        }

        // Clear the interrupt by writing the status back
        self.write_register(&status).await?;

        Ok(status)
    }

    /// Wait for AINT via INT pin, then read spectral data.
    ///
    /// The MCU sleeps until the sensor completes a measurement cycle and
    /// asserts the AINT interrupt. This is the most power-efficient way
    /// to read spectral data.
    ///
    /// Prerequisite: SP_IEN must be enabled via `set_interrupt_enable()`
    /// before calling `start()`.
    pub async fn measure_with_interrupt(
        &mut self,
        int_pin: &mut impl Wait,
    ) -> Result<ChannelData, E> {
        loop {
            let status = self.wait_for_interrupt(int_pin).await?;
            if status.aint {
                let raw = self.read_spectral_data().await?;
                return Ok(raw.to_channel_data());
            }
        }
    }

    /// Wait for a threshold alarm event via INT pin.
    ///
    /// Waits for AINT (spectral threshold interrupt), reads STATUS3 to
    /// determine which threshold was crossed, and reads the full spectral data.
    ///
    /// Prerequisite: Call `configure_threshold()` before `start()`.
    pub async fn wait_for_threshold_event(
        &mut self,
        int_pin: &mut impl Wait,
    ) -> Result<ThresholdEvent, E> {
        loop {
            let status = self.wait_for_interrupt(int_pin).await?;
            if status.aint {
                // Read STATUS3 to determine threshold direction
                let status3: Status3 = self.read_register().await?;
                let direction = match (status3.int_sp_h, status3.int_sp_l) {
                    (true, true) => ThresholdDirection::Both,
                    (true, false) => ThresholdDirection::AboveHigh,
                    (false, true) => ThresholdDirection::BelowLow,
                    // Spurious AINT without threshold flags — re-read
                    (false, false) => continue,
                };

                logging::info!("threshold event: {:?}", direction);
                let raw = self.read_spectral_data().await?;
                return Ok(ThresholdEvent {
                    direction,
                    data: raw.to_channel_data(),
                });
            }
        }
    }

    /// Wait for a flicker detection result via the INT pin.
    ///
    /// Waits for SINT (system interrupt) with SINT_FD set, then reads
    /// FD_STATUS to determine the detected flicker frequency.
    ///
    /// Prerequisite: Call `configure_flicker_with_interrupt()` in Idle
    /// state to enable SIEN_FD and SIEN before `start()`.
    pub async fn detect_flicker_with_interrupt(
        &mut self,
        int_pin: &mut impl Wait,
    ) -> Result<FdStatus, E> {
        loop {
            let status = self.wait_for_interrupt(int_pin).await?;
            if status.sint {
                let fd: FdStatus = self.read_register().await?;
                if fd.fd_measurement_valid {
                    if fd.fd_saturation_detected {
                        logging::log_warn!("flicker detection saturated — result may be invalid");
                    }
                    if let Some(_hz) = fd.detected_frequency() {
                        logging::info!("flicker detected (INT): {}Hz", _hz);
                    } else {
                        logging::debug!("no flicker detected (INT)");
                    }
                    // Clear the FD status flags
                    self.write_register(&fd).await?;
                    return Ok(fd);
                }
            }
        }
    }
}

// ============================================================================
// Timeout-protected methods (requires embassy-time feature)
// ============================================================================

#[cfg(all(feature = "embassy-interrupt", feature = "embassy-time"))]
impl<I, E> As7343<I, Active>
where
    I: I2c<Error = E>,
{
    /// Wait for AINT via INT pin with timeout protection.
    ///
    /// Same as `measure_with_interrupt` but returns `Error::Timeout`
    /// if no measurement completes within the specified duration.
    pub async fn measure_with_timeout(
        &mut self,
        int_pin: &mut impl Wait,
        timeout: Duration,
    ) -> Result<ChannelData, Error<E>> {
        match with_timeout(timeout, self.measure_with_interrupt(int_pin)).await {
            Ok(result) => result.map_err(Error::I2c),
            Err(_) => {
                logging::log_warn!("measurement timed out");
                Err(Error::Timeout)
            }
        }
    }

    /// Wait for FIFO threshold interrupt with timeout, then drain everything.
    ///
    /// The MCU sleeps until the sensor fires FINT (FIFO level exceeded threshold)
    /// or the timeout expires. Then one burst read drains all available data.
    ///
    /// Parse the result with `config.parse(&buf[..n])`.
    ///
    /// # Arguments
    ///
    /// * `int_pin` - GPIO pin connected to the sensor's INT output
    /// * `buf` - Buffer to store FIFO data
    /// * `timeout` - Maximum time to wait for interrupt
    pub async fn wait_and_drain_fifo(
        &mut self,
        int_pin: &mut impl Wait,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error<E>> {
        with_timeout(timeout, async {
            loop {
                let status = self.wait_for_interrupt(int_pin).await?;
                if status.fint {
                    return self.drain_fifo(buf).await.map_err(Error::from);
                }
            }
        })
        .await
        .map_err(|_| Error::Timeout)?
    }

    /// Continuous FIFO streaming with a callback per sample.
    ///
    /// Runs indefinitely, draining the FIFO each time FINT fires
    /// and calling `handler` for each parsed sample. This is the
    /// most efficient way to continuously acquire spectral data.
    ///
    /// # Arguments
    ///
    /// * `int_pin` - GPIO pin connected to the sensor's INT output
    /// * `config` - FIFO configuration (same as passed to `configure_fifo`)
    /// * `handler` - Callback invoked for each complete sample
    ///
    /// # Returns
    ///
    /// Never returns under normal operation (infinite loop). Returns an
    /// error only if an I2C failure occurs.
    pub async fn stream_fifo<F>(
        &mut self,
        int_pin: &mut impl Wait,
        config: &FifoConfig,
        mut handler: F,
    ) -> Result<core::convert::Infallible, E>
    where
        F: FnMut(FifoSample),
    {
        let mut buf = [0u8; 256];
        loop {
            let status = self.wait_for_interrupt(int_pin).await?;
            if status.fint {
                // Check for FIFO overflow before draining
                self.check_errors().await?;
                let n = self.drain_fifo(&mut buf).await?;
                for sample in config.parse(&buf[..n]) {
                    handler(sample);
                }
            }
        }
    }

    /// Continuous threshold monitoring with a callback.
    ///
    /// Waits for threshold events via AINT interrupt and calls the handler
    /// for each event. If the handler returns `false`, monitoring stops.
    ///
    /// If Sleep After Interrupt (SAI) was configured, this method
    /// automatically wakes the sensor by clearing SAI before each
    /// subsequent wait.
    ///
    /// Prerequisite: Call `configure_threshold()` before `start()`.
    pub async fn monitor_threshold<F>(
        &mut self,
        int_pin: &mut impl Wait,
        mut handler: F,
    ) -> Result<(), Error<E>>
    where
        F: FnMut(ThresholdEvent) -> bool,
    {
        loop {
            let event = self.wait_for_threshold_event(int_pin).await?;
            let continue_monitoring = handler(event);
            if !continue_monitoring {
                return Ok(());
            }
            // Clear SAI if the sensor entered sleep mode
            self.write_register(&Control::clear_sleep_after_interrupt())
                .await?;
        }
    }

    /// Continuous measurement stream via AINT interrupt.
    ///
    /// Waits for each spectral measurement to complete, reads the data
    /// registers, and calls the handler. Unlike `stream_fifo`, this reads
    /// from the data registers directly (not the FIFO).
    ///
    /// Prerequisite: SP_IEN must be enabled via `set_interrupt_enable()`
    /// before calling `start()`.
    ///
    /// # Returns
    ///
    /// Never returns under normal operation (infinite loop). Returns an
    /// error only if an I2C failure occurs.
    pub async fn stream_measurements<F>(
        &mut self,
        int_pin: &mut impl Wait,
        mut handler: F,
    ) -> Result<core::convert::Infallible, E>
    where
        F: FnMut(ChannelData),
    {
        loop {
            let data = self.measure_with_interrupt(int_pin).await?;
            handler(data);
        }
    }
}
