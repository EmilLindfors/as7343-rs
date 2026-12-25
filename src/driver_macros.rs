//! Shared method bodies for the blocking and async drivers.
//!
//! `blocking` and `asynch` are the same driver twice: identical typestate,
//! identical register sequences. The async one only differs by marking methods
//! `async` and `.await`-ing each I2C call. Rather than maintain two verbatim
//! copies (and fix every bug twice), the shared method bodies live here once and
//! are emitted into both drivers via these macros.
//!
//! Each macro is invoked once per driver with the driver's flavor:
//! - `impl_idle_config!(sync)`  — blocking driver: no `async`, no `.await`.
//! - `impl_idle_config!(async)` — async driver: `async fn` + `.await` per call.
//!
//! Internally the flavor expands to two bracket-delimited token groups
//! (`[$($a:tt)*]` = the asyncness, `[$($w:tt)*]` = the await tokens) forwarded to
//! an `@impl` rule. The brackets bound each repetition so there's no parsing
//! ambiguity (`.await` is two token-trees, and a bare `;` separator would itself
//! be a `tt`).
//!
//! A macro emits a **whole `impl` block** (not loose methods) so the `I`/`E`
//! generics are introduced and used within one expansion — `macro_rules`
//! resolves type/method paths (`As7343`, `Led`, `Cfg1`, `logging::*`) at the
//! call site, so each driver's own `use … I2c` (sync vs async) binds the
//! `I: I2c<Error = E>` bound correctly.

/// Common methods available in every state (`impl<I, E, S> As7343<I, S>`).
///
/// The pure helpers (`release`/`config`/`address`/`transition`) carry no
/// `$($a)*`/`$($w)*` and stay plain `fn`; only the I2C methods are async.
macro_rules! impl_common {
    (sync)  => { impl_common!(@impl [] []); };
    (async) => { impl_common!(@impl [async] [.await]); };

    (@impl [$($a:tt)*] [$($w:tt)*]) => {
        impl<I, E, S> As7343<I, S>
        where
            I: I2c<Error = E>,
        {
            /// Release the I2C bus, discarding driver state.
            ///
            /// Use this when you need to share the I2C bus with other devices.
            pub fn release(self) -> I {
                self.i2c
            }

            /// Current sensor configuration.
            pub fn config(&self) -> &Config {
                &self.config
            }

            /// I2C device address (typically 0x39).
            pub fn address(&self) -> u8 {
                self.address
            }

            /// Zero-cost state transition helper.
            ///
            /// Private — only our own methods should call this after confirming
            /// the I2C operation succeeded.
            fn transition<NewState>(self) -> As7343<I, NewState> {
                As7343 {
                    i2c: self.i2c,
                    config: self.config,
                    address: self.address,
                    current_bank: self.current_bank,
                    _state: PhantomData,
                }
            }

            /// Ensure we're in the correct register bank.
            $($a)* fn ensure_bank(&mut self, target: RegBank) -> Result<(), E> {
                if self.current_bank != target {
                    logging::trace!("bank switch -> {}", target.to_byte());
                    self.i2c
                        .write(
                            self.address,
                            &[Register::Cfg0.addr(), target.to_byte()],
                        )
                        $($w)* ?;
                    self.current_bank = target;
                }
                Ok(())
            }

            /// Write any register. Bank switching is handled automatically.
            pub $($a)* fn write_register<R: WritableRegister>(&mut self, reg: &R) -> Result<(), E> {
                self.ensure_bank(R::ADDRESS.bank()) $($w)* ?;

                let addr = self.address;
                let reg_addr = R::ADDRESS.addr();
                let mut val = [0u8; 2];
                reg.encode(&mut val);

                match R::WIDTH {
                    Width::Byte => self.i2c.write(addr, &[reg_addr, val[0]]) $($w)*,
                    Width::Word => {
                        // Burst write: low byte first (triggers latch), high byte immediately after.
                        self.i2c.write(addr, &[reg_addr, val[0], val[1]]) $($w)*
                    }
                }
            }

            /// Read any register. Bank switching is handled automatically.
            pub $($a)* fn read_register<R: ReadableRegister>(&mut self) -> Result<R, E> {
                self.ensure_bank(R::ADDRESS.bank()) $($w)* ?;

                let addr = self.address;
                let reg_addr = R::ADDRESS.addr();
                let len = R::WIDTH.byte_len();
                let mut buf = [0u8; 2];

                self.i2c
                    .write_read(addr, &[reg_addr], &mut buf[..len])
                    $($w)* ?;

                // Invariant: `buf[..len]` is exactly `R::WIDTH` bytes, the slice
                // `R::decode` requires, so decode is infallible here. A failure would be
                // a register-table bug (wrong WIDTH), not a runtime/I2C condition.
                Ok(R::decode(&buf[..len]).expect("register decode failed"))
            }

            /// Read the STATUS register.
            pub $($a)* fn read_status(&mut self) -> Result<Status, E> {
                self.read_register() $($w)*
            }

            /// Perform a software reset and return to uninitialized state.
            ///
            /// This resets all registers to power-on defaults. The caller must wait
            /// at least 300 µs before accessing the sensor, then call `init()` again.
            ///
            /// Available from any state.
            pub $($a)* fn software_reset(mut self) -> Result<As7343<I, Uninit>, Error<E>> {
                self.write_register(&Control::software_reset()) $($w)* ?;
                Ok(self.transition())
            }
        }
    };
}

/// `Uninit`-state constructors and `init`. The constructors are pure (no
/// `$($a)*`); only `init` performs I2C.
macro_rules! impl_uninit {
    (sync)  => { impl_uninit!(@impl [] []); };
    (async) => { impl_uninit!(@impl [async] [.await]); };

    (@impl [$($a:tt)*] [$($w:tt)*]) => {
        impl<I, E> As7343<I, Uninit>
        where
            I: I2c<Error = E>,
        {
            /// Create a new driver instance in uninitialized state.
            ///
            /// Call `init()` to verify the device ID and transition to `Idle` state.
            pub fn new(i2c: I) -> Self {
                Self {
                    i2c,
                    config: Config::default(),
                    address: I2C_ADDRESS,
                    current_bank: RegBank::Bank0,
                    _state: PhantomData,
                }
            }

            /// Create a new driver with a custom I2C address.
            ///
            /// The default address is 0x39. Use this if your AS7343 is configured
            /// with a different address.
            pub fn with_address(i2c: I, address: u8) -> Self {
                Self {
                    i2c,
                    config: Config::default(),
                    address,
                    current_bank: RegBank::Bank0,
                    _state: PhantomData,
                }
            }

            /// Create a new driver with a custom configuration.
            ///
            /// The provided config will be applied during `init()`. Use this to
            /// change the default gain, timing, or SMUX mode before initialization.
            ///
            /// # Example
            ///
            /// ```ignore
            /// let config = Config {
            ///     gain: Gain::X64,
            ///     atime: 9,
            ///     astep: 999,
            ///     ..Config::default()
            /// };
            /// let sensor = As7343::with_config(i2c, config);
            /// // ...then `init()` (blocking) or `init().await` (async).
            /// ```
            pub fn with_config(i2c: I, config: Config) -> Self {
                Self {
                    i2c,
                    config,
                    address: I2C_ADDRESS,
                    current_bank: RegBank::Bank0,
                    _state: PhantomData,
                }
            }

            /// Initialize the sensor and verify device ID.
            ///
            /// This reads the device ID register to verify communication,
            /// enables the power oscillator (PON=1), and applies default configuration
            /// including gain (CFG1) and SMUX mode (CFG20).
            ///
            /// # Power-on timing
            ///
            /// After a power-on-reset or software reset, the sensor requires ~300 µs
            /// before it will respond on I2C. This method does **not** insert any
            /// delay — if you are calling `init()` immediately after applying power
            /// or performing a software reset, add at least a 300 µs delay beforehand.
            ///
            /// # Errors
            ///
            /// Returns `Error::InvalidDeviceId` if the device ID is not 0x81.
            pub $($a)* fn init(mut self) -> Result<As7343<I, Idle>, Error<E>> {
                // Read device ID (bank 1) - bank switching is automatic
                let id: DeviceId = self.read_register() $($w)* ?;
                if !id.is_valid() {
                    logging::log_error!("device ID mismatch: expected 0x81, got {:#04x}", id.0);
                    return Err(Error::InvalidDeviceId(id.0));
                }

                // Enable power (PON=1) to enter Idle state
                self.write_register(&Enable {
                    pon: true,
                    ..Default::default()
                })
                $($w)* ?;

                let config = self.config.clone();

                // Apply default timing configuration
                self.write_register(&Atime(config.atime)) $($w)* ?;
                self.write_register(&Astep(config.astep)) $($w)* ?;

                // Apply default gain
                self.write_register(&Cfg1::new(config.gain as u8)) $($w)* ?;

                // Apply default SMUX mode
                self.write_register(&Cfg20::with_auto_smux(config.smux_mode as u8)) $($w)* ?;

                logging::info!(
                    "AS7343 init ok — gain={} atime={} astep={} smux={}ch",
                    config.gain as u8,
                    config.atime,
                    config.astep,
                    config.smux_mode.cycles() * 6
                );

                Ok(self.transition())
            }
        }
    };
}

/// The whole `Idle`-state surface: configuration setters, flicker/FIFO/threshold
/// setup, and the `start`/`measure_once`/`sleep` transitions. `set_flicker_enabled`
/// is pure (no `$($a)*`); `apply_config` is `wire`-gated but lives here so both
/// drivers get it (it only composes setters that exist in both).
macro_rules! impl_idle_config {
    (sync)  => { impl_idle_config!(@impl [] []); };
    (async) => { impl_idle_config!(@impl [async] [.await]); };

    (@impl [$($a:tt)*] [$($w:tt)*]) => {
        impl<I, E> As7343<I, Idle>
        where
            I: I2c<Error = E>,
        {
            /// Configure the LED drive current.
            pub $($a)* fn set_led(&mut self, led: Led) -> Result<(), E> {
                self.write_register(&led) $($w)*
            }

            /// Configure interrupt enables.
            pub $($a)* fn set_interrupt_enable(&mut self, enable: InterruptEnable) -> Result<(), E> {
                self.write_register(&enable) $($w)*
            }

            /// Set the spectral engine gain.
            ///
            /// Writes CFG1 register and updates the internal Config state.
            pub $($a)* fn set_gain(&mut self, gain: Gain) -> Result<(), E> {
                logging::debug!("set gain={}", gain as u8);
                self.write_register(&Cfg1::new(gain as u8)) $($w)* ?;
                self.config.gain = gain;
                Ok(())
            }

            /// Set the auto-SMUX channel readout mode.
            ///
            /// Controls how many spectral channels are read per measurement:
            /// - `Channels6` — 1 cycle, 6 channels
            /// - `Channels12` — 2 cycles, 12 channels
            /// - `Channels18` — 3 cycles, all 18 channels
            ///
            /// Note: `ChannelData::from_raw()` assumes 18-channel mode.
            /// In 6ch/12ch mode, unused channels will contain stale data.
            pub $($a)* fn set_smux_mode(&mut self, mode: SmuxMode) -> Result<(), E> {
                self.write_register(&Cfg20::with_auto_smux(mode as u8)) $($w)* ?;
                self.config.smux_mode = mode;
                Ok(())
            }

            /// Set integration timing parameters.
            ///
            /// Integration time = (atime + 1) × (astep + 1) × 2.78µs
            pub $($a)* fn set_timing(&mut self, atime: u8, astep: u16) -> Result<(), E> {
                logging::debug!("set timing atime={} astep={}", atime, astep);
                self.write_register(&Atime(atime)) $($w)* ?;
                self.write_register(&Astep(astep)) $($w)* ?;
                self.config.atime = atime;
                self.config.astep = astep;
                Ok(())
            }

            /// Set the wait time between measurements.
            ///
            /// Wait time = (wtime + 1) × 2.78ms. Set `enabled` to activate.
            pub $($a)* fn set_wait_time(&mut self, wtime: u8, enabled: bool) -> Result<(), E> {
                self.write_register(&Wtime(wtime)) $($w)* ?;
                self.config.wtime = wtime;
                self.config.wait_enabled = enabled;
                Ok(())
            }

            /// Enable or disable Sleep After Interrupt (SAI).
            ///
            /// When enabled, the sensor enters sleep mode after generating an interrupt.
            /// Use `Control::clear_sleep_after_interrupt()` to wake it.
            pub $($a)* fn set_sleep_after_interrupt(&mut self, enabled: bool) -> Result<(), E> {
                self.write_register(&Cfg3 { sai: enabled }) $($w)*
            }

            /// Configure the auto-zero frequency.
            ///
            /// - 0: Auto-zero before every measurement cycle (default)
            /// - N>0: Auto-zero every Nth cycle (reduces power, slightly less accurate)
            pub $($a)* fn set_auto_zero(&mut self, nth_iteration: u8) -> Result<(), E> {
                self.write_register(&AzConfig::new(nth_iteration)) $($w)*
            }

            /// Configure the GPIO pin.
            ///
            /// The AS7343 has a single GPIO pin that can be configured as input or output.
            /// Use `Gpio::output(state, invert)` or `Gpio::input()` to create a configuration.
            pub $($a)* fn configure_gpio(&mut self, gpio: &Gpio) -> Result<(), E> {
                self.write_register(gpio) $($w)*
            }

            /// Read the current GPIO register state.
            ///
            /// In input mode, the `input` field reflects the current pin level.
            pub $($a)* fn read_gpio(&mut self) -> Result<Gpio, E> {
                self.read_register() $($w)*
            }

            /// Set the AGC (automatic gain control) maximum gain ceiling.
            ///
            /// Limits how high the auto-gain controller can increase gain for both
            /// the spectral engine and flicker detection.
            ///
            /// Both values use the same encoding as [`Gain`] (0=0.5x to 12=2048x).
            pub $($a)* fn set_agc_gain_max(&mut self, spectral: Gain, flicker: Gain) -> Result<(), E> {
                self.write_register(&AgcGainMax {
                    agc_again_max: spectral as u8,
                    agc_fd_gain_max: flicker as u8,
                }) $($w)*
            }

            /// Configure flicker detection timing and gain.
            ///
            /// Writes FD_TIME_1, FD_TIME_2 (with FD_GAIN), and CFG10 (FD_PERS).
            /// Also updates the internal `Config.flicker_config`.
            ///
            /// Call this before `start()`. To actually enable flicker detection,
            /// also call `set_flicker_enabled(true)`.
            pub $($a)* fn configure_flicker(&mut self, config: &FlickerConfig) -> Result<(), E> {
                logging::info!(
                    "configure flicker: gain={} fd_time={} pers={}",
                    config.gain as u8,
                    config.fd_time,
                    config.persistence
                );

                // Write FD_TIME low byte (bits 7:0)
                self.write_register(&FdTime1(config.fd_time as u8)) $($w)* ?;

                // Write FD_TIME high bits (10:8) + FD_GAIN into FD_TIME_2
                self.write_register(&FdTime2 {
                    fd_gain: config.gain as u8,
                    fd_time_high: (config.fd_time >> 8) as u8,
                }) $($w)* ?;

                // Write persistence
                self.write_register(&Cfg10 {
                    fd_pers: config.persistence,
                }) $($w)* ?;

                self.config.flicker_config = *config;
                Ok(())
            }

            /// Configure flicker detection with interrupt routing.
            ///
            /// Same as `configure_flicker`, but also enables SIEN_FD in CFG9
            /// and SIEN in INTENAB so that flicker status changes assert the
            /// INT pin.
            pub $($a)* fn configure_flicker_with_interrupt(
                &mut self,
                config: &FlickerConfig,
            ) -> Result<(), E> {
                self.configure_flicker(config) $($w)* ?;

                // Route FD status changes to SINT
                self.write_register(&Cfg9 {
                    sien_fd: true,
                    sien_smux: false,
                }) $($w)* ?;

                // Enable system interrupt on INT pin
                self.write_register(&InterruptEnable {
                    sien: true,
                    ..Default::default()
                }) $($w)* ?;

                Ok(())
            }

            /// Enable or disable flicker detection.
            ///
            /// Takes effect on the next `start()` call. The FDEN bit in the
            /// ENABLE register is set based on this flag.
            pub fn set_flicker_enabled(&mut self, enabled: bool) {
                self.config.flicker_enabled = enabled;
            }

            /// Configure the FIFO subsystem.
            ///
            /// Writes FIFO_MAP (0xFC), FIFO_CFG0 (0xDF), and CFG8 (threshold).
            /// Call this before starting measurement — the sensor reads these
            /// registers each time it completes a measurement cycle.
            pub $($a)* fn configure_fifo(&mut self, config: &FifoConfig) -> Result<(), E> {
                self.write_register(&config.map) $($w)* ?;
                self.write_register(&config.flicker) $($w)* ?;
                self.write_register(&FifoThreshold::new(config.threshold)) $($w)*
            }

            /// Clear the FIFO buffer.
            ///
            /// Always do this after configuring and before `start()` — otherwise
            /// the FIFO may contain stale data from a previous configuration
            /// with a different channel layout, which would misalign the parser.
            pub $($a)* fn clear_fifo(&mut self) -> Result<(), E> {
                self.write_register(&Control::fifo_clear()) $($w)*
            }

            /// Configure the hardware threshold alarm system.
            ///
            /// Writes the threshold channel (CFG12), low/high thresholds (SP_TH_L/H),
            /// persistence filter (PERS), sleep-after-interrupt (CFG3), and enables
            /// the spectral interrupt (SP_IEN in INTENAB).
            ///
            /// After calling this, `start()` the sensor and poll for threshold events.
            pub $($a)* fn configure_threshold(&mut self, config: &ThresholdConfig) -> Result<(), E> {
                logging::info!(
                    "configure threshold: ch={} low={} high={} pers={} sai={}",
                    config.channel.raw(),
                    config.low_threshold,
                    config.high_threshold,
                    config.persistence,
                    config.sleep_after_interrupt
                );
                // Set threshold channel in CFG12 (bank 1)
                self.write_register(&Cfg12 {
                    threshold_channel: config.channel.raw(),
                }) $($w)* ?;

                // Set threshold values
                self.write_register(&SpThresholdLow::new(config.low_threshold)) $($w)* ?;
                self.write_register(&SpThresholdHigh::new(config.high_threshold)) $($w)* ?;

                // Set persistence filter
                self.write_register(&Pers::new(config.persistence)) $($w)* ?;

                // Set sleep-after-interrupt
                self.write_register(&Cfg3 {
                    sai: config.sleep_after_interrupt,
                }) $($w)* ?;

                // Enable spectral interrupt
                self.write_register(&InterruptEnable {
                    sp_ien: true,
                    ..Default::default()
                }) $($w)* ?;

                Ok(())
            }

            /// Start spectral measurement, transitioning to Active state.
            ///
            /// After calling this, the sensor begins acquiring data according to
            /// the configured timing (ATIME, ASTEP, WTIME) and SMUX settings.
            /// The ENABLE register is built from the current Config state,
            /// respecting `wait_enabled` and `flicker_enabled` settings.
            pub $($a)* fn start(mut self) -> Result<As7343<I, Active>, E> {
                let config = self.config.clone();
                logging::info!(
                    "start measurement — wait={} flicker={}",
                    config.wait_enabled,
                    config.flicker_enabled
                );
                self.write_register(&Enable {
                    pon: true,
                    sp_en: true,
                    wen: config.wait_enabled,
                    fden: config.flicker_enabled,
                    ..Default::default()
                }) $($w)* ?;

                Ok(self.transition())
            }

            /// One-shot measurement: start, poll for data, read, stop.
            ///
            /// Convenience method for taking a single spectral measurement.
            /// Returns the channel data and the driver back in Idle state.
            ///
            /// Note: This polls STATUS2.AVALID in a loop. For power-efficient
            /// measurement, use interrupt-driven methods instead.
            pub $($a)* fn measure_once(self) -> Result<(ChannelData, As7343<I, Idle>), Error<E>> {
                let mut active = self.start() $($w)* ?;
                let data = active.poll_measurement() $($w)* ?;
                let idle = active.stop() $($w)* ?;
                Ok((data, idle))
            }

            /// Apply a full [`SensorConfig`](crate::wire::SensorConfig) to the sensor.
            ///
            /// Writes spectral gain (with a matching AGC ceiling), integration
            /// timing, LED drive, SMUX mode, and wait time in one call. The
            /// `board_led` field is ignored — it is a host GPIO, not a sensor
            /// register.
            ///
            /// Call this in `Idle` state (i.e. after `stop()` if the sensor is
            /// running). Fields whose raw value is out of range (gain, SMUX mode)
            /// are skipped rather than rejected.
            ///
            /// Returns [`Error<E>`] to match the rest of the high-level surface
            /// (`measure_once`, `calibrate_*`); the bare-`E` register setters it
            /// composes convert in via `?`.
            #[cfg(feature = "wire")]
            #[cfg_attr(docsrs, doc(cfg(feature = "wire")))]
            pub $($a)* fn apply_config(&mut self, cfg: &crate::wire::SensorConfig) -> Result<(), Error<E>> {
                if let Some(gain) = cfg.gain() {
                    self.set_gain(gain) $($w)* ?;
                    self.set_agc_gain_max(Gain::X512, gain) $($w)* ?;
                }
                self.set_timing(cfg.atime, cfg.astep()) $($w)* ?;
                self.set_led(cfg.led()) $($w)* ?;
                if let Some(mode) = cfg.smux() {
                    self.set_smux_mode(mode) $($w)* ?;
                }
                self.set_wait_time(cfg.wtime, cfg.wait_enabled()) $($w)* ?;
                Ok(())
            }

            /// Enter ultra-low-power sleep mode (PON=0, ~1 µA).
            ///
            /// Clears the PON bit in the ENABLE register. All register contents
            /// are preserved, but the oscillator stops and the sensor cannot
            /// measure. Call `wake()` on the returned handle to resume.
            ///
            /// Use this between infrequent measurements to minimize battery drain.
            pub $($a)* fn sleep(mut self) -> Result<As7343<I, Sleep>, E> {
                logging::info!("entering sleep (PON=0)");
                self.write_register(&Enable::default()) $($w)* ?;
                Ok(self.transition())
            }
        }
    };
}

/// `Sleep`-state `wake` transition shared by both drivers.
macro_rules! impl_sleep {
    (sync)  => { impl_sleep!(@impl [] []); };
    (async) => { impl_sleep!(@impl [async] [.await]); };

    (@impl [$($a:tt)*] [$($w:tt)*]) => {
        impl<I, E> As7343<I, Sleep>
        where
            I: I2c<Error = E>,
        {
            /// Wake from sleep mode, transitioning back to Idle (PON=1, ~70 µA).
            ///
            /// Re-enables the power oscillator. Configuration registers are
            /// preserved across sleep/wake cycles so no reconfiguration is needed.
            ///
            /// # Power-on timing
            ///
            /// After PON=1, the sensor requires ~300 µs before it can start
            /// measurement. This method does **not** insert any delay — if you
            /// call `start()` immediately after `wake()`, add at least a 300 µs
            /// delay in between.
            pub $($a)* fn wake(mut self) -> Result<As7343<I, Idle>, E> {
                logging::info!("waking from sleep (PON=1)");
                self.write_register(&Enable {
                    pon: true,
                    ..Default::default()
                }) $($w)* ?;
                Ok(self.transition())
            }
        }
    };
}

/// `Active`-state measurement and data-reading methods shared by both drivers.
///
/// `build_calibration` is pure (no `$($a)*`). `read_spectral_data` references the
/// `ASTATUS_ADDR` / `SPECTRAL_BURST_LEN` consts shared from `crate::driver` (both
/// drivers `use` them, resolved at the call site). The async-only embassy
/// interrupt/timeout/streaming methods stay hand-written in `asynch.rs`.
macro_rules! impl_active {
    (sync)  => { impl_active!(@impl [] []); };
    (async) => { impl_active!(@impl [async] [.await]); };

    (@impl [$($a:tt)*] [$($w:tt)*]) => {
        impl<I, E> As7343<I, Active>
        where
            I: I2c<Error = E>,
        {
            /// Stop spectral measurement, transitioning back to Idle state.
            pub $($a)* fn stop(mut self) -> Result<As7343<I, Idle>, E> {
                logging::info!("stop measurement");
                self.write_register(&Enable {
                    pon: true,
                    sp_en: false,
                    ..Default::default()
                }) $($w)* ?;

                Ok(self.transition())
            }

            /// Burst-read ASTATUS (0x94) through DATA_17_H (0xB8) — 37 bytes.
            ///
            /// Returns a zero-copy `SpectralDataRaw` overlay on the register data.
            /// Reading ASTATUS first latches all 36 data bytes per the datasheet.
            pub $($a)* fn read_spectral_data(&mut self) -> Result<SpectralDataRaw, E> {
                self.ensure_bank(RegBank::Bank0) $($w)* ?;

                let mut buf = [0u8; SPECTRAL_BURST_LEN];
                self.i2c
                    .write_read(self.address, &[ASTATUS_ADDR], &mut buf)
                    $($w)* ?;

                let raw: SpectralDataRaw = *zerocopy::transmute_ref!(&buf);
                let status = raw.status();
                if status.saturated {
                    logging::log_warn!("ADC saturation detected (gain={})", status.gain as u8);
                }
                logging::trace!("spectral read: gain={} sat={}", status.gain as u8, status.saturated);
                Ok(raw)
            }

            /// Read the current hardware gain from CFG1.
            ///
            /// This reads the actual register on the sensor, which may differ from
            /// `config().gain` if the write failed or AGC adjusted it.
            /// For the gain used in the most recent measurement, prefer
            /// `SpectralDataRaw::status().gain` which is latched per-reading.
            pub $($a)* fn read_current_gain(&mut self) -> Result<Gain, E> {
                let cfg1: Cfg1 = self.read_register() $($w)* ?;
                Ok(Gain::from_raw(cfg1.again).unwrap_or(Gain::X256))
            }

            /// Read the full STATUS2 register (saturation and data validity).
            ///
            /// Includes `avalid`, `asat_digital`, `asat_analog`, `fdsat_analog`,
            /// `fdsat_digital`. Use `data_available()` if you only need AVALID.
            pub $($a)* fn read_status2(&mut self) -> Result<Status2, E> {
                self.read_register() $($w)*
            }

            /// Read STATUS3 (threshold interrupt direction).
            ///
            /// Shows which threshold boundary was crossed: `int_sp_h` (above high)
            /// and/or `int_sp_l` (below low). Useful after AINT fires.
            pub $($a)* fn read_status3(&mut self) -> Result<Status3, E> {
                self.read_register() $($w)*
            }

            /// Check if measurement data is ready (STATUS2.AVALID).
            pub $($a)* fn data_available(&mut self) -> Result<bool, E> {
                let status2: Status2 = self.read_register() $($w)* ?;
                Ok(status2.avalid)
            }

            /// Poll STATUS2.AVALID then read spectral data.
            ///
            /// Spins in a loop checking for data readiness, then burst-reads
            /// the spectral data registers and converts to `ChannelData`.
            ///
            /// For power-efficient waiting, use interrupt-driven methods instead.
            pub $($a)* fn poll_measurement(&mut self) -> Result<ChannelData, Error<E>> {
                loop {
                    if self.data_available() $($w)* ? {
                        let raw = self.read_spectral_data() $($w)* ?;
                        return Ok(raw.to_channel_data());
                    }
                }
            }

            /// Capture a dark reference: average `samples` measurements with the sensor
            /// covered (no light). Use the result as the dark input to
            /// [`build_calibration`](Self::build_calibration).
            ///
            /// `samples` is clamped to a minimum of 1.
            pub $($a)* fn calibrate_dark(&mut self, samples: u16) -> Result<ChannelData, Error<E>> {
                self.average_samples(samples) $($w)*
            }

            /// Capture a white reference: average `samples` measurements with the sensor
            /// exposed to a known white illuminant (D65 recommended). Use the result as
            /// the white input to [`build_calibration`](Self::build_calibration).
            ///
            /// `samples` is clamped to a minimum of 1.
            pub $($a)* fn calibrate_white(&mut self, samples: u16) -> Result<ChannelData, Error<E>> {
                self.average_samples(samples) $($w)*
            }

            /// Average `samples` consecutive measurements per channel.
            ///
            /// Accumulates in `u32` to avoid `u16` overflow; gain/saturation are taken
            /// from the last sample. `samples` is clamped to a minimum of 1.
            $($a)* fn average_samples(&mut self, samples: u16) -> Result<ChannelData, Error<E>> {
                let n = samples.max(1);
                let mut acc = [0u32; TOTAL_CHANNEL_COUNT];
                let mut gain = Gain::default();
                let mut saturated = false;

                for _ in 0..n {
                    let data = self.poll_measurement() $($w)* ?;
                    for (slot, count) in acc.iter_mut().zip(data.as_array()) {
                        *slot += count.value() as u32;
                    }
                    gain = data.gain;
                    saturated = data.saturated;
                }

                let mut avg = [RawCounts::ZERO; TOTAL_CHANNEL_COUNT];
                for (out, sum) in avg.iter_mut().zip(acc) {
                    *out = RawCounts::new((sum / n as u32) as u16);
                }
                Ok(ChannelData::from_array(avg, gain, saturated))
            }

            /// Assemble a [`Calibration`] from captured dark and white references.
            ///
            /// Pure (no I2C): pairs the captures with the current ATIME/ASTEP from
            /// [`config`](Self::config) so the calibration records the timing it was
            /// taken at. Gain provenance comes from the white capture.
            pub fn build_calibration(&self, dark: &ChannelData, white: &ChannelData) -> Calibration {
                // Calibration is only valid when both captures share the same gain; the
                // recorded provenance is taken from the white capture.
                debug_assert_eq!(
                    dark.gain, white.gain,
                    "dark/white captures must share gain for a valid calibration"
                );
                let config = self.config();
                Calibration::from_dark_white(dark, white, config.atime, config.astep)
            }

            /// Read the current FIFO level (number of 2-byte entries).
            pub $($a)* fn fifo_level(&mut self) -> Result<FifoLevel, E> {
                self.read_register() $($w)*
            }

            /// Read raw bytes from the FIFO data port.
            $($a)* fn read_fifo_raw(&mut self, buf: &mut [u8], len: usize) -> Result<(), E> {
                self.ensure_bank(RegBank::Bank0) $($w)* ?;
                self.i2c
                    .write_read(self.address, &[FDATA_ADDR], &mut buf[..len])
                    $($w)*
            }

            /// Drain all available FIFO data in a single I2C burst.
            ///
            /// Returns the number of bytes read. Parse the result using
            /// `FifoConfig::parse()` with the same config used to set up the FIFO.
            ///
            /// # Example
            ///
            /// ```ignore
            /// let fifo_config = FifoConfig::standard(1);
            /// sensor.configure_fifo(&fifo_config)?;
            /// sensor.clear_fifo()?;
            /// let mut sensor = sensor.start()?;
            ///
            /// // ... wait for data ...
            ///
            /// let mut buf = [0u8; 256];
            /// let n = sensor.drain_fifo(&mut buf)?;
            ///
            /// for sample in fifo_config.parse(&buf[..n]) {
            ///     println!("channels: {:?}", sample.channels.as_slice());
            /// }
            /// ```
            pub $($a)* fn drain_fifo(&mut self, buf: &mut [u8]) -> Result<usize, E> {
                let level: FifoLevel = self.read_register() $($w)* ?;
                if level.is_empty() {
                    return Ok(0);
                }

                let available_bytes = level.bytes();
                let to_read = available_bytes.min(buf.len());
                logging::trace!("fifo drain: {} bytes available, reading {}", available_bytes, to_read);
                if to_read < available_bytes {
                    logging::log_warn!(
                        "fifo drain truncated: {} bytes available but buffer only holds {}",
                        available_bytes,
                        buf.len()
                    );
                }
                self.read_fifo_raw(buf, to_read) $($w)* ?;
                Ok(to_read)
            }

            /// Check STATUS4 for error conditions and log any warnings.
            ///
            /// Reads STATUS4 to detect FIFO overflow, over-temperature,
            /// and timing errors. Returns the status for further inspection.
            pub $($a)* fn check_errors(&mut self) -> Result<Status4, E> {
                let s4: Status4 = self.read_register() $($w)* ?;
                if s4.fifo_ov {
                    logging::log_warn!("FIFO overflow — data lost");
                }
                if s4.ovtemp {
                    logging::log_warn!("over-temperature detected");
                }
                if s4.fd_trig {
                    logging::log_warn!("flicker detect timing error (FD_TRIG)");
                }
                if s4.sp_trig {
                    logging::log_warn!("spectral timing error (SP_TRIG) — WTIME too short for ATIME");
                }
                Ok(s4)
            }

            /// Trigger a manual auto-zero cycle.
            ///
            /// Forces one auto-zero calibration immediately during an active measurement.
            /// The SP_MAN_AZ bit is self-clearing.
            pub $($a)* fn trigger_auto_zero(&mut self) -> Result<(), E> {
                self.write_register(&Control::manual_auto_zero()) $($w)*
            }

            /// Read the flicker detection status register.
            pub $($a)* fn read_flicker_status(&mut self) -> Result<FdStatus, E> {
                self.read_register() $($w)*
            }

            /// Poll FD_STATUS until a valid flicker measurement is available,
            /// then return the detected frequency.
            ///
            /// Returns `Some(100)` or `Some(120)` if mains flicker is detected,
            /// or `None` if no flicker is detected (e.g. DC lighting or daylight).
            ///
            /// Prerequisite: flicker detection must be enabled via
            /// `set_flicker_enabled(true)` before `start()`.
            pub $($a)* fn detect_flicker(&mut self) -> Result<Option<u8>, Error<E>> {
                loop {
                    let fd: FdStatus = self.read_register() $($w)* ?;
                    if fd.fd_measurement_valid {
                        if fd.fd_saturation_detected {
                            logging::log_warn!("flicker detection saturated — result may be invalid");
                        }
                        let freq = fd.detected_frequency();
                        if let Some(_hz) = freq {
                            logging::info!("flicker detected: {}Hz", _hz);
                        } else {
                            logging::debug!("no flicker detected");
                        }
                        // Clear the status by writing back
                        self.write_register(&fd) $($w)* ?;
                        return Ok(freq);
                    }
                }
            }
        }
    };
}
