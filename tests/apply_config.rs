//! Integration test for `As7343::<Idle>::apply_config`.
//!
//! Drives the async driver against an `embedded-hal-mock` I2C and asserts the
//! exact register write sequence a `SensorConfig` produces, plus the resulting
//! internal `Config` state. This locks in the behavior that the binary now
//! delegates to the crate (one `apply_config` call instead of a hand-rolled
//! per-field reconfigure block).
//!
//! Run with:
//! ```text
//! cargo test --test apply_config --features "async,wire"
//! ```
#![cfg(all(feature = "async", feature = "wire"))]

use as7343::asynch::As7343;
use as7343::{Gain, SensorConfig, SmuxMode};

use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTransaction};

const ADDR: u8 = 0x39;

// Register addresses (bank in comments).
const CFG0: u8 = 0xBF; // bank select
const BANK0: u8 = 0x00;
const BANK1: u8 = 0x10;
const DEVICE_ID: u8 = 0x5A; // bank 1
const ENABLE: u8 = 0x80; // bank 0
const ATIME: u8 = 0x81; // bank 0
const WTIME: u8 = 0x83; // bank 0
const CFG1: u8 = 0xC6; // bank 0 (gain)
const LED: u8 = 0xCD; // bank 0
const ASTEP: u8 = 0xD4; // bank 0
const CFG20: u8 = 0xD6; // bank 0 (smux)
const AGC_GAIN_MAX: u8 = 0xD7; // bank 0

// ============================================================================
// Minimal async wrapper over the sync embedded-hal-mock I2C.
// (Same shape as examples/embassy_std.rs.)
// ============================================================================

#[derive(Debug)]
struct I2cError(embedded_hal::i2c::ErrorKind);

impl embedded_hal_async::i2c::Error for I2cError {
    fn kind(&self) -> embedded_hal_async::i2c::ErrorKind {
        self.0
    }
}

struct AsyncI2cMock(I2cMock);

impl embedded_hal_async::i2c::ErrorType for AsyncI2cMock {
    type Error = I2cError;
}

impl embedded_hal_async::i2c::I2c for AsyncI2cMock {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal_async::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        use embedded_hal::i2c::I2c as SyncI2c;
        match operations {
            [embedded_hal_async::i2c::Operation::Write(data)] => {
                self.0.write(address, data).map_err(I2cError)
            }
            [embedded_hal_async::i2c::Operation::Write(w), embedded_hal_async::i2c::Operation::Read(r)] => {
                self.0.write_read(address, w, r).map_err(I2cError)
            }
            _ => panic!("unsupported transaction pattern"),
        }
    }
}

/// The fixed I2C traffic of `init()` with the driver's default `Config`
/// (gain X256, ATIME 29, ASTEP 599, SMUX Channels18). Leaves the chip in bank 0.
fn init_expectations() -> Vec<I2cTransaction> {
    vec![
        I2cTransaction::write(ADDR, vec![CFG0, BANK1]),
        I2cTransaction::write_read(ADDR, vec![DEVICE_ID], vec![0x81]),
        I2cTransaction::write(ADDR, vec![CFG0, BANK0]),
        I2cTransaction::write(ADDR, vec![ENABLE, 0x01]),
        I2cTransaction::write(ADDR, vec![ATIME, 29]),
        I2cTransaction::write(ADDR, vec![ASTEP, 0x57, 0x02]), // 599 LE
        I2cTransaction::write(ADDR, vec![CFG1, 0x09]),        // X256
        I2cTransaction::write(ADDR, vec![CFG20, 0x60]),       // Channels18
    ]
}

#[test]
fn apply_config_writes_expected_registers() {
    // A config that differs from every init default so each write is distinct.
    let cfg = SensorConfig {
        gain: Gain::X64 as u8,
        atime: 10,
        led_on: 1,
        led_current: 23, // LedCurrent::MA_50 raw
        astep: 100,
        smux_mode: SmuxMode::Channels6 as u8,
        wtime: 5,
        wait_enable: 1,
        board_led: 1, // ignored by apply_config (host GPIO)
        _reserved: [0; 6],
    };

    let mut expected = init_expectations();
    // apply_config: gain, AGC ceiling, timing, LED, SMUX, wait — all bank 0,
    // so no bank switches follow init.
    expected.extend([
        I2cTransaction::write(ADDR, vec![CFG1, 0x07]),         // set_gain(X64)
        I2cTransaction::write(ADDR, vec![AGC_GAIN_MAX, 0x7A]), // (flicker X64<<4)|spectral X512
        I2cTransaction::write(ADDR, vec![ATIME, 10]),          // set_timing
        I2cTransaction::write(ADDR, vec![ASTEP, 100, 0]),      // set_timing (100 LE)
        I2cTransaction::write(ADDR, vec![LED, 0x97]),          // LED on @ 50mA (0x80|23)
        I2cTransaction::write(ADDR, vec![CFG20, 0x00]),        // set_smux(Channels6)
        I2cTransaction::write(ADDR, vec![WTIME, 5]),           // set_wait_time
    ]);

    let i2c = AsyncI2cMock(I2cMock::new(&expected));

    let driver = pollster::block_on(async {
        let mut driver = As7343::new(i2c).init().await.expect("init");
        driver.apply_config(&cfg).await.expect("apply_config");

        // Internal config tracks what was written.
        let c = driver.config();
        assert_eq!(c.gain, Gain::X64);
        assert_eq!(c.atime, 10);
        assert_eq!(c.astep, 100);
        assert_eq!(c.smux_mode, SmuxMode::Channels6);
        assert_eq!(c.wtime, 5);
        assert!(c.wait_enabled);

        driver
    });

    // Verify every expected transaction occurred and no extras.
    let mut mock = driver.release().0;
    mock.done();
}

#[test]
fn apply_config_skips_led_and_uses_off_when_led_disabled() {
    // LED off → Led::OFF byte (active=0, default 12mA raw=4) regardless of current.
    let cfg = SensorConfig {
        led_on: 0,
        led_current: 99, // should be ignored since LED is off
        ..SensorConfig::DEFAULT
    };

    let mut expected = init_expectations();
    expected.extend([
        I2cTransaction::write(ADDR, vec![CFG1, Gain::X128 as u8]), // DEFAULT gain X128 = 0x08
        I2cTransaction::write(ADDR, vec![AGC_GAIN_MAX, 0x8A]),     // (X128<<4)|X512
        I2cTransaction::write(ADDR, vec![ATIME, 29]),
        I2cTransaction::write(ADDR, vec![ASTEP, 0x57, 0x02]), // 599 LE
        I2cTransaction::write(ADDR, vec![LED, 0x04]),         // Led::OFF
        I2cTransaction::write(ADDR, vec![CFG20, 0x60]),       // Channels18
        I2cTransaction::write(ADDR, vec![WTIME, 0]),
    ]);

    let i2c = AsyncI2cMock(I2cMock::new(&expected));
    let driver = pollster::block_on(async {
        let mut driver = As7343::new(i2c).init().await.expect("init");
        driver.apply_config(&cfg).await.expect("apply_config");
        driver
    });
    let mut mock = driver.release().0;
    mock.done();
}
