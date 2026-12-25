//! Embassy std example for AS7343 spectral sensor
//!
//! This example demonstrates how to use the AS7343 driver with Embassy
//! on a desktop/std environment using embedded-hal-mock for I2C simulation.
//!
//! It showcases the full driver API including:
//! - Initialization and typestate transitions
//! - Gain adjustment
//! - GPIO pin configuration and readback
//! - AGC gain ceiling configuration
//! - Flicker detection (100Hz mains flicker)
//! - LED control and FIFO configuration
//! - Error checking (STATUS4)
//! - Manual auto-zero trigger
//! - Spectral data reading via FIFO
//! - Calibration with BasicCounts (no-FPU integer normalization)
//! - Software reset
//!
//! Run with:
//! ```
//! cargo run --example embassy_std --features "async"
//! ```

use as7343::{
    BasicCounts, Channel, FifoConfig, FlickerConfig, Gain, Gpio, InterruptEnable, Led, LedCurrent,
};

use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTransaction};

const ADDR: u8 = 0x39;

// Register addresses (using constants for clarity in mock expectations)
const CFG0_ADDR: u8 = 0xBF;
const REG_BANK_0: u8 = 0x00;
const REG_BANK_1: u8 = 0x10;
const ENABLE_ADDR: u8 = 0x80;
const ATIME_ADDR: u8 = 0x81;
const ASTEP_ADDR: u8 = 0xD4;
const DEVICE_ID_ADDR: u8 = 0x5A;
const STATUS_ADDR: u8 = 0x93;
const STATUS4_ADDR: u8 = 0xBC;
const FIFO_LVL_ADDR: u8 = 0xFD;
const FDATA_ADDR: u8 = 0xFE;
const LED_ADDR: u8 = 0xCD;
const FIFO_MAP_ADDR: u8 = 0xFC;
const FIFO_CFG0_ADDR: u8 = 0xDF;
const CFG8_ADDR: u8 = 0xC9;
const CONTROL_ADDR: u8 = 0xFA;
const INTENAB_ADDR: u8 = 0xF9;
const CFG1_ADDR: u8 = 0xC6;
const CFG20_ADDR: u8 = 0xD6;
const FD_TIME_1_ADDR: u8 = 0xE0;
const FD_TIME_2_ADDR: u8 = 0xE2;
const CFG10_ADDR: u8 = 0x65;
const FD_STATUS_ADDR: u8 = 0xE3;
const GPIO_ADDR: u8 = 0x6B;
const AGC_GAIN_MAX_ADDR: u8 = 0xD7;

// ============================================================================
// Custom I2C Error for async wrapper
// ============================================================================

#[derive(Debug)]
struct I2cError(String);

impl embedded_hal_async::i2c::Error for I2cError {
    fn kind(&self) -> embedded_hal_async::i2c::ErrorKind {
        embedded_hal_async::i2c::ErrorKind::Other
    }
}

impl From<embedded_hal_mock::eh1::MockError> for I2cError {
    fn from(e: embedded_hal_mock::eh1::MockError) -> Self {
        I2cError(format!("{:?}", e))
    }
}

// ============================================================================
// Async wrapper for embedded-hal-mock I2C
// ============================================================================

/// Wrapper that implements async I2C trait for the sync mock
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

        // Handle common patterns: write-only and write-read
        match operations {
            [embedded_hal_async::i2c::Operation::Write(data)] => {
                self.0
                    .write(address, data)
                    .map_err(|e| I2cError(format!("{:?}", e)))
            }
            [embedded_hal_async::i2c::Operation::Write(write_data), embedded_hal_async::i2c::Operation::Read(read_buf)] =>
            {
                self.0
                    .write_read(address, write_data, read_buf)
                    .map_err(|e| I2cError(format!("{:?}", e)))
            }
            _ => {
                // Fallback for other patterns
                Err(I2cError("Unsupported transaction pattern".to_string()))
            }
        }
    }
}

impl AsyncI2cMock {
    fn done(mut self) {
        self.0.done()
    }
}

fn main() {
    println!("AS7343 Embassy std Example with embedded-hal-mock");
    println!("==================================================\n");

    // Build expected I2C transactions for a complete measurement cycle
    let expectations = build_measurement_expectations();

    // Create mock I2C with expectations
    let i2c = AsyncI2cMock(I2cMock::new(&expectations));

    // Run the driver demo using pollster to block on async
    pollster::block_on(async {
        if let Err(e) = run_driver_demo(i2c).await {
            println!("Error: {:?}", e);
        }
    });

    println!("\nExample complete!");
}

/// Build the expected I2C transaction sequence for a full measurement cycle
fn build_measurement_expectations() -> Vec<I2cTransaction> {
    let mut txns = Vec::new();

    // === Init sequence ===
    // 1. Switch to bank 1 for device ID read
    txns.push(I2cTransaction::write(ADDR, vec![CFG0_ADDR, REG_BANK_1]));
    // 2. Read device ID (0x81 = valid AS7343)
    txns.push(I2cTransaction::write_read(ADDR, vec![DEVICE_ID_ADDR], vec![0x81]));
    // 3. Switch to bank 0
    txns.push(I2cTransaction::write(ADDR, vec![CFG0_ADDR, REG_BANK_0]));
    // 4. Enable PON
    txns.push(I2cTransaction::write(ADDR, vec![ENABLE_ADDR, 0x01]));
    // 5. Write ATIME=29 (0x1D)
    txns.push(I2cTransaction::write(ADDR, vec![ATIME_ADDR, 0x1D]));
    // 6. Write ASTEP=599 LE (599 = 0x0257 → bytes [0x57, 0x02])
    txns.push(I2cTransaction::write(ADDR, vec![ASTEP_ADDR, 0x57, 0x02]));
    // 7. Write CFG1 gain=9 (X256 default)
    txns.push(I2cTransaction::write(ADDR, vec![CFG1_ADDR, 0x09]));
    // 8. Write CFG20 smux=Channels18 (3 << 5 = 0x60)
    txns.push(I2cTransaction::write(ADDR, vec![CFG20_ADDR, 0x60]));
    // Bank is now Bank0 after init

    // === Set gain to X128 ===
    // CFG1 is bank 0, so no bank switch needed
    txns.push(I2cTransaction::write(ADDR, vec![CFG1_ADDR, 0x08]));
    // Bank is Bank0

    // === Configure GPIO as output (high, not inverted) ===
    // GPIO (0x6B) is bank 1 → switch to bank 1
    txns.push(I2cTransaction::write(ADDR, vec![CFG0_ADDR, REG_BANK_1]));
    // GPIO byte: GPIO_INV=0, GPIO_IN_EN=0 (output), GPIO_OUT=1, GPIO_IN=0 → 0x02
    txns.push(I2cTransaction::write(ADDR, vec![GPIO_ADDR, 0x02]));
    // Bank is now Bank1

    // === Read GPIO ===
    // Still in bank 1, no switch needed
    txns.push(I2cTransaction::write_read(ADDR, vec![GPIO_ADDR], vec![0x02]));
    // Bank is still Bank1

    // === Set AGC gain ceiling ===
    // AGC_GAIN_MAX (0xD7) is bank 0 → switch to bank 0
    txns.push(I2cTransaction::write(ADDR, vec![CFG0_ADDR, REG_BANK_0]));
    // spectral=X512 (raw 10), flicker=X128 (raw 8) → (8 << 4) | 10 = 0x8A
    txns.push(I2cTransaction::write(ADDR, vec![AGC_GAIN_MAX_ADDR, 0x8A]));
    // Bank is now Bank0

    // === Configure flicker detection ===
    // FD_TIME_1 (bank 0): fd_time=359 → low byte = 359 & 0xFF = 0x67
    txns.push(I2cTransaction::write(ADDR, vec![FD_TIME_1_ADDR, 0x67]));
    // FD_TIME_2 (bank 0): gain=X16=5, high bits = 359 >> 8 = 1 → (5 << 3) | 1 = 0x29
    txns.push(I2cTransaction::write(ADDR, vec![FD_TIME_2_ADDR, 0x29]));
    // CFG10 (bank 1): persistence=2 → switch to bank 1
    txns.push(I2cTransaction::write(ADDR, vec![CFG0_ADDR, REG_BANK_1]));
    txns.push(I2cTransaction::write(ADDR, vec![CFG10_ADDR, 0x02]));
    // Bank is now Bank1

    // === Configure LED ===
    // LED is bank 0, so switch back
    txns.push(I2cTransaction::write(ADDR, vec![CFG0_ADDR, REG_BANK_0]));
    // LED on at 50mA: LED_ACT=1, current=(50-4)/2=23
    txns.push(I2cTransaction::write(ADDR, vec![LED_ADDR, 0x80 | 23]));

    // === Configure FIFO ===
    // FIFO_MAP: all 6 channels enabled (0x7E)
    txns.push(I2cTransaction::write(ADDR, vec![FIFO_MAP_ADDR, 0x7E]));
    // FIFO_CFG0: default (0x41)
    txns.push(I2cTransaction::write(ADDR, vec![FIFO_CFG0_ADDR, 0x41]));
    // CFG8: FifoThreshold::new(36) = Self(36 & 0x03) = Self(0) -> to_byte() = 0x00
    txns.push(I2cTransaction::write(ADDR, vec![CFG8_ADDR, 0x00]));

    // === Clear FIFO ===
    txns.push(I2cTransaction::write(ADDR, vec![CONTROL_ADDR, 0x02]));

    // === Enable interrupts ===
    // SP_IEN (bit 3) + F_IEN (bit 2) = 0x0C
    txns.push(I2cTransaction::write(ADDR, vec![INTENAB_ADDR, 0x0C]));

    // === Start measurement ===
    // PON + SP_EN + FDEN = 0x01 | 0x02 | 0x08 = 0x0B
    // (flicker_enabled was set to true via set_flicker_enabled)
    // FDEN is bit 6 in ENABLE register per the datasheet
    // ENABLE: PON(0) | SP_EN(1) | FDEN(6) = 0x01 | 0x02 | 0x40 = 0x43
    txns.push(I2cTransaction::write(ADDR, vec![ENABLE_ADDR, 0x43]));

    // === Check errors (STATUS4) ===
    // STATUS4 is bank 0, no switch needed
    txns.push(I2cTransaction::write_read(ADDR, vec![STATUS4_ADDR], vec![0x00]));

    // === Trigger manual auto-zero ===
    // CONTROL register: SP_MAN_AZ (bit 2) = 0x04
    txns.push(I2cTransaction::write(ADDR, vec![CONTROL_ADDR, 0x04]));

    // === Detect flicker ===
    // FD_STATUS is bank 0, no switch needed
    // First poll: not valid yet → 0x00
    txns.push(I2cTransaction::write_read(ADDR, vec![FD_STATUS_ADDR], vec![0x00]));
    // Second poll: valid, 100Hz detected
    // fd_measurement_valid(5)=1, fd_100hz_flicker_valid(2)=1, fd_100hz_flicker(0)=1
    // = 0x20 | 0x04 | 0x01 = 0x25
    txns.push(I2cTransaction::write_read(ADDR, vec![FD_STATUS_ADDR], vec![0x25]));
    // Write back FD_STATUS to clear: 0x25
    txns.push(I2cTransaction::write(ADDR, vec![FD_STATUS_ADDR, 0x25]));

    // === Read cycle 1 ===
    // fifo_level() reads FIFO_LVL
    txns.push(I2cTransaction::write_read(ADDR, vec![FIFO_LVL_ADDR], vec![12]));
    // drain_fifo() reads FIFO_LVL again internally
    txns.push(I2cTransaction::write_read(ADDR, vec![FIFO_LVL_ADDR], vec![12]));
    // Then reads FIFO data (24 bytes = 2 samples of 6 channels)
    let sample1 = generate_sample_data(100);
    let sample2 = generate_sample_data(150);
    let mut fifo_data = sample1;
    fifo_data.extend(sample2);
    txns.push(I2cTransaction::write_read(ADDR, vec![FDATA_ADDR], fifo_data));

    // === Read cycle 2 ===
    // fifo_level() reads FIFO_LVL
    txns.push(I2cTransaction::write_read(ADDR, vec![FIFO_LVL_ADDR], vec![18]));
    // drain_fifo() reads FIFO_LVL again internally
    txns.push(I2cTransaction::write_read(ADDR, vec![FIFO_LVL_ADDR], vec![18]));
    // Then reads FIFO data
    let sample3 = generate_sample_data(200);
    let sample4 = generate_sample_data(250);
    let sample5 = generate_sample_data(300);
    let mut fifo_data2 = sample3;
    fifo_data2.extend(sample4);
    fifo_data2.extend(sample5);
    txns.push(I2cTransaction::write_read(ADDR, vec![FDATA_ADDR], fifo_data2));

    // === Read status ===
    // AINT set (measurement complete)
    txns.push(I2cTransaction::write_read(ADDR, vec![STATUS_ADDR], vec![0x08]));

    // === Stop measurement ===
    // PON only = 0x01
    txns.push(I2cTransaction::write(ADDR, vec![ENABLE_ADDR, 0x01]));

    // === Turn off LED ===
    // LED_ACT=0, current=MA_12 -> raw=(12-4)/2=4
    txns.push(I2cTransaction::write(ADDR, vec![LED_ADDR, 0x04]));

    // === Software reset ===
    // CONTROL register: SW_RESET (bit 3) = 0x08
    txns.push(I2cTransaction::write(ADDR, vec![CONTROL_ADDR, 0x08]));

    txns
}

/// Generate fake sample data for 6 channels
fn generate_sample_data(base: u16) -> Vec<u8> {
    let mut data = Vec::with_capacity(12);
    for ch in 0..6 {
        let value = base + (ch as u16 * 50);
        data.push((value & 0xFF) as u8);
        data.push(((value >> 8) & 0xFF) as u8);
    }
    data
}

async fn run_driver_demo(i2c: AsyncI2cMock) -> Result<(), as7343::asynch::Error<I2cError>> {
    use as7343::asynch::As7343;

    // Step 1: Create driver in Uninit state
    println!("1. Creating AS7343 driver...");
    let driver = As7343::new(i2c);
    println!("   Driver created (Uninit state)");

    // Step 2: Initialize - transitions to Idle state
    println!("\n2. Initializing sensor...");
    let mut driver = driver.init().await?;
    println!("   Sensor initialized (Idle state)");
    println!("   Address: 0x{:02X}", driver.address());
    println!(
        "   Integration time: {:.1}ms",
        driver.config().integration_time_ms()
    );

    // Step 3: Set gain
    println!("\n3. Setting gain to X128...");
    driver.set_gain(Gain::X128).await?;
    println!("   Gain set to X128 (was X256 default)");

    // Step 4: Configure GPIO as output (high, not inverted)
    println!("\n4. Configuring GPIO as output (high)...");
    driver.configure_gpio(&Gpio::output(true, false)).await?;
    println!("   GPIO configured as output, state=high");

    // Step 5: Read back GPIO state
    println!("\n5. Reading GPIO state...");
    let gpio = driver.read_gpio().await?;
    println!(
        "   GPIO: mode={:?}, output={}, input={}",
        gpio.mode, gpio.output, gpio.input
    );

    // Step 6: Set AGC gain ceiling
    println!("\n6. Setting AGC gain ceiling...");
    driver.set_agc_gain_max(Gain::X512, Gain::X128).await?;
    println!("   AGC max: spectral=X512, flicker=X128");

    // Step 7: Configure flicker detection (100Hz mains detection)
    println!("\n7. Configuring flicker detection...");
    let flicker_cfg = FlickerConfig::preset_100hz();
    driver.configure_flicker(&flicker_cfg).await?;
    driver.set_flicker_enabled(true);
    println!(
        "   Flicker config: gain=X{}, fd_time={}, persistence={}",
        flicker_cfg.gain.multiplier() as u32,
        flicker_cfg.fd_time,
        flicker_cfg.persistence
    );
    println!("   Flicker detection enabled (will activate on start)");

    // Step 8: Configure LED
    println!("\n8. Configuring LED...");
    driver.set_led(Led::on(LedCurrent::MA_50)).await?;
    println!("   LED enabled at 50mA");

    // Step 9: Configure FIFO
    println!("\n9. Configuring FIFO...");
    let fifo_config = FifoConfig::standard(6);
    driver.configure_fifo(&fifo_config).await?;
    println!(
        "   FIFO configured: {} bytes per sample",
        fifo_config.bytes_per_sample()
    );
    println!("   Threshold: {} samples", fifo_config.threshold);

    // Step 10: Clear FIFO
    println!("\n10. Clearing FIFO...");
    driver.clear_fifo().await?;
    println!("    FIFO cleared");

    // Step 11: Enable interrupts
    println!("\n11. Enabling interrupts...");
    driver
        .set_interrupt_enable(InterruptEnable {
            asien: false,
            sp_ien: true,
            f_ien: true,
            sien: false,
        })
        .await?;
    println!("    Interrupts enabled (SP_IEN, F_IEN)");

    // Step 12: Start measurement (FDEN will be set since flicker is enabled)
    println!("\n12. Starting measurement...");
    let mut driver = driver.start().await?;
    println!("    Measurement started (Active state)");
    println!("    ENABLE: PON + SP_EN + FDEN (flicker detection active)");

    // Step 13: Check errors (reads STATUS4)
    println!("\n13. Checking sensor errors...");
    let status4 = driver.check_errors().await?;
    if status4.has_error() {
        println!("    WARNING: errors detected!");
        if status4.fifo_ov {
            println!("    - FIFO overflow");
        }
        if status4.ovtemp {
            println!("    - Over-temperature");
        }
    } else {
        println!("    No errors detected (STATUS4 clean)");
    }

    // Step 14: Trigger manual auto-zero calibration
    println!("\n14. Triggering manual auto-zero...");
    driver.trigger_auto_zero().await?;
    println!("    Auto-zero cycle triggered (self-clearing)");

    // Step 15: Detect flicker (polls FD_STATUS)
    println!("\n15. Detecting flicker...");
    match driver.detect_flicker().await? {
        Some(hz) => println!("    Flicker detected: {}Hz mains frequency", hz),
        None => println!("    No flicker detected (DC lighting or daylight)"),
    }

    // Step 16: Read FIFO data (two cycles)
    println!("\n16. Reading spectral data...");
    let mut buf = [0u8; 256];

    // Read cycle 1
    let level = driver.fifo_level().await?;
    println!(
        "\n    Cycle 1: FIFO level = {} entries ({} bytes)",
        level.entries(),
        level.bytes()
    );

    let bytes_read = driver.drain_fifo(&mut buf).await?;
    println!("    Read {} bytes from FIFO", bytes_read);

    for (i, sample) in fifo_config.parse(&buf[..bytes_read]).enumerate() {
        print!("    Sample {}: ", i + 1);
        for (ch, &val) in sample.channels.iter().enumerate() {
            print!("CH{}={:4} ", ch, val);
        }
        println!();
    }

    // Read cycle 2
    let level = driver.fifo_level().await?;
    println!(
        "\n    Cycle 2: FIFO level = {} entries ({} bytes)",
        level.entries(),
        level.bytes()
    );

    let bytes_read = driver.drain_fifo(&mut buf).await?;
    println!("    Read {} bytes from FIFO", bytes_read);

    for (i, sample) in fifo_config.parse(&buf[..bytes_read]).enumerate() {
        print!("    Sample {}: ", i + 3);
        for (ch, &val) in sample.channels.iter().enumerate() {
            print!("CH{}={:4} ", ch, val);
        }
        println!();
    }

    // Step 17: Read status
    println!("\n17. Reading status...");
    let status = driver.read_status().await?;
    println!(
        "    Status: ASAT={}, AINT={}, FINT={}, SINT={}",
        status.asat, status.aint, status.fint, status.sint
    );

    // Step 18: Calibration demo (pure computation, no I2C)
    println!("\n18. Calibration demo (BasicCounts — no FPU needed)...");
    let typical = BasicCounts::DATASHEET_TYPICAL;
    println!(
        "    Datasheet typical F1 (405nm): {} counts",
        typical.get(Channel::F1).value()
    );
    println!(
        "    Datasheet typical NIR (855nm): {} counts",
        typical.get(Channel::Nir).value()
    );
    println!(
        "    Datasheet range valid: {}",
        typical.within_datasheet_range()
    );

    // Demonstrate per-channel normalization with permille_of
    let f1_reading = as7343::core::data::RawCounts::new(2800);
    let f1_basic = typical.get(Channel::F1);
    let normalized = f1_reading.permille_of(f1_basic);
    println!(
        "    Example: F1 reading {} / basic {} = {} permille (1000 = reference)",
        f1_reading.value(),
        f1_basic.value(),
        normalized.value()
    );

    // Step 19: Stop measurement
    println!("\n19. Stopping measurement...");
    let mut driver = driver.stop().await?;
    println!("    Measurement stopped (Idle state)");

    // Step 20: Turn off LED
    println!("\n20. Turning off LED...");
    driver.set_led(Led::OFF).await?;
    println!("    LED disabled");

    // Step 21: Software reset (returns to Uninit state)
    println!("\n21. Software reset...");
    let driver = driver.software_reset().await?;
    println!("    All registers reset to defaults (Uninit state)");
    println!("    Note: wait >= 300us before calling init() again");

    // Step 22: Release and verify mock
    println!("\n22. Releasing I2C bus...");
    let i2c = driver.release();
    i2c.done(); // Verify all expected transactions occurred
    println!("    I2C bus released, all transactions verified!");

    Ok(())
}
