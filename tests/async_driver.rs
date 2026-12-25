//! Integration tests for the async driver
//!
//! These tests use embedded-hal-mock to simulate I2C communication
//! and verify the driver's behavior without real hardware.

use as7343::{DeviceId, Enable, ReadableRegister, Register, Width, WritableRegister};
use as7343::regs::adc_timing::{Astep, Atime};
use as7343::regs::addresses::RegBank;

// Note: The async driver tests would ideally use embedded-hal-mock's async support,
// but the mock crate may not have full async I2C support. These tests verify
// the driver's command generation and state management logic.

// ============================================================================
// Driver state machine tests
// ============================================================================

#[cfg(feature = "blocking")]
#[test]
fn test_driver_default_address_and_config() {
    use embedded_hal_mock::eh1::i2c::Mock as I2cMock;
    // Construction + the `address`/`config` accessors are pure (no I2C traffic).
    let sensor = as7343::blocking::As7343::new(I2cMock::new(&[]));
    assert_eq!(sensor.address(), 0x39);
    assert_eq!(sensor.config().gain, as7343::Gain::X256);
    sensor.release().done();
}

#[cfg(feature = "blocking")]
#[test]
fn test_driver_custom_address() {
    use embedded_hal_mock::eh1::i2c::Mock as I2cMock;
    let sensor = as7343::blocking::As7343::with_address(I2cMock::new(&[]), 0x40);
    assert_eq!(sensor.address(), 0x40);
    sensor.release().done();
}

// ============================================================================
// Register trait verification tests
// ============================================================================

#[test]
fn test_enable_register_encoding() {
    let enable = Enable {
        pon: true,
        sp_en: true,
        wen: false,
        smux_en: false,
        fden: false,
    };

    let mut buf = [0u8; 2];
    let len = enable.encode(&mut buf);

    assert_eq!(len, 1);
    assert_eq!(buf[0], 0x03); // PON | SP_EN
    assert_eq!(<Enable as WritableRegister>::ADDRESS, Register::Enable);
    assert_eq!(<Enable as WritableRegister>::ADDRESS.bank(), RegBank::Bank0);
}

#[test]
fn test_device_id_register_decoding() {
    let id = DeviceId::decode(&[0x81]).unwrap();

    assert!(id.is_valid());
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS, Register::Id);
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS.bank(), RegBank::Bank1);
}

#[test]
fn test_atime_register_encoding() {
    let atime = Atime(29);

    let mut buf = [0u8; 2];
    let len = atime.encode(&mut buf);

    assert_eq!(len, 1);
    assert_eq!(buf[0], 29);
    assert_eq!(<Atime as WritableRegister>::ADDRESS, Register::Atime);
}

#[test]
fn test_astep_register_encoding() {
    let astep = Astep(599);

    let mut buf = [0u8; 2];
    let len = astep.encode(&mut buf);

    assert_eq!(len, 2);
    assert_eq!(buf[0], 0x57); // 599 & 0xFF
    assert_eq!(buf[1], 0x02); // 599 >> 8
    assert_eq!(<Astep as WritableRegister>::ADDRESS, Register::AstepL);
    assert_eq!(<Astep as WritableRegister>::WIDTH, Width::Word);
}

// ============================================================================
// Bank switching logic tests
// ============================================================================

#[test]
fn test_bank_values() {
    assert_eq!(RegBank::Bank0.to_byte(), 0x00);
    assert_eq!(RegBank::Bank1.to_byte(), 0x10);
    assert_eq!(Register::Cfg0.addr(), 0xBF);
}

#[test]
fn test_register_banks() {
    // Bank 0 registers
    assert_eq!(<Enable as WritableRegister>::ADDRESS.bank(), RegBank::Bank0);
    assert_eq!(<Atime as WritableRegister>::ADDRESS.bank(), RegBank::Bank0);
    assert_eq!(<Astep as WritableRegister>::ADDRESS.bank(), RegBank::Bank0);

    // Bank 1 registers
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS.bank(), RegBank::Bank1);
}

// ============================================================================
// I2C transaction structure tests
// ============================================================================

/// These tests verify the expected I2C transaction patterns
/// that the driver should generate.

#[test]
fn test_expected_init_sequence() {
    // The init sequence should:
    // 1. Switch to bank 1 (write CFG0 = 0x10)
    // 2. Read device ID (address 0x5A)
    // 3. Switch to bank 0 (write CFG0 = 0x00)
    // 4. Write ENABLE register (PON=1)
    // 5. Write ATIME
    // 6. Write ASTEP (2 bytes)

    // Verify register addresses
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS.addr(), 0x5A);
    assert_eq!(<Enable as WritableRegister>::ADDRESS.addr(), 0x80);
    assert_eq!(<Atime as WritableRegister>::ADDRESS.addr(), 0x81);
    assert_eq!(<Astep as WritableRegister>::ADDRESS.addr(), 0xD4);
}

#[test]
fn test_expected_start_measurement_transaction() {
    // Starting measurement should write ENABLE with PON=1, SP_EN=1
    let enable = Enable {
        pon: true,
        sp_en: true,
        wen: false,
        smux_en: false,
        fden: false,
    };

    let mut buf = [0u8; 2];
    enable.encode(&mut buf);

    // Expected I2C write: [0x80, 0x03]
    assert_eq!(<Enable as WritableRegister>::ADDRESS.addr(), 0x80);
    assert_eq!(buf[0], 0x03);
}

#[test]
fn test_expected_stop_measurement_transaction() {
    // Stopping measurement should write ENABLE with PON=1, SP_EN=0
    let enable = Enable {
        pon: true,
        sp_en: false,
        wen: false,
        smux_en: false,
        fden: false,
    };

    let mut buf = [0u8; 2];
    enable.encode(&mut buf);

    // Expected I2C write: [0x80, 0x01]
    assert_eq!(buf[0], 0x01);
}

// ============================================================================
// Configuration validation tests
// ============================================================================

#[test]
fn test_config_timing_calculation() {
    let config = as7343::core::Config::default();

    // Default: ATIME=29, ASTEP=599
    // Integration time = (29+1) * (599+1) * 2.78µs ≈ 50ms
    let time_ms = config.integration_time_ms();
    assert!((time_ms - 50.0).abs() < 1.0);
}

#[test]
fn test_config_full_scale_calculation() {
    let config = as7343::core::Config {
        atime: 0,
        astep: 999,
        ..Default::default()
    };

    // Full scale = (0+1) * (999+1) = 1000
    assert_eq!(config.full_scale(), 1000);
}

// ============================================================================
// Error handling tests
// ============================================================================

#[test]
fn test_invalid_device_id_detection() {
    // Device ID should be 0x81
    let valid_id = DeviceId::decode(&[0x81]).unwrap();
    assert!(valid_id.is_valid());

    let invalid_id = DeviceId::decode(&[0x00]).unwrap();
    assert!(!invalid_id.is_valid());

    let wrong_id = DeviceId::decode(&[0xFF]).unwrap();
    assert!(!wrong_id.is_valid());
}

// ============================================================================
// FIFO operation tests
// ============================================================================

#[test]
fn test_fifo_configuration_encoding() {
    use as7343::regs::control::Control;
    use as7343::regs::fifo::{FifoMap, FifoThreshold};

    // FIFO_MAP register encoding
    let map = FifoMap::all_channels();
    let byte = map.to_byte();
    // CH0-CH5 enabled (bits 1-6), ASTATUS disabled (bit 0)
    assert_eq!(byte, 0x7E);

    // FIFO threshold encoding
    let threshold = FifoThreshold::ENTRIES_32;
    let byte = threshold.to_byte();
    assert_eq!(byte, 0x40); // Bits 7:6 = 01

    // FIFO clear command
    let ctrl = Control::fifo_clear();
    let byte = ctrl.to_byte();
    assert_eq!(byte, 0x02); // FIFO_CLR bit
}

#[test]
fn test_fifo_level_interpretation() {
    use as7343::regs::fifo::FifoLevel;

    let empty = FifoLevel(0);
    assert!(empty.is_empty());
    assert_eq!(empty.bytes(), 0);

    let partial = FifoLevel(64);
    assert!(!partial.is_empty());
    assert!(!partial.is_full());
    assert_eq!(partial.bytes(), 128);

    let full = FifoLevel(128);
    assert!(full.is_full());
    assert_eq!(full.bytes(), 256);
}

// ============================================================================
// Interrupt configuration tests
// ============================================================================

#[test]
fn test_interrupt_enable_encoding() {
    use as7343::regs::InterruptEnable;

    let enable = InterruptEnable {
        asien: false, // Saturation interrupt
        sp_ien: true, // Spectral interrupt
        f_ien: true,  // FIFO interrupt
        sien: false,  // System interrupt
    };

    let byte = enable.to_byte();
    // SP_IEN = bit 3, F_IEN = bit 2
    assert_eq!(byte & 0x0C, 0x0C);
}

#[test]
fn test_status_interrupt_flags() {
    use as7343::regs::status::Status;

    let status = Status::from_byte(0x8D);
    assert!(status.asat); // Bit 7
    assert!(status.aint); // Bit 3
    assert!(status.fint); // Bit 2
    assert!(status.sint); // Bit 0
    assert!(status.any());
}

// ============================================================================
// LED control tests
// ============================================================================

#[test]
fn test_led_control_encoding() {
    use as7343::regs::led::{Led, LedCurrent};

    let led_off = Led::OFF;
    assert_eq!(led_off.to_byte() & 0x80, 0x00);

    let led_on = Led::on(LedCurrent::MA_50);
    let byte = led_on.to_byte();
    assert_eq!(byte & 0x80, 0x80); // LED_EN bit
}

// ============================================================================
// Typestate pattern verification tests
// ============================================================================

/// These tests verify compile-time constraints.
/// Invalid state transitions would cause compile errors.

#[test]
fn test_state_markers_are_zero_sized() {
    use as7343::asynch::{Active, Idle, Sleep, Uninit};

    assert_eq!(core::mem::size_of::<Uninit>(), 0);
    assert_eq!(core::mem::size_of::<Idle>(), 0);
    assert_eq!(core::mem::size_of::<Active>(), 0);
    assert_eq!(core::mem::size_of::<Sleep>(), 0);
}

#[test]
fn test_blocking_state_markers_are_zero_sized() {
    use as7343::blocking::{Active, Idle, Sleep, Uninit};

    assert_eq!(core::mem::size_of::<Uninit>(), 0);
    assert_eq!(core::mem::size_of::<Idle>(), 0);
    assert_eq!(core::mem::size_of::<Active>(), 0);
    assert_eq!(core::mem::size_of::<Sleep>(), 0);
}
