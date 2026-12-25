//! Integration tests for register encoding/decoding
//!
//! These tests verify that register types correctly encode to and decode from
//! their byte representations according to the AS7343 datasheet.

use as7343::regs::adc_timing::{Astep, Atime, Wtime};
use as7343::regs::control::Control;
use as7343::regs::enable::Enable;
use as7343::regs::fifo::{FifoCfg0, FifoLevel, FifoMap, FifoThreshold};
use as7343::regs::led::{Led, LedCurrent};
use as7343::regs::status::{FdStatus, Status, Status2, Status3, Status4, Status5};
use as7343::regs::addresses::{RegBank, Register};
use as7343::regs::{DeviceId, ReadableRegister, Width, WritableRegister};

// ============================================================================
// Enable register tests
// ============================================================================

#[test]
fn test_enable_default() {
    let enable = Enable::default();
    assert!(!enable.pon);
    assert!(!enable.sp_en);
    assert!(!enable.wen);
    assert!(!enable.smux_en);
    assert!(!enable.fden);
    assert_eq!(enable.to_byte(), 0x00);
}

#[test]
fn test_enable_pon_only() {
    let enable = Enable {
        pon: true,
        ..Default::default()
    };
    assert_eq!(enable.to_byte(), 0x01);
}

#[test]
fn test_enable_spectral_measurement() {
    let enable = Enable {
        pon: true,
        sp_en: true,
        ..Default::default()
    };
    // PON=bit0, SP_EN=bit1
    assert_eq!(enable.to_byte(), 0x03);
}

#[test]
fn test_enable_all_flags() {
    let enable = Enable {
        pon: true,
        sp_en: true,
        wen: true,
        smux_en: true,
        fden: true,
    };
    // PON=0x01, SP_EN=0x02, WEN=0x08, SMUX_EN=0x10, FDEN=0x40
    assert_eq!(enable.to_byte(), 0x01 | 0x02 | 0x08 | 0x10 | 0x40);
}

#[test]
fn test_enable_roundtrip() {
    let original = Enable {
        pon: true,
        sp_en: false,
        wen: true,
        smux_en: false,
        fden: true,
    };
    let byte = original.to_byte();
    let decoded = Enable::from_byte(byte);

    assert_eq!(original.pon, decoded.pon);
    assert_eq!(original.sp_en, decoded.sp_en);
    assert_eq!(original.wen, decoded.wen);
    assert_eq!(original.smux_en, decoded.smux_en);
    assert_eq!(original.fden, decoded.fden);
}

#[test]
fn test_enable_register_traits() {
    assert_eq!(<Enable as WritableRegister>::ADDRESS, Register::Enable);
    assert_eq!(<Enable as WritableRegister>::ADDRESS.addr(), 0x80);
    assert_eq!(<Enable as WritableRegister>::WIDTH, Width::Byte);
    assert_eq!(<Enable as WritableRegister>::ADDRESS.bank(), RegBank::Bank0);
}

// ============================================================================
// Status register tests
// ============================================================================

#[test]
fn test_status_clear() {
    let status = Status::from_byte(0x00);
    assert!(!status.asat);
    assert!(!status.aint);
    assert!(!status.fint);
    assert!(!status.sint);
    assert!(!status.any());
}

#[test]
fn test_status_all_interrupts() {
    // ASAT=bit7, AINT=bit3, FINT=bit2, SINT=bit0
    let status = Status::from_byte(0x8D);
    assert!(status.asat);
    assert!(status.aint);
    assert!(status.fint);
    assert!(status.sint);
    assert!(status.any());
}

#[test]
fn test_status_fifo_interrupt_only() {
    let status = Status::from_byte(0x04);
    assert!(!status.asat);
    assert!(!status.aint);
    assert!(status.fint);
    assert!(!status.sint);
}

#[test]
fn test_status_clear_mask() {
    let mask = Status::clear_mask(true, true, true, true);
    assert_eq!(mask, Status::CLEAR_ALL);
}

#[test]
fn test_status_roundtrip() {
    let status = Status {
        asat: true,
        aint: false,
        fint: true,
        sint: false,
    };
    let byte = status.to_byte();
    let decoded = Status::from_byte(byte);

    assert_eq!(status.asat, decoded.asat);
    assert_eq!(status.aint, decoded.aint);
    assert_eq!(status.fint, decoded.fint);
    assert_eq!(status.sint, decoded.sint);
}

// ============================================================================
// Status2 register tests
// ============================================================================

#[test]
fn test_status2_avalid() {
    let status = Status2::from_byte(0x40);
    assert!(status.avalid);
    assert!(!status.asat_digital);
    assert!(!status.asat_analog);
}

#[test]
fn test_status2_saturation_flags() {
    // ASAT_DIGITAL=bit4, ASAT_ANALOG=bit3
    let status = Status2::from_byte(0x18);
    assert!(status.asat_digital);
    assert!(status.asat_analog);
    assert!(status.spectral_saturated());
}

#[test]
fn test_status2_flicker_saturation() {
    // FDSAT_ANALOG=bit1, FDSAT_DIGITAL=bit0
    let status = Status2::from_byte(0x03);
    assert!(status.fdsat_analog);
    assert!(status.fdsat_digital);
    assert!(status.flicker_saturated());
}

// ============================================================================
// Status3 register tests
// ============================================================================

#[test]
fn test_status3_threshold_interrupts() {
    // INT_SP_H=bit5, INT_SP_L=bit4
    let status = Status3::from_byte(0x30);
    assert!(status.int_sp_h);
    assert!(status.int_sp_l);
    assert!(status.any());
}

#[test]
fn test_status3_high_threshold_only() {
    let status = Status3::from_byte(0x20);
    assert!(status.above_high_threshold());
    assert!(!status.below_low_threshold());
}

// ============================================================================
// Status4 register tests
// ============================================================================

#[test]
fn test_status4_fifo_overflow() {
    let status = Status4::from_byte(0x80);
    assert!(status.fifo_ov);
    assert!(status.has_error());
}

#[test]
fn test_status4_initialization_busy() {
    let status = Status4::from_byte(0x01);
    assert!(status.int_busy);
    assert!(!status.is_ready());
}

#[test]
fn test_status4_timing_errors() {
    // FD_TRIG=bit4, SP_TRIG=bit2
    let status = Status4::from_byte(0x14);
    assert!(status.fd_trig);
    assert!(status.sp_trig);
    assert!(status.has_timing_error());
}

// ============================================================================
// Status5 register tests
// ============================================================================

#[test]
fn test_status5_smux_complete() {
    let status = Status5::from_byte(0x04);
    assert!(status.smux_complete());
    assert!(!status.flicker_status_changed());
}

#[test]
fn test_status5_flicker_interrupt() {
    let status = Status5::from_byte(0x08);
    assert!(!status.smux_complete());
    assert!(status.flicker_status_changed());
}

// ============================================================================
// FdStatus register tests
// ============================================================================

#[test]
fn test_fd_status_100hz_detected() {
    // FD_100HZ_FLICKER_VALID=bit2, FD_100HZ_FLICKER=bit0
    let status = FdStatus::from_byte(0x05);
    assert!(status.fd_100hz_flicker_valid);
    assert!(status.fd_100hz_flicker);
    assert!(status.has_100hz_flicker());
    assert_eq!(status.detected_frequency(), Some(100));
}

#[test]
fn test_fd_status_120hz_detected() {
    // FD_120HZ_FLICKER_VALID=bit3, FD_120HZ_FLICKER=bit1
    let status = FdStatus::from_byte(0x0A);
    assert!(status.fd_120hz_flicker_valid);
    assert!(status.fd_120hz_flicker);
    assert!(status.has_120hz_flicker());
    assert_eq!(status.detected_frequency(), Some(120));
}

#[test]
fn test_fd_status_measurement_valid() {
    let status = FdStatus::from_byte(0x20);
    assert!(status.fd_measurement_valid);
    assert!(!status.fd_saturation_detected);
    assert!(status.is_valid());
}

#[test]
fn test_fd_status_saturated() {
    let status = FdStatus::from_byte(0x30);
    assert!(status.fd_measurement_valid);
    assert!(status.fd_saturation_detected);
    assert!(!status.is_valid());
}

// ============================================================================
// Control register tests
// ============================================================================

#[test]
fn test_control_fifo_clear() {
    let ctrl = Control::fifo_clear();
    assert!(ctrl.fifo_clr);
    assert!(!ctrl.sw_reset);
    assert_eq!(ctrl.to_byte(), 0x02);
}

#[test]
fn test_control_software_reset() {
    let ctrl = Control::software_reset();
    assert!(ctrl.sw_reset);
    assert!(!ctrl.fifo_clr);
    assert_eq!(ctrl.to_byte(), 0x08);
}

#[test]
fn test_control_clear_sai() {
    let ctrl = Control::clear_sleep_after_interrupt();
    assert!(ctrl.clear_sai);
    assert_eq!(ctrl.to_byte(), 0x01);
}

#[test]
fn test_control_roundtrip() {
    let ctrl = Control {
        sw_reset: false,
        sp_man_az: true,
        fifo_clr: false,
        clear_sai: true,
    };
    let byte = ctrl.to_byte();
    let decoded = Control::from_byte(byte);

    assert_eq!(ctrl.sw_reset, decoded.sw_reset);
    assert_eq!(ctrl.sp_man_az, decoded.sp_man_az);
    assert_eq!(ctrl.fifo_clr, decoded.fifo_clr);
    assert_eq!(ctrl.clear_sai, decoded.clear_sai);
}

// ============================================================================
// LED register tests
// ============================================================================

#[test]
fn test_led_off() {
    let led = Led::OFF;
    assert!(!led.active);
    assert_eq!(led.to_byte() & 0x80, 0);
}

#[test]
fn test_led_on() {
    let led = Led::on(LedCurrent::MA_12);
    assert!(led.active);
    // LED_ACT=bit7, current in bits 6:0
    let byte = led.to_byte();
    assert_eq!(byte & 0x80, 0x80);
}

#[test]
fn test_led_current_conversion() {
    assert_eq!(LedCurrent::MA_4.milliamps(), 4);
    assert_eq!(LedCurrent::MA_12.milliamps(), 12);
    assert_eq!(LedCurrent::MA_100.milliamps(), 100);
    assert_eq!(LedCurrent::MA_258.milliamps(), 258);
}

#[test]
fn test_led_current_from_ma() {
    let current = LedCurrent::from_ma(50);
    assert_eq!(current.milliamps(), 50);

    // Test clamping
    let low = LedCurrent::from_ma(0);
    assert_eq!(low.milliamps(), LedCurrent::MIN_MA);
}

#[test]
fn test_led_roundtrip() {
    let led = Led::on(LedCurrent::from_ma(100));
    let byte = led.to_byte();
    let decoded = Led::from_byte(byte);

    assert_eq!(led.active, decoded.active);
    assert_eq!(led.current.milliamps(), decoded.current.milliamps());
}

// ============================================================================
// ADC timing register tests
// ============================================================================

#[test]
fn test_atime_encoding() {
    let atime = Atime(29);
    assert_eq!(atime.to_byte(), 29);

    let decoded = Atime::from_byte(29);
    assert_eq!(decoded.0, 29);
}

#[test]
fn test_wtime_encoding() {
    let wtime = Wtime(100);
    assert_eq!(wtime.to_byte(), 100);
}

#[test]
fn test_astep_encoding() {
    let astep = Astep(599);
    let bytes = astep.to_le_bytes();
    assert_eq!(bytes[0], 0x57); // 599 & 0xFF
    assert_eq!(bytes[1], 0x02); // 599 >> 8

    let decoded = Astep::from_le_bytes(bytes);
    assert_eq!(decoded.0, 599);
}

#[test]
fn test_astep_register_traits() {
    assert_eq!(<Astep as WritableRegister>::ADDRESS, Register::AstepL);
    assert_eq!(<Astep as WritableRegister>::ADDRESS.addr(), 0xD4);
    assert_eq!(<Astep as WritableRegister>::WIDTH, Width::Word);
    assert_eq!(<Astep as WritableRegister>::ADDRESS.bank(), RegBank::Bank0);
}

// ============================================================================
// FIFO register tests
// ============================================================================

#[test]
fn test_fifo_map_all_channels() {
    let map = FifoMap::all_channels();
    assert!(map.ch0);
    assert!(map.ch1);
    assert!(map.ch2);
    assert!(map.ch3);
    assert!(map.ch4);
    assert!(map.ch5);
    assert!(!map.astatus);
    assert_eq!(map.channel_count(), 6);
    assert_eq!(map.bytes_per_sample(), 12);
}

#[test]
fn test_fifo_map_with_status() {
    let map = FifoMap::all_channels_with_status();
    assert!(map.astatus);
    assert_eq!(map.bytes_per_sample(), 13); // 1 + 6*2
}

#[test]
fn test_fifo_map_single_channel() {
    let map = FifoMap::single(as7343::regs::fifo::FifoChannel::Ch0);
    assert!(map.ch0);
    assert!(!map.ch1);
    assert_eq!(map.channel_count(), 1);
    assert_eq!(map.bytes_per_sample(), 2);
}

#[test]
fn test_fifo_map_max_samples() {
    let map = FifoMap::all_channels();
    // 256 bytes / 12 bytes per sample = 21 samples
    assert_eq!(map.max_samples(), Some(21));
}

#[test]
fn test_fifo_map_threshold_calculation() {
    let map = FifoMap::all_channels();
    // For 2 samples: 2 * 12 = 24 bytes = 12 entries
    let threshold = map.threshold_for_samples(2);
    assert_eq!(threshold, 12);
}

#[test]
fn test_fifo_map_roundtrip() {
    let map = FifoMap {
        astatus: true,
        ch0: true,
        ch1: false,
        ch2: true,
        ch3: false,
        ch4: true,
        ch5: false,
    };
    let byte = map.to_byte();
    let decoded = FifoMap::from_byte(byte);

    assert_eq!(map.astatus, decoded.astatus);
    assert_eq!(map.ch0, decoded.ch0);
    assert_eq!(map.ch1, decoded.ch1);
    assert_eq!(map.ch2, decoded.ch2);
    assert_eq!(map.ch3, decoded.ch3);
    assert_eq!(map.ch4, decoded.ch4);
    assert_eq!(map.ch5, decoded.ch5);
}

#[test]
fn test_fifo_level() {
    let level = FifoLevel(64);
    assert_eq!(level.entries(), 64);
    assert_eq!(level.bytes(), 128);
    assert!(!level.is_empty());
    assert!(!level.is_full());
}

#[test]
fn test_fifo_level_empty() {
    let level = FifoLevel(0);
    assert!(level.is_empty());
}

#[test]
fn test_fifo_level_full() {
    let level = FifoLevel(128);
    assert!(level.is_full());
}

#[test]
fn test_fifo_level_complete_samples() {
    let level = FifoLevel(12); // 24 bytes
    let map = FifoMap::all_channels(); // 12 bytes per sample
    assert_eq!(level.complete_samples(&map), 2);
}

#[test]
fn test_fifo_threshold_encoding() {
    let threshold = FifoThreshold::ENTRIES_32;
    assert_eq!(threshold.entries(), 32);
    assert_eq!(threshold.bytes(), 64);
    // Threshold goes in bits 7:6
    assert_eq!(threshold.to_byte(), 0x40);
}

#[test]
fn test_fifo_threshold_roundtrip() {
    let threshold = FifoThreshold::ENTRIES_64;
    let byte = threshold.to_byte();
    let decoded = FifoThreshold::from_byte(byte);
    assert_eq!(threshold.entries(), decoded.entries());
}

#[test]
fn test_fifo_cfg0_default() {
    let cfg = FifoCfg0::default();
    assert!(!cfg.write_flicker);
    // Reserved bits 6:0 should be 0x41
    assert_eq!(cfg.to_byte(), 0x41);
}

#[test]
fn test_fifo_cfg0_with_flicker() {
    let cfg = FifoCfg0 { write_flicker: true };
    // Bit 7 set + reserved bits
    assert_eq!(cfg.to_byte(), 0xC1);
}

// ============================================================================
// Device ID tests
// ============================================================================

#[test]
fn test_device_id_valid() {
    let id = DeviceId(0x81);
    assert!(id.is_valid());
    assert_eq!(DeviceId::EXPECTED, 0x81);
}

#[test]
fn test_device_id_invalid() {
    let id = DeviceId(0x00);
    assert!(!id.is_valid());
}

#[test]
fn test_device_id_register_traits() {
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS, Register::Id);
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS.addr(), 0x5A);
    assert_eq!(<DeviceId as ReadableRegister>::WIDTH, Width::Byte);
    assert_eq!(<DeviceId as ReadableRegister>::ADDRESS.bank(), RegBank::Bank1);
}
