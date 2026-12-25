//! Integration tests for core types
//!
//! These tests verify the behavior of Config, Gain, SmuxMode, and other
//! core types used throughout the driver.

use as7343::{
    AStatus, BasicCounts, Channel, ChannelData, Config, Gain, PermilleOfBasic,
    RawCounts, SmuxMode, ASTEP_US, SPECTRAL_CHANNEL_COUNT, TOTAL_CHANNEL_COUNT,
    WAVELENGTHS_NM,
};

// ============================================================================
// Gain tests
// ============================================================================

#[test]
fn test_gain_from_raw() {
    assert_eq!(Gain::from_raw(0), Some(Gain::X0_5));
    assert_eq!(Gain::from_raw(1), Some(Gain::X1));
    assert_eq!(Gain::from_raw(9), Some(Gain::X256));
    assert_eq!(Gain::from_raw(12), Some(Gain::X2048));
    assert_eq!(Gain::from_raw(13), None);
    assert_eq!(Gain::from_raw(255), None);
}

#[test]
fn test_gain_multipliers() {
    assert_eq!(Gain::X0_5.multiplier(), 0.5);
    assert_eq!(Gain::X1.multiplier(), 1.0);
    assert_eq!(Gain::X2.multiplier(), 2.0);
    assert_eq!(Gain::X4.multiplier(), 4.0);
    assert_eq!(Gain::X8.multiplier(), 8.0);
    assert_eq!(Gain::X16.multiplier(), 16.0);
    assert_eq!(Gain::X32.multiplier(), 32.0);
    assert_eq!(Gain::X64.multiplier(), 64.0);
    assert_eq!(Gain::X128.multiplier(), 128.0);
    assert_eq!(Gain::X256.multiplier(), 256.0);
    assert_eq!(Gain::X512.multiplier(), 512.0);
    assert_eq!(Gain::X1024.multiplier(), 1024.0);
    assert_eq!(Gain::X2048.multiplier(), 2048.0);
}

#[test]
fn test_gain_default() {
    assert_eq!(Gain::default(), Gain::X256);
}

// ============================================================================
// SmuxMode tests
// ============================================================================

#[test]
fn test_smux_mode_cycles() {
    assert_eq!(SmuxMode::Channels6.cycles(), 1);
    assert_eq!(SmuxMode::Channels12.cycles(), 2);
    assert_eq!(SmuxMode::Channels18.cycles(), 3);
}

#[test]
fn test_smux_mode_default() {
    assert_eq!(SmuxMode::default(), SmuxMode::Channels6);
}

// ============================================================================
// Config tests
// ============================================================================

#[test]
fn test_config_default() {
    let config = Config::default();

    assert_eq!(config.gain, Gain::X256);
    assert_eq!(config.atime, 29);
    assert_eq!(config.astep, 599);
    assert_eq!(config.smux_mode, SmuxMode::Channels18);
    assert_eq!(config.wtime, 0);
    assert!(!config.wait_enabled);
    assert!(!config.flicker_enabled);
}

#[test]
fn test_config_integration_time() {
    let config = Config::default();
    let time = config.integration_time_ms();

    // (29+1) * (599+1) * 2.78µs = 50.04ms
    assert!((time - 50.0).abs() < 1.0);
}

#[test]
fn test_config_integration_time_custom() {
    let config = Config {
        atime: 0,
        astep: 999,
        ..Default::default()
    };
    let time = config.integration_time_ms();

    // (0+1) * (999+1) * 2.78µs = 2.78ms
    assert!((time - 2.78).abs() < 0.1);
}

#[test]
fn test_config_full_scale() {
    let config = Config::default();
    let full_scale = config.full_scale();

    // (29+1) * (599+1) = 18000
    assert_eq!(full_scale, 18000);
}

#[test]
fn test_config_full_scale_max() {
    let config = Config {
        atime: 255,
        astep: 65534,
        ..Default::default()
    };
    let full_scale = config.full_scale();

    // Clamped to 65535
    assert_eq!(full_scale, 65535);
}

#[test]
fn test_config_set_integration_time() {
    let mut config = Config::default();
    config.set_integration_time_ms(100.0);

    // Should adjust atime to achieve ~100ms
    let actual_time = config.integration_time_ms();
    assert!((actual_time - 100.0).abs() < 5.0);
}

// ============================================================================
// Default address + Config
// ============================================================================

#[test]
fn test_default_i2c_address() {
    assert_eq!(as7343::I2C_ADDRESS, 0x39);
}

#[test]
fn test_config_default_and_mutation() {
    let mut config = Config::default();
    assert_eq!(config.gain, Gain::X256);

    config.gain = Gain::X16;
    assert_eq!(config.gain, Gain::X16);
}

// ============================================================================
// RawCounts tests
// ============================================================================

#[test]
fn test_raw_counts_basic() {
    let counts = RawCounts::new(1000);
    assert_eq!(counts.value(), 1000);
    assert!(!counts.is_zero());
    assert!(!counts.is_near_saturation());
}

#[test]
fn test_raw_counts_zero() {
    let counts = RawCounts::ZERO;
    assert_eq!(counts.value(), 0);
    assert!(counts.is_zero());
}

#[test]
fn test_raw_counts_max() {
    let counts = RawCounts::MAX;
    assert_eq!(counts.value(), 65535);
    assert!(counts.is_near_saturation());
}

#[test]
fn test_raw_counts_saturation_threshold() {
    // 95% of 65535 ≈ 62258
    let below = RawCounts::new(62000);
    let above = RawCounts::new(63000);

    assert!(!below.is_near_saturation());
    assert!(above.is_near_saturation());
}

#[test]
fn test_raw_counts_subtract_dark() {
    let reading = RawCounts::new(1000);
    let dark = RawCounts::new(100);

    let corrected = reading.subtract_dark(dark);
    assert_eq!(corrected.value(), 900);
}

#[test]
fn test_raw_counts_subtract_dark_underflow() {
    let reading = RawCounts::new(50);
    let dark = RawCounts::new(100);

    let corrected = reading.subtract_dark(dark);
    assert_eq!(corrected.value(), 0); // Saturates at zero
}

#[test]
fn test_raw_counts_permille() {
    let reading = RawCounts::new(500);
    let basic = RawCounts::new(1000);

    let permille = reading.permille_of(basic);
    assert_eq!(permille.value(), 500); // 50% = 500‰
}

#[test]
fn test_raw_counts_permille_above_reference() {
    let reading = RawCounts::new(1500);
    let basic = RawCounts::new(1000);

    let permille = reading.permille_of(basic);
    assert_eq!(permille.value(), 1500); // 150% = 1500‰
}

#[test]
fn test_raw_counts_permille_zero_reference() {
    let reading = RawCounts::new(1000);
    let basic = RawCounts::ZERO;

    let permille = reading.permille_of(basic);
    assert_eq!(permille.value(), 0); // Avoid division by zero
}

// ============================================================================
// PermilleOfBasic tests
// ============================================================================

#[test]
fn test_permille_reference() {
    assert_eq!(PermilleOfBasic::REFERENCE.value(), 1000);
}

#[test]
fn test_permille_near_reference() {
    let at_ref = PermilleOfBasic::REFERENCE;
    assert!(at_ref.is_near_reference());

    // 10% tolerance
    let low = PermilleOfBasic::ZERO;
    assert!(!low.is_near_reference());
}

// ============================================================================
// Channel tests
// ============================================================================

#[test]
fn test_channel_wavelengths() {
    assert_eq!(Channel::F1.peak_wavelength_nm(), Some(405));
    assert_eq!(Channel::F2.peak_wavelength_nm(), Some(425));
    assert_eq!(Channel::Fz.peak_wavelength_nm(), Some(450));
    assert_eq!(Channel::F3.peak_wavelength_nm(), Some(475));
    assert_eq!(Channel::F4.peak_wavelength_nm(), Some(515));
    assert_eq!(Channel::Fy.peak_wavelength_nm(), Some(555));
    assert_eq!(Channel::F5.peak_wavelength_nm(), Some(550));
    assert_eq!(Channel::Fxl.peak_wavelength_nm(), Some(600));
    assert_eq!(Channel::F6.peak_wavelength_nm(), Some(640));
    assert_eq!(Channel::F7.peak_wavelength_nm(), Some(690));
    assert_eq!(Channel::F8.peak_wavelength_nm(), Some(745));
    assert_eq!(Channel::Nir.peak_wavelength_nm(), Some(855));
    assert_eq!(Channel::Clear.peak_wavelength_nm(), None);
    assert_eq!(Channel::Flicker.peak_wavelength_nm(), None);
}

#[test]
fn test_channel_indices() {
    assert_eq!(Channel::F1.index(), 0);
    assert_eq!(Channel::F2.index(), 1);
    assert_eq!(Channel::Fz.index(), 2);
    assert_eq!(Channel::Nir.index(), 11);
    assert_eq!(Channel::Clear.index(), 12);
    assert_eq!(Channel::Flicker.index(), 13);
}

// ============================================================================
// ChannelData tests
// ============================================================================

#[test]
fn test_channel_data_as_array() {
    let data = ChannelData {
        f1: RawCounts::new(1),
        f2: RawCounts::new(2),
        fz: RawCounts::new(3),
        f3: RawCounts::new(4),
        f4: RawCounts::new(5),
        f5: RawCounts::new(6),
        fy: RawCounts::new(7),
        fxl: RawCounts::new(8),
        f6: RawCounts::new(9),
        f7: RawCounts::new(10),
        f8: RawCounts::new(11),
        nir: RawCounts::new(12),
        clear: RawCounts::new(13),
        flicker: RawCounts::new(14),
        gain: Gain::X256,
        saturated: false,
    };

    let arr = data.as_u16_array();
    assert_eq!(arr.len(), TOTAL_CHANNEL_COUNT);
    assert_eq!(arr[0], 1);
    assert_eq!(arr[13], 14);
}

#[test]
fn test_channel_data_spectral_ordered() {
    let data = ChannelData {
        f1: RawCounts::new(1),
        f2: RawCounts::new(2),
        fz: RawCounts::new(3),
        f3: RawCounts::new(4),
        f4: RawCounts::new(5),
        f5: RawCounts::new(6),
        fy: RawCounts::new(7),
        fxl: RawCounts::new(8),
        f6: RawCounts::new(9),
        f7: RawCounts::new(10),
        f8: RawCounts::new(11),
        nir: RawCounts::new(12),
        clear: RawCounts::new(13),
        flicker: RawCounts::new(14),
        gain: Gain::X256,
        saturated: false,
    };

    let spectral = data.spectral_ordered();
    assert_eq!(spectral.len(), SPECTRAL_CHANNEL_COUNT);
    // Excludes Clear and Flicker
    assert_eq!(spectral[0], 1);  // F1
    assert_eq!(spectral[11], 12); // NIR
}

#[test]
fn test_channel_data_get_by_channel() {
    let data = ChannelData {
        f1: RawCounts::new(100),
        fz: RawCounts::new(450),
        ..Default::default()
    };

    assert_eq!(data.get(Channel::F1).value(), 100);
    assert_eq!(data.get(Channel::Fz).value(), 450);
}

#[test]
fn test_channel_data_saturation_check() {
    let mut data = ChannelData::default();
    assert!(!data.any_near_saturation());

    data.f1 = RawCounts::new(65000);
    assert!(data.any_near_saturation());
}

#[test]
fn test_channel_data_zero_check() {
    let data = ChannelData::default();
    assert!(data.any_zero());

    let non_zero = ChannelData {
        f1: RawCounts::new(100),
        f2: RawCounts::new(100),
        fz: RawCounts::new(100),
        f3: RawCounts::new(100),
        f4: RawCounts::new(100),
        f5: RawCounts::new(100),
        fy: RawCounts::new(100),
        fxl: RawCounts::new(100),
        f6: RawCounts::new(100),
        f7: RawCounts::new(100),
        f8: RawCounts::new(100),
        nir: RawCounts::new(100),
        clear: RawCounts::new(100),
        flicker: RawCounts::new(100),
        gain: Gain::X256,
        saturated: false,
    };
    assert!(!non_zero.any_zero());
}

// ============================================================================
// AStatus tests
// ============================================================================

#[test]
fn test_astatus_parsing() {
    let status = AStatus::from_byte(0x09);
    assert_eq!(status.gain, Gain::X256);
    assert!(!status.saturated);
}

#[test]
fn test_astatus_saturated() {
    let status = AStatus::from_byte(0x89);
    assert_eq!(status.gain, Gain::X256);
    assert!(status.saturated);
}

#[test]
fn test_astatus_all_gains() {
    for gain_idx in 0..=12 {
        let status = AStatus::from_byte(gain_idx);
        let expected = Gain::from_raw(gain_idx).unwrap();
        assert_eq!(status.gain, expected);
    }
}

// ============================================================================
// SMUX cycle remap (ChannelData::from_hw_order)
// ============================================================================

#[test]
fn test_channel_data_from_hw_order() {
    // 18 raw ADC values in hardware (SMUX-cycle) order.
    let hw: [u16; 18] = [
        100, 200, 300, 400, 500, 600, // cycle 1: FZ, FY, FXL, NIR, Clear, Flicker
        110, 120, 130, 140, 500, 600, // cycle 2: F2, F3, F4, F6, Clear, Flicker
        150, 160, 170, 180, 500, 600, // cycle 3: F1, F7, F8, F5, Clear, Flicker
    ];

    let channels = ChannelData::from_hw_order(&hw, Gain::X256, false);

    // Check remapped values
    assert_eq!(channels.fz.value(), 100);
    assert_eq!(channels.fy.value(), 200);
    assert_eq!(channels.fxl.value(), 300);
    assert_eq!(channels.nir.value(), 400);
    assert_eq!(channels.f2.value(), 110);
    assert_eq!(channels.f3.value(), 120);
    assert_eq!(channels.f4.value(), 130);
    assert_eq!(channels.f6.value(), 140);
    assert_eq!(channels.f1.value(), 150);
    assert_eq!(channels.f7.value(), 160);
    assert_eq!(channels.f8.value(), 170);
    assert_eq!(channels.f5.value(), 180);

    // Clear and Flicker are averaged across 3 cycles
    assert_eq!(channels.clear.value(), 500);
    assert_eq!(channels.flicker.value(), 600);

    assert_eq!(channels.gain, Gain::X256);
    assert!(!channels.saturated);
}

// ============================================================================
// BasicCounts tests
// ============================================================================

#[test]
fn test_basic_counts_new() {
    let values = [100u16; TOTAL_CHANNEL_COUNT];
    let basic = BasicCounts::new(values);

    for ch in 0..TOTAL_CHANNEL_COUNT {
        assert_eq!(basic.as_array()[ch].value(), 100);
    }
}

#[test]
fn test_basic_counts_get_by_channel() {
    let mut values = [0u16; TOTAL_CHANNEL_COUNT];
    values[Channel::F1.index()] = 1000;
    values[Channel::Fz.index()] = 2000;

    let basic = BasicCounts::new(values);

    assert_eq!(basic.get(Channel::F1).value(), 1000);
    assert_eq!(basic.get(Channel::Fz).value(), 2000);
}

// ============================================================================
// Constants tests
// ============================================================================

#[test]
fn test_constants() {
    assert_eq!(SPECTRAL_CHANNEL_COUNT, 12);
    assert_eq!(TOTAL_CHANNEL_COUNT, 14);
    assert!((ASTEP_US - 2.78).abs() < 0.01);
}

#[test]
fn test_wavelengths() {
    assert_eq!(WAVELENGTHS_NM.len(), SPECTRAL_CHANNEL_COUNT);
    assert_eq!(WAVELENGTHS_NM[0], 405); // F1
    assert_eq!(WAVELENGTHS_NM[11], 855); // NIR
}
