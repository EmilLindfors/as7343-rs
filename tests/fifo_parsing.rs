//! Integration tests for FIFO data parsing
//!
//! These tests verify that the zero-copy FIFO parser correctly interprets
//! raw byte streams according to the configured FIFO_MAP settings.

use as7343::fifo_data_port::{AstatusField, FifoConfig, FifoSample};
use as7343::regs::fifo::{FifoCfg0, FifoMap};

// ============================================================================
// FifoConfig tests
// ============================================================================

#[test]
fn test_fifo_config_standard() {
    let config = FifoConfig::standard(1);
    assert_eq!(config.map.channel_count(), 6);
    assert!(!config.flicker.write_flicker);
    assert_eq!(config.bytes_per_sample(), 12);
}

#[test]
fn test_fifo_config_with_status() {
    let config = FifoConfig::with_status(1);
    assert!(config.map.astatus);
    assert_eq!(config.bytes_per_sample(), 13); // 1 status + 6*2 channels
}

#[test]
fn test_fifo_config_with_flicker() {
    let map = FifoMap::all_channels();
    let config = FifoConfig {
        map,
        flicker: FifoCfg0 { write_flicker: true },
        threshold: 6,
    };
    assert_eq!(config.bytes_per_sample(), 13); // 6*2 channels + 1 flicker
}

// ============================================================================
// FIFO parsing tests - basic channel data
// ============================================================================

#[test]
fn test_parse_single_sample_all_channels() {
    let config = FifoConfig::standard(1);

    // Create raw data: 6 channels, 2 bytes each (little-endian)
    // CH0=100, CH1=200, CH2=300, CH3=400, CH4=500, CH5=600
    let raw = [
        100, 0, // CH0 = 100
        200, 0, // CH1 = 200
        44, 1, // CH2 = 300 (0x012C)
        144, 1, // CH3 = 400 (0x0190)
        244, 1, // CH4 = 500 (0x01F4)
        88, 2, // CH5 = 600 (0x0258)
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    assert!(sample.astatus.is_none());
    assert_eq!(sample.channels.len(), 6);
    assert_eq!(sample.channels[0], 100);
    assert_eq!(sample.channels[1], 200);
    assert_eq!(sample.channels[2], 300);
    assert_eq!(sample.channels[3], 400);
    assert_eq!(sample.channels[4], 500);
    assert_eq!(sample.channels[5], 600);
    assert!(sample.flicker.is_none());

    // No more samples
    assert!(parser.next().is_none());
}

#[test]
fn test_parse_multiple_samples() {
    let config = FifoConfig::standard(1);

    // Two complete samples
    let raw = [
        // Sample 1: all channels = 100
        100, 0, 100, 0, 100, 0, 100, 0, 100, 0, 100, 0,
        // Sample 2: all channels = 200
        200, 0, 200, 0, 200, 0, 200, 0, 200, 0, 200, 0,
    ];

    let samples: Vec<FifoSample> = config.parse(&raw).collect();
    assert_eq!(samples.len(), 2);

    assert_eq!(samples[0].channels[0], 100);
    assert_eq!(samples[1].channels[0], 200);
}

#[test]
fn test_parse_with_astatus() {
    let config = FifoConfig::with_status(1);

    // ASTATUS byte + 6 channels
    let raw = [
        0x89, // ASTATUS: saturated=1, again_status=9 (X256)
        100, 0, // CH0
        200, 0, // CH1
        44, 1, // CH2
        144, 1, // CH3
        244, 1, // CH4
        88, 2, // CH5
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    let astatus = sample.astatus.expect("Should have ASTATUS");
    assert!(astatus.saturated);
    assert_eq!(astatus.again_status, 9);

    assert_eq!(sample.channels.len(), 6);
    assert_eq!(sample.channels[0], 100);
}

#[test]
fn test_parse_with_flicker() {
    let config = FifoConfig {
        map: FifoMap::all_channels(),
        flicker: FifoCfg0 { write_flicker: true },
        threshold: 6,
    };

    // 6 channels + flicker byte
    let raw = [
        100, 0, // CH0
        200, 0, // CH1
        44, 1, // CH2
        144, 1, // CH3
        244, 1, // CH4
        88, 2, // CH5
        0x42, // Flicker raw data
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    assert_eq!(sample.flicker, Some(0x42));
}

#[test]
fn test_parse_with_astatus_and_flicker() {
    let config = FifoConfig {
        map: FifoMap::all_channels_with_status(),
        flicker: FifoCfg0 { write_flicker: true },
        threshold: 6,
    };

    // ASTATUS + 6 channels + flicker
    let raw = [
        0x09, // ASTATUS: not saturated, again_status=9
        100, 0, // CH0
        200, 0, // CH1
        44, 1, // CH2
        144, 1, // CH3
        244, 1, // CH4
        88, 2, // CH5
        0x55, // Flicker
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    let astatus = sample.astatus.expect("Should have ASTATUS");
    assert!(!astatus.saturated);
    assert_eq!(astatus.again_status, 9);

    assert_eq!(sample.channels.len(), 6);
    assert_eq!(sample.flicker, Some(0x55));
}

// ============================================================================
// FIFO parsing tests - partial channel configurations
// ============================================================================

#[test]
fn test_parse_single_channel() {
    let config = FifoConfig {
        map: FifoMap::single(as7343::regs::fifo::FifoChannel::Ch0),
        flicker: FifoCfg0::default(),
        threshold: 1,
    };

    assert_eq!(config.bytes_per_sample(), 2);

    let raw = [
        0xE8, 0x03, // CH0 = 1000 (0x03E8)
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    assert_eq!(sample.channels.len(), 1);
    assert_eq!(sample.channels[0], 1000);
}

#[test]
fn test_parse_subset_of_channels() {
    // Only CH0, CH2, CH4 enabled
    let map = FifoMap {
        astatus: false,
        ch0: true,
        ch1: false,
        ch2: true,
        ch3: false,
        ch4: true,
        ch5: false,
    };

    let config = FifoConfig {
        map,
        flicker: FifoCfg0::default(),
        threshold: 3,
    };

    assert_eq!(config.bytes_per_sample(), 6); // 3 channels * 2 bytes

    let raw = [
        100, 0, // CH0
        200, 0, // CH2
        44, 1, // CH4
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    assert_eq!(sample.channels.len(), 3);
    assert_eq!(sample.channels[0], 100); // CH0
    assert_eq!(sample.channels[1], 200); // CH2
    assert_eq!(sample.channels[2], 300); // CH4
}

// ============================================================================
// FIFO parsing tests - edge cases
// ============================================================================

#[test]
fn test_parse_incomplete_sample() {
    let config = FifoConfig::standard(1);

    // Only 10 bytes, need 12 for a complete sample
    let raw = [100, 0, 200, 0, 44, 1, 144, 1, 244, 1];

    let mut parser = config.parse(&raw);
    assert!(parser.next().is_none());
    assert_eq!(parser.remaining(), 0);
    assert_eq!(parser.remaining_bytes(), 10);
}

#[test]
fn test_parse_empty_buffer() {
    let config = FifoConfig::standard(1);
    let raw: [u8; 0] = [];

    let mut parser = config.parse(&raw);
    assert!(parser.next().is_none());
    assert_eq!(parser.remaining(), 0);
}

#[test]
fn test_parse_trailing_bytes() {
    let config = FifoConfig::standard(1);

    // One complete sample (12 bytes) + 5 trailing bytes
    let raw = [
        100, 0, 100, 0, 100, 0, 100, 0, 100, 0, 100, 0, // Complete sample
        1, 2, 3, 4, 5, // Trailing bytes
    ];

    let mut parser = config.parse(&raw);

    // Should get exactly one sample
    let sample = parser.next().expect("Should parse one sample");
    assert_eq!(sample.channels.len(), 6);

    // Second iteration should return None
    assert!(parser.next().is_none());
    assert_eq!(parser.remaining_bytes(), 5);
}

#[test]
fn test_parser_remaining_count() {
    let config = FifoConfig::standard(1);

    // 3 complete samples = 36 bytes
    let raw = [0u8; 36];

    let parser = config.parse(&raw);
    assert_eq!(parser.remaining(), 3);
}

// ============================================================================
// AstatusField tests
// ============================================================================

#[test]
fn test_astatus_field_parsing() {
    // Not saturated, gain = X256 (index 9)
    let field = AstatusField::from_byte(0x09);
    assert!(!field.saturated);
    assert_eq!(field.again_status, 9);
}

#[test]
fn test_astatus_field_saturated() {
    // Saturated (bit 7 set), gain = X1 (index 1)
    let field = AstatusField::from_byte(0x81);
    assert!(field.saturated);
    assert_eq!(field.again_status, 1);
}

#[test]
fn test_astatus_field_all_gain_values() {
    for gain in 0..=12 {
        let field = AstatusField::from_byte(gain);
        assert_eq!(field.again_status, gain);
        assert!(!field.saturated);
    }
}

// ============================================================================
// Large buffer parsing tests
// ============================================================================

#[test]
fn test_parse_full_fifo() {
    let config = FifoConfig::standard(1);

    // Fill a 256-byte buffer (simulating full FIFO)
    let mut raw = [0u8; 256];

    // Fill with incrementing values for each sample
    for sample_idx in 0..21 {
        // 21 samples fit in 256 bytes (21 * 12 = 252)
        for ch in 0..6 {
            let offset = sample_idx * 12 + ch * 2;
            let value = (sample_idx * 6 + ch) as u16;
            raw[offset] = value as u8;
            raw[offset + 1] = (value >> 8) as u8;
        }
    }

    let samples: Vec<FifoSample> = config.parse(&raw).collect();
    assert_eq!(samples.len(), 21);

    // Verify first sample
    for ch in 0..6 {
        assert_eq!(samples[0].channels[ch], ch as u16);
    }

    // Verify last sample
    let last_sample = &samples[20];
    assert_eq!(last_sample.channels[0], 120); // 20 * 6 + 0
}

// ============================================================================
// Real-world data patterns
// ============================================================================

#[test]
fn test_parse_realistic_spectral_data() {
    let config = FifoConfig::with_status(1);

    // Simulated measurement: typical daylight spectrum
    // Lower values in blue, higher in green/yellow, moderate in red
    let raw = [
        0x09, // ASTATUS: not saturated, X256 gain
        0x20, 0x03, // CH0 (FZ - 450nm blue): 800
        0x90, 0x01, // CH1 (FY - 555nm green): 400
        0xC8, 0x00, // CH2 (FXL - 600nm orange): 200
        0x2C, 0x01, // CH3 (NIR - 855nm): 300
        0x58, 0x02, // CH4 (Clear): 600
        0x64, 0x00, // CH5 (Flicker): 100
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    let astatus = sample.astatus.expect("Should have ASTATUS");
    assert!(!astatus.saturated);

    // Verify spectral shape
    assert_eq!(sample.channels[0], 800); // Blue
    assert_eq!(sample.channels[1], 400); // Green
    assert_eq!(sample.channels[2], 200); // Orange
    assert_eq!(sample.channels[3], 300); // NIR
    assert_eq!(sample.channels[4], 600); // Clear
    assert_eq!(sample.channels[5], 100); // Flicker
}

#[test]
fn test_parse_saturated_sample() {
    let config = FifoConfig::with_status(1);

    // Saturated measurement - bright light
    let raw = [
        0x89, // ASTATUS: saturated, X256 gain
        0xFF, 0xFF, // CH0: max value
        0xFF, 0xFF, // CH1: max value
        0xFF, 0xFF, // CH2: max value
        0xFF, 0xFF, // CH3: max value
        0xFF, 0xFF, // CH4: max value
        0xFF, 0xFF, // CH5: max value
    ];

    let mut parser = config.parse(&raw);
    let sample = parser.next().expect("Should parse one sample");

    let astatus = sample.astatus.expect("Should have ASTATUS");
    assert!(astatus.saturated);

    for ch in 0..6 {
        assert_eq!(sample.channels[ch], 65535);
    }
}
