//! Wire format for transmitting spectral data over USB/serial
//!
//! This module provides COBS-framed, zerocopy-compatible packet structures
//! for efficient transmission of AS7343 spectral readings over byte streams
//! (USB CDC, UART, etc.).
//!
//! # Protocol
//!
//! Each packet is COBS-encoded with a trailing 0x00 delimiter:
//!
//! ```text
//! [COBS-encoded payload][0x00]
//! ```
//!
//! The payload before encoding contains:
//! - 1 byte: packet type
//! - N bytes: type-specific data (zerocopy layout)
//! - 2 bytes: CRC-16 (optional, for noisy links)
//!
//! # Packet Types
//!
//! - [`SpectralPacket`] (0x01): Full 18-channel spectral reading
//! - [`CompactPacket`] (0x02): 6-channel FIFO sample
//! - [`StatusPacket`] (0x03): Sensor status and configuration
//! - [`CommandPacket`] (0x05): Host → device configuration command
//! - [`CalibrationPacket`] (0x08): Calibration coefficients (storable in flash)
//! - [`ChangeEventPacket`] (0x09): Device → host config-change push (changed-field
//!   bitmask + new config snapshot)
//! - [`DbQueryPacket`] (0x0A): Host → device request to replay stored spectral
//!   history from flash
//! - History record (0x0B): a stored [`SpectralPacket`] replayed from flash in
//!   response to a [`DbQueryPacket`] (identical 40-byte layout, distinct type byte
//!   so consumers can tell replayed records from the live stream)
//! - [`IdentityPacket`] (0x0C): Device → host identity & provenance — assigned
//!   sensor UUID, board hardware id, firmware id, and persistent boot counter
//!
//! # Example
//!
//! ```ignore
//! use as7343::wire::{SpectralPacket, encode_packet};
//!
//! // Create packet from raw sensor data
//! let packet = SpectralPacket::from_raw(&raw_data);
//!
//! // Encode for transmission
//! let mut buf = [0u8; 64];
//! let len = encode_packet(&packet, &mut buf)?;
//!
//! // Send over USB
//! usb.write(&buf[..len])?;
//! ```

use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

use crate::core::calibration::Calibration;
use crate::core::config::{Gain, SmuxMode};
use crate::core::data::{BasicCounts, RawCounts, TOTAL_CHANNEL_COUNT};
use crate::regs::led::{Led, LedCurrent};

// ============================================================================
// Packet type identifiers
// ============================================================================

/// Packet type byte values
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketType {
    /// Full 18-channel spectral reading (37 bytes payload)
    Spectral = 0x01,
    /// Compact 6-channel FIFO sample (13 bytes payload)
    Compact = 0x02,
    /// Sensor status and configuration (16 bytes payload)
    Status = 0x03,
    /// Command/maintenance acknowledgment (see [`AckPacket`])
    Ack = 0x04,
    /// Host → device command (12 bytes payload)
    Command = 0x05,
    /// Periodic device diagnostics / flash-DB telemetry (see [`DiagPacket`])
    Diag = 0x06,
    /// Host → device database maintenance action (see [`DbCommandPacket`])
    DbCommand = 0x07,
    /// Calibration coefficients (see [`CalibrationPacket`])
    Calibration = 0x08,
    /// Device → host config-change notification (see [`ChangeEventPacket`])
    ConfigChanged = 0x09,
    /// Host → device history replay request (see [`DbQueryPacket`])
    DbQuery = 0x0A,
    /// Device → host replayed stored spectral record (same layout as
    /// [`SpectralPacket`], distinct type byte — see [`DbQueryPacket`]).
    History = 0x0B,
    /// Device → host identity & provenance (see [`IdentityPacket`])
    Identity = 0x0C,
    /// Device → host generic sensor reading envelope (see [`ReadingView`]):
    /// `sensor_id` + `payload_kind` header followed by a sensor-specific payload.
    /// Carries any sensor's live readings, distinguished by id — the
    /// multi-sensor generalisation of [`Spectral`](Self::Spectral).
    Reading = 0x10,
    /// Device → host replayed stored reading (same envelope as
    /// [`Reading`](Self::Reading), distinct type byte — the multi-sensor
    /// generalisation of [`History`](Self::History)).
    ReadingHistory = 0x11,
    /// Error report (variable payload)
    Error = 0xFF,
}

impl PacketType {
    /// Parse from raw byte
    pub fn from_byte(b: u8) -> Option<Self> {
        match b {
            0x01 => Some(Self::Spectral),
            0x02 => Some(Self::Compact),
            0x03 => Some(Self::Status),
            0x04 => Some(Self::Ack),
            0x05 => Some(Self::Command),
            0x06 => Some(Self::Diag),
            0x07 => Some(Self::DbCommand),
            0x08 => Some(Self::Calibration),
            0x09 => Some(Self::ConfigChanged),
            0x0A => Some(Self::DbQuery),
            0x0B => Some(Self::History),
            0x0C => Some(Self::Identity),
            0x10 => Some(Self::Reading),
            0x11 => Some(Self::ReadingHistory),
            0xFF => Some(Self::Error),
            _ => None,
        }
    }
}

/// Fixed header length of a [`PacketType::Reading`] envelope: `type(1)` +
/// `sensor_id(2 LE)` + `seq(2 LE)` + `payload_kind(1)` + `len(1)`.
pub const READING_HEADER_LEN: usize = 7;

/// Payload-kind tags for a [`PacketType::Reading`] envelope — how the host
/// interprets the payload. Shared so firmware and host agree on the meaning.
pub mod reading_kind {
    /// 18-channel spectral payload: the payload bytes are a verbatim
    /// [`SpectralPacket`](super::SpectralPacket), so the host's existing spectral
    /// decode is reused behind the envelope.
    pub const SPECTRAL18: u8 = 1;
    /// Scalar temperature payload (added with the on-die temperature sensor).
    pub const TEMPERATURE: u8 = 2;
}

// ============================================================================
// Spectral packet — full 18-channel reading
// ============================================================================

/// Full spectral reading packet (18 channels + metadata).
///
/// This is a wire-format structure that can be directly transmitted
/// after COBS encoding. The layout is packed for minimal overhead.
///
/// Total size: 40 bytes (1 type + 1 status + 2 seq + 36 data)
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct SpectralPacket {
    /// Packet type identifier (always 0x01)
    pub packet_type: u8,
    /// ASTATUS register (gain + saturation flag)
    pub astatus: u8,
    /// Sequence number for packet ordering/loss detection
    pub sequence: u16,
    /// 18 channels as little-endian u16 values
    pub channels: [u16; 18],
}

// Compile-time size verification
const _: () = assert!(core::mem::size_of::<SpectralPacket>() == 40);

impl SpectralPacket {
    /// Create from raw spectral data
    pub fn new(astatus: u8, channels: &[u16; 18], sequence: u16) -> Self {
        Self {
            packet_type: PacketType::Spectral as u8,
            astatus,
            sequence: sequence.to_le(),
            channels: *channels,
        }
    }

    /// Create from a SpectralDataRaw reference
    pub fn from_raw(raw: &crate::core::data::SpectralDataRaw, sequence: u16) -> Self {
        let mut channels = [0u16; 18];
        for (i, ch) in raw.channels.iter().enumerate() {
            channels[i] = ch.get();
        }
        Self::new(raw.astatus, &channels, sequence)
    }

    /// Get sequence number (host byte order)
    pub fn sequence(&self) -> u16 {
        u16::from_le(self.sequence)
    }

    /// Get channel value by index
    pub fn channel(&self, index: usize) -> Option<u16> {
        if index < 18 {
            // Safe: copy value to avoid unaligned reference from packed struct
            Some(self.channels[index])
        } else {
            None
        }
    }
}

// ============================================================================
// Compact packet — 6-channel FIFO sample
// ============================================================================

/// Compact 6-channel packet for FIFO streaming.
///
/// Used when streaming at high rates with reduced channel count.
/// Total size: 16 bytes (1 type + 1 status + 2 seq + 12 data)
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct CompactPacket {
    /// Packet type identifier (always 0x02)
    pub packet_type: u8,
    /// ASTATUS or FIFO status byte
    pub status: u8,
    /// Sequence number
    pub sequence: u16,
    /// 6 channels as little-endian u16 values
    pub channels: [u16; 6],
}

const _: () = assert!(core::mem::size_of::<CompactPacket>() == 16);

impl CompactPacket {
    /// Create a new compact packet
    pub fn new(status: u8, channels: &[u16; 6], sequence: u16) -> Self {
        Self {
            packet_type: PacketType::Compact as u8,
            status,
            sequence: sequence.to_le(),
            channels: *channels,
        }
    }

    /// Create from FIFO sample data
    pub fn from_fifo_sample(sample: &crate::fifo_data_port::FifoSample, sequence: u16) -> Self {
        let mut channels = [0u16; 6];
        let len = sample.channels.len().min(6);
        channels[..len].copy_from_slice(&sample.channels[..len]);
        Self::new(0, &channels, sequence)
    }

    /// Get sequence number (host byte order)
    pub fn sequence(&self) -> u16 {
        u16::from_le(self.sequence)
    }
}

// ============================================================================
// Status packet — sensor configuration
// ============================================================================

/// Sensor status and configuration packet.
///
/// Total size: 16 bytes
///
/// ```text
/// Offset  Field              Type   Notes
/// [0]     packet_type        u8     Always 0x03
/// [1]     device_id          u8     0x81
/// [2]     gain               u8     Current gain discriminant
/// [3]     state              u8     0=boot,1=init,2=fail,3=run
/// [4]     atime              u8
/// [5]     led_on             u8     0/1
/// [6–7]   astep              u16    (LE)
/// [8–11]  integration_time   u32    Microseconds (LE)
/// [12]    led_current        u8     Raw 0–127
/// [13]    smux_mode          u8     0/2/3
/// [14]    wtime              u8
/// [15]    flags              u8     bit0=wait_enable, bit1=board_led
/// ```
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct StatusPacket {
    /// Packet type identifier (always 0x03)
    pub packet_type: u8,
    /// Device ID (should be 0x81)
    pub device_id: u8,
    /// Current gain setting (AGAIN register value)
    pub gain: u8,
    /// Sensor state (0=boot, 1=init, 2=fail, 3=run)
    pub state: u8,
    /// ATIME register value
    pub atime: u8,
    /// AS7343 LED on/off (0/1)
    pub led_on: u8,
    /// ASTEP register value (16-bit, LE)
    pub astep: u16,
    /// Integration time in microseconds (LE)
    pub integration_time_us: u32,
    /// LED drive current raw value (0–127)
    pub led_current: u8,
    /// SMUX mode (0=6ch, 2=12ch, 3=18ch)
    pub smux_mode: u8,
    /// Wait time register value
    pub wtime: u8,
    /// Flags: bit0=wait_enable, bit1=board_led
    pub flags: u8,
}

const _: () = assert!(core::mem::size_of::<StatusPacket>() == 16);

impl StatusPacket {
    /// Flag bit: wait time enabled
    pub const FLAG_WAIT_ENABLE: u8 = 1 << 0;
    /// Flag bit: board LED on
    pub const FLAG_BOARD_LED: u8 = 1 << 1;

    /// Create a new status packet (basic fields, extended fields zeroed)
    pub fn new(device_id: u8, gain: u8, state: u8, atime: u8, astep: u16) -> Self {
        let integration_time_us = crate::regs::addresses::AstepReg::integration_time_us(atime, astep);
        Self {
            packet_type: PacketType::Status as u8,
            device_id,
            gain,
            state,
            atime,
            led_on: 0,
            astep: astep.to_le(),
            integration_time_us: integration_time_us.to_le(),
            led_current: 0,
            smux_mode: 0,
            wtime: 0,
            flags: 0,
        }
    }

    /// Create a full status packet with all fields
    pub fn new_full(
        device_id: u8,
        gain: u8,
        state: u8,
        atime: u8,
        astep: u16,
        led_on: u8,
        led_current: u8,
        smux_mode: u8,
        wtime: u8,
        wait_enable: bool,
        board_led: bool,
    ) -> Self {
        let integration_time_us = crate::regs::addresses::AstepReg::integration_time_us(atime, astep);
        let mut flags = 0u8;
        if wait_enable {
            flags |= Self::FLAG_WAIT_ENABLE;
        }
        if board_led {
            flags |= Self::FLAG_BOARD_LED;
        }
        Self {
            packet_type: PacketType::Status as u8,
            device_id,
            gain,
            state,
            atime,
            led_on,
            astep: astep.to_le(),
            integration_time_us: integration_time_us.to_le(),
            led_current,
            smux_mode,
            wtime,
            flags,
        }
    }

    /// Whether wait time is enabled (from flags)
    pub fn wait_enabled(&self) -> bool {
        self.flags & Self::FLAG_WAIT_ENABLE != 0
    }

    /// Whether the board LED is on (from flags)
    pub fn board_led_on(&self) -> bool {
        self.flags & Self::FLAG_BOARD_LED != 0
    }
}

// ============================================================================
// Command packet — host → device configuration
// ============================================================================

/// Host-to-device configuration command.
///
/// Sentinel values (0xFF for u8 fields, 0xFFFF for u16 fields) mean
/// "don't change this setting".
///
/// Total size: 12 bytes
///
/// ```text
/// Offset  Field          Type   Sentinel    Notes
/// [0]     packet_type    u8     —           Always 0x05
/// [1]     gain           u8     0xFF        Gain discriminant 0–12
/// [2]     atime          u8     0xFF        ATIME register
/// [3]     led_on         u8     0xFF        0=off, 1=on (AS7343 LDR LED)
/// [4–5]   astep          u16    0xFFFF      ASTEP register (LE)
/// [6]     led_current    u8     0xFF        Raw 0–127 → 4+(N×2) mA
/// [7]     smux_mode      u8     0xFF        0/2/3 = 6/12/18 channels
/// [8]     wtime          u8     0xFF        Wait register 0–255
/// [9]     wait_enable    u8     0xFF        0=disable, 1=enable
/// [10]    board_led      u8     0xFF        0=off, 1=on (GPIO25)
/// [11]    _reserved      u8     —           Padding
/// ```
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct CommandPacket {
    /// Packet type identifier (always 0x05)
    pub packet_type: u8,
    /// Gain discriminant (0–12), 0xFF = no change
    pub gain: u8,
    /// ATIME register value, 0xFF = no change
    pub atime: u8,
    /// AS7343 LED on/off (0=off, 1=on), 0xFF = no change
    pub led_on: u8,
    /// ASTEP register value (LE), 0xFFFF = no change
    pub astep: u16,
    /// LED drive current raw value (0–127), 0xFF = no change
    pub led_current: u8,
    /// SMUX mode (0=6ch, 2=12ch, 3=18ch), 0xFF = no change
    pub smux_mode: u8,
    /// Wait time register (0–255), 0xFF = no change
    pub wtime: u8,
    /// Wait enable (0=disable, 1=enable), 0xFF = no change
    pub wait_enable: u8,
    /// Board LED on/off (0=off, 1=on), 0xFF = no change
    pub board_led: u8,
    /// Reserved/padding
    pub _reserved: u8,
}

const _: () = assert!(core::mem::size_of::<CommandPacket>() == 12);

impl CommandPacket {
    /// "No change" sentinel for u8 fields
    pub const NO_CHANGE_U8: u8 = 0xFF;
    /// "No change" sentinel for u16 fields
    pub const NO_CHANGE_U16: u16 = 0xFFFF;

    /// Create a command packet with all fields.
    ///
    /// Use `NO_CHANGE_U8` / `NO_CHANGE_U16` for fields that should not change.
    pub fn new(
        gain: u8,
        atime: u8,
        astep: u16,
        led_on: u8,
        led_current: u8,
        smux_mode: u8,
        wtime: u8,
        wait_enable: u8,
        board_led: u8,
    ) -> Self {
        Self {
            packet_type: PacketType::Command as u8,
            gain,
            atime,
            led_on,
            astep: astep.to_le(),
            led_current,
            smux_mode,
            wtime,
            wait_enable,
            board_led,
            _reserved: 0,
        }
    }

    /// Create a simple command affecting only gain, atime, and astep.
    ///
    /// All other fields are set to NO_CHANGE.
    pub fn new_simple(gain: u8, atime: u8, astep: u16) -> Self {
        Self::new(
            gain,
            atime,
            astep,
            Self::NO_CHANGE_U8,
            Self::NO_CHANGE_U8,
            Self::NO_CHANGE_U8,
            Self::NO_CHANGE_U8,
            Self::NO_CHANGE_U8,
            Self::NO_CHANGE_U8,
        )
    }

    /// Whether the gain field carries a real value
    pub fn has_gain(&self) -> bool {
        self.gain != Self::NO_CHANGE_U8
    }

    /// Whether the atime field carries a real value
    pub fn has_atime(&self) -> bool {
        self.atime != Self::NO_CHANGE_U8
    }

    /// Whether the astep field carries a real value
    pub fn has_astep(&self) -> bool {
        u16::from_le(self.astep) != Self::NO_CHANGE_U16
    }

    /// Whether the led_on field carries a real value
    pub fn has_led_on(&self) -> bool {
        self.led_on != Self::NO_CHANGE_U8
    }

    /// Whether the led_current field carries a real value
    pub fn has_led_current(&self) -> bool {
        self.led_current != Self::NO_CHANGE_U8
    }

    /// Whether the smux_mode field carries a real value
    pub fn has_smux_mode(&self) -> bool {
        self.smux_mode != Self::NO_CHANGE_U8
    }

    /// Whether the wtime field carries a real value
    pub fn has_wtime(&self) -> bool {
        self.wtime != Self::NO_CHANGE_U8
    }

    /// Whether the wait_enable field carries a real value
    pub fn has_wait_enable(&self) -> bool {
        self.wait_enable != Self::NO_CHANGE_U8
    }

    /// Whether the board_led field carries a real value
    pub fn has_board_led(&self) -> bool {
        self.board_led != Self::NO_CHANGE_U8
    }

    /// Get ASTEP in host byte order
    pub fn astep(&self) -> u16 {
        u16::from_le(self.astep)
    }
}

// ============================================================================
// Diag packet — periodic device diagnostics / flash-DB telemetry
// ============================================================================

/// Periodic device telemetry: flash database usage and wear, plus uptime.
///
/// Emitted by the device alongside the status heartbeat so any host tool can
/// read "how much flash is left" without a round-trip. All multi-byte fields are
/// little-endian on the wire; use the accessor methods for host byte order.
///
/// Total size: 38 bytes.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct DiagPacket {
    /// Packet type identifier (always 0x06)
    pub packet_type: u8,
    /// Reserved/padding
    pub _reserved: u8,
    /// Sectors in use (active + sealed), LE
    pub used_sectors: u16,
    /// Erased sectors available, LE
    pub free_sectors: u16,
    /// Reserved sectors held for compaction headroom, LE
    pub reserved_sectors: u16,
    /// Total sectors in the DB region, LE
    pub sector_count: u16,
    /// Total valid entries across all sectors, LE
    pub total_entries: u32,
    /// Minimum sector erase count (wear), LE
    pub min_erase_count: u32,
    /// Maximum sector erase count (wear), LE
    pub max_erase_count: u32,
    /// Spectral records written this session, LE
    pub spectral_writes: u32,
    /// Device uptime in milliseconds, LE
    pub uptime_ms: u32,
    /// Sum of all sector erase counts (total wear), LE
    pub total_erase_count: u64,
}

const _: () = assert!(core::mem::size_of::<DiagPacket>() == 38);

impl DiagPacket {
    /// Bytes per flash sector (RP2350 erase block).
    pub const SECTOR_BYTES: u32 = 4096;

    /// Create a diagnostics packet. All values are in host byte order and stored
    /// little-endian.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        used_sectors: u16,
        free_sectors: u16,
        reserved_sectors: u16,
        sector_count: u16,
        total_entries: u32,
        min_erase_count: u32,
        max_erase_count: u32,
        spectral_writes: u32,
        uptime_ms: u32,
        total_erase_count: u64,
    ) -> Self {
        Self {
            packet_type: PacketType::Diag as u8,
            _reserved: 0,
            used_sectors: used_sectors.to_le(),
            free_sectors: free_sectors.to_le(),
            reserved_sectors: reserved_sectors.to_le(),
            sector_count: sector_count.to_le(),
            total_entries: total_entries.to_le(),
            min_erase_count: min_erase_count.to_le(),
            max_erase_count: max_erase_count.to_le(),
            spectral_writes: spectral_writes.to_le(),
            uptime_ms: uptime_ms.to_le(),
            total_erase_count: total_erase_count.to_le(),
        }
    }

    /// Sectors in use (host byte order).
    pub fn used_sectors(&self) -> u16 {
        u16::from_le(self.used_sectors)
    }
    /// Free (erased) sectors (host byte order).
    pub fn free_sectors(&self) -> u16 {
        u16::from_le(self.free_sectors)
    }
    /// Reserved sectors (host byte order).
    pub fn reserved_sectors(&self) -> u16 {
        u16::from_le(self.reserved_sectors)
    }
    /// Total sectors in the DB region (host byte order).
    pub fn sector_count(&self) -> u16 {
        u16::from_le(self.sector_count)
    }
    /// Total valid entries (host byte order).
    pub fn total_entries(&self) -> u32 {
        u32::from_le(self.total_entries)
    }
    /// Minimum sector erase count (host byte order).
    pub fn min_erase_count(&self) -> u32 {
        u32::from_le(self.min_erase_count)
    }
    /// Maximum sector erase count (host byte order).
    pub fn max_erase_count(&self) -> u32 {
        u32::from_le(self.max_erase_count)
    }
    /// Spectral records written this session (host byte order).
    pub fn spectral_writes(&self) -> u32 {
        u32::from_le(self.spectral_writes)
    }
    /// Device uptime in milliseconds (host byte order).
    pub fn uptime_ms(&self) -> u32 {
        u32::from_le(self.uptime_ms)
    }
    /// Total sector erase count (host byte order).
    pub fn total_erase_count(&self) -> u64 {
        u64::from_le(self.total_erase_count)
    }

    /// Bytes free for new entries: `(free_sectors - reserved_sectors) * SECTOR_BYTES`.
    pub fn free_bytes(&self) -> u32 {
        self.free_sectors().saturating_sub(self.reserved_sectors()) as u32 * Self::SECTOR_BYTES
    }
}

// ============================================================================
// DbCommand packet — host → device database maintenance
// ============================================================================

/// Host-to-device database maintenance action.
///
/// Total size: 4 bytes.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct DbCommandPacket {
    /// Packet type identifier (always 0x07)
    pub packet_type: u8,
    /// Action: see `ACTION_*` constants
    pub action: u8,
    /// Action argument (e.g. compact sector count), LE; ignored otherwise
    pub arg: u16,
}

const _: () = assert!(core::mem::size_of::<DbCommandPacket>() == 4);

impl DbCommandPacket {
    /// Flush the page buffer to flash.
    pub const ACTION_SYNC: u8 = 0;
    /// Erase the oldest `arg` sealed sectors.
    pub const ACTION_COMPACT: u8 = 1;
    /// Erase all sectors (destructive: wipes data and persisted config).
    pub const ACTION_FORMAT: u8 = 2;

    /// Create a maintenance command.
    pub fn new(action: u8, arg: u16) -> Self {
        Self {
            packet_type: PacketType::DbCommand as u8,
            action,
            arg: arg.to_le(),
        }
    }

    /// Action argument in host byte order.
    pub fn arg(&self) -> u16 {
        u16::from_le(self.arg)
    }
}

// ============================================================================
// Ack packet — device → host command/maintenance result
// ============================================================================

/// Device acknowledgment for a command or maintenance action.
///
/// Total size: 4 bytes.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct AckPacket {
    /// Packet type identifier (always 0x04)
    pub packet_type: u8,
    /// Echoes what is being acknowledged (e.g. the DbCommand action byte)
    pub ref_type: u8,
    /// Result code: 0 = success, non-zero = error
    pub code: u8,
    /// Reserved/padding
    pub _reserved: u8,
}

const _: () = assert!(core::mem::size_of::<AckPacket>() == 4);

impl AckPacket {
    /// Success result code.
    pub const CODE_OK: u8 = 0;

    /// Create an acknowledgment.
    pub fn new(ref_type: u8, code: u8) -> Self {
        Self {
            packet_type: PacketType::Ack as u8,
            ref_type,
            code,
            _reserved: 0,
        }
    }

    /// Whether the acknowledged action succeeded.
    pub fn is_ok(&self) -> bool {
        self.code == Self::CODE_OK
    }
}

// ============================================================================
// DbQuery packet — host → device spectral-history replay request
// ============================================================================

/// Host-to-device request to replay stored spectral records from flash.
///
/// The device answers by streaming the `max_count` most-recent stored
/// [`SpectralPacket`]s, re-tagged with [`PacketType::History`] (`0x0B`) so the
/// host can distinguish them from the live stream, followed by an [`AckPacket`]
/// whose `ref_type` is [`PacketType::DbQuery`] (`0x0A`) as an end-of-replay
/// marker (its `code` carries the number of records sent).
///
/// Total size: 4 bytes.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct DbQueryPacket {
    /// Packet type identifier (always 0x0A)
    pub packet_type: u8,
    /// Reserved/padding
    pub _reserved: u8,
    /// Maximum number of most-recent records to replay, LE (0 = device default
    /// cap). The device additionally clamps this to its own replay-buffer size.
    pub max_count: u16,
}

const _: () = assert!(core::mem::size_of::<DbQueryPacket>() == 4);

impl DbQueryPacket {
    /// Create a replay request for the `max_count` most-recent records
    /// (`0` = the device's default cap).
    pub fn new(max_count: u16) -> Self {
        Self {
            packet_type: PacketType::DbQuery as u8,
            _reserved: 0,
            max_count: max_count.to_le(),
        }
    }

    /// Requested record count in host byte order.
    pub fn max_count(&self) -> u16 {
        u16::from_le(self.max_count)
    }
}

// ============================================================================
// Identity packet — device → host identity & provenance
// ============================================================================

/// Device identity and provenance, emitted on connect and periodically.
///
/// The AS7343 has no unique serial (its `ID` register is a fixed part number), and
/// the controller has no wall clock, so correctness on the host side relies on the
/// device reporting *who it is* and *which session this is*:
///
/// - `sensor_uuid` — an **assigned** 16-byte identity, persisted on-device and
///   written once; all-zero means unprovisioned. Survives a sensor swap on the same
///   board (unlike `board_uid`).
/// - `board_uid` — the board's hardware-unique QSPI flash id (zero provisioning).
/// - `firmware_id` — a compiled-in build identifier; a change means the device was
///   **reflashed**.
/// - `boot_counter` — a persistent counter incremented once per power-on; a change
///   means the device **rebooted**. Together with the firmware id and the live
///   config, it is the host's segment-boundary signal for resetting baselines.
///
/// All multi-byte fields are little-endian on the wire; use the accessors for host
/// byte order.
///
/// Total size: 36 bytes.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct IdentityPacket {
    /// Packet type identifier (always 0x0C)
    pub packet_type: u8,
    /// Reserved/padding
    pub _reserved: u8,
    /// On-device DB record schema version, LE
    pub db_schema_version: u16,
    /// Firmware build identifier (e.g. git short hash as hex), LE
    pub firmware_id: u32,
    /// Persistent boot counter — increments once per power-on, LE
    pub boot_counter: u32,
    /// Assigned 16-byte sensor identity (all-zero = unprovisioned)
    pub sensor_uuid: [u8; 16],
    /// Board hardware-unique id (e.g. RP2350 OTP chip id, or QSPI flash RUID)
    pub board_uid: [u8; 8],
}

const _: () = assert!(core::mem::size_of::<IdentityPacket>() == 36);

impl IdentityPacket {
    /// Create an identity packet. All scalar values are in host byte order and
    /// stored little-endian; the byte-array ids are stored verbatim.
    pub fn new(
        sensor_uuid: [u8; 16],
        board_uid: [u8; 8],
        firmware_id: u32,
        boot_counter: u32,
        db_schema_version: u16,
    ) -> Self {
        Self {
            packet_type: PacketType::Identity as u8,
            _reserved: 0,
            db_schema_version: db_schema_version.to_le(),
            firmware_id: firmware_id.to_le(),
            boot_counter: boot_counter.to_le(),
            sensor_uuid,
            board_uid,
        }
    }

    /// Firmware build identifier (host byte order).
    pub fn firmware_id(&self) -> u32 {
        u32::from_le(self.firmware_id)
    }

    /// Persistent boot counter (host byte order).
    pub fn boot_counter(&self) -> u32 {
        u32::from_le(self.boot_counter)
    }

    /// On-device DB schema version (host byte order).
    pub fn db_schema_version(&self) -> u16 {
        u16::from_le(self.db_schema_version)
    }

    /// Whether the device is carrying an assigned (non-zero) sensor UUID.
    pub fn is_provisioned(&self) -> bool {
        self.sensor_uuid != [0u8; 16]
    }
}

// ============================================================================
// Calibration packet — calibration coefficients (transmit + flash storage)
// ============================================================================

/// Calibration coefficients in wire/flash form.
///
/// Carries the per-channel dark offsets and dark-corrected white reference of a
/// [`Calibration`], in canonical channel order
/// (F1, F2, FZ, F3, F4, F5, FY, FXL, F6, F7, F8, NIR, Clear, Flicker), plus the
/// gain/ATIME/ASTEP the calibration was taken at.
///
/// The layout is `repr(C, packed)`, exactly 62 bytes, and implements the
/// zerocopy traits, so it can be transmitted after COBS framing or persisted
/// directly to a byte-oriented store (wrap it in a local newtype to attach a
/// storage id).
///
/// At 62 bytes it COBS-encodes to exactly 64 (62 + 1 overhead + 1 delimiter),
/// so it fits a single USB full-speed bulk packet — no multi-packet framing on
/// the device side. A calibration is a one-shot blob, not a stream, so there is
/// deliberately no sequence number.
///
/// Total size: 62 bytes (6 header + 28 dark + 28 white).
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct CalibrationPacket {
    /// Packet type identifier (always 0x08)
    pub packet_type: u8,
    /// Flags: bit0 = valid (see [`FLAG_VALID`](Self::FLAG_VALID))
    pub flags: u8,
    /// Gain discriminant (0–12) the calibration was captured at
    pub gain: u8,
    /// ATIME the calibration was captured at
    pub atime: u8,
    /// ASTEP the calibration was captured at, LE
    pub astep: u16,
    /// Per-channel dark offsets, LE, canonical order
    pub dark: [u16; TOTAL_CHANNEL_COUNT],
    /// Per-channel dark-corrected white reference, LE, canonical order
    pub white: [u16; TOTAL_CHANNEL_COUNT],
}

const _: () = assert!(core::mem::size_of::<CalibrationPacket>() == 62);

impl CalibrationPacket {
    /// `flags` bit indicating the calibration is valid.
    pub const FLAG_VALID: u8 = 1 << 0;

    /// Build a wire packet from a [`Calibration`].
    pub fn from_calibration(cal: &Calibration) -> Self {
        let dark_src = cal.dark();
        let white_src = cal.white().as_array();

        let mut dark = [0u16; TOTAL_CHANNEL_COUNT];
        let mut white = [0u16; TOTAL_CHANNEL_COUNT];
        for i in 0..TOTAL_CHANNEL_COUNT {
            dark[i] = dark_src[i].value().to_le();
            white[i] = white_src[i].value().to_le();
        }

        Self {
            packet_type: PacketType::Calibration as u8,
            flags: if cal.is_valid() { Self::FLAG_VALID } else { 0 },
            gain: cal.gain_raw(),
            atime: cal.atime(),
            astep: cal.astep().to_le(),
            dark,
            white,
        }
    }

    /// Reconstruct a [`Calibration`] from this packet.
    pub fn to_calibration(&self) -> Calibration {
        let mut dark = [RawCounts::ZERO; TOTAL_CHANNEL_COUNT];
        let mut white = [0u16; TOTAL_CHANNEL_COUNT];
        for i in 0..TOTAL_CHANNEL_COUNT {
            // Copy packed array elements by value (no reference into packed field).
            dark[i] = RawCounts::new(u16::from_le(self.dark[i]));
            white[i] = u16::from_le(self.white[i]);
        }
        Calibration::from_parts(
            dark,
            BasicCounts::new(white),
            self.gain,
            self.atime,
            u16::from_le(self.astep),
            self.is_valid(),
        )
    }

    /// ASTEP in host byte order.
    pub fn astep(&self) -> u16 {
        u16::from_le(self.astep)
    }

    /// Whether the calibration is marked valid.
    pub fn is_valid(&self) -> bool {
        self.flags & Self::FLAG_VALID != 0
    }
}

// ============================================================================
// Change-event packet — device → host config-change push
// ============================================================================

/// Device → host notification emitted **immediately** whenever any configuration
/// field changes (e.g. the host toggles the LED, or a persisted config is
/// restored on boot), so consumers react to changes instead of polling the
/// periodic [`StatusPacket`] heartbeat.
///
/// Carries a `changed` bitmask (one [`bit`](Self::BIT_GAIN) per field) plus the
/// full new config snapshot, so a consumer can both tell *what* changed and read
/// the resulting values in one packet.
///
/// Older consumers that don't recognise `0x09` ignore it gracefully (see
/// [`parse_packet`]'s `InvalidPacketType`), so adding this is backwards
/// compatible on the wire.
///
/// Total size: 12 bytes.
///
/// ```text
/// Offset  Field          Type   Notes
/// [0]     packet_type    u8     Always 0x09
/// [1]     flags          u8     bit0=wait_enable, bit1=board_led
/// [2–3]   changed        u16    Changed-field bitmask (LE), see BIT_*
/// [4–5]   astep          u16    ASTEP register (LE)
/// [6]     gain           u8     Gain discriminant
/// [7]     atime          u8
/// [8]     led_on         u8     0/1
/// [9]     led_current    u8     Raw 0–127
/// [10]    smux_mode      u8     0/2/3
/// [11]    wtime          u8
/// ```
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct ChangeEventPacket {
    /// Packet type identifier (always 0x09)
    pub packet_type: u8,
    /// Flags: bit0=wait_enable, bit1=board_led
    pub flags: u8,
    /// Changed-field bitmask (LE), one `BIT_*` per config field
    pub changed: u16,
    /// ASTEP register value (LE)
    pub astep: u16,
    /// Gain discriminant (0–12)
    pub gain: u8,
    /// ATIME register value
    pub atime: u8,
    /// AS7343 LED on/off (0/1)
    pub led_on: u8,
    /// LED drive current, raw 0–127
    pub led_current: u8,
    /// SMUX mode (0/2/3)
    pub smux_mode: u8,
    /// Wait time register value
    pub wtime: u8,
}

const _: () = assert!(core::mem::size_of::<ChangeEventPacket>() == 12);

impl ChangeEventPacket {
    /// Changed bit: `gain`.
    pub const BIT_GAIN: u16 = 1 << 0;
    /// Changed bit: `atime`.
    pub const BIT_ATIME: u16 = 1 << 1;
    /// Changed bit: `astep`.
    pub const BIT_ASTEP: u16 = 1 << 2;
    /// Changed bit: `led_on`.
    pub const BIT_LED_ON: u16 = 1 << 3;
    /// Changed bit: `led_current`.
    pub const BIT_LED_CURRENT: u16 = 1 << 4;
    /// Changed bit: `smux_mode`.
    pub const BIT_SMUX_MODE: u16 = 1 << 5;
    /// Changed bit: `wtime`.
    pub const BIT_WTIME: u16 = 1 << 6;
    /// Changed bit: `wait_enable`.
    pub const BIT_WAIT_ENABLE: u16 = 1 << 7;
    /// Changed bit: `board_led`.
    pub const BIT_BOARD_LED: u16 = 1 << 8;

    /// Flag bit: wait time enabled (mirrors [`StatusPacket::FLAG_WAIT_ENABLE`]).
    pub const FLAG_WAIT_ENABLE: u8 = StatusPacket::FLAG_WAIT_ENABLE;
    /// Flag bit: board LED on (mirrors [`StatusPacket::FLAG_BOARD_LED`]).
    pub const FLAG_BOARD_LED: u8 = StatusPacket::FLAG_BOARD_LED;

    /// Bitmask of the config fields that differ between `prev` and `next`.
    ///
    /// `board_led` is included (it's a tracked config field) even though
    /// [`SensorConfig::sensor_differs`] ignores it for the sensor-reconfigure
    /// decision.
    pub fn changed_mask(prev: &SensorConfig, next: &SensorConfig) -> u16 {
        // Copy out of the (potentially packed) structs first.
        let (a, b) = (*prev, *next);
        let mut m = 0u16;
        if a.gain != b.gain {
            m |= Self::BIT_GAIN;
        }
        if a.atime != b.atime {
            m |= Self::BIT_ATIME;
        }
        if a.astep() != b.astep() {
            m |= Self::BIT_ASTEP;
        }
        if a.led_on != b.led_on {
            m |= Self::BIT_LED_ON;
        }
        if a.led_current != b.led_current {
            m |= Self::BIT_LED_CURRENT;
        }
        if a.smux_mode != b.smux_mode {
            m |= Self::BIT_SMUX_MODE;
        }
        if a.wtime != b.wtime {
            m |= Self::BIT_WTIME;
        }
        if a.wait_enable != b.wait_enable {
            m |= Self::BIT_WAIT_ENABLE;
        }
        if a.board_led != b.board_led {
            m |= Self::BIT_BOARD_LED;
        }
        m
    }

    /// Build a change event carrying `changed` bits and a snapshot of `config`.
    pub fn from_config(changed: u16, config: &SensorConfig) -> Self {
        let mut flags = 0u8;
        if config.wait_enabled() {
            flags |= Self::FLAG_WAIT_ENABLE;
        }
        if config.board_led_on() {
            flags |= Self::FLAG_BOARD_LED;
        }
        Self {
            packet_type: PacketType::ConfigChanged as u8,
            flags,
            changed: changed.to_le(),
            astep: config.astep().to_le(),
            gain: config.gain,
            atime: config.atime,
            led_on: config.led_on,
            led_current: config.led_current,
            smux_mode: config.smux_mode,
            wtime: config.wtime,
        }
    }

    /// Build a change event from a `prev → next` config transition, or `None` if
    /// nothing changed. The snapshot is taken from `next`.
    pub fn from_configs(prev: &SensorConfig, next: &SensorConfig) -> Option<Self> {
        let changed = Self::changed_mask(prev, next);
        if changed == 0 {
            None
        } else {
            Some(Self::from_config(changed, next))
        }
    }

    /// Changed-field bitmask in host byte order.
    pub fn changed(&self) -> u16 {
        u16::from_le(self.changed)
    }

    /// ASTEP in host byte order.
    pub fn astep(&self) -> u16 {
        u16::from_le(self.astep)
    }

    /// Whether the given `BIT_*` is set in the changed mask.
    pub fn is_changed(&self, bit: u16) -> bool {
        self.changed() & bit != 0
    }

    /// Whether wait time is enabled (from flags).
    pub fn wait_enabled(&self) -> bool {
        self.flags & Self::FLAG_WAIT_ENABLE != 0
    }

    /// Whether the board LED is on (from flags).
    pub fn board_led_on(&self) -> bool {
        self.flags & Self::FLAG_BOARD_LED != 0
    }
}

// ============================================================================
// Sensor configuration — runtime config bag bridging protocol & driver
// ============================================================================

/// Full runtime sensor configuration as carried by the host-control protocol.
///
/// This is the single source of truth for "how is the sensor currently set
/// up": it merges incoming [`CommandPacket`]s ([`apply_command`]), produces
/// outgoing [`StatusPacket`]s ([`to_status_packet`]), and applies itself to
/// the driver (`As7343::<Idle>::apply_config`, with the `async` feature).
///
/// The layout is `repr(C, packed)`, exactly 16 bytes, and implements the
/// zerocopy traits, so it can also be persisted directly to a byte-oriented
/// store without serialization (wrap it in a local newtype to attach a
/// storage id).
///
/// Field encodings mirror [`CommandPacket`]:
/// - `gain`: [`Gain`] discriminant (0–12)
/// - `led_on` / `wait_enable` / `board_led`: 0 = off, non-zero = on
/// - `led_current`: raw [`LedCurrent`] value (0–127)
/// - `smux_mode`: [`SmuxMode`] discriminant (0/2/3)
///
/// `board_led` is a host-board concern (an MCU GPIO), not a sensor register;
/// [`sensor_differs`] and `apply_config` deliberately ignore it.
///
/// [`apply_command`]: SensorConfig::apply_command
/// [`to_status_packet`]: SensorConfig::to_status_packet
/// [`sensor_differs`]: SensorConfig::sensor_differs
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct SensorConfig {
    /// Spectral gain discriminant (0–12)
    pub gain: u8,
    /// ATIME register value
    pub atime: u8,
    /// AS7343 LED on/off (0/1)
    pub led_on: u8,
    /// LED drive current, raw 0–127
    pub led_current: u8,
    /// ASTEP register value
    pub astep: u16,
    /// SMUX mode (0/2/3)
    pub smux_mode: u8,
    /// Wait time register value
    pub wtime: u8,
    /// Wait enable (0/1)
    pub wait_enable: u8,
    /// Board LED on/off (0/1) — host GPIO, not a sensor register
    pub board_led: u8,
    /// Reserved padding (rounds the struct to 16 bytes for persistence)
    pub _reserved: [u8; 6],
}

const _: () = assert!(core::mem::size_of::<SensorConfig>() == 16);

impl SensorConfig {
    /// Default runtime configuration: gain 128×, ATIME 29, ASTEP 599,
    /// 18-channel SMUX, LED off (~12 mA drive), no wait, board LED off.
    pub const DEFAULT: Self = Self {
        gain: Gain::X128 as u8,
        atime: 29,
        led_on: 0,
        led_current: 4,
        astep: 599,
        smux_mode: SmuxMode::Channels18 as u8,
        wtime: 0,
        wait_enable: 0,
        board_led: 0,
        _reserved: [0; 6],
    };

    /// ASTEP register value (host byte order).
    #[inline]
    pub fn astep(&self) -> u16 {
        self.astep
    }

    /// Decoded spectral gain, or `None` if the raw value is out of range.
    #[inline]
    pub fn gain(&self) -> Option<Gain> {
        Gain::from_raw(self.gain)
    }

    /// Decoded LED setting (`Led::OFF` when `led_on == 0`).
    #[inline]
    pub fn led(&self) -> Led {
        if self.led_on != 0 {
            Led::on(LedCurrent::from_raw(self.led_current))
        } else {
            Led::OFF
        }
    }

    /// Decoded SMUX mode, or `None` if the raw value is invalid.
    #[inline]
    pub fn smux(&self) -> Option<SmuxMode> {
        SmuxMode::from_raw(self.smux_mode)
    }

    /// Whether the wait timer is enabled.
    #[inline]
    pub fn wait_enabled(&self) -> bool {
        self.wait_enable != 0
    }

    /// Whether the board LED should be on.
    #[inline]
    pub fn board_led_on(&self) -> bool {
        self.board_led != 0
    }

    /// Merge a [`CommandPacket`]'s non-sentinel fields into this config.
    ///
    /// Fields whose command value is the "no change" sentinel are left
    /// untouched, so a sparse command updates only the settings it names.
    pub fn apply_command(&mut self, cmd: &CommandPacket) {
        if cmd.has_gain() {
            self.gain = cmd.gain;
        }
        if cmd.has_atime() {
            self.atime = cmd.atime;
        }
        if cmd.has_astep() {
            self.astep = cmd.astep();
        }
        if cmd.has_led_on() {
            self.led_on = cmd.led_on;
        }
        if cmd.has_led_current() {
            self.led_current = cmd.led_current;
        }
        if cmd.has_smux_mode() {
            self.smux_mode = cmd.smux_mode;
        }
        if cmd.has_wtime() {
            self.wtime = cmd.wtime;
        }
        if cmd.has_wait_enable() {
            self.wait_enable = cmd.wait_enable;
        }
        if cmd.has_board_led() {
            self.board_led = cmd.board_led;
        }
    }

    /// Build a [`StatusPacket`] snapshot from this config and a diagnostic state.
    pub fn to_status_packet(&self, device_id: u8, state: u8) -> StatusPacket {
        StatusPacket::new_full(
            device_id,
            self.gain,
            state,
            self.atime,
            self.astep,
            self.led_on,
            self.led_current,
            self.smux_mode,
            self.wtime,
            self.wait_enabled(),
            self.board_led_on(),
        )
    }

    /// Whether any *sensor-register* field differs from `other`.
    ///
    /// Ignores `board_led`, which is a host GPIO rather than a sensor
    /// register and can be toggled without a sensor stop/reconfigure cycle.
    /// Use this to decide whether a config change warrants re-applying the
    /// sensor registers.
    pub fn sensor_differs(&self, other: &SensorConfig) -> bool {
        // Copy out of the packed structs first to avoid unaligned references.
        let a = *self;
        let b = *other;
        (
            a.gain, a.atime, a.astep, a.led_on, a.led_current, a.smux_mode, a.wtime, a.wait_enable,
        ) != (
            b.gain, b.atime, b.astep, b.led_on, b.led_current, b.smux_mode, b.wtime, b.wait_enable,
        )
    }
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

// ============================================================================
// COBS encoding/decoding
// ============================================================================

/// Error type for wire format operations
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireError {
    /// Output buffer too small
    BufferTooSmall,
    /// COBS decoding failed
    DecodeFailed,
    /// Invalid packet type
    InvalidPacketType,
    /// Packet too short
    PacketTooShort,
}

impl core::fmt::Display for WireError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            WireError::BufferTooSmall => write!(f, "output buffer too small"),
            WireError::DecodeFailed => write!(f, "COBS decoding failed"),
            WireError::InvalidPacketType => write!(f, "invalid packet type"),
            WireError::PacketTooShort => write!(f, "packet too short"),
        }
    }
}

/// Maximum encoded packet size (with COBS overhead + delimiter)
///
/// COBS adds at most 1 byte per 254 bytes, plus 1 delimiter. Sized by the
/// largest packet, the 62-byte `CalibrationPacket`: 62 + 1 + 1 = 64 bytes max,
/// rounded up to 66 for headroom.
pub const MAX_ENCODED_SIZE: usize = 66;

/// Encode a packet with COBS framing.
///
/// Returns the number of bytes written to the output buffer.
/// The output includes the COBS-encoded data followed by a 0x00 delimiter.
///
/// # Arguments
///
/// * `packet` - Any zerocopy-compatible packet struct
/// * `output` - Output buffer (must be at least packet.len() + 3 bytes)
///
/// # Returns
///
/// Number of bytes written, or error if buffer too small.
#[cfg(feature = "wire")]
pub fn encode_packet<T: IntoBytes + Immutable>(
    packet: &T,
    output: &mut [u8],
) -> Result<usize, WireError> {
    encode_frame(packet.as_bytes(), output)
}

/// COBS-encode a raw byte slice into one delimited frame. The shared framing core
/// behind [`encode_packet`] and [`encode_reading`].
#[cfg(feature = "wire")]
pub fn encode_frame(data: &[u8], output: &mut [u8]) -> Result<usize, WireError> {
    // COBS encoding needs at most data.len() + 1 bytes, plus the delimiter.
    let max_encoded = cobs::max_encoding_length(data.len());
    if output.len() < max_encoded + 1 {
        return Err(WireError::BufferTooSmall);
    }
    let encoded_len = cobs::encode(data, output);
    output[encoded_len] = 0x00; // frame delimiter
    Ok(encoded_len + 1)
}

/// Largest raw (pre-COBS) reading envelope: header + the biggest payload. The
/// spectral payload is 40 B (a verbatim [`SpectralPacket`]); the headroom covers
/// future sensors. Sized so the COBS-encoded frame still fits [`MAX_ENCODED_SIZE`].
pub const MAX_READING_RAW: usize = READING_HEADER_LEN + 56;

/// Encode a generic reading envelope (live or history) with COBS framing.
///
/// Lays out `[type | sensor_id LE | seq LE | payload_kind | len | payload…]` then
/// frames it. `payload` must be ≤ `MAX_READING_RAW - READING_HEADER_LEN`.
#[cfg(feature = "wire")]
pub fn encode_reading(
    is_history: bool,
    sensor_id: u16,
    seq: u16,
    payload_kind: u8,
    payload: &[u8],
    output: &mut [u8],
) -> Result<usize, WireError> {
    let raw_len = READING_HEADER_LEN + payload.len();
    if raw_len > MAX_READING_RAW {
        return Err(WireError::BufferTooSmall);
    }
    let mut scratch = [0u8; MAX_READING_RAW];
    scratch[0] = if is_history {
        PacketType::ReadingHistory as u8
    } else {
        PacketType::Reading as u8
    };
    scratch[1..3].copy_from_slice(&sensor_id.to_le_bytes());
    scratch[3..5].copy_from_slice(&seq.to_le_bytes());
    scratch[5] = payload_kind;
    scratch[6] = payload.len() as u8;
    scratch[READING_HEADER_LEN..raw_len].copy_from_slice(payload);
    encode_frame(&scratch[..raw_len], output)
}

/// Decode a COBS-framed packet.
///
/// The input should be a complete frame including the trailing 0x00 delimiter.
///
/// # Arguments
///
/// * `input` - COBS-encoded data with trailing delimiter
/// * `output` - Output buffer for decoded data
///
/// # Returns
///
/// Number of bytes decoded, or error.
#[cfg(feature = "wire")]
pub fn decode_packet(input: &[u8], output: &mut [u8]) -> Result<usize, WireError> {
    // Find and strip delimiter
    let data = if input.last() == Some(&0x00) {
        &input[..input.len() - 1]
    } else {
        input
    };

    if data.is_empty() {
        return Err(WireError::PacketTooShort);
    }

    let decoded_len = cobs::decode(data, output).map_err(|_| WireError::DecodeFailed)?;

    Ok(decoded_len)
}

/// Parse a decoded packet by type.
///
/// Returns a reference to the packet data if the type and size match.
#[cfg(feature = "wire")]
pub fn parse_packet(data: &[u8]) -> Result<ParsedPacket<'_>, WireError> {
    if data.is_empty() {
        return Err(WireError::PacketTooShort);
    }

    let packet_type = PacketType::from_byte(data[0]).ok_or(WireError::InvalidPacketType)?;

    match packet_type {
        PacketType::Spectral => {
            if data.len() < core::mem::size_of::<SpectralPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = SpectralPacket::ref_from_bytes(&data[..core::mem::size_of::<SpectralPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Spectral(packet))
        }
        PacketType::Compact => {
            if data.len() < core::mem::size_of::<CompactPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = CompactPacket::ref_from_bytes(&data[..core::mem::size_of::<CompactPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Compact(packet))
        }
        PacketType::Status => {
            if data.len() < core::mem::size_of::<StatusPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = StatusPacket::ref_from_bytes(&data[..core::mem::size_of::<StatusPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Status(packet))
        }
        PacketType::Command => {
            if data.len() < core::mem::size_of::<CommandPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = CommandPacket::ref_from_bytes(&data[..core::mem::size_of::<CommandPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Command(packet))
        }
        PacketType::Diag => {
            if data.len() < core::mem::size_of::<DiagPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = DiagPacket::ref_from_bytes(&data[..core::mem::size_of::<DiagPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Diag(packet))
        }
        PacketType::DbCommand => {
            if data.len() < core::mem::size_of::<DbCommandPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = DbCommandPacket::ref_from_bytes(&data[..core::mem::size_of::<DbCommandPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::DbCommand(packet))
        }
        PacketType::Ack => {
            if data.len() < core::mem::size_of::<AckPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = AckPacket::ref_from_bytes(&data[..core::mem::size_of::<AckPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Ack(packet))
        }
        PacketType::Calibration => {
            if data.len() < core::mem::size_of::<CalibrationPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet =
                CalibrationPacket::ref_from_bytes(&data[..core::mem::size_of::<CalibrationPacket>()])
                    .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Calibration(packet))
        }
        PacketType::ConfigChanged => {
            if data.len() < core::mem::size_of::<ChangeEventPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = ChangeEventPacket::ref_from_bytes(
                &data[..core::mem::size_of::<ChangeEventPacket>()],
            )
            .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::ConfigChanged(packet))
        }
        PacketType::DbQuery => {
            if data.len() < core::mem::size_of::<DbQueryPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = DbQueryPacket::ref_from_bytes(&data[..core::mem::size_of::<DbQueryPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::DbQuery(packet))
        }
        PacketType::History => {
            // A history record is a stored SpectralPacket replayed with a
            // distinct type byte, so it parses against the same 40-byte layout.
            if data.len() < core::mem::size_of::<SpectralPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = SpectralPacket::ref_from_bytes(&data[..core::mem::size_of::<SpectralPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::History(packet))
        }
        PacketType::Identity => {
            if data.len() < core::mem::size_of::<IdentityPacket>() {
                return Err(WireError::PacketTooShort);
            }
            let packet = IdentityPacket::ref_from_bytes(&data[..core::mem::size_of::<IdentityPacket>()])
                .map_err(|_| WireError::DecodeFailed)?;
            Ok(ParsedPacket::Identity(packet))
        }
        PacketType::Reading | PacketType::ReadingHistory => {
            if data.len() < READING_HEADER_LEN {
                return Err(WireError::PacketTooShort);
            }
            let len = data[6] as usize;
            if data.len() < READING_HEADER_LEN + len {
                return Err(WireError::PacketTooShort);
            }
            Ok(ParsedPacket::Reading(ReadingView {
                sensor_id: u16::from_le_bytes([data[1], data[2]]),
                seq: u16::from_le_bytes([data[3], data[4]]),
                payload_kind: data[5],
                is_history: packet_type == PacketType::ReadingHistory,
                payload: &data[READING_HEADER_LEN..READING_HEADER_LEN + len],
            }))
        }
        _ => Err(WireError::InvalidPacketType),
    }
}

/// Parsed packet variant
#[derive(Debug)]
pub enum ParsedPacket<'a> {
    /// Full spectral reading
    Spectral(&'a SpectralPacket),
    /// Compact 6-channel sample
    Compact(&'a CompactPacket),
    /// Status/configuration
    Status(&'a StatusPacket),
    /// Host → device command
    Command(&'a CommandPacket),
    /// Periodic device diagnostics / flash-DB telemetry
    Diag(&'a DiagPacket),
    /// Host → device database maintenance action
    DbCommand(&'a DbCommandPacket),
    /// Command/maintenance acknowledgment
    Ack(&'a AckPacket),
    /// Calibration coefficients
    Calibration(&'a CalibrationPacket),
    /// Device → host config-change notification
    ConfigChanged(&'a ChangeEventPacket),
    /// Host → device spectral-history replay request
    DbQuery(&'a DbQueryPacket),
    /// Device → host replayed stored spectral record (same payload shape as
    /// [`ParsedPacket::Spectral`], distinguished by the `0x0B` type byte).
    History(&'a SpectralPacket),
    /// Device → host identity & provenance
    Identity(&'a IdentityPacket),
    /// Device → host generic reading envelope (live or replayed history). The
    /// `payload` is interpreted per [`ReadingView::payload_kind`].
    Reading(ReadingView<'a>),
}

/// A parsed [`PacketType::Reading`] / [`PacketType::ReadingHistory`] envelope: a
/// sensor-addressed header plus a borrowed, kind-tagged payload. For
/// [`reading_kind::SPECTRAL18`] the `payload` is a verbatim [`SpectralPacket`].
#[derive(Debug, Clone, Copy)]
pub struct ReadingView<'a> {
    /// Source sensor instance id (and flash-store key).
    pub sensor_id: u16,
    /// Per-sensor sequence number.
    pub seq: u16,
    /// How to interpret `payload` (see [`reading_kind`]).
    pub payload_kind: u8,
    /// Whether this is a replayed stored reading (`ReadingHistory`) vs live.
    pub is_history: bool,
    /// Sensor-specific payload bytes.
    pub payload: &'a [u8],
}

// ============================================================================
// Frame accumulator for streaming reception
// ============================================================================

/// Frame accumulator for receiving COBS-framed packets.
///
/// Buffers incoming bytes until a complete frame (ending with 0x00)
/// is received, then provides access to the decoded packet.
///
/// # Example
///
/// ```ignore
/// let mut framer = FrameAccumulator::new();
///
/// loop {
///     let byte = usb.read_byte()?;
///     if let Some(frame) = framer.push(byte) {
///         let mut decoded = [0u8; 64];
///         let len = decode_packet(frame, &mut decoded)?;
///         let packet = parse_packet(&decoded[..len])?;
///         // Process packet...
///     }
/// }
/// ```
pub struct FrameAccumulator<const N: usize = 64> {
    buffer: [u8; N],
    pos: usize,
}

impl<const N: usize> FrameAccumulator<N> {
    /// Create a new frame accumulator
    pub const fn new() -> Self {
        Self {
            buffer: [0u8; N],
            pos: 0,
        }
    }

    /// Push a byte into the accumulator.
    ///
    /// Returns `Some(&[u8])` with the complete frame when a delimiter is received,
    /// or `None` if more bytes are needed.
    pub fn push(&mut self, byte: u8) -> Option<&[u8]> {
        if byte == 0x00 {
            // Frame complete
            let frame = &self.buffer[..self.pos];
            self.pos = 0;
            if frame.is_empty() {
                None
            } else {
                Some(frame)
            }
        } else if self.pos < N {
            self.buffer[self.pos] = byte;
            self.pos += 1;
            None
        } else {
            // Buffer overflow - reset
            self.pos = 0;
            None
        }
    }

    /// Reset the accumulator, discarding any partial frame
    pub fn reset(&mut self) {
        self.pos = 0;
    }

    /// Current buffer position (bytes accumulated)
    pub fn len(&self) -> usize {
        self.pos
    }

    /// Check if buffer is empty
    pub fn is_empty(&self) -> bool {
        self.pos == 0
    }
}

impl<const N: usize> Default for FrameAccumulator<N> {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reading_envelope_roundtrips_live_and_history() {
        // A verbatim SpectralPacket as the spectral reading payload.
        let inner = SpectralPacket::new(0x42, &[7u16; 18], 99);
        let payload = inner.as_bytes();

        for (is_history, want_hist) in [(false, false), (true, true)] {
            let mut framed = [0u8; MAX_ENCODED_SIZE];
            let n = encode_reading(
                is_history,
                0x73,
                99,
                reading_kind::SPECTRAL18,
                payload,
                &mut framed,
            )
            .unwrap();

            let mut decoded = [0u8; MAX_ENCODED_SIZE];
            let len = decode_packet(&framed[..n], &mut decoded).unwrap();
            match parse_packet(&decoded[..len]).unwrap() {
                ParsedPacket::Reading(r) => {
                    assert_eq!(r.sensor_id, 0x73);
                    assert_eq!(r.seq, 99);
                    assert_eq!(r.payload_kind, reading_kind::SPECTRAL18);
                    assert_eq!(r.is_history, want_hist);
                    assert_eq!(r.payload, payload);
                    // The payload re-parses as the inner spectral packet.
                    let sp = SpectralPacket::ref_from_bytes(r.payload).unwrap();
                    assert_eq!(sp.sequence(), 99);
                }
                other => panic!("expected Reading, got {other:?}"),
            }
        }
    }

    #[test]
    fn test_packet_sizes() {
        assert_eq!(core::mem::size_of::<SpectralPacket>(), 40);
        assert_eq!(core::mem::size_of::<CompactPacket>(), 16);
        assert_eq!(core::mem::size_of::<StatusPacket>(), 16);
        assert_eq!(core::mem::size_of::<CommandPacket>(), 12);
        assert_eq!(core::mem::size_of::<CalibrationPacket>(), 62);
        assert_eq!(core::mem::size_of::<ChangeEventPacket>(), 12);
    }

    #[test]
    fn test_spectral_packet_creation() {
        let channels = [100u16; 18];
        let packet = SpectralPacket::new(0x81, &channels, 42);

        assert_eq!(packet.packet_type, PacketType::Spectral as u8);
        assert_eq!(packet.astatus, 0x81);
        assert_eq!(packet.sequence(), 42);
        assert_eq!(packet.channel(0), Some(100));
        assert_eq!(packet.channel(17), Some(100));
        assert_eq!(packet.channel(18), None);
    }

    #[test]
    fn test_compact_packet_creation() {
        let channels = [200u16; 6];
        let packet = CompactPacket::new(0x00, &channels, 123);

        assert_eq!(packet.packet_type, PacketType::Compact as u8);
        assert_eq!(packet.sequence(), 123);
    }

    #[test]
    fn test_status_packet_creation() {
        let packet = StatusPacket::new(0x81, 9, 1, 29, 599);

        assert_eq!(packet.packet_type, PacketType::Status as u8);
        assert_eq!(packet.device_id, 0x81);
        assert_eq!(packet.gain, 9);
        assert_eq!(packet.state, 1);
    }

    #[test]
    fn test_command_packet_creation() {
        let packet = CommandPacket::new_simple(8, CommandPacket::NO_CHANGE_U8, 599);

        assert_eq!(packet.packet_type, PacketType::Command as u8);
        assert_eq!(packet.gain, 8);
        assert!(packet.has_gain());
        assert!(!packet.has_atime());
        assert!(packet.has_astep());
        assert_eq!(packet.astep(), 599);
        // Extended fields should all be NO_CHANGE
        assert!(!packet.has_led_on());
        assert!(!packet.has_led_current());
        assert!(!packet.has_smux_mode());
        assert!(!packet.has_wtime());
        assert!(!packet.has_wait_enable());
        assert!(!packet.has_board_led());
    }

    #[test]
    fn test_command_packet_no_change() {
        let packet = CommandPacket::new_simple(
            CommandPacket::NO_CHANGE_U8,
            CommandPacket::NO_CHANGE_U8,
            CommandPacket::NO_CHANGE_U16,
        );

        assert!(!packet.has_gain());
        assert!(!packet.has_atime());
        assert!(!packet.has_astep());
    }

    #[test]
    fn test_command_packet_full() {
        let packet = CommandPacket::new(
            8, 29, 599,
            1,    // led_on
            4,    // led_current raw
            3,    // smux_mode = 18ch
            100,  // wtime
            1,    // wait_enable
            0,    // board_led off
        );

        assert!(packet.has_gain());
        assert!(packet.has_atime());
        assert!(packet.has_astep());
        assert!(packet.has_led_on());
        assert_eq!(packet.led_on, 1);
        assert!(packet.has_led_current());
        assert_eq!(packet.led_current, 4);
        assert!(packet.has_smux_mode());
        assert_eq!(packet.smux_mode, 3);
        assert!(packet.has_wtime());
        assert_eq!(packet.wtime, 100);
        assert!(packet.has_wait_enable());
        assert_eq!(packet.wait_enable, 1);
        assert!(packet.has_board_led());
        assert_eq!(packet.board_led, 0);
    }

    #[test]
    fn test_status_packet_flags() {
        let pkt = StatusPacket::new_full(0x81, 9, 3, 29, 599, 1, 4, 3, 100, true, true);
        assert_eq!(pkt.led_on, 1);
        assert_eq!(pkt.led_current, 4);
        assert_eq!(pkt.smux_mode, 3);
        assert_eq!(pkt.wtime, 100);
        assert!(pkt.wait_enabled());
        assert!(pkt.board_led_on());

        let pkt2 = StatusPacket::new_full(0x81, 9, 3, 29, 599, 0, 0, 0, 0, false, false);
        assert!(!pkt2.wait_enabled());
        assert!(!pkt2.board_led_on());
    }

    #[test]
    fn test_sensor_config_size_and_default() {
        assert_eq!(core::mem::size_of::<SensorConfig>(), 16);

        let cfg = SensorConfig::DEFAULT;
        assert_eq!(cfg.gain(), Some(Gain::X128));
        assert_eq!(cfg.smux(), Some(SmuxMode::Channels18));
        assert!(!cfg.wait_enabled());
        assert!(!cfg.board_led_on());
        // LED off → Led::OFF regardless of stored current
        assert!(!cfg.led().active);
    }

    #[test]
    fn test_sensor_config_apply_command_is_sparse() {
        let mut cfg = SensorConfig::DEFAULT;

        // A command that only sets the LED on at 50 mA, nothing else.
        let cmd = CommandPacket::new(
            CommandPacket::NO_CHANGE_U8, // gain unchanged
            CommandPacket::NO_CHANGE_U8, // atime unchanged
            CommandPacket::NO_CHANGE_U16, // astep unchanged
            1,                            // led_on
            LedCurrent::MA_50.raw(),      // led_current
            CommandPacket::NO_CHANGE_U8,  // smux unchanged
            CommandPacket::NO_CHANGE_U8,  // wtime unchanged
            CommandPacket::NO_CHANGE_U8,  // wait_enable unchanged
            CommandPacket::NO_CHANGE_U8,  // board_led unchanged
        );
        cfg.apply_command(&cmd);

        // Touched fields updated...
        let led = cfg.led();
        assert!(led.active);
        assert_eq!(led.current, LedCurrent::MA_50);
        // ...untouched fields preserved.
        assert_eq!(cfg.gain(), Some(Gain::X128));
        assert_eq!(cfg.astep(), 599);
        assert_eq!(cfg.smux(), Some(SmuxMode::Channels18));
    }

    #[test]
    fn test_sensor_config_sensor_differs_ignores_board_led() {
        let a = SensorConfig::DEFAULT;
        let mut b = a;
        b.board_led = 1;
        assert!(!a.sensor_differs(&b), "board_led must not count as a sensor change");

        b.gain = Gain::X64 as u8;
        assert!(a.sensor_differs(&b), "a gain change is a sensor change");
    }

    #[test]
    fn test_sensor_config_to_status_packet() {
        let mut cfg = SensorConfig::DEFAULT;
        cfg.led_on = 1;
        cfg.wait_enable = 1;
        cfg.board_led = 1;

        let status = cfg.to_status_packet(0x81, 3);
        assert_eq!(status.device_id, 0x81);
        assert_eq!(status.state, 3);
        assert_eq!(status.gain, Gain::X128 as u8);
        assert_eq!(status.led_on, 1);
        assert!(status.wait_enabled());
        assert!(status.board_led_on());
    }

    #[test]
    fn test_calibration_packet_roundtrip() {
        // Distinct per-channel values to catch ordering/index bugs.
        let mut dark = [RawCounts::ZERO; TOTAL_CHANNEL_COUNT];
        let mut white = [0u16; TOTAL_CHANNEL_COUNT];
        for i in 0..TOTAL_CHANNEL_COUNT {
            dark[i] = RawCounts::new(10 + i as u16);
            white[i] = 1000 + i as u16 * 7;
        }
        let cal =
            Calibration::from_parts(dark, BasicCounts::new(white), Gain::X128.raw(), 29, 599, true);

        let packet = CalibrationPacket::from_calibration(&cal);

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&packet, &mut encoded).unwrap();
        let mut decoded = [0u8; MAX_ENCODED_SIZE];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::Calibration(p) => {
                assert!(p.is_valid());
                let restored = p.to_calibration();
                assert_eq!(*restored.dark(), dark);
                for i in 0..TOTAL_CHANNEL_COUNT {
                    assert_eq!(restored.white().as_array()[i].value(), white[i]);
                }
                assert_eq!(restored.gain(), Some(Gain::X128));
                assert_eq!(restored.atime(), 29);
                assert_eq!(restored.astep(), 599);
                assert!(restored.is_valid());
            }
            other => panic!("expected Calibration, got {other:?}"),
        }
    }

    #[test]
    fn test_calibration_packet_invalid_flag() {
        let cal = Calibration::empty(); // invalid
        let packet = CalibrationPacket::from_calibration(&cal);
        assert!(!packet.is_valid());
        assert_eq!(packet.flags & CalibrationPacket::FLAG_VALID, 0);
        assert!(!packet.to_calibration().is_valid());
    }

    #[test]
    fn test_frame_accumulator() {
        let mut acc = FrameAccumulator::<32>::new();

        // Push some bytes
        assert!(acc.push(0x01).is_none());
        assert!(acc.push(0x02).is_none());
        assert!(acc.push(0x03).is_none());
        assert_eq!(acc.len(), 3);

        // Complete frame with delimiter
        let frame = acc.push(0x00);
        assert!(frame.is_some());
        assert_eq!(frame.unwrap(), &[0x01, 0x02, 0x03]);
        assert_eq!(acc.len(), 0);
    }

    #[test]
    fn test_frame_accumulator_empty_frame() {
        let mut acc = FrameAccumulator::<32>::new();

        // Empty frame (just delimiter)
        assert!(acc.push(0x00).is_none());
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_encode_decode_roundtrip() {
        let channels = [100u16; 18];
        let original = SpectralPacket::new(0x81, &channels, 42);

        // Encode
        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let encoded_len = encode_packet(&original, &mut encoded).unwrap();

        // Verify delimiter
        assert_eq!(encoded[encoded_len - 1], 0x00);

        // Decode
        let mut decoded = [0u8; 64];
        let decoded_len = decode_packet(&encoded[..encoded_len], &mut decoded).unwrap();

        // Parse
        let parsed = parse_packet(&decoded[..decoded_len]).unwrap();

        match parsed {
            ParsedPacket::Spectral(packet) => {
                assert_eq!(packet.astatus, 0x81);
                assert_eq!(packet.sequence(), 42);
            }
            _ => panic!("Wrong packet type"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_diag_packet_roundtrip() {
        let original = DiagPacket::new(6, 120, 2, 128, 4321, 1, 3, 99, 123_456, 42);

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&original, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::Diag(p) => {
                assert_eq!(p.used_sectors(), 6);
                assert_eq!(p.free_sectors(), 120);
                assert_eq!(p.reserved_sectors(), 2);
                assert_eq!(p.sector_count(), 128);
                assert_eq!(p.total_entries(), 4321);
                assert_eq!(p.max_erase_count(), 3);
                assert_eq!(p.spectral_writes(), 99);
                assert_eq!(p.uptime_ms(), 123_456);
                assert_eq!(p.total_erase_count(), 42);
                // free_bytes = (120 - 2) * 4096
                assert_eq!(p.free_bytes(), 118 * 4096);
            }
            _ => panic!("Wrong packet type"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_db_command_roundtrip() {
        let original = DbCommandPacket::new(DbCommandPacket::ACTION_COMPACT, 3);

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&original, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::DbCommand(p) => {
                assert_eq!(p.action, DbCommandPacket::ACTION_COMPACT);
                assert_eq!(p.arg(), 3);
            }
            _ => panic!("Wrong packet type"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_db_query_roundtrip() {
        let original = DbQueryPacket::new(64);

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&original, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::DbQuery(p) => assert_eq!(p.max_count(), 64),
            _ => panic!("Wrong packet type"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_history_record_parses_as_spectral_layout() {
        // A history record is a stored SpectralPacket re-tagged with the History
        // type byte; it must parse back to the same channels via the 0x0B arm.
        let channels: [u16; 18] = core::array::from_fn(|i| (i * 100) as u16);
        let mut packet = SpectralPacket::new(0x42, &channels, 7);
        packet.packet_type = PacketType::History as u8;

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&packet, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::History(p) => {
                assert_eq!(p.sequence(), 7);
                assert_eq!(p.channel(3), Some(300));
            }
            _ => panic!("Wrong packet type"),
        }
    }

    #[test]
    fn test_change_event_mask_and_snapshot() {
        let prev = SensorConfig::DEFAULT;
        let mut next = prev;
        // No change yet.
        assert!(ChangeEventPacket::from_configs(&prev, &next).is_none());

        // Toggle LED on and bump current.
        next.led_on = 1;
        next.led_current = LedCurrent::MA_50.raw();
        next.board_led = 1;

        let mask = ChangeEventPacket::changed_mask(&prev, &next);
        assert_eq!(
            mask,
            ChangeEventPacket::BIT_LED_ON
                | ChangeEventPacket::BIT_LED_CURRENT
                | ChangeEventPacket::BIT_BOARD_LED
        );

        let pkt = ChangeEventPacket::from_configs(&prev, &next).unwrap();
        assert_eq!(pkt.packet_type, PacketType::ConfigChanged as u8);
        assert!(pkt.is_changed(ChangeEventPacket::BIT_LED_ON));
        assert!(pkt.is_changed(ChangeEventPacket::BIT_BOARD_LED));
        assert!(!pkt.is_changed(ChangeEventPacket::BIT_GAIN));
        assert_eq!(pkt.led_on, 1);
        assert_eq!(pkt.led_current, LedCurrent::MA_50.raw());
        assert!(pkt.board_led_on());
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_change_event_roundtrip() {
        let prev = SensorConfig::DEFAULT;
        let mut next = prev;
        next.gain = Gain::X64 as u8;
        next.wtime = 35;
        next.wait_enable = 1;

        let original = ChangeEventPacket::from_configs(&prev, &next).unwrap();

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&original, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::ConfigChanged(p) => {
                assert_eq!(
                    p.changed(),
                    ChangeEventPacket::BIT_GAIN
                        | ChangeEventPacket::BIT_WTIME
                        | ChangeEventPacket::BIT_WAIT_ENABLE
                );
                assert_eq!(p.gain, Gain::X64 as u8);
                assert_eq!(p.wtime, 35);
                assert!(p.wait_enabled());
            }
            other => panic!("expected ConfigChanged, got {other:?}"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_ack_roundtrip() {
        let original = AckPacket::new(DbCommandPacket::ACTION_FORMAT, AckPacket::CODE_OK);

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&original, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::Ack(p) => {
                assert_eq!(p.ref_type, DbCommandPacket::ACTION_FORMAT);
                assert!(p.is_ok());
            }
            _ => panic!("Wrong packet type"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_identity_roundtrip() {
        let sensor_uuid = [
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E,
            0x0F, 0x10,
        ];
        let board_uid = [0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE, 0xBA, 0xBE];
        let original = IdentityPacket::new(sensor_uuid, board_uid, 0x00AB_CDEF, 7, 1);

        let mut encoded = [0u8; MAX_ENCODED_SIZE];
        let len = encode_packet(&original, &mut encoded).unwrap();
        let mut decoded = [0u8; 64];
        let dlen = decode_packet(&encoded[..len], &mut decoded).unwrap();

        match parse_packet(&decoded[..dlen]).unwrap() {
            ParsedPacket::Identity(p) => {
                assert_eq!(p.sensor_uuid, sensor_uuid);
                assert_eq!(p.board_uid, board_uid);
                assert_eq!(p.firmware_id(), 0x00AB_CDEF);
                assert_eq!(p.boot_counter(), 7);
                assert_eq!(p.db_schema_version(), 1);
                assert!(p.is_provisioned());
            }
            other => panic!("expected Identity, got {other:?}"),
        }
    }

    #[cfg(feature = "wire")]
    #[test]
    fn test_identity_unprovisioned() {
        let pkt = IdentityPacket::new([0u8; 16], [1, 2, 3, 4, 5, 6, 7, 8], 0, 0, 1);
        assert!(!pkt.is_provisioned());
    }
}
