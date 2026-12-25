//! AS7343 Status Register Definitions
//!
//! This module contains accurate bitfield definitions for all status registers
//! based on the AS7343 datasheet.
use crate::impl_register_byte_bank0;
use crate::regs::{ReadableRegister, Register, Width, WritableRegister};

/// STATUS register (0x93) — read to determine interrupt source,
/// write back to clear.
///
/// Each flag here corresponds to an enable bit in INTENAB.
/// A flag can be set internally even if the corresponding INTENAB
/// bit is cleared — it just won't trigger the INT pin.
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Status {
    /// Bit 7: ASAT — Spectral and Flicker Detect Saturation.
    /// If ASIEN is set, indicates Spectral saturation. Check STATUS2 register
    /// to distinguish between analog or digital saturation.
    pub asat: bool,
    /// Bit 3: AINT — Spectral Channel Interrupt.
    /// If SP_IEN is set, indicates that a spectral event that met the programmed
    /// thresholds and persistence (APERS) occurred.
    pub aint: bool,
    /// Bit 2: FINT — FIFO Buffer Interrupt.
    /// If FIEN is set, indicates that the FIFO_LVL fulfills the threshold condition.
    /// If cleared by writing 1, the interrupt will be asserted again as more data
    /// is collected. To fully clear this interrupt, all data must be read from the FIFO.
    pub fint: bool,
    /// Bit 0: SINT — System Interrupt.
    /// If SIEN is set, indicates that a system interrupt is set. Refer to STATUS5.
    pub sint: bool,
}

impl Status {
    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            asat: byte & (1 << 7) != 0,
            aint: byte & (1 << 3) != 0,
            fint: byte & (1 << 2) != 0,
            sint: byte & 1 != 0,
        }
    }

    /// Convert to register byte value (for clearing interrupts)
    pub fn to_byte(&self) -> u8 {
        ((self.asat as u8) << 7)
            | ((self.aint as u8) << 3)
            | ((self.fint as u8) << 2)
            | (self.sint as u8)
    }

    /// Check if any interrupt source is active
    pub fn any(&self) -> bool {
        self.asat || self.aint || self.fint || self.sint
    }

    /// Create a byte to clear specific interrupts (write 1 to clear)
    pub fn clear_mask(asat: bool, aint: bool, fint: bool, sint: bool) -> u8 {
        ((asat as u8) << 7) | ((aint as u8) << 3) | ((fint as u8) << 2) | (sint as u8)
    }

    /// Byte value to clear all interrupts
    pub const CLEAR_ALL: u8 = 0x8D; // bits 7, 3, 2, 0
}

/// STATUS2 register (0x90) — Saturation and data validity flags
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Status2 {
    /// Bit 6: AVALID — Spectral Valid.
    /// Indicates that the spectral measurement has been completed.
    pub avalid: bool,
    /// Bit 4: ASAT_DIGITAL — Digital Saturation.
    /// Indicates that the maximum counter value has been reached.
    /// Maximum counter value depends on integration time set in the ATIME register.
    pub asat_digital: bool,
    /// Bit 3: ASAT_ANALOG — Analog Saturation.
    /// Indicates that the intensity of ambient light has exceeded the maximum
    /// integration level for the spectral analog circuit.
    pub asat_analog: bool,
    /// Bit 1: FDSAT_ANALOG — Flicker Detect Analog Saturation.
    /// Indicates that the intensity of ambient light has exceeded the maximum
    /// integration level for the analog circuit for flicker detection.
    pub fdsat_analog: bool,
    /// Bit 0: FDSAT_DIGITAL — Flicker Detect Digital Saturation.
    /// Indicates that the maximum counter value has been reached during flicker detection.
    pub fdsat_digital: bool,
}

impl Status2 {
    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            avalid: byte & (1 << 6) != 0,
            asat_digital: byte & (1 << 4) != 0,
            asat_analog: byte & (1 << 3) != 0,
            fdsat_analog: byte & (1 << 1) != 0,
            fdsat_digital: byte & 1 != 0,
        }
    }

    /// Check if any spectral saturation occurred (analog or digital)
    pub fn spectral_saturated(&self) -> bool {
        self.asat_analog || self.asat_digital
    }

    /// Check if any flicker detect saturation occurred (analog or digital)
    pub fn flicker_saturated(&self) -> bool {
        self.fdsat_analog || self.fdsat_digital
    }

    /// Check if any saturation occurred
    pub fn any_saturation(&self) -> bool {
        self.spectral_saturated() || self.flicker_saturated()
    }
}

/// STATUS3 register (0x91) — Spectral threshold interrupt status
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Status3 {
    /// Bit 5: INT_SP_H — Spectral Interrupt High.
    /// Indicates that a spectral interrupt occurred because the data exceeded
    /// the high threshold.
    pub int_sp_h: bool,
    /// Bit 4: INT_SP_L — Spectral Interrupt Low.
    /// Indicates that a spectral interrupt occurred because the data is below
    /// the low threshold.
    pub int_sp_l: bool,
}

impl Status3 {
    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            int_sp_h: byte & (1 << 5) != 0,
            int_sp_l: byte & (1 << 4) != 0,
        }
    }

    /// Check if any threshold interrupt is active
    pub fn any(&self) -> bool {
        self.int_sp_h || self.int_sp_l
    }

    /// Check if high threshold was exceeded
    pub fn above_high_threshold(&self) -> bool {
        self.int_sp_h
    }

    /// Check if below low threshold
    pub fn below_low_threshold(&self) -> bool {
        self.int_sp_l
    }
}

/// STATUS4 register (0xBC) — FIFO, temperature, and timing status
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Status4 {
    /// Bit 7: FIFO_OV — FIFO Buffer Overflow.
    /// Indicates that the FIFO buffer overflowed and information has been lost.
    /// Bit is automatically cleared when the FIFO buffer is read.
    pub fifo_ov: bool,
    /// Bit 5: OVTEMP — Over Temperature Detected.
    /// Indicates the device temperature is too high. Write 1 to clear this bit.
    pub ovtemp: bool,
    /// Bit 4: FD_TRIG — Flicker Detect Trigger Error.
    /// Indicates that there is a timing error that prevents flicker detect
    /// from working correctly.
    pub fd_trig: bool,
    /// Bit 2: SP_TRIG — Spectral Trigger Error.
    /// Indicates that there is a timing error. The WTIME is too short for
    /// the selected ATIME.
    pub sp_trig: bool,
    /// Bit 1: SAI_ACTIVE — Sleep After Interrupt Active.
    /// Indicates that the device is in SLEEP due to an interrupt.
    /// To exit SLEEP mode, clear this bit.
    pub sai_active: bool,
    /// Bit 0: INT_BUSY — Initialization Busy.
    /// Indicates that the device is initializing. This bit will remain 1 for
    /// about 300 µs after power on. Do not interact with the device until
    /// initialization is complete.
    pub int_busy: bool,
}

impl Status4 {
    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            fifo_ov: byte & (1 << 7) != 0,
            ovtemp: byte & (1 << 5) != 0,
            fd_trig: byte & (1 << 4) != 0,
            sp_trig: byte & (1 << 2) != 0,
            sai_active: byte & (1 << 1) != 0,
            int_busy: byte & 1 != 0,
        }
    }

    /// Convert to byte for clearing specific flags (write 1 to clear)
    pub fn to_byte(&self) -> u8 {
        ((self.fifo_ov as u8) << 7)
            | ((self.ovtemp as u8) << 5)
            | ((self.fd_trig as u8) << 4)
            | ((self.sp_trig as u8) << 2)
            | ((self.sai_active as u8) << 1)
            | (self.int_busy as u8)
    }

    /// Check if device is ready (not initializing)
    pub fn is_ready(&self) -> bool {
        !self.int_busy
    }

    /// Check if any timing error occurred
    pub fn has_timing_error(&self) -> bool {
        self.fd_trig || self.sp_trig
    }

    /// Check if any error condition exists
    pub fn has_error(&self) -> bool {
        self.fifo_ov || self.ovtemp || self.fd_trig || self.sp_trig
    }

    /// Byte value to clear over-temperature flag
    pub const CLEAR_OVTEMP: u8 = 1 << 5;

    /// Byte value to exit SAI sleep mode
    pub const CLEAR_SAI: u8 = 1 << 1;
}

/// STATUS5 register (0xBB) — System interrupt details
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Status5 {
    /// Bit 3: SINT_FD — Flicker Detect Interrupt.
    /// If SIEN_FD is set, indicates that the FD_STATUS register status has changed.
    pub sint_fd: bool,
    /// Bit 2: SINT_SMUX — SMUX Operation Interrupt.
    /// Indicates that SMUX command execution has finished.
    pub sint_smux: bool,
}

impl Status5 {
    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            sint_fd: byte & (1 << 3) != 0,
            sint_smux: byte & (1 << 2) != 0,
        }
    }

    /// Check if any system interrupt source is active
    pub fn any(&self) -> bool {
        self.sint_fd || self.sint_smux
    }

    /// Check if flicker detect status changed
    pub fn flicker_status_changed(&self) -> bool {
        self.sint_fd
    }

    /// Check if SMUX operation completed
    pub fn smux_complete(&self) -> bool {
        self.sint_smux
    }
}

/// FD_STATUS register (0xE3) — Flicker detection status
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct FdStatus {
    /// Bit 5: FD_MEASUREMENT_VALID — Flicker Detection Measurement Valid.
    /// Indicates that flicker detection measurement is complete.
    /// Write 1 to this bit to clear this field.
    pub fd_measurement_valid: bool,
    /// Bit 4: FD_SATURATION_DETECTED — Flicker Saturation Detected.
    /// Indicates that saturation occurred during the last flicker detection
    /// measurement, and the result may not be valid.
    /// Write 1 to this bit to clear this field.
    pub fd_saturation_detected: bool,
    /// Bit 3: FD_120HZ_FLICKER_VALID — Flicker Detection 120 Hz Flicker Valid.
    /// Indicates that the 120 Hz flicker detection calculation is valid.
    /// Write 1 to this bit to clear this field.
    pub fd_120hz_flicker_valid: bool,
    /// Bit 2: FD_100HZ_FLICKER_VALID — Flicker Detection 100 Hz Flicker Valid.
    /// Indicates that the 100 Hz flicker detection calculation is valid.
    /// Write 1 to this bit to clear this field.
    pub fd_100hz_flicker_valid: bool,
    /// Bit 1: FD_120HZ_FLICKER — Flicker Detected at 120 Hz.
    /// Indicates if an ambient light source is flickering at 120 Hz.
    pub fd_120hz_flicker: bool,
    /// Bit 0: FD_100HZ_FLICKER — Flicker Detected at 100 Hz.
    /// Indicates if an ambient light source is flickering at 100 Hz.
    pub fd_100hz_flicker: bool,
}

impl FdStatus {
    /// Parse from register byte value
    pub fn from_byte(byte: u8) -> Self {
        Self {
            fd_measurement_valid: byte & (1 << 5) != 0,
            fd_saturation_detected: byte & (1 << 4) != 0,
            fd_120hz_flicker_valid: byte & (1 << 3) != 0,
            fd_100hz_flicker_valid: byte & (1 << 2) != 0,
            fd_120hz_flicker: byte & (1 << 1) != 0,
            fd_100hz_flicker: byte & 1 != 0,
        }
    }

    /// Convert to byte for clearing specific flags (write 1 to clear)
    pub fn to_byte(&self) -> u8 {
        ((self.fd_measurement_valid as u8) << 5)
            | ((self.fd_saturation_detected as u8) << 4)
            | ((self.fd_120hz_flicker_valid as u8) << 3)
            | ((self.fd_100hz_flicker_valid as u8) << 2)
            | ((self.fd_120hz_flicker as u8) << 1)
            | (self.fd_100hz_flicker as u8)
    }

    /// Check if measurement is complete and valid
    pub fn is_valid(&self) -> bool {
        self.fd_measurement_valid && !self.fd_saturation_detected
    }

    /// Check if 100 Hz flicker is detected and valid
    pub fn has_100hz_flicker(&self) -> bool {
        self.fd_100hz_flicker_valid && self.fd_100hz_flicker
    }

    /// Check if 120 Hz flicker is detected and valid
    pub fn has_120hz_flicker(&self) -> bool {
        self.fd_120hz_flicker_valid && self.fd_120hz_flicker
    }

    /// Get detected flicker frequency (if any valid detection)
    ///
    /// Returns the first detected frequency. If both are detected,
    /// returns 100 Hz (use `detected_frequencies()` for both).
    pub fn detected_frequency(&self) -> Option<u8> {
        if self.has_100hz_flicker() {
            Some(100)
        } else if self.has_120hz_flicker() {
            Some(120)
        } else {
            None
        }
    }

    /// Get both detection results as a tuple (100Hz detected, 120Hz detected)
    pub fn detected_frequencies(&self) -> (bool, bool) {
        (self.has_100hz_flicker(), self.has_120hz_flicker())
    }

    /// Byte value to clear all status flags
    pub const CLEAR_ALL: u8 = 0x3F; // bits 5:0
}

impl_register_byte_bank0!(Status, Register::Status, rw); // write-to-clear
impl_register_byte_bank0!(Status2, Register::Status2, read); // Saturation and data validity flags
impl_register_byte_bank0!(Status3, Register::Status3, read); // Spectral threshold interrupt status
impl_register_byte_bank0!(Status5, Register::Status5, read); // System interrupt details
impl_register_byte_bank0!(Status4, Register::Status4, read); // FIFO, temperature, and timing status
impl_register_byte_bank0!(FdStatus, Register::FdStatus, rw); // Write-1-to-clear
