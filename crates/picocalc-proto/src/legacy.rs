//! The legacy protocol at I²C address `0x1F`.
//!
//! This is a bug-compatible model of the stock firmware (BIOS v1.6). Every
//! quirk here is deliberate: PicoMite, MicroPython, FUZIX, uLisp and
//! picocalc-nx all depend on this behaviour, so "fixing" any of it is a
//! breaking change. The new protocol lives at [`crate::v2`] instead.
//!
//! Reference: `PicoCalc/Code/picocalc_keyboard/` and
//! `PicoCalc-i2c-protocol.md`.

use crate::event::KeyEvent;

/// 7-bit I²C address of the legacy protocol.
pub const ADDRESS: u8 = 0x1F;

/// Set in the register byte to make a transaction a write.
pub const WRITE_MASK: u8 = 0x80;

/// Version byte returned by [`RegId::Ver`]. Must not change: clients gate on it.
pub const BIOS_VERSION: u8 = 0x16;

/// Depth of the key FIFO.
pub const FIFO_SIZE: usize = 31;

/// Quantisation step for the LCD backlight.
pub const LCD_BACKLIGHT_STEP: i32 = 16;

/// Quantisation step for the keyboard backlight.
pub const KBD_BACKLIGHT_STEP: i32 = 32;

/// Upper clamp for both backlights.
pub const BACKLIGHT_MAX: i32 = 240;

/// Legacy register ids.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum RegId {
    /// Firmware version. Returns `[0x00, 0x16]`.
    Ver = 0x01,
    /// Config. **Not reachable over I²C** -- falls through to the default.
    Cfg = 0x02,
    /// Interrupt status. **Not implemented.**
    Int = 0x03,
    /// FIFO depth + lock state.
    Key = 0x04,
    /// LCD backlight.
    Bkl = 0x05,
    /// Debounce config. **Not implemented.**
    Deb = 0x06,
    /// Poll frequency config. **Not implemented.**
    Frq = 0x07,
    /// Reset the MCU.
    Rst = 0x08,
    /// Pop one key event.
    Fif = 0x09,
    /// Keyboard backlight.
    Bk2 = 0x0A,
    /// Battery percentage + charging flag.
    Bat = 0x0B,
    /// Raw matrix bitmap (10-byte reply).
    C64Mtx = 0x0C,
    /// Joystick bits.
    C64Js = 0x0D,
    /// Schedule power-off.
    Off = 0x0E,
}

impl RegId {
    /// Decode a register id, ignoring [`WRITE_MASK`].
    ///
    /// Unknown ids return `None`; the caller must then reply
    /// [`Reply::ZEROS`], matching the firmware's `default:` branch.
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v & !WRITE_MASK {
            0x01 => Some(Self::Ver),
            0x02 => Some(Self::Cfg),
            0x03 => Some(Self::Int),
            0x04 => Some(Self::Key),
            0x05 => Some(Self::Bkl),
            0x06 => Some(Self::Deb),
            0x07 => Some(Self::Frq),
            0x08 => Some(Self::Rst),
            0x09 => Some(Self::Fif),
            0x0A => Some(Self::Bk2),
            0x0B => Some(Self::Bat),
            0x0C => Some(Self::C64Mtx),
            0x0D => Some(Self::C64Js),
            0x0E => Some(Self::Off),
            _ => None,
        }
    }
}

/// True if a register byte has the write bit set.
pub const fn is_write(reg_byte: u8) -> bool {
    reg_byte & WRITE_MASK != 0
}

/// Bit set in the [`RegId::Key`] status byte when caps lock is active.
pub const KEY_CAPSLOCK: u8 = 1 << 5;
/// Bit set in the [`RegId::Key`] status byte when num lock is active.
pub const KEY_NUMLOCK: u8 = 1 << 6;
/// Mask for the FIFO count in the [`RegId::Key`] status byte.
pub const KEY_COUNT_MASK: u8 = 0x1F;

/// Bit set in the [`RegId::Bat`] value while charging.
pub const BAT_CHARGING: u8 = 1 << 7;

// ---------------------------------------------------------------------------
// Backlight quantisation
// ---------------------------------------------------------------------------

/// Apply the LCD backlight update rule.
///
/// Mirrors `lcd_backlight_update()`: quantise to a multiple of 16 (C integer
/// division, truncating toward zero), then clamp below to 16 and above to 240.
///
/// **The lower clamp means the LCD backlight can never be turned off through
/// this register** -- 0 becomes 16. The new protocol's `BL_LCD` is linear and
/// does reach 0.
pub const fn step_lcd_backlight(current: u8, delta: i32) -> u8 {
    let mut val = current as i32 + delta;
    val = (val / LCD_BACKLIGHT_STEP) * LCD_BACKLIGHT_STEP;
    if val < LCD_BACKLIGHT_STEP {
        val = LCD_BACKLIGHT_STEP;
    }
    if val > BACKLIGHT_MAX {
        val = BACKLIGHT_MAX;
    }
    val as u8
}

/// Apply the keyboard backlight update rule.
///
/// Mirrors `kbd_backlight_update()`: quantise to a multiple of 32, then map
/// anything below 32 to 0 and anything above 240 to **0**.
///
/// That second rule is the wrap that makes the Alt+Space chord cycle back to
/// off: 224 + 32 = 256, which quantises to 256 and is `> 240`, so it becomes 0.
///
/// Note it is **not** reachable from an I²C write. A write supplies a `u8`, so
/// the largest post-quantisation value is `(255 / 32) * 32 = 224`, which is not
/// `> 240`. Writing 250 yields **224**, not 0.
pub const fn step_kbd_backlight(current: u8, delta: i32) -> u8 {
    let mut val = current as i32 + delta;
    val = (val / KBD_BACKLIGHT_STEP) * KBD_BACKLIGHT_STEP;
    if val < KBD_BACKLIGHT_STEP {
        val = 0;
    }
    if val > BACKLIGHT_MAX {
        val = 0;
    }
    val as u8
}

/// Value actually stored after an I²C write of `v` to [`RegId::Bkl`].
pub const fn write_lcd_backlight(v: u8) -> u8 {
    step_lcd_backlight(v, 0)
}

/// Value actually stored after an I²C write of `v` to [`RegId::Bk2`].
pub const fn write_kbd_backlight(v: u8) -> u8 {
    step_kbd_backlight(v, 0)
}

// ---------------------------------------------------------------------------
// Replies
// ---------------------------------------------------------------------------

/// A legacy reply: at most 10 bytes.
///
/// Every register replies 2 bytes except [`RegId::C64Mtx`], which replies 10.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reply {
    buf: [u8; 10],
    len: u8,
}

impl Reply {
    /// The `[0, 0]` reply used for unimplemented and unknown registers.
    pub const ZEROS: Reply = Reply::two(0, 0);

    /// A two-byte reply.
    pub const fn two(a: u8, b: u8) -> Self {
        Self {
            buf: [a, b, 0, 0, 0, 0, 0, 0, 0, 0],
            len: 2,
        }
    }

    /// The ten-byte [`RegId::C64Mtx`] reply: the register id then `m[0..9]`.
    pub const fn matrix(matrix: [u8; 9]) -> Self {
        Self {
            buf: [
                RegId::C64Mtx as u8,
                matrix[0],
                matrix[1],
                matrix[2],
                matrix[3],
                matrix[4],
                matrix[5],
                matrix[6],
                matrix[7],
                matrix[8],
            ],
            len: 10,
        }
    }

    /// Bytes to clock out, in wire order.
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len as usize]
    }
}

/// Everything a legacy reply can be built from.
///
/// The firmware assembles its reply during the **write** phase and latches it,
/// so a bare read returns whatever the previous register select left behind.
/// Callers must therefore apply any write *before* building the reply -- the
/// fields here are post-write values.
#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    /// Number of events waiting, saturating at [`KEY_COUNT_MASK`].
    pub fifo_count: u8,
    /// Caps lock active.
    pub capslock: bool,
    /// Num lock active.
    pub numlock: bool,
    /// Current LCD backlight, already quantised.
    pub lcd_backlight: u8,
    /// Current keyboard backlight, already quantised.
    pub kbd_backlight: u8,
    /// Battery percentage in bits `[6:0]`, charging in bit 7.
    pub battery: u8,
    /// Raw column bitmaps; `matrix[8]` is always `0xFF`.
    pub matrix: [u8; 9],
    /// Joystick bits.
    pub js_bits: u8,
    /// Event popped for this transaction, if the register was [`RegId::Fif`].
    pub popped: Option<KeyEvent>,
}

/// Build the reply for a register byte.
///
/// `reg_byte` may carry [`WRITE_MASK`]; it is masked off. Unknown and
/// unimplemented registers yield [`Reply::ZEROS`].
///
/// [`RegId::Rst`] and [`RegId::Off`] are side-effecting: this returns the
/// reply the firmware sends, and the caller is responsible for scheduling the
/// reset / shutdown.
pub fn reply(reg_byte: u8, snap: &Snapshot) -> Reply {
    let Some(reg) = RegId::from_u8(reg_byte) else {
        return Reply::ZEROS;
    };

    match reg {
        RegId::Ver => Reply::two(0x00, BIOS_VERSION),

        RegId::Key => {
            let mut status = snap.fifo_count & KEY_COUNT_MASK;
            if snap.capslock {
                status |= KEY_CAPSLOCK;
            }
            if snap.numlock {
                status |= KEY_NUMLOCK;
            }
            Reply::two(status, 0x00)
        }

        RegId::Bkl => Reply::two(RegId::Bkl as u8, snap.lcd_backlight),
        RegId::Bk2 => Reply::two(RegId::Bk2 as u8, snap.kbd_backlight),
        RegId::Bat => Reply::two(RegId::Bat as u8, snap.battery),

        RegId::Fif => match snap.popped {
            Some(ev) => {
                let [a, b] = ev.to_legacy_bytes();
                Reply::two(a, b)
            }
            None => Reply::ZEROS,
        },

        RegId::C64Mtx => Reply::matrix(snap.matrix),
        RegId::C64Js => Reply::two(RegId::C64Js as u8, snap.js_bits),

        // Write schedules a shutdown; the reply is a constant either way.
        RegId::Off => Reply::two(RegId::Off as u8, 0x01),

        // Reset replies nothing meaningful -- the stock firmware leaves the
        // zeroed buffer in place and then reboots.
        RegId::Rst => Reply::ZEROS,

        // Declared but never wired to the I²C dispatcher.
        RegId::Cfg | RegId::Int | RegId::Deb | RegId::Frq => Reply::ZEROS,
    }
}

/// Delay in seconds before [`RegId::Off`] powers the system down.
///
/// The firmware clamps to a 6 second floor, and **any** write triggers it --
/// including a write of 0. There is no way to cancel it.
pub const fn off_delay_secs(written: u8) -> u8 {
    if written < 6 {
        6
    } else {
        written
    }
}
