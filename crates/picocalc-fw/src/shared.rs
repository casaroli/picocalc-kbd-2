//! State shared between the scan task and the I2C slave task.
//!
//! Both live on the same thread-mode executor, so a blocking critical-section
//! mutex around a `RefCell` is sufficient and cheap. When the hand-rolled I2C
//! ISR replaces the Embassy slave driver this has to become atomics and
//! flip-buffers, because the ISR must never take a lock.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;

use picocalc_proto::legacy::{self, Reply};
use picocalc_proto::Keyboard;

use crate::fifo::Fifo;

/// Everything both tasks touch.
pub struct Shared {
    /// Key event FIFO.
    pub fifo: Fifo,
    /// The key state machine.
    pub keyboard: Keyboard,
    /// Raw column bitmaps for the legacy `0x0C` register.
    pub matrix: [u8; 9],
    /// Joystick bits for the legacy `0x0D` register.
    pub js_bits: u8,
    /// LCD backlight, already quantised.
    pub lcd_backlight: u8,
    /// Keyboard backlight, already quantised.
    pub kbd_backlight: u8,
    /// Battery percentage with the charging flag in bit 7.
    pub battery: u8,
    /// The reply latched during the write phase of an I2C transaction.
    ///
    /// The legacy protocol assembles its response when the register is
    /// selected, not when the master reads, so a bare read returns whatever
    /// the previous selection left here.  Several third-party drivers depend
    /// on that, so it is reproduced rather than tidied away.
    pub latched: Reply,
    /// Pending backlight changes requested over I2C, applied by the scan task
    /// which owns the timers.
    pub lcd_bl_dirty: bool,
    /// As above, for the keyboard backlight.
    pub kbd_bl_dirty: bool,
}

impl Shared {
    const fn new() -> Self {
        Self {
            fifo: Fifo::new(),
            keyboard: Keyboard::new(),
            matrix: [0xff; 9],
            js_bits: 0xff,
            lcd_backlight: legacy::LCD_BACKLIGHT_STEP as u8 * 2,
            kbd_backlight: 0,
            battery: 0,
            latched: Reply::ZEROS,
            lcd_bl_dirty: false,
            kbd_bl_dirty: false,
        }
    }

    /// A snapshot for the legacy reply builder.
    pub fn snapshot(&self) -> legacy::Snapshot {
        legacy::Snapshot {
            fifo_count: self.fifo.len() as u8,
            capslock: self.keyboard.capslock(),
            numlock: self.keyboard.numlock(),
            lcd_backlight: self.lcd_backlight,
            kbd_backlight: self.kbd_backlight,
            battery: self.battery,
            matrix: self.matrix,
            js_bits: self.js_bits,
            popped: None,
        }
    }
}

/// The shared state.
pub static SHARED: Mutex<CriticalSectionRawMutex, RefCell<Shared>> =
    Mutex::new(RefCell::new(Shared::new()));

/// Run a closure with mutable access to the shared state.
pub fn with<R>(f: impl FnOnce(&mut Shared) -> R) -> R {
    SHARED.lock(|s| f(&mut s.borrow_mut()))
}
