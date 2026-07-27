//! The key event FIFO.
//!
//! 31 entries deep, matching `FIFO_SIZE` in the stock firmware, with the same
//! overflow policy: when `OVERFLOW_ON` is clear (the default, and the only
//! reachable setting over I2C) a full FIFO drops the *new* event rather than
//! overwriting the oldest.

use picocalc_proto::legacy::FIFO_SIZE;
use picocalc_proto::{KeyEvent, KeyState};

/// A fixed-capacity ring of key events.
pub struct Fifo {
    buf: [KeyEvent; FIFO_SIZE],
    read: usize,
    write: usize,
    count: usize,
    overflowed: bool,
}

impl Default for Fifo {
    fn default() -> Self {
        Self::new()
    }
}

impl Fifo {
    /// An empty FIFO.
    pub const fn new() -> Self {
        Self {
            buf: [KeyEvent::new(KeyState::Idle, 0); FIFO_SIZE],
            read: 0,
            write: 0,
            count: 0,
            overflowed: false,
        }
    }

    /// Number of events waiting.
    pub const fn len(&self) -> usize {
        self.count
    }

    /// True if no events are waiting.
    #[allow(dead_code)]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// True if an event has been dropped since the flag was last cleared.
    #[allow(dead_code)]
    pub const fn overflowed(&self) -> bool {
        self.overflowed
    }

    /// Clear the overflow flag.
    #[allow(dead_code)]
    pub fn clear_overflow(&mut self) {
        self.overflowed = false;
    }

    /// Discard everything.
    #[allow(dead_code)]
    pub fn flush(&mut self) {
        self.read = 0;
        self.write = 0;
        self.count = 0;
    }

    /// Push an event.  Returns false if it was dropped because the FIFO was
    /// full, which also latches the overflow flag.
    pub fn push(&mut self, ev: KeyEvent) -> bool {
        if self.count >= FIFO_SIZE {
            self.overflowed = true;
            return false;
        }

        self.buf[self.write] = ev;
        self.write = (self.write + 1) % FIFO_SIZE;
        self.count += 1;
        true
    }

    /// Push, overwriting the oldest event if the FIFO is full.
    ///
    /// This is what `OVERFLOW_ON` selects.  The stock firmware cannot reach it
    /// over I2C because the config register is not writable there, but the
    /// path exists and is kept.
    pub fn push_force(&mut self, ev: KeyEvent) {
        if self.push(ev) {
            return;
        }

        self.buf[self.write] = ev;
        self.write = (self.write + 1) % FIFO_SIZE;
        self.read = (self.read + 1) % FIFO_SIZE;
    }

    /// Pop the oldest event, or `None` if empty.
    pub fn pop(&mut self) -> Option<KeyEvent> {
        if self.count == 0 {
            return None;
        }

        let ev = self.buf[self.read];
        self.read = (self.read + 1) % FIFO_SIZE;
        self.count -= 1;
        Some(ev)
    }
}
