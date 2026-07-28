//! The key event ring, between the scan task and the I2C1 interrupt.
//!
//! This replaces the mutex-guarded FIFO the A2 milestone used. The hand-rolled
//! ISR must never take a lock -- a slave that blocks stretches SCL, and the
//! critical section the old design needed would have put the whole scan pass
//! in the way of a byte the master is already clocking.
//!
//! So: a single-producer single-consumer ring, with the scan task the only
//! producer and the ISR the only consumer. Nothing else may push or pop. The
//! ISR cannot preempt itself and the producer cannot preempt the ISR, which is
//! what makes the plain acquire/release pairing below sufficient.
//!
//! # Lazy pop
//!
//! A hot read hands out up to [`picocalc_proto::v2::BURST_MAX`] events, but a
//! master is free to NACK after any one of them, and an aborted transfer must
//! not eat the events it never received. [`Ring::peek`] therefore reads without
//! consuming and the ISR only calls [`Ring::commit`] once the transaction has
//! actually ended, at STOP. Events that arrive mid-read stay queued, so the
//! attention line simply stays asserted and the host loops.

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicUsize, Ordering};

use picocalc_proto::legacy::FIFO_SIZE;
use picocalc_proto::{KeyEvent, KeyState};

/// Slots in the ring.
///
/// One slot is always left empty to keep `head == tail` meaning "empty", so
/// the usable depth is [`FIFO_SIZE`] -- exactly the stock firmware's, which
/// matters because the legacy status byte has only five bits for the count and
/// a 32nd event would wrap it to zero, reading as "empty".
const SLOTS: usize = FIFO_SIZE + 1;

const MASK: usize = SLOTS - 1;

/* A power of two keeps the index arithmetic to a mask.  If FIFO_SIZE ever
 * changes this catches it at compile time rather than in the field.
 */
const _: () = assert!(SLOTS.is_power_of_two());

/// A single-producer single-consumer ring of key events.
pub struct Ring {
    /// Events, packed as `state | code << 8`.
    slots: [AtomicU16; SLOTS],
    /// Producer's cursor.
    head: AtomicUsize,
    /// Consumer's cursor.
    tail: AtomicUsize,
    /// An event was dropped because the ring was full.
    overflowed: AtomicBool,
}

const fn pack(ev: KeyEvent) -> u16 {
    (ev.state as u16) | ((ev.code as u16) << 8)
}

fn unpack(v: u16) -> KeyEvent {
    let state = KeyState::from_u8(v as u8).unwrap_or(KeyState::Idle);
    KeyEvent::new(state, (v >> 8) as u8)
}

#[allow(clippy::declare_interior_mutable_const)]
const EMPTY_SLOT: AtomicU16 = AtomicU16::new(0);

impl Ring {
    /// An empty ring.
    pub const fn new() -> Self {
        Self {
            slots: [EMPTY_SLOT; SLOTS],
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            overflowed: AtomicBool::new(false),
        }
    }

    // -- producer side, scan task only -----------------------------------

    /// Queue an event. Returns false if the ring was full, which also latches
    /// the overflow flag.
    ///
    /// Dropping the *new* event rather than the oldest is the stock firmware's
    /// policy and the one clients have been written against.
    pub fn push(&self, ev: KeyEvent) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        let next = (head + 1) & MASK;

        if next == self.tail.load(Ordering::Acquire) {
            self.overflowed.store(true, Ordering::Relaxed);
            return false;
        }

        self.slots[head].store(pack(ev), Ordering::Relaxed);
        self.head.store(next, Ordering::Release);
        true
    }

    /// Queue an event, discarding the oldest if the ring is full.
    ///
    /// This is what `OVERFLOW_ON` selects. Dropping the oldest means moving
    /// `tail`, which belongs to the consumer, so this one path takes a
    /// critical section: without it the store could land between the ISR's
    /// [`Ring::peek`] and its [`Ring::commit`] and hand the master an event
    /// twice.
    ///
    /// The cost is bounded and lands only where it cannot matter. A full ring
    /// means 31 events are queued and the host is not reading, so the few
    /// microseconds of masked interrupts cannot delay a transaction that is
    /// happening anyway. The hot path never comes here.
    pub fn push_force(&self, ev: KeyEvent) {
        if self.push(ev) {
            return;
        }

        cortex_m::interrupt::free(|_| {
            let tail = self.tail.load(Ordering::Relaxed);
            self.tail.store((tail + 1) & MASK, Ordering::Release);
            let _ = self.push(ev);
        });
    }

    // -- either side ------------------------------------------------------

    /// Number of events waiting.
    pub fn len(&self) -> usize {
        let head = self.head.load(Ordering::Acquire);
        let tail = self.tail.load(Ordering::Acquire);
        head.wrapping_sub(tail) & MASK
    }

    /// True if an event has been dropped since the flag was last cleared.
    pub fn overflowed(&self) -> bool {
        self.overflowed.load(Ordering::Relaxed)
    }

    /// Clear the overflow flag.
    pub fn clear_overflow(&self) {
        self.overflowed.store(false, Ordering::Relaxed);
    }

    // -- consumer side, the I2C1 ISR only ---------------------------------

    /// Read the event `n` places from the front without consuming it.
    ///
    /// `peek(0)` is the oldest queued event.
    pub fn peek(&self, n: usize) -> Option<KeyEvent> {
        if n >= self.len() {
            return None;
        }

        let tail = self.tail.load(Ordering::Relaxed);
        let v = self.slots[(tail + n) & MASK].load(Ordering::Relaxed);
        Some(unpack(v))
    }

    /// Consume the `n` events most recently handed out by [`Ring::peek`].
    ///
    /// Called at STOP, once the master can no longer take any of them back.
    pub fn commit(&self, n: usize) {
        if n == 0 {
            return;
        }

        let n = n.min(self.len());
        let tail = self.tail.load(Ordering::Relaxed);
        self.tail.store((tail + n) & MASK, Ordering::Release);
    }

    /// Consume one event.
    pub fn pop(&self) -> Option<KeyEvent> {
        let ev = self.peek(0)?;
        self.commit(1);
        Some(ev)
    }

    /// Discard everything queued.
    pub fn flush(&self) {
        let head = self.head.load(Ordering::Acquire);
        self.tail.store(head, Ordering::Release);
    }
}

impl Default for Ring {
    fn default() -> Self {
        Self::new()
    }
}
