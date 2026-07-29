//! State shared between the scan task and the I2C1 interrupt.
//!
//! The A2 design put everything behind one critical-section mutex and held it
//! across a whole scan pass. That was fine while Embassy's slave driver served
//! I2C from a task, and is not fine now: the ISR is the hot path, and a lock
//! held for the length of a scan is a lock the ISR waits behind while the
//! master is already clocking SCL.
//!
//! So the state is split three ways by who writes it:
//!
//! * **Atomics** for the register-shaped values both sides touch
//!   ([`FLAGS`], [`IRQ_MASK`], [`CONFIG`], [`SCAN_CFG`], [`SEQ`]). Read-
//!   modify-write from either side is a single atomic op.
//! * **[`RING`]**, lock-free, written only by the scan task and read only by
//!   the ISR.
//! * **[`PUBLISHED`]**, the small block of derived state the ISR needs but
//!   cannot compute. The scan task builds it on its own stack and copies it in
//!   under a critical section that spans a 17-byte struct copy and nothing
//!   else -- microseconds, not a scan pass.
//!
//! Anything the ISR wants *done* rather than recorded goes the other way
//! through the request cells below, because the scan task owns the timers.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU16, AtomicU32, AtomicU8, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;

use picocalc_proto::{legacy, v2};

use crate::ring::Ring;

/// The key event ring. Scan task pushes, ISR pops.
pub static RING: Ring = Ring::new();

/// Pending interrupt flags, [`v2::Reg::IrqFlags`].
///
/// Sticky and write-1-to-clear, except [`v2::irq::KEY_AVAILABLE`], which is
/// derived from the ring depth and never stored here.
pub static FLAGS: AtomicU16 = AtomicU16::new(0);

/// Which flags drive the PC10 attention line, [`v2::Reg::IrqMask`].
///
/// Boots with the key bits set so a host that never configures anything still
/// gets told about keystrokes.
pub static IRQ_MASK: AtomicU16 =
    AtomicU16::new(v2::irq::KEY_AVAILABLE | v2::irq::FIFO_OVERFLOW);

/// Behaviour flags, [`v2::Reg::Config`].
pub static CONFIG: AtomicU16 = AtomicU16::new(DEFAULT_CONFIG);

/// Boot value of [`CONFIG`].
///
/// Mirrors the legacy state machine's defaults so the two protocols describe
/// one keyboard rather than two.
const DEFAULT_CONFIG: u16 = v2::cfg::USE_MODS | v2::cfg::REPORT_MODS;

/// `debounce_ms, period_ms, hold_ms, repeat_ms`, packed little-endian.
pub static SCAN_CFG: AtomicU32 = AtomicU32::new(0);

/// Hot-block sequence number, incremented once per hot read.
pub static SEQ: AtomicU8 = AtomicU8::new(0);

/// Capability bitmap, [`v2::Reg::Caps`]. Written once at boot.
pub static CAPS: AtomicU32 = AtomicU32::new(0);

/// What this firmware can actually do.
///
/// Kept honest deliberately: the whole point of the probe is that a host can
/// trust it. Bits for things that are not built yet stay clear, and the
/// registers behind them refuse to answer -- see [`v2::read`].
pub const fn caps_bits() -> u32 {
    let base = v2::caps::LEGACY_1F_PRESENT
        | v2::caps::BURST_EVENTS
        | v2::caps::IRQ_LINE
        | v2::caps::RAW_MATRIX
        | v2::caps::BL_LINEAR;

    /* PA13 is left as SWDIO in a dev-swd build, so PICO_EN is not ours to
     * drive and saying otherwise would be a lie a host could act on.
     */

    #[cfg(not(feature = "dev-swd"))]
    {
        base | v2::caps::PICO_EN_CONTROLLABLE
    }
    #[cfg(feature = "dev-swd")]
    {
        base
    }
}

// ---------------------------------------------------------------------------
// Published state
// ---------------------------------------------------------------------------

/// Derived state the ISR needs and cannot compute for itself.
#[derive(Clone, Copy)]
pub struct Published {
    /// Raw column bitmaps, legacy `0x0C`.
    pub matrix: [u8; 9],
    /// Joystick bits, legacy `0x0D`.
    pub js_bits: u8,
    /// Held modifiers, see [`v2::mods`].
    pub mod_bits: u8,
    /// Caps lock active.
    pub capslock: bool,
    /// Num lock active.
    pub numlock: bool,
    /// LCD backlight, linear.
    pub bl_lcd: u8,
    /// Keyboard backlight, linear.
    pub bl_key: u8,
    /// Indicator LED mode.
    pub led: u8,
    /// Battery percentage with the charging flag in bit 7. Zero until the PMU
    /// lands.
    pub battery: u8,
}

impl Published {
    const fn new() -> Self {
        Self {
            matrix: [0xFF; 9],
            js_bits: 0xFF,
            mod_bits: 0,
            capslock: false,
            numlock: false,
            bl_lcd: legacy::LCD_BACKLIGHT_STEP as u8 * 2,
            bl_key: 0,
            led: 0,
            battery: 0,
        }
    }
}

/// The published block. Written by the scan task, read by the ISR.
pub static PUBLISHED: Mutex<CriticalSectionRawMutex, RefCell<Published>> =
    Mutex::new(RefCell::new(Published::new()));

/// Replace the published block. Scan task only.
pub fn publish(p: Published) {
    PUBLISHED.lock(|c| *c.borrow_mut() = p);
}

/// Take a copy of the published block.
pub fn published() -> Published {
    PUBLISHED.lock(|c| *c.borrow())
}

// ---------------------------------------------------------------------------
// Requests: ISR -> scan task
// ---------------------------------------------------------------------------

/// Sentinel for "nothing requested" in the cells below.
///
/// The payloads are all bytes, so any value with a high bit set is
/// unambiguous and the whole request is one atomic word -- no flag to get out
/// of step with the value.
pub const NO_REQUEST: u16 = 0xFFFF;

/// Requested LCD backlight.
pub static REQ_BL_LCD: AtomicU16 = AtomicU16::new(NO_REQUEST);
/// Requested keyboard backlight.
pub static REQ_BL_KEY: AtomicU16 = AtomicU16::new(NO_REQUEST);
/// Requested indicator LED mode.
pub static REQ_LED: AtomicU16 = AtomicU16::new(NO_REQUEST);
/// Requested lock state, see [`v2::locks`].
pub static REQ_LOCKS: AtomicU16 = AtomicU16::new(NO_REQUEST);

/// Record a request. ISR side.
pub fn request(cell: &AtomicU16, value: u8) {
    cell.store(value as u16, Ordering::Relaxed);
}

/// Take a request, leaving the cell empty. Scan task side.
pub fn take_request(cell: &AtomicU16) -> Option<u8> {
    match cell.swap(NO_REQUEST, Ordering::Relaxed) {
        NO_REQUEST => None,
        v => Some(v as u8),
    }
}

// ---------------------------------------------------------------------------
// Interrupt flags
// ---------------------------------------------------------------------------

/// Set interrupt flags. Safe from either side.
pub fn set_flags(bits: u16) {
    FLAGS.fetch_or(bits, Ordering::Relaxed);
}

/// Clear interrupt flags. Safe from either side.
pub fn clear_flags(bits: u16) {
    FLAGS.fetch_and(!bits, Ordering::Relaxed);
}

/// The flags as a host sees them.
///
/// [`v2::irq::KEY_AVAILABLE`] is a level bit derived from the ring rather than
/// a stored one, so it can never be left set over an empty FIFO -- which is
/// exactly the failure the legacy protocol's interrupt register has.
pub fn flags() -> u16 {
    let mut f = FLAGS.load(Ordering::Relaxed);

    if RING.len() > 0 {
        f |= v2::irq::KEY_AVAILABLE;
    }
    if RING.overflowed() {
        f |= v2::irq::FIFO_OVERFLOW;
    }

    f
}

/// True when the attention line should be asserted.
pub fn attention() -> bool {
    flags() & IRQ_MASK.load(Ordering::Relaxed) != 0
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

/// Free-running counters behind [`v2::Reg::Diag`].
///
/// These exist to answer a question two rounds of code reading could not: when
/// a register read is served as a bare one, which path lost the selection. A
/// host reads them before and after a soak and takes the difference.
pub mod diag {
    use core::sync::atomic::{AtomicU16, Ordering};

    use picocalc_proto::v2;

    #[allow(clippy::declare_interior_mutable_const)]
    const ZERO: AtomicU16 = AtomicU16::new(0);

    static COUNTERS: [AtomicU16; v2::DIAG_COUNT] = [ZERO; v2::DIAG_COUNT];

    /// Count one occurrence. Safe from the interrupt.
    pub fn bump(which: usize) {
        if which < v2::DIAG_COUNT {
            COUNTERS[which].fetch_add(1, Ordering::Relaxed);
        }
    }

    /// The counters, little-endian, in [`v2::diag`] order.
    pub fn encode() -> [u8; v2::DIAG_LEN] {
        let mut out = [0u8; v2::DIAG_LEN];

        for (i, c) in COUNTERS.iter().enumerate() {
            let v = c.load(Ordering::Relaxed).to_le_bytes();
            out[2 * i] = v[0];
            out[2 * i + 1] = v[1];
        }

        out
    }
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

/// Build the v2 snapshot the register dispatch reads from.
pub fn v2_snapshot() -> v2::Snapshot {
    let p = published();
    let scan_cfg = SCAN_CFG.load(Ordering::Relaxed).to_le_bytes();

    v2::Snapshot {
        fifo_count: RING.len() as u8,
        overflowed: RING.overflowed(),
        seq: SEQ.load(Ordering::Relaxed),
        irq_flags: flags(),
        irq_mask: IRQ_MASK.load(Ordering::Relaxed),
        config: CONFIG.load(Ordering::Relaxed),
        scan_cfg,
        caps: CAPS.load(Ordering::Relaxed),
        capslock: p.capslock,
        numlock: p.numlock,
        mod_bits: p.mod_bits,
        charging: p.battery & legacy::BAT_CHARGING != 0,
        vbus: false,
        low_batt: false,
        hp_present: false,
        matrix: p.matrix,
        js_bits: p.js_bits,
        bl_lcd: p.bl_lcd,
        bl_key: p.bl_key,
        led: p.led,
        diag: diag::encode(),
    }
}

/// Build the legacy snapshot, minus the popped event, which the ISR fills in.
pub fn legacy_snapshot() -> legacy::Snapshot {
    let p = published();

    legacy::Snapshot {
        fifo_count: RING.len() as u8,
        capslock: p.capslock,
        numlock: p.numlock,
        lcd_backlight: p.bl_lcd,
        kbd_backlight: p.bl_key,
        battery: p.battery,
        matrix: p.matrix,
        js_bits: p.js_bits,
        popped: None,
    }
}
