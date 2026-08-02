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

use picocalc_proto::{legacy, pmu as proto_pmu, v2};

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
/// Whether the audio capability can honestly be claimed.
///
/// PA14 is SWCLK as well as `PA_EN`, and a `dev-swd` build leaves it to the
/// debugger -- where SWCLK's pull-down holds the amplifiers off for good. The
/// jack can still be sensed, but nothing can be switched, so the bit stays
/// clear rather than promising half of it.
#[cfg(not(feature = "dev-swd"))]
const AUDIO_CAP: u32 = v2::caps::AUDIO;

/// Keys the host is holding down through [`v2::Reg::KeyForce`], packed one
/// index per byte.  A single word, so the scan task reads the whole set
/// without a lock and never sees half an update.
pub static FORCE: AtomicU32 = AtomicU32::new(u32::from_le_bytes(
    [v2::FORCE_NONE, v2::FORCE_NONE, v2::FORCE_NONE, v2::FORCE_NONE],
));

/// Store the held-key list.
pub fn set_force(keys: &[u8; v2::FORCE_LEN]) {
    FORCE.store(u32::from_le_bytes(*keys), Ordering::Relaxed);
}

/// True if the host is holding key `idx` down.
pub fn forced(idx: usize) -> bool {
    let keys = FORCE.load(Ordering::Relaxed).to_le_bytes();
    idx <= u8::MAX as usize && keys.contains(&(idx as u8))
}
#[cfg(feature = "dev-swd")]
const AUDIO_CAP: u32 = 0;

pub const fn caps_bits() -> u32 {
    let base = v2::caps::LEGACY_1F_PRESENT
        | v2::caps::BURST_EVENTS
        | v2::caps::IRQ_LINE
        | v2::caps::RAW_MATRIX
        | v2::caps::BL_LINEAR
        | v2::caps::PMU_SUMMARY
        | v2::caps::PMU_MAILBOX
        | v2::caps::LATENCY_STATS
        | v2::caps::BOOTLOADER_ENTRY
        | v2::caps::KEY_INJECT
        | v2::caps::KEY_FORCE
        | AUDIO_CAP;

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
    /// Amplifier and jack status, see [`v2::audio`].
    pub audio: u8,
    /// Something is in the headphone socket.
    pub hp_present: bool,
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
            audio: v2::audio::status(v2::audio::MODE_OFF, false, false),
            hp_present: false,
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
/// Requested amplifier mode, see [`v2::audio`].
pub static REQ_AUDIO: AtomicU16 = AtomicU16::new(NO_REQUEST);

/// Set when a host has asked to be dropped into the ROM bootloader.
///
/// A flag rather than an action, because the reset must not happen inside the
/// I2C interrupt: the master is mid-transaction at that point and would be
/// left waiting for bytes from a chip that had already restarted. The scan
/// task performs it a few milliseconds later, by which time the transaction
/// has ended and the host has its acknowledgement.
pub static REQ_BOOTLOADER: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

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
// Latency
// ---------------------------------------------------------------------------

/// How long the host takes to collect a keystroke.
///
/// This firmware is the only thing that can see both ends of that interval. It
/// knows when a key was queued -- the same instant the attention line asserted
/// -- and it knows when the host finished clocking that event out, because it
/// is the thing being clocked. So the measurement needs no scope, no second
/// device, and no agreement with the host about anything.
///
/// The clock is the Cortex-M3's cycle counter. Reading it is one load, which
/// is what makes it usable from the I2C interrupt; at 72MHz it wraps every
/// ~59.6 seconds, far longer than any interval being measured, and the
/// subtraction is done modulo 2^32 so a wrap between the two reads is still
/// the right answer.
pub mod latency {
    use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};

    use picocalc_proto::v2;

    /// Cycles per microsecond at the configured 72MHz system clock.
    const CYCLES_PER_US: u32 = 72;

    /// Cycle count when the interval opened.
    static T0: AtomicU32 = AtomicU32::new(0);

    /// True while an interval is open.
    ///
    /// Separate from `T0` because zero is a legal cycle count, and because the
    /// scan task and the interrupt have to agree on whether a measurement is
    /// in progress without either being able to lock.
    static ARMED: AtomicBool = AtomicBool::new(false);

    static LAST: AtomicU16 = AtomicU16::new(0);
    static MIN: AtomicU16 = AtomicU16::new(v2::latency::NO_MIN);
    static MAX: AtomicU16 = AtomicU16::new(0);
    static COUNT: AtomicU16 = AtomicU16::new(0);
    static SUM: AtomicU32 = AtomicU32::new(0);

    /// Read the cycle counter.
    fn cycles() -> u32 {
        /* SAFETY: DWT::CYCCNT is a read-only 32-bit register and this is a
         * plain volatile load of it. It is enabled once at boot by init().
         */

        unsafe { core::ptr::read_volatile(0xe000_1004 as *const u32) }
    }

    /// Turn the cycle counter on. Called once, before anything measures.
    ///
    /// Both bits are needed and in this order: the debug block gates the whole
    /// trace unit, and the counter's own enable does nothing while it is off.
    pub fn init() {
        unsafe {
            /* DEMCR.TRCENA */

            let demcr = 0xe000_edfc as *mut u32;
            core::ptr::write_volatile(demcr, core::ptr::read_volatile(demcr) | 1 << 24);

            /* DWT.CTRL.CYCCNTENA */

            let ctrl = 0xe000_1000 as *mut u32;
            core::ptr::write_volatile(ctrl, core::ptr::read_volatile(ctrl) | 1);
        }
    }

    /// Open an interval. Scan task only, and only for a key queued into an
    /// empty ring.
    ///
    /// Arming on every key would measure the queueing delay of the *last* one
    /// rather than the host's response to the first, and it is the first that
    /// the attention line signalled. A second key arriving while an interval
    /// is open is therefore ignored rather than restarting it.
    pub fn arm() {
        if !ARMED.swap(true, Ordering::Relaxed) {
            T0.store(cycles(), Ordering::Relaxed);
        }
    }

    /// Close an interval and record it. Interrupt side, at the end of a read
    /// that handed over at least one event.
    pub fn sample() {
        if !ARMED.swap(false, Ordering::Relaxed) {
            return;
        }

        let dt = cycles().wrapping_sub(T0.load(Ordering::Relaxed));
        let us = dt / CYCLES_PER_US;

        let us = if us > v2::latency::SATURATED as u32 {
            v2::latency::SATURATED
        }
        else {
            us as u16
        };

        LAST.store(us, Ordering::Relaxed);
        COUNT.fetch_add(1, Ordering::Relaxed);
        SUM.fetch_add(us as u32, Ordering::Relaxed);

        MIN.fetch_min(us, Ordering::Relaxed);
        MAX.fetch_max(us, Ordering::Relaxed);
    }

    /// Discard every sample.
    pub fn reset() {
        LAST.store(0, Ordering::Relaxed);
        MIN.store(v2::latency::NO_MIN, Ordering::Relaxed);
        MAX.store(0, Ordering::Relaxed);
        COUNT.store(0, Ordering::Relaxed);
        SUM.store(0, Ordering::Relaxed);
    }

    /// The statistics, as the register reports them.
    pub fn stats() -> v2::Latency {
        v2::Latency {
            last_us: LAST.load(Ordering::Relaxed),
            min_us: MIN.load(Ordering::Relaxed),
            max_us: MAX.load(Ordering::Relaxed),
            count: COUNT.load(Ordering::Relaxed),
            sum_us: SUM.load(Ordering::Relaxed),
        }
    }
}

// ---------------------------------------------------------------------------
// PMU
// ---------------------------------------------------------------------------

/// State shared between the I2C1 interrupt and the PMU task.
///
/// The PMU task is the only thing that ever touches I2C2, and it is a task
/// rather than an interrupt because an AXP2101 transaction takes hundreds of
/// microseconds -- far too long to do while a host is clocking SCL at us. So
/// nothing here does PMU work; it hands work over and takes answers back.
pub mod pmu {
    use core::cell::RefCell;
    use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::blocking_mutex::Mutex;

    use picocalc_proto::pmu::{Summary, Xfer, XferResult};

    /// The cached summary. Written by the PMU task, read by the interrupt.
    static SUMMARY: Mutex<CriticalSectionRawMutex, RefCell<Summary>> =
        Mutex::new(RefCell::new(Summary::UNKNOWN));

    /// Replace the cached summary. PMU task only.
    pub fn publish(s: Summary) {
        SUMMARY.lock(|c| *c.borrow_mut() = s);
    }

    /// Take a copy of the cached summary.
    pub fn summary() -> Summary {
        SUMMARY.lock(|c| *c.borrow())
    }

    /// The pending mailbox request, if the task has not collected it yet.
    static REQUEST: Mutex<CriticalSectionRawMutex, RefCell<Option<Xfer>>> =
        Mutex::new(RefCell::new(None));

    /// The outcome of the most recent mailbox request.
    static RESULT: Mutex<CriticalSectionRawMutex, RefCell<XferResult>> =
        Mutex::new(RefCell::new(XferResult::IDLE));

    /// Submit a mailbox request. Interrupt side.
    ///
    /// A submission arriving while one is in flight replaces it. The
    /// alternative -- refusing -- would make the mailbox's behaviour depend on
    /// timing the host cannot observe, and a host that submits twice without
    /// reading the result in between has already told us it does not want the
    /// first answer.
    pub fn submit(x: Xfer, status: u8) {
        REQUEST.lock(|c| *c.borrow_mut() = Some(x));
        set_result(XferResult::bare(status));
    }

    /// Take the pending request. PMU task side.
    pub fn take_request() -> Option<Xfer> {
        REQUEST.lock(|c| c.borrow_mut().take())
    }

    /// Record an outcome.
    pub fn set_result(r: XferResult) {
        RESULT.lock(|c| *c.borrow_mut() = r);
    }

    /// The most recent outcome.
    pub fn result() -> XferResult {
        RESULT.lock(|c| *c.borrow())
    }

    /// A pending [`picocalc_proto::pmu::ctl_op`], as `1 << 16 | op << 8 | arg`.
    ///
    /// The presence bit is part of the same word rather than a separate flag,
    /// so the request can never be half-published: any `op`/`arg` pair is a
    /// legal value, including one that would collide with a sentinel.
    static CTL_REQ: AtomicU32 = AtomicU32::new(0);

    /// Submit a control opcode. Interrupt side.
    pub fn request_ctl(op: u8, arg: u8) {
        let word = 1 << 16 | (op as u32) << 8 | arg as u32;
        CTL_REQ.store(word, Ordering::Relaxed);
    }

    /// Take a pending control opcode. PMU task side.
    pub fn take_ctl() -> Option<(u8, u8)> {
        match CTL_REQ.swap(0, Ordering::Relaxed) {
            0 => None,
            w => Some(((w >> 8) as u8, w as u8)),
        }
    }

    /// The last control opcode and its outcome, as
    /// [`picocalc_proto::v2::Reg::PmuCtl`] reports them.
    static CTL_STATE: AtomicU32 = AtomicU32::new(0);

    /// Record how a control opcode went.
    pub fn set_ctl_state(op: u8, status: u8) {
        CTL_STATE.store((op as u32) << 8 | status as u32, Ordering::Relaxed);
    }

    /// The last control opcode and its outcome.
    pub fn ctl_state() -> [u8; 2] {
        let v = CTL_STATE.load(Ordering::Relaxed);
        [(v >> 8) as u8, v as u8]
    }

    /// True while privileged mailbox writes are armed.
    static UNLOCKED: AtomicBool = AtomicBool::new(false);

    /// Set when the arming happens, so the scan task can start its timer.
    static ARMED: AtomicBool = AtomicBool::new(false);

    /// Arm privileged writes. Interrupt side.
    ///
    /// Takes effect immediately rather than waiting for the scan task to notice
    /// -- a host that writes the magic and the privileged register back to back
    /// at 400kHz would otherwise lose a race against an 8ms tick, which is
    /// exactly the kind of intermittent refusal that is impossible to debug
    /// from the far side of an I²C bus.
    pub fn arm_unlock() {
        UNLOCKED.store(true, Ordering::Relaxed);
        ARMED.store(true, Ordering::Relaxed);
    }

    /// True if privileged writes are currently armed.
    pub fn unlocked() -> bool {
        UNLOCKED.load(Ordering::Relaxed)
    }

    /// Take the "just armed" edge. Scan task side.
    pub fn take_armed() -> bool {
        ARMED.swap(false, Ordering::Relaxed)
    }

    /// Disarm. Scan task side, once the window has elapsed.
    pub fn disarm() {
        UNLOCKED.store(false, Ordering::Relaxed);
    }
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

/// Build the v2 snapshot the register dispatch reads from.
pub fn v2_snapshot() -> v2::Snapshot {
    let p = published();
    let scan_cfg = SCAN_CFG.load(Ordering::Relaxed).to_le_bytes();
    let pm = pmu::summary();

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
        charging: pm.has(proto_pmu::flags::CHARGING),
        vbus: pm.has(proto_pmu::flags::VBUS_PRESENT),
        low_batt: pm.has(proto_pmu::flags::LOW_BATT),
        hp_present: p.hp_present,
        matrix: p.matrix,
        js_bits: p.js_bits,
        bl_lcd: p.bl_lcd,
        bl_key: p.bl_key,
        led: p.led,
        diag: diag::encode(),
        latency: latency::stats(),
        audio: p.audio,
        pmu: pm,
        pmu_xfer: pmu::result(),
        pmu_ctl: pmu::ctl_state(),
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
        /* Read straight from the PMU cache rather than routed through the
         * published block. The scan task has nothing to add to it, and going
         * the long way round would mean the battery a legacy client sees lagged
         * the one a v2 client sees by up to one scan period.
         */
        battery: pmu::summary().legacy_byte(),
        matrix: p.matrix,
        js_bits: p.js_bits,
        popped: None,
    }
}
