//! The new protocol at I²C address `0x1E`.
//!
//! Set as the STM32's second own-address (OAR2/ENDUAL), so it coexists with
//! [`crate::legacy`] on `0x1F`. **Host firmware detection is a probe of
//! `0x1E`: a NACK means stock firmware.**
//!
//! Unlike the legacy protocol there is no mandatory inter-phase delay and
//! repeated-START is supported, so a poll is one transaction.

use crate::event::{KeyEvent, KeyState};
use crate::pmu;

/// 7-bit I²C address of the new protocol.
pub const ADDRESS: u8 = 0x1E;

/// Set in the register byte to make a transaction a write. Same convention as
/// the legacy protocol, for familiarity.
pub const WRITE_MASK: u8 = 0x80;

/// Value of [`Reg::WhoAmI`]: `"PKB"` then the protocol generation.
pub const WHO_AM_I: [u8; 4] = [0x50, 0x4B, 0x42, 0x01];

/// How many keys [`Reg::KeyForce`] can hold down at once.  Four is enough
/// for a modifier, a second modifier and a key, with one spare.
pub const FORCE_LEN: usize = 4;

/// Value in a [`Reg::KeyForce`] slot meaning "nothing held".
pub const FORCE_NONE: u8 = 0xFF;

/// Maximum events a single hot read can carry.
pub const BURST_MAX: usize = 8;

/// Length of the hot block: a 4-byte header then [`BURST_MAX`] events.
pub const HOT_BLOCK_LEN: usize = 4 + 2 * BURST_MAX;

/// New-protocol registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Reg {
    /// Identity, 4 bytes. See [`WHO_AM_I`].
    WhoAmI = 0x00,
    /// Firmware version, 6 bytes.
    FwVersion = 0x01,
    /// Capability bitmap, 4 bytes LE. See [`caps`].
    Caps = 0x02,
    /// Hot-block header only, non-destructive. 4 bytes.
    Status = 0x03,
    /// Pending interrupt flags, 2 bytes. Write-1-to-clear. See [`irq`].
    IrqFlags = 0x04,
    /// Which flags drive the attention line, 2 bytes.
    IrqMask = 0x05,
    /// Behaviour flags, 2 bytes. See [`cfg`].
    Config = 0x06,
    /// `debounce_ms, period_ms, hold_ms, repeat_ms`.
    ScanCfg = 0x07,
    /// Explicit alias of the hot read, [`HOT_BLOCK_LEN`] bytes.
    KeyEvents = 0x08,
    /// Debounced matrix + buttons + mods, 12 bytes. No FIFO interaction.
    KeyState = 0x09,
    /// Modifier and lock state, 2 bytes. Writable to force locks.
    ModLock = 0x0A,
    /// FIFO control, 1 byte: `0x01` flush, `0x02` clear overflow.
    FifoCtl = 0x0B,
    /// Push a synthetic key event into the FIFO, 2 bytes: `state, code`.
    /// Write-only. See [`caps::KEY_INJECT`].
    ///
    /// The event is indistinguishable from a real one once it is in the ring,
    /// which is the point: it lets a host exercise its keyboard path with no
    /// finger on the keyboard.
    KeyInject = 0x0C,
    /// Hold keys down from the host: up to [`FORCE_LEN`] key indices, each
    /// [`FORCE_NONE`] for an empty slot, applied to every scan.  Write-only.
    /// See [`caps::KEY_FORCE`].
    ///
    /// Unlike [`Reg::KeyInject`], which appends a finished event to the
    /// queue, this injects at the matrix and the event is produced by the
    /// scanner exactly as a real press would be.  It is therefore the only
    /// way to exercise the modifier layer -- Alt+B, the backlight steps --
    /// from a host.
    KeyForce = 0x0D,
    /// Key-to-host latency statistics, [`latency::LEN`] bytes. See
    /// [`latency`]. Any write resets them.
    Latency = 0x0E,
    /// Diagnostic counters, [`DIAG_LEN`] bytes. See [`diag`].
    Diag = 0x0F,
    /// LCD backlight, linear 0-255. **0 is truly off**, unlike legacy.
    BlLcd = 0x10,
    /// Keyboard backlight, linear 0-255.
    BlKey = 0x11,
    /// Indicator LED mode.
    Led = 0x12,
    /// Audio amp enable / headphone status.
    Audio = 0x13,
    /// Cached PMU summary, 12 bytes.
    PmuSummary = 0x20,
    /// PMU control opcode + argument.
    PmuCtl = 0x21,
    /// Submit an asynchronous AXP2101 transfer.
    PmuXfer = 0x22,
    /// Collect the result of a [`Reg::PmuXfer`].
    PmuXferResult = 0x23,
    /// Power control opcode. See [`power_op`].
    PowerCtl = 0x30,
    /// Power state, 6 bytes.
    PowerState = 0x31,
    /// 64 bytes of STM32 SRAM that survive a `PICO_EN` rail cut.
    Scratch = 0x32,
    /// LSE-backed epoch. The only clock that survives the rail cut.
    Rtc = 0x33,
    /// Backup-register panic info, 8 bytes. Survives an MCU reset.
    PanicInfo = 0x40,
    /// Drain the firmware log ring.
    LogRead = 0x41,
    /// `0x01` disable the legacy address, `0x02` re-enable.
    ProtoCtl = 0x7E,
    /// Magic unlock arming privileged PMU writes for one second.
    Unlock = 0x7F,
}

impl Reg {
    /// Decode a register id, ignoring [`WRITE_MASK`].
    ///
    /// Unknown ids return `None`. Unlike the legacy protocol an unknown
    /// register is not silently answered with zeros -- see [`read`], which
    /// distinguishes "not a register" from "a register that reads as zero", so
    /// a host probing for capabilities gets an honest answer.
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v & !WRITE_MASK {
            0x00 => Some(Self::WhoAmI),
            0x01 => Some(Self::FwVersion),
            0x02 => Some(Self::Caps),
            0x03 => Some(Self::Status),
            0x04 => Some(Self::IrqFlags),
            0x05 => Some(Self::IrqMask),
            0x06 => Some(Self::Config),
            0x07 => Some(Self::ScanCfg),
            0x08 => Some(Self::KeyEvents),
            0x09 => Some(Self::KeyState),
            0x0A => Some(Self::ModLock),
            0x0B => Some(Self::FifoCtl),
            0x0C => Some(Self::KeyInject),
            0x0D => Some(Self::KeyForce),
            0x0E => Some(Self::Latency),
            0x0F => Some(Self::Diag),
            0x10 => Some(Self::BlLcd),
            0x11 => Some(Self::BlKey),
            0x12 => Some(Self::Led),
            0x13 => Some(Self::Audio),
            0x20 => Some(Self::PmuSummary),
            0x21 => Some(Self::PmuCtl),
            0x22 => Some(Self::PmuXfer),
            0x23 => Some(Self::PmuXferResult),
            0x30 => Some(Self::PowerCtl),
            0x31 => Some(Self::PowerState),
            0x32 => Some(Self::Scratch),
            0x33 => Some(Self::Rtc),
            0x40 => Some(Self::PanicInfo),
            0x41 => Some(Self::LogRead),
            0x7E => Some(Self::ProtoCtl),
            0x7F => Some(Self::Unlock),
            _ => None,
        }
    }
}

/// True if a register byte has the write bit set.
pub const fn is_write(reg_byte: u8) -> bool {
    reg_byte & WRITE_MASK != 0
}

/// Capability bits, [`Reg::Caps`], u32 LE.
pub mod caps {
    /// The legacy `0x1F` address is also being served.
    pub const LEGACY_1F_PRESENT: u32 = 1 << 0;
    /// Burst key reads are supported.
    pub const BURST_EVENTS: u32 = 1 << 1;
    /// The PC10 attention line is wired and driven.
    pub const IRQ_LINE: u32 = 1 << 2;
    /// The PC11 host-wake line is wired and honoured.
    pub const WAKE_LINE: u32 = 1 << 3;
    /// Cached PMU summary available.
    pub const PMU_SUMMARY: u32 = 1 << 4;
    /// PMU passthrough mailbox available.
    pub const PMU_MAILBOX: u32 = 1 << 5;
    /// Power control opcodes honoured.
    pub const POWER_CTL: u32 = 1 << 6;
    /// Raw matrix readable.
    pub const RAW_MATRIX: u32 = 1 << 7;
    /// Scan timing is writable.
    pub const SCAN_CFG_WRITABLE: u32 = 1 << 8;
    /// Firmware log readable over I²C.
    pub const LOG_BUFFER: u32 = 1 << 9;
    /// The MCU can enter STOP.
    pub const STOP_MODE: u32 = 1 << 10;
    /// Backlights are linear 0-255 rather than quantised.
    pub const BL_LINEAR: u32 = 1 << 11;
    /// Ghost suppression is implemented.
    pub const GHOST_SUPPRESSION: u32 = 1 << 12;
    /// `PICO_EN` is under firmware control. **Clear in `dev-swd` builds**,
    /// where PA13 is left as SWDIO.
    pub const PICO_EN_CONTROLLABLE: u32 = 1 << 13;
    /// Panic info is retained across a reset.
    pub const PANIC_INFO: u32 = 1 << 14;
    /// [`Reg::Latency`] answers with real measurements.
    pub const LATENCY_STATS: u32 = 1 << 15;
    /// [`power_op::BOOTLOADER`] is honoured: the co-processor can be put into
    /// its ROM bootloader over I²C, so flashing it needs no serial lead.
    ///
    /// Deliberately its own bit rather than [`POWER_CTL`], which promises the
    /// whole power state machine. This is one opcode of it.
    pub const BOOTLOADER_ENTRY: u32 = 1 << 17;
    /// [`Reg::Audio`] works: the amplifiers can be switched and the headphone
    /// jack is sensed.
    pub const AUDIO: u32 = 1 << 16;
    /// [`Reg::KeyInject`] is honoured: a host can push a synthetic key event
    /// into the FIFO and exercise its keyboard path without a keypress.
    pub const KEY_INJECT: u32 = 1 << 18;
    /// [`Reg::KeyForce`] is honoured: a host can hold keys down at the
    /// matrix and drive the modifier layer without touching the keyboard.
    pub const KEY_FORCE: u32 = 1 << 19;
}

/// Interrupt flags, [`Reg::IrqFlags`], u16.
///
/// All are sticky write-1-to-clear **except** [`irq::KEY_AVAILABLE`], which is
/// a derived level bit that clears itself when the FIFO drains.
pub mod irq {
    /// Level bit: the FIFO is non-empty.
    pub const KEY_AVAILABLE: u16 = 1 << 0;
    /// The FIFO overflowed and events were lost.
    pub const FIFO_OVERFLOW: u16 = 1 << 1;
    /// Caps or num lock toggled.
    pub const LOCK_CHANGED: u16 = 1 << 2;
    /// The PMU raised an interrupt.
    pub const PMU_EVENT: u16 = 1 << 3;
    /// AXP power button short press.
    pub const POWER_BUTTON: u16 = 1 << 4;
    /// Headphone inserted or removed.
    pub const HP_CHANGED: u16 = 1 << 5;
    /// A PMU mailbox transfer completed.
    pub const MAILBOX_DONE: u16 = 1 << 6;
    /// Battery crossed the low threshold.
    pub const LOW_BATTERY: u16 = 1 << 7;
    /// Charge state changed.
    pub const CHARGE_CHANGED: u16 = 1 << 8;
    /// VBUS appeared or disappeared.
    pub const VBUS_CHANGED: u16 = 1 << 9;
    /// Shutdown is imminent; 5 second grace.
    pub const SHUTDOWN_IMMINENT: u16 = 1 << 10;
    /// Firmware finished booting, or exited STOP.
    pub const FW_READY: u16 = 1 << 11;
    /// Bus recovery, PMU timeout, or a panic was recorded.
    pub const ERROR: u16 = 1 << 15;
}

/// Behaviour flags, [`Reg::Config`], u16.
pub mod cfg {
    /// Modifiers transform the reported character.
    pub const USE_MODS: u16 = 1 << 0;
    /// Modifiers are reported as their own events.
    pub const REPORT_MODS: u16 = 1 << 1;
    /// On overflow, overwrite the oldest event instead of dropping the new one.
    pub const OVERFLOW_OVERWRITE: u16 = 1 << 2;
    /// Suppress ghosted keys in the FIFO. Never applied to the raw matrix.
    pub const GHOST_SUPPRESS: u16 = 1 << 3;
    /// Give the legacy address its own mirror FIFO.
    pub const LEGACY_FIFO_MIRROR: u16 = 1 << 4;
    /// Periodically re-pulse the attention line for edge-only hosts.
    pub const IRQ_REPULSE: u16 = 1 << 5;
    /// Never enter STOP.
    pub const NEVER_STOP: u16 = 1 << 6;
    /// The host implements the PC11 wake handshake, so STOP is safe while it
    /// is running.
    pub const ALLOW_STOP_WITH_HOST: u16 = 1 << 7;
    /// Wake when VBUS appears.
    pub const WAKE_ON_VBUS: u16 = 1 << 8;
    /// Report the Enter key rather than `I` in the joystick fire bit, fixing
    /// the legacy bug.
    pub const FIRE_BIT_IS_ENTER: u16 = 1 << 9;
    /// Let the legacy version register report the true firmware version.
    pub const VER_REPORTS_TRUE: u16 = 1 << 10;
    /// Enable the host watchdog.
    pub const HOST_WDT_EN: u16 = 1 << 14;
}

/// [`Reg::PowerCtl`] opcodes.
pub mod power_op {
    /// Cut `PICO_EN` after `arg` seconds.
    pub const PICO_OFF: u8 = 0x01;
    /// Restore `PICO_EN`.
    pub const PICO_ON: u8 = 0x02;
    /// Power-cycle the host, off for `arg` milliseconds.
    pub const PICO_CYCLE: u8 = 0x03;
    /// Full AXP2101 shutdown after `arg` seconds.
    pub const SYSTEM_OFF: u8 = 0x04;
    /// Reset the MCU after `arg` seconds.
    pub const MCU_RESET: u8 = 0x05;
    /// Hint whether the MCU may sleep.
    pub const SLEEP_HINT: u8 = 0x06;
    /// Inhibit sleep for `arg` milliseconds.
    pub const KEEP_AWAKE: u8 = 0x07;

    /// Reset into the ROM bootloader, ready to be flashed.
    ///
    /// **Requires [`Reg::Unlock`] to be armed.** This stops the co-processor
    /// being a co-processor: no keyboard, no backlight, no PMU service, until
    /// something writes new firmware. That it is recoverable only by flashing
    /// is exactly what the guard is for.
    ///
    /// The point of it is that the alternative is worse. Entering the
    /// bootloader otherwise needs a serial lead on an internal header, and a
    /// lead that has to be right is a lead that is sometimes wrong -- which is
    /// the failure that prompted this. I²C is the link that is proven working
    /// by the act of asking.
    pub const BOOTLOADER: u8 = 0x08;
}

/// Status byte 0 of the hot block.
pub mod s0 {
    /// FIFO count, saturating at 63.
    pub const COUNT_MASK: u8 = 0x3F;
    /// The FIFO overflowed since the flag was last cleared.
    pub const OVERFLOW: u8 = 1 << 6;
    /// At least one unmasked interrupt flag is set.
    pub const IRQ_PENDING: u8 = 1 << 7;
}

/// Status byte 1 of the hot block.
pub mod s1 {
    /// Caps lock active.
    pub const CAPSLOCK: u8 = 1 << 0;
    /// Num lock active.
    pub const NUMLOCK: u8 = 1 << 1;
    /// Any modifier is held.
    pub const ANY_MOD: u8 = 1 << 2;
    /// A PMU event is pending.
    pub const PMU_EVENT: u8 = 1 << 3;
    /// Battery is charging.
    pub const CHARGING: u8 = 1 << 4;
    /// VBUS present.
    pub const VBUS: u8 = 1 << 5;
    /// Battery is low.
    pub const LOW_BATT: u8 = 1 << 6;
    /// Headphones inserted.
    pub const HP_PRESENT: u8 = 1 << 7;
}

/// A decoded hot block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HotBlock {
    /// Status byte 0, see [`s0`].
    pub s0: u8,
    /// Status byte 1, see [`s1`].
    pub s1: u8,
    /// Free-running sequence number, +1 per hot read. Lets the host detect a
    /// lost or duplicated burst.
    pub seq: u8,
    /// Number of valid events in `events`.
    pub count: u8,
    /// The events. Slots beyond `count` are `(Idle, 0)`.
    pub events: [KeyEvent; BURST_MAX],
}

impl HotBlock {
    /// Encode into wire bytes.
    pub fn encode(&self) -> [u8; HOT_BLOCK_LEN] {
        let mut out = [0u8; HOT_BLOCK_LEN];
        out[0] = self.s0;
        out[1] = self.s1;
        out[2] = self.seq;
        out[3] = self.count;
        for (i, ev) in self.events.iter().enumerate() {
            let [a, b] = ev.to_legacy_bytes();
            out[4 + 2 * i] = a;
            out[5 + 2 * i] = b;
        }
        out
    }

    /// Decode from wire bytes.
    ///
    /// Returns `None` if a state byte is not a valid [`KeyState`].
    pub fn decode(buf: &[u8; HOT_BLOCK_LEN]) -> Option<Self> {
        let mut events = [KeyEvent::new(KeyState::Idle, 0); BURST_MAX];
        for (i, slot) in events.iter_mut().enumerate() {
            let state = KeyState::from_u8(buf[4 + 2 * i])?;
            *slot = KeyEvent::new(state, buf[5 + 2 * i]);
        }
        Some(Self {
            s0: buf[0],
            s1: buf[1],
            seq: buf[2],
            count: buf[3],
            events,
        })
    }

    /// The valid events only.
    pub fn valid(&self) -> &[KeyEvent] {
        let n = (self.count as usize).min(BURST_MAX);
        &self.events[..n]
    }
}

// ---------------------------------------------------------------------------
// Register dispatch
// ---------------------------------------------------------------------------

/// Value of [`Reg::FwVersion`]: `major, minor, patch` then three reserved
/// bytes.
///
/// Independent of the legacy [`crate::legacy::BIOS_VERSION`], which is frozen
/// at `0x16` forever because clients gate on it.
pub const FW_VERSION: [u8; 6] = [0, 3, 0, 0, 0, 0];

/// Longest reply any register produces, and therefore the size of the buffer
/// the firmware clocks out of.
///
/// The hot block is the longest thing implemented. [`Reg::Scratch`] is 64
/// bytes and will raise this when it lands; it is not implemented yet.
pub const MAX_REPLY: usize = HOT_BLOCK_LEN;

/// Byte clocked out when a master reads past the end of a reply.
///
/// Zero rather than `0xFF` so that an over-read of the hot block yields more
/// `(Idle, 0)` empty-event pairs rather than a run of plausible-looking
/// keycodes.
pub const PAD: u8 = 0x00;

/// Number of diagnostic counters in [`Reg::Diag`].
pub const DIAG_COUNT: usize = 8;

/// Length of [`Reg::Diag`]: [`DIAG_COUNT`] little-endian `u16`s.
pub const DIAG_LEN: usize = 2 * DIAG_COUNT;

/// Index of each counter within [`Reg::Diag`].
///
/// These exist to answer one question that inspection could not: when a
/// register read is served as a bare one, which path lost the selection. They
/// are free-running and wrap; a host reads them before and after and takes the
/// difference.
pub mod diag {
    /// Reads served as the hot block because no register was selected. During
    /// a pure register-read workload this should not move at all.
    pub const BARE_READ: usize = 0;
    /// A received byte was drained inside the ADDR handler, meaning it arrived
    /// alongside the address event.
    pub const RXNE_AT_ADDR: usize = 1;
    /// A STOPF was consumed inside the ADDR handler, meaning the previous
    /// transaction's stop and this one's start were seen together.
    pub const STOPF_AT_ADDR: usize = 2;
    /// Receiver overrun: a byte was lost.
    pub const OVR: usize = 3;
    /// Bus error. The errata says these can be spurious.
    pub const BERR: usize = 4;
    /// Arbitration lost.
    pub const ARLO: usize = 5;
    /// Bus recoveries performed.
    pub const RECOVER: usize = 6;
    /// A write ran past the receive buffer.
    pub const RX_FULL: usize = 7;
}

/// Modifier bitmap, byte 10 of [`Reg::KeyState`] and byte 0 of
/// [`Reg::ModLock`].
///
/// Bit positions follow [`crate::keymap::Mod`]'s discriminants, so bit 0 is
/// unused.
pub mod mods {
    /// Symbol modifier. Declared by the firmware; no physical key maps to it.
    pub const SYM: u8 = 1 << 1;
    /// Alt.
    pub const ALT: u8 = 1 << 2;
    /// Left shift.
    pub const SHIFT_L: u8 = 1 << 3;
    /// Right shift.
    pub const SHIFT_R: u8 = 1 << 4;
    /// Ctrl.
    pub const CTRL: u8 = 1 << 5;
}

/// Lock bitmap, byte 11 of [`Reg::KeyState`] and byte 1 of [`Reg::ModLock`].
pub mod locks {
    /// Caps lock active.
    pub const CAPS: u8 = 1 << 0;
    /// Num lock active.
    pub const NUM: u8 = 1 << 1;
}

/// Amplifier and headphone jack, [`Reg::Audio`].
///
/// # Why the co-processor owns this at all
///
/// The sound itself is the host's: two PWM pins on the Pico drive a buffer, an
/// RC filter and then the jack. But the amplifier enable and the jack's detect
/// contact are both wired to the co-processor, so the host can generate a
/// waveform and still not be heard, and cannot tell whether anything is
/// plugged in. That is what this register is for.
///
/// # The default is off, deliberately
///
/// Enabling an amplifier makes a noise -- the supply steps and the speaker
/// coil moves. Doing that at every boot, on a device whose owner may be in a
/// quiet room, is a decision for whoever is driving the audio rather than for
/// firmware that has no idea whether anything is about to be played. So the
/// amplifiers come up off and a host asks for [`audio::MODE_AUTO`] when it is
/// ready to make sound.
pub mod audio {
    /// Amplifiers off, whatever is plugged in. The boot state.
    pub const MODE_OFF: u8 = 0;
    /// Amplifiers on, whatever is plugged in.
    ///
    /// Driving the speakers with headphones inserted is not possible on this
    /// board -- the jack switch disconnects them mechanically -- so this is
    /// not dangerous, merely pointless in that case. It exists because a host
    /// testing the amplifier path should not have to unplug anything.
    pub const MODE_ON: u8 = 1;
    /// Amplifiers follow the jack: on when nothing is inserted, off when
    /// something is. What a user expects, and what the stock firmware does.
    pub const MODE_AUTO: u8 = 2;

    /// Read: the amplifier enable is currently asserted.
    pub const AMP_ON: u8 = 1 << 0;
    /// Read: something is in the headphone socket.
    pub const HP_PRESENT: u8 = 1 << 1;
    /// Read: the mode, in bits 3:2.
    pub const MODE_SHIFT: u8 = 2;
    /// Mask of the mode field once shifted down.
    pub const MODE_MASK: u8 = 0x03;

    /// Compose the byte the register reports.
    pub const fn status(mode: u8, amp_on: bool, hp: bool) -> u8 {
        let mut v = (mode & MODE_MASK) << MODE_SHIFT;

        if amp_on {
            v |= AMP_ON;
        }
        if hp {
            v |= HP_PRESENT;
        }
        v
    }

    /// The mode a status byte reports.
    pub const fn mode_of(status: u8) -> u8 {
        (status >> MODE_SHIFT) & MODE_MASK
    }

    /// True if `mode` is one this firmware implements.
    pub const fn known(mode: u8) -> bool {
        matches!(mode, MODE_OFF | MODE_ON | MODE_AUTO)
    }
}

/// Key-to-host latency, [`Reg::Latency`].
///
/// # What is actually being measured
///
/// The firmware is the only thing on either side of this link that can see
/// both ends of it. It knows the instant a keypress was queued -- which is
/// also the instant the attention line asserted -- and it knows the instant
/// the host finished clocking that event out, because it is the thing being
/// clocked. The difference is the whole of the host's response time, and it
/// needs no instrument and no second device to measure.
///
/// The clock is the Cortex-M3's cycle counter, so the resolution is one CPU
/// cycle and the cost in the interrupt is a single load.
///
/// **The interval starts only when an event is queued into an *empty* ring.**
/// A burst arriving while the host is already being told about the first one
/// would otherwise report the queueing delay of the last key rather than the
/// response time to the first, and it is the first that the attention line
/// signalled.
pub mod latency {
    /// Length of [`crate::v2::Reg::Latency`] on the wire.
    pub const LEN: usize = 12;

    /// Value reported for `min` before any sample has been taken.
    ///
    /// A minimum has to start at the top of the range to be lowered by the
    /// first sample, and `0` would be indistinguishable from a real reading
    /// of zero on a fast host.
    pub const NO_MIN: u16 = u16::MAX;

    /// Reported when a measurement exceeded what the field can hold.
    ///
    /// Saturating rather than wrapping: a host that sees this knows the
    /// answer is "longer than 65 ms", which is true and useful, where a
    /// wrapped value would be a small number that is false.
    pub const SATURATED: u16 = u16::MAX;
}

/// A decoded [`Reg::Latency`] block.
///
/// `count` and `sum` are free-running and wrap. A host takes two readings and
/// divides the differences, which gives the mean over exactly the interval it
/// chose and needs no agreement with the firmware about when to reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Latency {
    /// The most recent measurement, in microseconds.
    pub last_us: u16,
    /// The smallest seen, or [`latency::NO_MIN`] if there are no samples.
    pub min_us: u16,
    /// The largest seen.
    pub max_us: u16,
    /// Samples taken, wrapping.
    pub count: u16,
    /// Sum of every measurement in microseconds, wrapping.
    pub sum_us: u32,
}

impl Latency {
    /// The state before anything has been measured.
    pub const EMPTY: Latency = Latency {
        last_us: 0,
        min_us: latency::NO_MIN,
        max_us: 0,
        count: 0,
        sum_us: 0,
    };

    /// Encode into wire bytes.
    pub const fn encode(&self) -> [u8; latency::LEN] {
        let last = self.last_us.to_le_bytes();
        let min = self.min_us.to_le_bytes();
        let max = self.max_us.to_le_bytes();
        let cnt = self.count.to_le_bytes();
        let sum = self.sum_us.to_le_bytes();

        [
            last[0], last[1], min[0], min[1], max[0], max[1], cnt[0], cnt[1],
            sum[0], sum[1], sum[2], sum[3],
        ]
    }

    /// Decode from wire bytes.
    pub const fn decode(b: &[u8; latency::LEN]) -> Self {
        Self {
            last_us: u16::from_le_bytes([b[0], b[1]]),
            min_us: u16::from_le_bytes([b[2], b[3]]),
            max_us: u16::from_le_bytes([b[4], b[5]]),
            count: u16::from_le_bytes([b[6], b[7]]),
            sum_us: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
        }
    }

    /// Mean of every sample so far, or `None` if there are none.
    ///
    /// Only meaningful until `count` or `sum_us` wraps; prefer differencing
    /// two readings.
    pub const fn mean_us(&self) -> Option<u32> {
        if self.count == 0 {
            None
        }
        else {
            Some(self.sum_us / self.count as u32)
        }
    }
}

impl Default for Latency {
    fn default() -> Self {
        Self::EMPTY
    }
}

/// [`Reg::FifoCtl`] write opcodes.
pub mod fifo_ctl {
    /// Discard every queued event.
    pub const FLUSH: u8 = 0x01;
    /// Clear the overflow flag without discarding anything.
    pub const CLEAR_OVERFLOW: u8 = 0x02;
}

/// [`Reg::ProtoCtl`] write opcodes.
pub mod proto_ctl {
    /// Stop answering on the legacy `0x1F` address.
    pub const DISABLE_LEGACY: u8 = 0x01;
    /// Answer on `0x1F` again.
    pub const ENABLE_LEGACY: u8 = 0x02;
}

/// A reply, at most [`MAX_REPLY`] bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reply {
    buf: [u8; MAX_REPLY],
    len: u8,
}

impl Reply {
    /// An empty reply. A master reading it sees only [`PAD`].
    pub const EMPTY: Reply = Reply {
        buf: [PAD; MAX_REPLY],
        len: 0,
    };

    /// Build a reply from a slice, truncating at [`MAX_REPLY`].
    pub fn new(bytes: &[u8]) -> Self {
        let n = bytes.len().min(MAX_REPLY);
        let mut buf = [PAD; MAX_REPLY];
        buf[..n].copy_from_slice(&bytes[..n]);
        Self { buf, len: n as u8 }
    }

    /// A one-byte reply.
    pub const fn one(v: u8) -> Self {
        let mut buf = [PAD; MAX_REPLY];
        buf[0] = v;
        Self { buf, len: 1 }
    }

    /// A little-endian `u16` reply.
    pub const fn u16le(v: u16) -> Self {
        let mut buf = [PAD; MAX_REPLY];
        buf[0] = v as u8;
        buf[1] = (v >> 8) as u8;
        Self { buf, len: 2 }
    }

    /// A little-endian `u32` reply.
    pub const fn u32le(v: u32) -> Self {
        let mut buf = [PAD; MAX_REPLY];
        buf[0] = v as u8;
        buf[1] = (v >> 8) as u8;
        buf[2] = (v >> 16) as u8;
        buf[3] = (v >> 24) as u8;
        Self { buf, len: 4 }
    }

    /// Bytes to clock out, in wire order.
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len as usize]
    }
}

/// Everything a v2 read can be answered from.
///
/// Assembled by the firmware from state the scan task publishes. The hot read
/// deliberately does **not** go through here -- it is served straight out of
/// the event ring by the ISR, which is the whole point of the register.
#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    /// Events waiting, before clamping to [`BURST_MAX`].
    pub fifo_count: u8,
    /// The FIFO dropped an event since the flag was last cleared.
    pub overflowed: bool,
    /// Sequence number the next hot read will carry.
    pub seq: u8,
    /// Pending interrupt flags, see [`irq`].
    pub irq_flags: u16,
    /// Which flags drive the attention line.
    pub irq_mask: u16,
    /// Behaviour flags, see [`cfg`].
    pub config: u16,
    /// `debounce_ms, period_ms, hold_ms, repeat_ms`.
    pub scan_cfg: [u8; 4],
    /// Capability bitmap, see [`caps`].
    pub caps: u32,
    /// Caps lock active.
    pub capslock: bool,
    /// Num lock active.
    pub numlock: bool,
    /// Modifier bitmap, see [`mods`].
    pub mod_bits: u8,
    /// Battery is charging.
    pub charging: bool,
    /// VBUS present.
    pub vbus: bool,
    /// Battery is low.
    pub low_batt: bool,
    /// Headphones inserted.
    pub hp_present: bool,
    /// Raw column bitmaps, as the legacy `0x0C` register reports them.
    pub matrix: [u8; 9],
    /// Joystick and button bits.
    pub js_bits: u8,
    /// LCD backlight, linear.
    pub bl_lcd: u8,
    /// Keyboard backlight, linear.
    pub bl_key: u8,
    /// Indicator LED mode.
    pub led: u8,
    /// Diagnostic counters, already encoded. See [`diag`].
    pub diag: [u8; DIAG_LEN],
    /// Key-to-host latency statistics. See [`Latency`].
    pub latency: Latency,
    /// Amplifier and jack status. See [`audio`].
    pub audio: u8,
    /// Cached PMU state, refreshed by the PMU task rather than read on demand.
    pub pmu: pmu::Summary,
    /// Outcome of the most recent mailbox transfer.
    pub pmu_xfer: pmu::XferResult,
    /// The last [`pmu::ctl_op`] submitted and how it went: `op` then a
    /// [`pmu::status`] code.
    pub pmu_ctl: [u8; 2],
}

impl Snapshot {
    /// Status byte 0 of the hot block, see [`s0`].
    pub const fn s0(&self) -> u8 {
        let mut v = if self.fifo_count > s0::COUNT_MASK {
            s0::COUNT_MASK
        }
        else {
            self.fifo_count
        };

        if self.overflowed {
            v |= s0::OVERFLOW;
        }
        if self.irq_flags & self.irq_mask != 0 {
            v |= s0::IRQ_PENDING;
        }
        v
    }

    /// Status byte 1 of the hot block, see [`s1`].
    pub const fn s1(&self) -> u8 {
        let mut v = 0;
        if self.capslock {
            v |= s1::CAPSLOCK;
        }
        if self.numlock {
            v |= s1::NUMLOCK;
        }
        if self.mod_bits != 0 {
            v |= s1::ANY_MOD;
        }
        if self.irq_flags & irq::PMU_EVENT != 0 {
            v |= s1::PMU_EVENT;
        }
        if self.charging {
            v |= s1::CHARGING;
        }
        if self.vbus {
            v |= s1::VBUS;
        }
        if self.low_batt {
            v |= s1::LOW_BATT;
        }
        if self.hp_present {
            v |= s1::HP_PRESENT;
        }
        v
    }

    /// How many events the next hot read will carry.
    pub const fn burst_count(&self) -> u8 {
        if self.fifo_count as usize > BURST_MAX {
            BURST_MAX as u8
        }
        else {
            self.fifo_count
        }
    }

    /// The lock bitmap, see [`locks`].
    pub const fn lock_bits(&self) -> u8 {
        let mut v = 0;
        if self.capslock {
            v |= locks::CAPS;
        }
        if self.numlock {
            v |= locks::NUM;
        }
        v
    }

    /// The four-byte hot-block header, which [`Reg::Status`] returns on its
    /// own and the hot read returns ahead of the events.
    pub const fn header(&self) -> [u8; 4] {
        [self.s0(), self.s1(), self.seq, self.burst_count()]
    }
}

/// Build the reply for a register byte.
///
/// Returns `None` for a register that does not exist **and** for one that
/// exists but is not implemented in this firmware. Refusing rather than
/// inventing zeros is what keeps [`Reg::Caps`] worth reading: every bit it
/// sets is a register that answers here.
///
/// A refusal cannot become a NACK on the wire. By the time the register byte
/// has been received the slave has already acknowledged its own address, and
/// I²C gives it no way to take that back mid-read; the firmware pads with
/// [`PAD`] and raises [`irq::ERROR`] instead. The honest signal a host should
/// act on is the capability bitmap, not the shape of a reply.
///
/// [`Reg::KeyEvents`] returns only the header here. The events are appended by
/// the ISR straight from the ring, because popping them is a side effect that
/// must not happen until the master actually clocks the bytes out.
pub fn read(reg_byte: u8, snap: &Snapshot) -> Option<Reply> {
    let reg = Reg::from_u8(reg_byte)?;

    let r = match reg {
        Reg::WhoAmI => Reply::new(&WHO_AM_I),
        Reg::FwVersion => Reply::new(&FW_VERSION),
        Reg::Caps => Reply::u32le(snap.caps),

        Reg::Status => Reply::new(&snap.header()),
        Reg::IrqFlags => Reply::u16le(snap.irq_flags),
        Reg::IrqMask => Reply::u16le(snap.irq_mask),
        Reg::Config => Reply::u16le(snap.config),
        Reg::ScanCfg => Reply::new(&snap.scan_cfg),

        /* Header only; the ISR appends the events. */
        Reg::KeyEvents => Reply::new(&snap.header()),

        Reg::KeyState => {
            let mut buf = [0u8; 12];
            buf[..9].copy_from_slice(&snap.matrix);
            buf[9] = snap.js_bits;
            buf[10] = snap.mod_bits;
            buf[11] = snap.lock_bits();
            Reply::new(&buf)
        }

        Reg::ModLock => Reply::new(&[snap.mod_bits, snap.lock_bits()]),
        Reg::FifoCtl => Reply::one(snap.s0()),
        Reg::Latency => Reply::new(&snap.latency.encode()),
        Reg::Diag => Reply::new(&snap.diag),

        Reg::BlLcd => Reply::one(snap.bl_lcd),
        Reg::BlKey => Reply::one(snap.bl_key),
        Reg::Led => Reply::one(snap.led),

        Reg::Audio => Reply::one(snap.audio),

        Reg::PmuSummary => Reply::new(&snap.pmu.encode()),
        Reg::PmuCtl => Reply::new(&snap.pmu_ctl),
        Reg::PmuXferResult => Reply::new(&snap.pmu_xfer.encode()),

        /* Not implemented yet. The matching capability bits are clear, so a
         * host that respects them never asks.
         */
        Reg::PowerCtl
        | Reg::PowerState
        | Reg::Scratch
        | Reg::Rtc
        | Reg::PanicInfo
        | Reg::LogRead => return None,

        /* Write-only. Reading Unlock would be a way to ask whether the guard
         * is currently off, which is not a question worth answering: a host
         * that armed it knows, and one that did not has no use for the answer.
         */
        Reg::ProtoCtl | Reg::PmuXfer | Reg::Unlock | Reg::KeyInject
        | Reg::KeyForce => return None,
    };

    Some(r)
}

/// Something a v2 write asks the firmware to do.
///
/// Returned rather than applied so the decision stays host-testable and the
/// ISR does no work beyond handing the outcome to the owning task.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Write {
    /// Clear the set bits of [`Reg::IrqFlags`]. Write-1-to-clear.
    ClearIrqFlags(u16),
    /// Replace [`Reg::IrqMask`].
    SetIrqMask(u16),
    /// Replace [`Reg::Config`].
    SetConfig(u16),
    /// Replace [`Reg::ScanCfg`].
    SetScanCfg([u8; 4]),
    /// Force the lock state, see [`locks`].
    SetLocks(u8),
    /// A [`fifo_ctl`] opcode.
    FifoCtl(u8),
    /// Push a synthetic key event into the FIFO.
    KeyInject(KeyEvent),
    /// Replace the held-key list.  All [`FORCE_NONE`] releases everything.
    KeyForce([u8; FORCE_LEN]),
    /// Reset the latency statistics. Any value does it; there is nothing
    /// else the register could be asked to do.
    ResetLatency,
    /// Set the LCD backlight, linear 0-255.
    SetBlLcd(u8),
    /// Set the keyboard backlight, linear 0-255.
    SetBlKey(u8),
    /// Set the indicator LED mode.
    SetLed(u8),
    /// Set the amplifier mode, see [`audio`].
    SetAudio(u8),
    /// A [`proto_ctl`] opcode.
    ProtoCtl(u8),
    /// A [`pmu::ctl_op`] opcode and its argument.
    PmuCtl {
        /// See [`pmu::ctl_op`].
        op: u8,
        /// Opcode-specific argument.
        arg: u8,
    },
    /// A mailbox submission, with the length of the payload it arrived in so
    /// that [`pmu::judge`] can tell a short write from a complete one.
    PmuXfer {
        /// The decoded request.
        xfer: pmu::Xfer,
        /// Length of the whole `0x22` body.
        body_len: usize,
    },
    /// The [`pmu::unlock::MAGIC`] was written to [`Reg::Unlock`]. Arms
    /// privileged mailbox writes for [`pmu::UNLOCK_MS`].
    Unlock,
    /// A [`power_op`] opcode and its argument.
    PowerCtl {
        /// See [`power_op`].
        op: u8,
        /// Opcode-specific argument.
        arg: u8,
    },
}

/// Decode a write.
///
/// `data` is everything after the register byte. Returns `None` if the
/// register is unknown, not writable, not implemented, or the payload is
/// short. A short payload is refused outright rather than zero-extended:
/// acting on half a `u16` would leave a mask in a state neither side asked
/// for, and the master has no way to tell.
///
/// As with [`read`], a refusal raises [`irq::ERROR`] rather than NACKing --
/// the write has already been acknowledged byte by byte by the time it can be
/// judged.
pub fn write(reg_byte: u8, data: &[u8]) -> Option<Write> {
    let reg = Reg::from_u8(reg_byte)?;

    let u16le = |d: &[u8]| -> Option<u16> {
        match d {
            [a, b, ..] => Some(u16::from_le_bytes([*a, *b])),
            _ => None,
        }
    };

    match reg {
        Reg::IrqFlags => u16le(data).map(Write::ClearIrqFlags),
        Reg::IrqMask => u16le(data).map(Write::SetIrqMask),
        Reg::Config => u16le(data).map(Write::SetConfig),

        Reg::ScanCfg => match data {
            [a, b, c, d, ..] => Some(Write::SetScanCfg([*a, *b, *c, *d])),
            _ => None,
        },

        /* Only the lock byte is writable; the modifier byte reflects physical
         * keys and accepting a value for it would be a lie.
         */
        Reg::ModLock => match data {
            [_, l, ..] => Some(Write::SetLocks(*l)),
            _ => None,
        },

        Reg::FifoCtl => data.first().copied().map(Write::FifoCtl),

        /* Idle is refused rather than enqueued: zero is the legacy "FIFO
         * empty" sentinel, so an Idle event in the ring would read as the end
         * of the queue and swallow everything behind it.
         */
        /* A short write is padded with FORCE_NONE rather than refused, so
         * that holding one key takes one byte and a two-byte write covers a
         * modifier plus a key -- which is what the combinations worth
         * testing actually are.
         */
        Reg::KeyForce => {
            let mut keys = [FORCE_NONE; FORCE_LEN];
            let n = core::cmp::min(data.len(), FORCE_LEN);
            let mut i = 0;
            while i < n {
                keys[i] = data[i];
                i += 1;
            }

            Some(Write::KeyForce(keys))
        }

        Reg::KeyInject => match data {
            [s, c, ..] => match KeyState::from_u8(*s) {
                Some(KeyState::Idle) | None => None,
                Some(state) => Some(Write::KeyInject(KeyEvent::new(state, *c))),
            },
            _ => None,
        },
        Reg::Latency => data.first().map(|_| Write::ResetLatency),
        Reg::BlLcd => data.first().copied().map(Write::SetBlLcd),
        Reg::BlKey => data.first().copied().map(Write::SetBlKey),
        Reg::Led => data.first().copied().map(Write::SetLed),
        Reg::Audio => data.first().copied().map(Write::SetAudio),
        Reg::ProtoCtl => data.first().copied().map(Write::ProtoCtl),

        Reg::PowerCtl => match data {
            [op] => Some(Write::PowerCtl { op: *op, arg: 0 }),
            [op, arg, ..] => Some(Write::PowerCtl {
                op: *op,
                arg: *arg,
            }),
            _ => None,
        },

        Reg::PmuCtl => match data {
            [op] => Some(Write::PmuCtl { op: *op, arg: 0 }),
            [op, arg, ..] => Some(Write::PmuCtl {
                op: *op,
                arg: *arg,
            }),
            _ => None,
        },

        /* A malformed submission is deliberately *not* refused here. Refusing
         * would raise irq::ERROR and leave PmuXferResult reporting whatever the
         * previous transfer did, so a host could not tell "you sent nonsense"
         * from "your transfer is still running". Decoding it and letting
         * pmu::judge return status::BAD puts the answer where the host is
         * already looking.
         */
        Reg::PmuXfer => pmu::Xfer::decode(data).map(|xfer| Write::PmuXfer {
            xfer,
            body_len: data.len(),
        }),

        Reg::Unlock => {
            if pmu::unlock::matches(data) {
                Some(Write::Unlock)
            }
            else {
                None
            }
        }

        _ => None,
    }
}
