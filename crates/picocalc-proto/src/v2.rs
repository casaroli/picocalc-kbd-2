//! The new protocol at I²C address `0x1E`.
//!
//! Set as the STM32's second own-address (OAR2/ENDUAL), so it coexists with
//! [`crate::legacy`] on `0x1F`. **Host firmware detection is a probe of
//! `0x1E`: a NACK means stock firmware.**
//!
//! Unlike the legacy protocol there is no mandatory inter-phase delay and
//! repeated-START is supported, so a poll is one transaction.

use crate::event::{KeyEvent, KeyState};

/// 7-bit I²C address of the new protocol.
pub const ADDRESS: u8 = 0x1E;

/// Set in the register byte to make a transaction a write. Same convention as
/// the legacy protocol, for familiarity.
pub const WRITE_MASK: u8 = 0x80;

/// Value of [`Reg::WhoAmI`]: `"PKB"` then the protocol generation.
pub const WHO_AM_I: [u8; 4] = [0x50, 0x4B, 0x42, 0x01];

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
