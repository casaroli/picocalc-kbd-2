//! The PMU half of the [`crate::v2`] register map: `0x20`-`0x23` and the
//! [`unlock`] magic behind them.
//!
//! # Why a mailbox and not a bridge
//!
//! The obvious design -- let the host talk to the AXP2101 directly -- cannot be
//! built. The I²C v1 peripheral has exactly two own-address registers and both
//! are spent, on `0x1F` and `0x1E`, so the co-processor cannot simply also
//! answer for `0x34`. Forwarding instead would mean running a blocking I2C2
//! master transaction from inside the slave interrupt, stretching SCL for
//! hundreds of microseconds and stalling the keyboard behind it.
//!
//! So there are two paths, and the split is the point:
//!
//! * [`Summary`] at `0x20` -- a cached block the firmware refreshes on its own
//!   schedule. It answers everything a host actually asks (how full is the
//!   battery, is it charging, is VBUS in) with no bus transaction at all.
//! * The mailbox at `0x22`/`0x23` -- an asynchronous single-slot request for
//!   the cases the summary does not cover. The host posts a transfer, the PMU
//!   task performs it, the host collects the result.
//!
//! # Why the denylist
//!
//! DCDC1 *is* `MCU_3V3`. A host that switches it off powers down the very
//! co-processor that would have to switch it back on, and the board is then
//! recoverable only by pulling every power source. The same is true, less
//! immediately, of the soft-off bit, the PWROK sequencing that drives the
//! STM32's own reset, and the charge-termination settings that decide when a
//! lithium cell stops being charged.
//!
//! [`judge`] refuses writes to those registers. It is not security -- anything
//! with bus access can be told to do anything by its owner -- it is the
//! difference between a mistake that returns an error code and a mistake that
//! bricks the handheld until it is opened up. [`unlock`] exists for the case
//! where the owner really did mean it.

/// The AXP2101's own I²C address, for a host that wants to name it in a
/// mailbox request. The co-processor is the only master on I2C2.
pub const AXP2101_ADDRESS: u8 = 0x34;

// ---------------------------------------------------------------------------
// 0x20 -- the cached summary
// ---------------------------------------------------------------------------

/// Length of [`Summary`] on the wire.
pub const SUMMARY_LEN: usize = 12;

/// Byte 0 of [`Summary`].
pub mod flags {
    /// A battery is connected.
    pub const BATT_PRESENT: u8 = 1 << 0;
    /// The charger is delivering current.
    pub const CHARGING: u8 = 1 << 1;
    /// VBUS is present and usable.
    pub const VBUS_PRESENT: u8 = 1 << 2;
    /// VBUS is inside its valid window.
    pub const VBUS_GOOD: u8 = 1 << 3;
    /// The battery is at or below the warning threshold.
    pub const LOW_BATT: u8 = 1 << 4;
    /// Charging has finished.
    pub const CHARGE_DONE: u8 = 1 << 5;
    /// The BATFET is on, i.e. the battery is connected to the system rail.
    pub const BATFET: u8 = 1 << 6;
    /// The firmware has successfully talked to the PMU.
    ///
    /// Clear means every other byte of the summary is meaningless. It is the
    /// first bit a host should look at.
    pub const ONLINE: u8 = 1 << 7;
}

/// Charge state, byte 1 of [`Summary`]. Values are the AXP2101's own encoding
/// of `STATUS2[2:0]`.
pub mod chg {
    /// Trickle charge.
    pub const TRICKLE: u8 = 0;
    /// Pre-charge.
    pub const PRE: u8 = 1;
    /// Constant current.
    pub const CC: u8 = 2;
    /// Constant voltage.
    pub const CV: u8 = 3;
    /// Charge complete.
    pub const DONE: u8 = 4;
    /// Not charging.
    pub const STOP: u8 = 5;
    /// The firmware has not read a valid state.
    pub const UNKNOWN: u8 = 0xFF;
}

/// Byte 2 of [`Summary`] when there is no battery, or the gauge has not
/// settled.
///
/// Deliberately not zero: zero percent and no battery are different facts, and
/// the legacy protocol's inability to say so is why the stock firmware reports
/// a flat battery on a board running from USB alone.
pub const PERCENT_UNKNOWN: u8 = 0xFF;

/// The cached PMU state behind [`crate::v2::Reg::PmuSummary`].
///
/// Every field is what the firmware last read, not what it reads now. `seq`
/// says how many refreshes have happened and `fails` how many consecutive ones
/// did not, which together let a host tell a stale summary from a live one
/// without a timestamp either side would have to agree on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Summary {
    /// See [`flags`].
    pub flags: u8,
    /// See [`chg`].
    pub chg_state: u8,
    /// Charge percentage, or [`PERCENT_UNKNOWN`].
    pub percent: u8,
    /// Free-running refresh counter, `+1` per successful refresh.
    pub seq: u8,
    /// Battery voltage in mV, zero when no battery is present.
    pub vbat_mv: u16,
    /// VBUS voltage in mV, zero when VBUS is absent.
    pub vbus_mv: u16,
    /// System rail voltage in mV.
    pub vsys_mv: u16,
    /// Consecutive failed refreshes, saturating. Zero when healthy.
    pub fails: u8,
}

/// The default is [`Summary::UNKNOWN`], not a zeroed struct: a derived default
/// would claim a charge state of "trickle" and zero percent, which is a
/// statement about the battery rather than an absence of one.
impl Default for Summary {
    fn default() -> Self {
        Self::UNKNOWN
    }
}

impl Summary {
    /// A summary that says only "nothing is known yet".
    pub const UNKNOWN: Summary = Summary {
        flags: 0,
        chg_state: chg::UNKNOWN,
        percent: PERCENT_UNKNOWN,
        seq: 0,
        vbat_mv: 0,
        vbus_mv: 0,
        vsys_mv: 0,
        fails: 0,
    };

    /// True if the named [`flags`] bit is set.
    pub const fn has(&self, bit: u8) -> bool {
        self.flags & bit != 0
    }

    /// Encode into wire bytes.
    pub const fn encode(&self) -> [u8; SUMMARY_LEN] {
        let vbat = self.vbat_mv.to_le_bytes();
        let vbus = self.vbus_mv.to_le_bytes();
        let vsys = self.vsys_mv.to_le_bytes();

        [
            self.flags,
            self.chg_state,
            self.percent,
            self.seq,
            vbat[0],
            vbat[1],
            vbus[0],
            vbus[1],
            vsys[0],
            vsys[1],
            self.fails,
            0, /* reserved */
        ]
    }

    /// Decode from wire bytes.
    pub const fn decode(b: &[u8; SUMMARY_LEN]) -> Self {
        Self {
            flags: b[0],
            chg_state: b[1],
            percent: b[2],
            seq: b[3],
            vbat_mv: u16::from_le_bytes([b[4], b[5]]),
            vbus_mv: u16::from_le_bytes([b[6], b[7]]),
            vsys_mv: u16::from_le_bytes([b[8], b[9]]),
            fails: b[10],
        }
    }

    /// The byte the legacy `REG_ID_BAT` register reports: percentage in the low
    /// seven bits, charging in bit 7.
    ///
    /// An unknown percentage becomes zero, because the legacy protocol has no
    /// way to express anything else and a client that sees `0xFF` there would
    /// read it as 127%.
    pub const fn legacy_byte(&self) -> u8 {
        let pct = if self.percent > 100 { 0 } else { self.percent };

        if self.has(flags::CHARGING) {
            pct | 0x80
        }
        else {
            pct
        }
    }
}

// ---------------------------------------------------------------------------
// 0x21 -- control opcodes
// ---------------------------------------------------------------------------

/// [`crate::v2::Reg::PmuCtl`] opcodes, written as `op, arg`.
///
/// Everything here is a setting the firmware knows how to express safely. The
/// destructive things a PMU can do are deliberately absent: powering the system
/// down belongs to [`crate::v2::Reg::PowerCtl`], and anything not modelled at
/// all goes through the mailbox, where [`judge`] can see it.
pub mod ctl_op {
    /// Do nothing. Useful only for reading back the last status.
    pub const NOP: u8 = 0x00;
    /// Charge indicator LED mode, `arg` in [`chg_led`].
    pub const CHG_LED: u8 = 0x01;
    /// Enable (`arg != 0`) or disable the charger.
    pub const CHG_ENABLE: u8 = 0x02;
    /// VBUS input current limit, `arg` in [`vbus_limit`].
    pub const VBUS_CUR_LIMIT: u8 = 0x03;
    /// Constant-current charge current, `arg` is the AXP2101's own code.
    pub const CHG_CURRENT: u8 = 0x04;
    /// Charge target voltage, `arg` is the AXP2101's own code, 1-5.
    pub const CHG_VOLTAGE: u8 = 0x05;
    /// Refresh the summary now rather than at the next tick.
    pub const REFRESH: u8 = 0x06;
}

/// `arg` values for [`ctl_op::CHG_LED`], matching the AXP2101 encoding.
pub mod chg_led {
    /// Off.
    pub const OFF: u8 = 0;
    /// Blink at 1Hz.
    pub const BLINK_1HZ: u8 = 1;
    /// Blink at 4Hz.
    pub const BLINK_4HZ: u8 = 2;
    /// Steady on.
    pub const ON: u8 = 3;
    /// Driven by the charger itself.
    pub const BY_CHARGER: u8 = 4;
}

/// `arg` values for [`ctl_op::VBUS_CUR_LIMIT`], matching the AXP2101 encoding.
pub mod vbus_limit {
    /// 100mA.
    pub const MA_100: u8 = 0;
    /// 500mA.
    pub const MA_500: u8 = 1;
    /// 900mA.
    pub const MA_900: u8 = 2;
    /// 1000mA.
    pub const MA_1000: u8 = 3;
    /// 1500mA.
    pub const MA_1500: u8 = 4;
    /// 2000mA.
    pub const MA_2000: u8 = 5;
}

/// True if `op` is an opcode this firmware implements.
pub const fn ctl_known(op: u8) -> bool {
    matches!(
        op,
        ctl_op::NOP
            | ctl_op::CHG_LED
            | ctl_op::CHG_ENABLE
            | ctl_op::VBUS_CUR_LIMIT
            | ctl_op::CHG_CURRENT
            | ctl_op::CHG_VOLTAGE
            | ctl_op::REFRESH
    )
}

// ---------------------------------------------------------------------------
// 0x22 / 0x23 -- the mailbox
// ---------------------------------------------------------------------------

/// Longest payload a mailbox transfer may carry, in either direction.
///
/// Four bytes covers every multi-byte structure the AXP2101 has that is worth
/// reaching this way -- the ADC result pairs, the three interrupt registers,
/// the four-byte data buffer. Longer transfers would have to be chunked, and
/// nothing needs one.
pub const XFER_MAX_DATA: usize = 4;

/// Length of [`crate::v2::Reg::PmuXferResult`] on the wire.
pub const XFER_RESULT_LEN: usize = 2 + XFER_MAX_DATA;

/// Mailbox direction, byte 0 of a [`crate::v2::Reg::PmuXfer`] write.
pub mod xfer_op {
    /// Read `len` bytes starting at `reg`.
    pub const READ: u8 = 0x01;
    /// Write the `len` bytes that follow, starting at `reg`.
    pub const WRITE: u8 = 0x02;
}

/// Byte 0 of [`crate::v2::Reg::PmuXferResult`].
pub mod status {
    /// Nothing has been submitted since boot.
    pub const IDLE: u8 = 0;
    /// Accepted; the PMU task has not finished it yet.
    pub const BUSY: u8 = 1;
    /// Completed. For a read, `data` holds the bytes.
    pub const OK: u8 = 2;
    /// Refused by the denylist. See [`judge`].
    pub const DENIED: u8 = 3;
    /// The AXP2101 did not answer, or the transfer failed on the bus.
    pub const NAK: u8 = 4;
    /// The request itself was malformed.
    pub const BAD: u8 = 5;
}

/// A mailbox transfer, as submitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Xfer {
    /// See [`xfer_op`].
    pub op: u8,
    /// First AXP2101 register the transfer touches.
    pub reg: u8,
    /// How many bytes, `1..=`[`XFER_MAX_DATA`].
    pub len: u8,
    /// Payload for a write. Ignored for a read.
    pub data: [u8; XFER_MAX_DATA],
}

impl Xfer {
    /// Decode the body of a `0x22` write: `op, reg, len` then the payload.
    ///
    /// Returns `None` only when the request is too short to have a shape at
    /// all. Everything else -- an unknown opcode, an impossible length, a write
    /// whose payload is missing -- decodes here and is refused by [`judge`],
    /// so the host gets a status code at `0x23` rather than silence.
    pub fn decode(body: &[u8]) -> Option<Self> {
        let [op, reg, len, rest @ ..] = body else {
            return None;
        };

        let mut data = [0u8; XFER_MAX_DATA];
        let n = rest.len().min(XFER_MAX_DATA);
        data[..n].copy_from_slice(&rest[..n]);

        Some(Self {
            op: *op,
            reg: *reg,
            len: *len,
            data,
        })
    }

    /// The payload bytes a write should send.
    pub fn payload(&self) -> &[u8] {
        &self.data[..(self.len as usize).min(XFER_MAX_DATA)]
    }

    /// How many bytes of payload the submission actually carried.
    fn supplied(body_len: usize) -> usize {
        body_len.saturating_sub(3)
    }
}

/// The outcome of a mailbox transfer, read back at `0x23`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct XferResult {
    /// See [`status`].
    pub status: u8,
    /// Valid bytes in `data`.
    pub len: u8,
    /// Bytes read, for a completed read.
    pub data: [u8; XFER_MAX_DATA],
}

impl XferResult {
    /// The boot state: nothing submitted, nothing to report.
    pub const IDLE: XferResult = XferResult {
        status: status::IDLE,
        len: 0,
        data: [0; XFER_MAX_DATA],
    };

    /// A result carrying only a status.
    pub const fn bare(status: u8) -> Self {
        Self {
            status,
            len: 0,
            data: [0; XFER_MAX_DATA],
        }
    }

    /// Encode into wire bytes.
    pub const fn encode(&self) -> [u8; XFER_RESULT_LEN] {
        [
            self.status,
            self.len,
            self.data[0],
            self.data[1],
            self.data[2],
            self.data[3],
        ]
    }

    /// Decode from wire bytes.
    pub const fn decode(b: &[u8; XFER_RESULT_LEN]) -> Self {
        Self {
            status: b[0],
            len: b[1],
            data: [b[2], b[3], b[4], b[5]],
        }
    }
}

// ---------------------------------------------------------------------------
// The denylist
// ---------------------------------------------------------------------------

/// AXP2101 registers a mailbox **write** may not touch without [`unlock`].
///
/// Each entry is here because a plausible value written to it takes the board
/// somewhere the firmware cannot come back from:
///
/// | Register | What it does |
/// |---|---|
/// | `0x10` `COMMON_CONFIG` | bit 0 is soft-off: the whole system, including us |
/// | `0x12` `BATFET_CTRL` | disconnects the cell from the system rail |
/// | `0x1A` `LOW_BAT_WARN_SET` | the low nibble is the auto-shutdown percentage |
/// | `0x22` `PWROFF_EN` | which faults power the system off |
/// | `0x23` `DC_OVP_UVP_CTRL` | a DCDC under-voltage trip that includes DCDC1 |
/// | `0x24` `VOFF_SET` | system power-down voltage; set it high and VSYS is gone |
/// | `0x25` `PWROK_SEQU_CTRL` | PWROK is wired to the STM32's own `NRST` |
/// | `0x26` `SLEEP_WAKEUP_CTRL` | can park the PMU in a state nothing here wakes |
/// | `0x27` `IRQ_OFF_ON_LEVEL_CTRL` | power-button off timing, i.e. how the user recovers |
/// | `0x63` `ITERM_CHG_SET_CTRL` | charge termination, on a lithium cell |
/// | `0x80` `DC_ONOFF_DVM_CTRL` | bit 0 is DCDC1's enable, and DCDC1 is `MCU_3V3` |
/// | `0x82` `DC_VOL0_CTRL` | DCDC1's voltage, likewise |
/// | `0xA1` `BAT_PARAMS` | fuel-gauge model |
/// | `0xA2` `FUEL_GAUGE_CTRL` | fuel-gauge ROM access |
///
/// Reads are never denied. Reading a PMU register cannot change anything, and
/// a host that can see the whole register file can write a driver for the parts
/// this firmware does not model.
pub const DENIED_WRITE: [u8; 14] = [
    0x10, 0x12, 0x1A, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x63, 0x80, 0x82, 0xA1, 0xA2,
];

/// True if a write to `reg` is on the denylist.
pub const fn write_denied(reg: u8) -> bool {
    let mut i = 0;
    while i < DENIED_WRITE.len() {
        if DENIED_WRITE[i] == reg {
            return true;
        }
        i += 1;
    }
    false
}

/// A write that starts below a denied register can still run into it.
///
/// The AXP2101 auto-increments, so `write reg 0x0F len 4` reaches `0x10`
/// without ever naming it. Checking only the first register would leave the
/// denylist trivially bypassable by accident, which is the failure mode it
/// exists to prevent.
pub const fn range_denied(reg: u8, len: u8) -> bool {
    let mut i = 0;
    while i < len {
        let r = reg as u16 + i as u16;
        if r > 0xFF {
            return false;
        }
        if write_denied(r as u8) {
            return true;
        }
        i += 1;
    }
    false
}

/// Magic that arms privileged mailbox writes, written to
/// [`crate::v2::Reg::Unlock`].
///
/// `"PKUL"`. Long enough that no plausible stray write hits it, and the arming
/// lapses on its own after [`UNLOCK_MS`] so a host cannot leave the guard off.
pub mod unlock {
    /// The magic bytes.
    pub const MAGIC: [u8; 4] = [0x50, 0x4B, 0x55, 0x4C];

    /// How long the arming lasts.
    pub const UNLOCK_MS: u32 = 1000;

    /// True if `data` begins with [`MAGIC`].
    pub fn matches(data: &[u8]) -> bool {
        data.len() >= MAGIC.len() && data[..MAGIC.len()] == MAGIC
    }
}

pub use unlock::UNLOCK_MS;

/// Decide what to do with a submitted transfer.
///
/// Returns the [`status`] to report. [`status::OK`] here means "accepted, go
/// and do it" -- the caller replaces it with [`status::BUSY`] while the
/// transfer is in flight and with the real outcome afterwards.
///
/// `body_len` is the length of the whole `0x22` payload, so that a write
/// claiming four bytes and supplying two is [`status::BAD`] rather than a
/// transfer of two bytes of stale buffer.
pub fn judge(x: &Xfer, body_len: usize, unlocked: bool) -> u8 {
    if x.len == 0 || x.len as usize > XFER_MAX_DATA {
        return status::BAD;
    }

    match x.op {
        xfer_op::READ => {
            /* Reads are always allowed; see DENIED_WRITE. */
            status::OK
        }

        xfer_op::WRITE => {
            if Xfer::supplied(body_len) < x.len as usize {
                return status::BAD;
            }

            if !unlocked && range_denied(x.reg, x.len) {
                return status::DENIED;
            }

            status::OK
        }

        _ => status::BAD,
    }
}
