//! The hand-rolled I2C1 slave.
//!
//! Replaces the Embassy slave driver the A2 milestone used. Two reasons, in
//! order of importance:
//!
//! 1. **The legacy protocol cannot be shared between two clients.** Its reply
//!    is assembled at register-select time and latched in one global buffer, so
//!    a second client that selects a register inside the select-to-read gap
//!    makes the first one read someone else's answer. Measured at 5.4% bad
//!    reads at 10kHz with two clients on the bus. The `0x1E` protocol below
//!    fixes that structurally: a bare read is stateless, and a register read is
//!    one transaction held together by a repeated START. There is no latch to
//!    corrupt.
//! 2. Driving the peripheral from a task means a reply cannot be assembled
//!    until the executor gets round to it, which rules out answering a burst
//!    read at 400kHz and rules out the lazy FIFO pop entirely.
//!
//! # Which protocol a transaction gets
//!
//! `SR2.DUALF` distinguishes the two own-addresses: clear means OA1 (`0x1F`,
//! legacy), set means OA2 (`0x1E`, new). The A2 firmware ignored this and
//! served everything from the legacy dispatch, so a host probing `0x1E` got a
//! plausible answer instead of the truth -- which defeated the capability
//! probe that the whole two-address design exists for.
//!
//! # Shape of a v2 transaction
//!
//! * **Bare read** -- `S 1E+R ... P`. Always the 20-byte hot block. No stored
//!   selection is consulted, so no other client can perturb it.
//! * **Register read** -- `S 1E+W reg Sr 1E+R ... P`. The repeated START is
//!   required. The register byte is remembered only for the length of one
//!   transaction, deliberately: a selection that outlives its transaction is
//!   precisely the bug being fixed.
//! * **Register write** -- `S 1E+W reg data... P`.
//!
//! # Lazy pop
//!
//! Events are handed out with [`crate::ring::Ring::peek`] and consumed only at
//! STOP, so a master that NACKs early loses nothing.

use core::sync::atomic::Ordering;

use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::pac;
use embassy_stm32::pac::gpio::vals as gpio_vals;
use embassy_stm32::pac::i2c::vals as i2c_vals;

use picocalc_proto::legacy::{self, RegId};
use picocalc_proto::pmu;
use picocalc_proto::v2;
use picocalc_proto::{KeyEvent, KeyState};

use crate::shared::{self, diag, RING};

/// Longest write worth keeping: a register byte plus the widest payload.
///
/// The widest is [`v2::Reg::PmuXfer`], whose body is `op, reg, len` and up to
/// [`pmu::XFER_MAX_DATA`] bytes of data. A byte past this is dropped and
/// counted in [`v2::diag::RX_FULL`], and a dropped byte would turn a mailbox
/// write into a shorter one the host never sent -- which [`pmu::judge`] would
/// then refuse as [`pmu::status::BAD`]. The assertion below is what keeps the
/// two definitions from drifting apart in silence.
const RX_MAX: usize = 8;

const _: () = assert!(RX_MAX >= 1 + 3 + pmu::XFER_MAX_DATA);

/// What the master is doing right now.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Between transactions.
    Idle,
    /// Master is writing to us.
    Rx,
    /// Master is reading from us.
    Tx,
}

/// State owned exclusively by the two I2C1 interrupt handlers.
struct Ctx {
    phase: Phase,
    /// This transaction matched OA2, so it belongs to the new protocol.
    is_v2: bool,

    /// Bytes received in the current write phase.
    rx: [u8; RX_MAX],
    rx_n: usize,

    /// Register byte selected earlier **in this transaction**, cleared at STOP.
    /// This is what makes a v2 register read need a repeated START.
    selected: Option<u8>,

    /// Bytes to clock out, and how many have gone.
    tx: [u8; v2::MAX_REPLY],
    tx_len: usize,
    tx_sent: usize,

    /// A hot read is in progress: once `tx` is exhausted, events follow
    /// straight out of the ring.
    hot: bool,
    /// How many events this hot read promised in its header.
    hot_count: usize,
    /// How many have been clocked out whole, and so how many to consume at the
    /// end of the transaction.
    peeked: usize,

    /// The master has NACKed, so stop feeding DR.
    ///
    /// The phase stays [`Phase::Tx`] so that the STOP still commits what was
    /// handed over. Without this flag, TxE remains set with DR empty after the
    /// NACK and the handler re-enters forever writing padding nobody reads.
    tx_done: bool,

    /// The legacy reply, assembled at register-select time and left here until
    /// the master reads it. Bug-compatible with the stock firmware, which is
    /// why it is scoped to the legacy path alone.
    latched: legacy::Reply,
}

impl Ctx {
    const fn new() -> Self {
        Self {
            phase: Phase::Idle,
            is_v2: false,
            rx: [0; RX_MAX],
            rx_n: 0,
            selected: None,
            tx: [0; v2::MAX_REPLY],
            tx_len: 0,
            tx_sent: 0,
            hot: false,
            hot_count: 0,
            peeked: 0,
            tx_done: false,
            latched: legacy::Reply::ZEROS,
        }
    }
}

static mut CTX: Ctx = Ctx::new();

/// Access the interrupt-owned state.
///
/// Sound because the only callers are the two I2C1 handlers, which run at the
/// same NVIC priority (set in [`init`]) and so cannot preempt each other or
/// themselves -- plus [`recover`], which masks interrupts for the duration.
fn ctx() -> &'static mut Ctx {
    unsafe { &mut *core::ptr::addr_of_mut!(CTX) }
}

/// Take over I2C1's interrupts.
///
/// The peripheral itself is already configured -- pins, AFIO remap, clock,
/// `CR2.FREQ`, both own-address registers -- by the Embassy driver that
/// `main` constructs and then leaks. This adds the slave settings that matter
/// and hands the peripheral to the handlers below.
pub fn init() {
    configure();

    /* Equal priorities, so the event and error handlers cannot preempt each
     * other. `ctx()`'s soundness rests on exactly that.
     */

    interrupt::I2C1_EV.set_priority(interrupt::Priority::P1);
    interrupt::I2C1_ER.set_priority(interrupt::Priority::P1);

    unsafe {
        interrupt::I2C1_EV.enable();
        interrupt::I2C1_ER.enable();
    }
}

/// APB1 in MHz, which is what `CR2.FREQ` must be told.
///
/// 8MHz HSE -> PLL x9 -> 72MHz SYSCLK, APB1 prescaler 2.
const PCLK1_MHZ: u8 = 36;

/// Program every slave register the peripheral needs.
///
/// **Everything here is reset by `SWRST`**, which is why this exists as one
/// routine rather than as setup scattered through [`init`]: `recover()` issues
/// a `SWRST` and must put all of it back. Leaving `OAR1`/`OAR2` unprogrammed
/// after a reset gives a slave that acknowledges no address at all -- the bus
/// scan simply stops finding it -- and leaving `CR2`'s interrupt enables off
/// gives one that never raises an event. Both are silent failures.
fn configure() {
    let regs = pac::I2C1;

    regs.cr1().modify(|w| w.set_pe(false));

    regs.cr2().modify(|w| w.set_freq(PCLK1_MHZ));

    /* OA1 serves the legacy protocol, OA2 the new one. The 7-bit address sits
     * in bits [7:1] of OAR1, and bit 14 must be written as 1 -- the reference
     * manual requires it and the peripheral misbehaves otherwise.
     */

    regs.oar1().write(|w| {
        w.set_add((legacy::ADDRESS as u16) << 1);
        w.set_addmode(i2c_vals::Addmode::BIT7);
        w.0 |= 1 << 14;
    });

    regs.oar2().write(|w| {
        w.set_add2(v2::ADDRESS);
        w.set_endual(i2c_vals::Endual::DUAL);
    });

    regs.cr1().modify(|w| {
        w.set_pe(true);
        w.set_ack(true);
        w.set_nostretch(false);
    });

    regs.cr2().modify(|w| {
        w.set_itevten(true);
        w.set_itbufen(true);
        w.set_iterren(true);
    });
}

#[interrupt]
fn I2C1_EV() {
    on_event(ctx());
}

#[interrupt]
fn I2C1_ER() {
    on_error(ctx());
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------

/// Serve one event.
///
/// **The order of the tests below is the order the events happen on the wire,
/// and it is load-bearing.** More than one flag can be pending on a single
/// entry whenever the handler is delayed -- at 400kHz that needs only about a
/// byte time -- and each belongs to a different transaction:
///
/// 1. `RxNE` -- a byte of the transaction that is still open.
/// 2. `STOPF` -- the end of that transaction.
/// 3. `ADDR` -- the start of the *next* one.
/// 4. `TxE`/`BTF` -- feeding a read already under way.
///
/// Getting 2 and 3 the wrong way round is a real bug, not a tidiness point:
/// `ADDR` opens the new transaction, then the `STOPF` branch clears
/// `selected` and `rx_n` and wipes it. The master's register select vanishes
/// and its read is served as a bare one, so it asks for a register and gets
/// the hot block instead. Both this and the `RxNE`/`ADDR` ordering were
/// measured at roughly one transaction in 10^6 at 400kHz.
fn on_event(c: &mut Ctx) {
    let regs = pac::I2C1;
    let sr1 = regs.sr1().read();

    /* A received byte belongs to the phase that is still open, so take it
     * before anything else -- including an ADDR that arrived alongside it.
     *
     * If the handler is delayed by about a byte time, RxNE for a register
     * select and ADDR for the repeated START that follows it are both pending
     * on the same entry. Servicing ADDR first runs `finish_phase` with `rx_n`
     * still zero, so no selection is recorded and the read is served as a bare
     * one -- the master asks for a register and gets the hot block. It fails
     * roughly once in 10^6 transactions at 400kHz, which is exactly often
     * enough to matter and exactly rare enough to blame on something else.
     *
     * Returning here is safe: ADDR stays asserted until it is cleared, so the
     * interrupt re-enters immediately and handles it with the byte in hand.
     */

    /* Address match. Clearing ADDR is a read of SR1 followed by a read of
     * SR2, in that order with nothing in between; SR2 also carries the
     * direction and which own-address matched, so the one read serves both.
     */

    if sr1.addr() {
        /* A byte pending alongside ADDR belongs to the phase that is still
         * open, if one is -- it was clocked before the repeated START. Take it
         * now, or `finish_phase` records no selection and the read that
         * follows is served as a bare one.
         */

        if sr1.rxne() && c.phase == Phase::Rx {
            diag::bump(v2::diag::RXNE_AT_ADDR);
            take_rx(c, regs.dr().read().dr());
        }

        let sr2 = regs.sr2().read();

        /* A repeated START lands here with the previous phase still open. The
         * master has already taken whatever it read, so settle up now -- no
         * STOP is coming to do it.
         */

        finish_phase(c);

        /* A STOPF pending here is the previous transaction's, and
         * `finish_phase` has just dealt with it. Consume it as part of opening
         * the new phase: left set, its own branch would run on a later entry
         * and clear the selection belonging to the transaction that has
         * already started. Clearing is a read of SR1 -- done above -- then a
         * write to CR1.
         */

        if sr1.stopf() {
            diag::bump(v2::diag::STOPF_AT_ADDR);
            regs.cr1().modify(|w| w.set_ack(true));
        }

        c.is_v2 = sr2.dualf();
        set_in_xfer(true);

        if sr2.tra() {
            begin_read(c);

            /* ADDR is clear and the peripheral is stretching SCL waiting for
             * DR. Filling it here rather than waiting for the TxE interrupt
             * removes one round trip from the front of every read.
             */

            let byte = next_tx_byte(c);
            regs.dr().write(|w| w.set_dr(byte));
        }
        else {
            c.phase = Phase::Rx;
            c.rx_n = 0;
            c.selected = None;
        }

        return;
    }

    /* Slave receiver, with no address event alongside: an ordinary data byte.
     * DR must be drained whatever the phase, or the next byte overruns.
     */

    if sr1.rxne() {
        take_rx(c, regs.dr().read().dr());
        return;
    }

    /* STOP. Clearing STOPF is a read of SR1 followed by a *write* to CR1;
     * reading alone leaves it set and the handler re-enters forever.
     */

    if sr1.stopf() {
        regs.cr1().modify(|w| w.set_ack(true));

        finish_phase(c);

        c.phase = Phase::Idle;
        c.selected = None;
        c.rx_n = 0;
        set_in_xfer(false);

        /* The ring may have just drained, or a write may have changed the
         * mask. Either way the attention line is stale until this runs, and
         * doing it here rather than on the next scan is the difference
         * between microseconds and 8ms.
         */

        crate::irq_line::update();
        return;
    }

    /* Slave transmitter. BTF means we were late and the shift register has
     * drained too; either way the cure is the next byte.
     */

    if c.phase == Phase::Tx && !c.tx_done && (sr1.txe() || sr1.btf()) {
        let byte = next_tx_byte(c);
        regs.dr().write(|w| w.set_dr(byte));
        progress();
    }
}

/// Record a received byte against the open write phase.
fn take_rx(c: &mut Ctx, byte: u8) {
    progress();

    if c.phase == Phase::Rx {
        if c.rx_n < RX_MAX {
            c.rx[c.rx_n] = byte;
            c.rx_n += 1;
        }
        else {
            diag::bump(v2::diag::RX_FULL);
        }
    }
}

fn on_error(c: &mut Ctx) {
    let regs = pac::I2C1;
    let sr1 = regs.sr1().read();

    /* AF on a slave transmitter is not a fault: it is how a master says "that
     * is enough". Everything below it is.
     */

    if sr1.af() {
        regs.sr1().write(|w| {
            w.0 = !0;
            w.set_af(false);
        });

        /* This is the end of the transaction, and the only notice of it we
         * will get.
         *
         * STOPF is set only for a stop that follows an *acknowledge*, and a
         * master ends a read by NACKing the byte it does not want -- so no
         * STOPF ever arrives for a read. Waiting for one leaves the events
         * handed out uncommitted and the transaction apparently open: the
         * master re-reads the same burst forever, and on an otherwise idle
         * bus the recovery watchdog eventually fires and discards them.
         *
         * That hid completely under back-to-back traffic, where the next
         * ADDR closed the phase before anything noticed.
         */

        if c.phase == Phase::Tx {
            c.tx_done = true;
            c.hot_count = c.peeked;

            finish_phase(c);

            c.phase = Phase::Idle;
            c.selected = None;
            c.rx_n = 0;
            set_in_xfer(false);

            crate::irq_line::update();
        }
    }

    /* The errata warns BERR can be set spuriously in slave mode, so clear it
     * and carry on rather than tearing down a live transaction.
     */

    if sr1.berr() {
        diag::bump(v2::diag::BERR);

        regs.sr1().write(|w| {
            w.0 = !0;
            w.set_berr(false);
        });
    }

    if sr1.arlo() {
        diag::bump(v2::diag::ARLO);

        regs.sr1().write(|w| {
            w.0 = !0;
            w.set_arlo(false);
        });
        abandon(c);
    }

    if sr1.ovr() {
        diag::bump(v2::diag::OVR);

        regs.sr1().write(|w| {
            w.0 = !0;
            w.set_ovr(false);
        });
        abandon(c);
    }
}

/// Give up on the current transaction without consuming anything.
///
/// Nothing is committed, so a burst cut short by a bus fault is handed out
/// again on the next read rather than lost.
fn abandon(c: &mut Ctx) {
    shared::set_flags(v2::irq::ERROR);

    c.phase = Phase::Idle;
    c.selected = None;
    c.peeked = 0;
    c.hot = false;
    c.tx_done = false;
    c.rx_n = 0;
    set_in_xfer(false);

    pac::I2C1.cr1().modify(|w| w.set_ack(true));
}

// ---------------------------------------------------------------------------
// Read path
// ---------------------------------------------------------------------------

/// The master has addressed us for a read. Decide what it gets.
fn begin_read(c: &mut Ctx) {
    c.phase = Phase::Tx;
    c.tx_sent = 0;
    c.peeked = 0;
    c.hot = false;
    c.hot_count = 0;
    c.tx_done = false;

    if !c.is_v2 {
        /* Legacy: whatever the last register select left behind, even when
         * that was a different transaction. Clients depend on it.
         */

        let bytes = c.latched.as_bytes();
        c.tx_len = bytes.len();
        c.tx[..c.tx_len].copy_from_slice(bytes);
        return;
    }

    let snap = shared::v2_snapshot();

    /* A register byte selected earlier in *this* transaction means a repeated
     * START, so this is a register read. Anything else is a bare read.
     */

    let is_register_read = match c.selected {
        Some(reg) => v2::Reg::from_u8(reg) != Some(v2::Reg::KeyEvents),
        None => false,
    };

    if is_register_read {
        match v2::read(c.selected.unwrap_or(0), &snap) {
            Some(reply) => {
                let bytes = reply.as_bytes();
                c.tx_len = bytes.len();
                c.tx[..c.tx_len].copy_from_slice(bytes);
            }
            None => {
                /* Nothing to say. A slave cannot NACK a read whose address it
                 * has already acknowledged, so the master gets padding; the
                 * honest signal is the capability bitmap, which never claims
                 * a register that lands here.
                 */

                shared::set_flags(v2::irq::ERROR);
                c.tx_len = 0;
            }
        }

        return;
    }

    /* Bare read, or an explicit select of KeyEvents: the hot block. */

    let hdr = snap.header();
    c.tx_len = hdr.len();
    c.tx[..c.tx_len].copy_from_slice(&hdr);
    c.hot = true;
    c.hot_count = snap.burst_count() as usize;

    /* A read served as the hot block when the master had selected a register
     * is the defect this counter exists for. During a pure register-read
     * workload it must not move.
     */

    diag::bump(v2::diag::BARE_READ);

    shared::SEQ.fetch_add(1, Ordering::Relaxed);
}

/// The next byte to clock out.
fn next_tx_byte(c: &mut Ctx) -> u8 {
    if c.tx_sent < c.tx_len {
        let b = c.tx[c.tx_sent];
        c.tx_sent += 1;
        return b;
    }

    if c.hot {
        /* Events follow the header, two bytes each, peeked but not consumed.
         * `peeked` counts events handed over whole, so a master that stops
         * between the two halves of an event leaves it queued.
         */

        let past = c.tx_sent - c.tx_len;
        let i = past / 2;

        if i < c.hot_count {
            let ev = RING.peek(i).unwrap_or(EMPTY_EVENT);
            let [state, code] = ev.to_legacy_bytes();
            c.tx_sent += 1;

            if past % 2 == 1 {
                c.peeked = i + 1;
                return code;
            }

            return state;
        }
    }

    /* Over-read. Zero rather than 0xFF, so a host that miscounts sees empty
     * events rather than plausible keycodes.
     */

    v2::PAD
}

const EMPTY_EVENT: KeyEvent = KeyEvent::new(KeyState::Idle, 0);

// ---------------------------------------------------------------------------
// End of a phase
// ---------------------------------------------------------------------------

/// Called at STOP and at a repeated START: the moment what the master took can
/// no longer be taken back.
fn finish_phase(c: &mut Ctx) {
    match c.phase {
        Phase::Tx => {
            if c.hot {
                /* The host has clocked the bytes out by the time this runs,
                 * so this is the far end of the latency interval the scan
                 * task opened when the first of these events was queued.
                 */

                if c.peeked > 0 {
                    shared::latency::sample();
                }

                RING.commit(c.peeked);
            }

            c.hot = false;
            c.peeked = 0;
            c.tx_done = false;
        }

        Phase::Rx => {
            if c.rx_n > 0 {
                c.selected = Some(c.rx[0]);

                if c.is_v2 {
                    apply_v2_write(c);
                }
                else {
                    apply_legacy_select(c);
                }
            }
        }

        Phase::Idle => {}
    }
}

/// Apply a completed write to the new protocol.
///
/// A one-byte write is a register select carrying no data. On this protocol
/// that is only meaningful as the first half of a repeated-START read, which
/// is handled in [`begin_read`], so here it does nothing.
fn apply_v2_write(c: &mut Ctx) {
    if c.rx_n < 2 {
        return;
    }

    let Some(w) = v2::write(c.rx[0], &c.rx[1..c.rx_n]) else {
        shared::set_flags(v2::irq::ERROR);
        return;
    };

    match w {
        v2::Write::ClearIrqFlags(bits) => {
            shared::clear_flags(bits);

            /* KEY_AVAILABLE and FIFO_OVERFLOW are derived rather than stored:
             * the first clears itself when the ring drains, the second is the
             * ring's own flag and has to be cleared there.
             */

            if bits & v2::irq::FIFO_OVERFLOW != 0 {
                RING.clear_overflow();
            }
        }

        v2::Write::SetIrqMask(m) => shared::IRQ_MASK.store(m, Ordering::Relaxed),
        v2::Write::SetConfig(v) => shared::CONFIG.store(v, Ordering::Relaxed),

        v2::Write::SetScanCfg(v) => {
            shared::SCAN_CFG.store(u32::from_le_bytes(v), Ordering::Relaxed)
        }

        v2::Write::SetLocks(l) => shared::request(&shared::REQ_LOCKS, l),

        v2::Write::ResetLatency => shared::latency::reset(),

        v2::Write::FifoCtl(op) => match op {
            v2::fifo_ctl::FLUSH => RING.flush(),
            v2::fifo_ctl::CLEAR_OVERFLOW => RING.clear_overflow(),
            _ => shared::set_flags(v2::irq::ERROR),
        },

        /* Injected exactly as the scan task pushes a real one, including the
         * latency arm and the attention-line update, so that what the host
         * sees is the path it will see in the field rather than a shortcut
         * that happens to deliver the same two bytes.
         *
         * push() rather than push_force(): a synthetic event has no business
         * evicting a real keystroke.
         */
        v2::Write::KeyForce(map) => shared::set_force(&map),

        v2::Write::KeyInject(ev) => {
            if RING.len() == 0 {
                shared::latency::arm();
            }

            RING.push(ev);
            crate::irq_line::update();
        }

        v2::Write::SetBlLcd(v) => shared::request(&shared::REQ_BL_LCD, v),
        v2::Write::SetBlKey(v) => shared::request(&shared::REQ_BL_KEY, v),
        v2::Write::SetLed(v) => shared::request(&shared::REQ_LED, v),
        v2::Write::SetAudio(v) => shared::request(&shared::REQ_AUDIO, v),

        v2::Write::ProtoCtl(op) => {
            set_legacy_enabled(op == v2::proto_ctl::ENABLE_LEGACY)
        }

        v2::Write::PmuCtl { op, arg } => {
            if pmu::ctl_known(op) {
                shared::pmu::request_ctl(op, arg);
                shared::pmu::set_ctl_state(op, pmu::status::BUSY);
            }
            else {
                shared::pmu::set_ctl_state(op, pmu::status::BAD);
                shared::set_flags(v2::irq::ERROR);
            }
        }

        /* The denylist is applied here, in the interrupt, rather than in the
         * PMU task. It is a comparison against a fourteen-entry constant array,
         * so it costs nothing, and doing it here means a refused write reports
         * DENIED at 0x23 immediately instead of BUSY for up to one PMU tick
         * first. A host testing that its write was refused should not have to
         * poll to find out.
         */
        v2::Write::PmuXfer { xfer, body_len } => {
            let verdict = pmu::judge(&xfer, body_len, shared::pmu::unlocked());

            if verdict == pmu::status::OK {
                shared::pmu::submit(xfer, pmu::status::BUSY);
            }
            else {
                shared::pmu::set_result(pmu::XferResult::bare(verdict));
                shared::set_flags(v2::irq::MAILBOX_DONE);
            }
        }

        v2::Write::Unlock => shared::pmu::arm_unlock(),

        /* Only one opcode of the power register is implemented, and it is the
         * one that needs no power state machine behind it. The guard is the
         * same one the PMU denylist uses: entering the bootloader stops the
         * co-processor being a co-processor until somebody flashes it, which
         * is not something to do by accident.
         */
        v2::Write::PowerCtl { op, arg: _ } => {
            if op == v2::power_op::BOOTLOADER && shared::pmu::unlocked() {
                shared::REQ_BOOTLOADER.store(true, Ordering::Relaxed);
            }
            else {
                shared::set_flags(v2::irq::ERROR);
            }
        }
    }
}

/// Enable or disable the legacy own-address.
///
/// OA1 is the one that can go; OA2 carries the register that asked, so it
/// stays. Parking OA1 on `0x00` rather than clearing the register keeps the
/// address comparator in a defined state, and `0x00` is the reserved general
/// call address, which `CR1.ENGC` leaves disabled.
fn set_legacy_enabled(on: bool) {
    let addr = if on { legacy::ADDRESS } else { 0x00 };

    pac::I2C1.oar1().write(|w| {
        w.set_add((addr as u16) << 1);
        w.set_addmode(i2c_vals::Addmode::BIT7);
        w.0 |= 1 << 14;
    });
}

/// Apply a completed legacy register select, and latch the reply.
///
/// Deliberately unchanged from the A2 behaviour, including the parts that are
/// bugs: the reply is assembled now rather than at read time, and selecting
/// `REG_ID_FIF` pops an event whether or not anybody ever reads it.
fn apply_legacy_select(c: &mut Ctx) {
    let reg_byte = c.rx[0];
    let value = if c.rx_n > 1 { c.rx[1] } else { 0 };
    let is_write = legacy::is_write(reg_byte);
    let reg = RegId::from_u8(reg_byte);

    if is_write {
        match reg {
            Some(RegId::Bkl) => {
                shared::request(&shared::REQ_BL_LCD, legacy::write_lcd_backlight(value));
            }
            Some(RegId::Bk2) => {
                shared::request(&shared::REQ_BL_KEY, legacy::write_kbd_backlight(value));
            }
            _ => {}
        }
    }

    let popped = if matches!(reg, Some(RegId::Fif)) {
        RING.pop()
    }
    else {
        None
    };

    let mut snap = shared::legacy_snapshot();
    snap.popped = popped;

    /* A backlight write reports the value it stored, not the one that was
     * sent. The scan task has not applied it yet, so answer from the request
     * rather than the published state, which is a scan behind.
     */

    if is_write {
        match reg {
            Some(RegId::Bkl) => snap.lcd_backlight = legacy::write_lcd_backlight(value),
            Some(RegId::Bk2) => snap.kbd_backlight = legacy::write_kbd_backlight(value),
            _ => {}
        }
    }

    c.latched = legacy::reply(reg_byte, &snap);
}

// ---------------------------------------------------------------------------
// Bus recovery
// ---------------------------------------------------------------------------

/// Bumped on every byte that moves in either direction.
///
/// The watchdog needs to tell "busy and progressing" from "busy and wedged",
/// and BUSY alone cannot: a 20-byte hot block at 10kHz legitimately holds the
/// bus for about 18ms.
pub static PROGRESS: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);

fn progress() {
    PROGRESS.fetch_add(1, Ordering::Relaxed);
}

/// True while a transaction is open, as the handler sees it.
///
/// **Deliberately not `SR2.BUSY`.** Reading SR1 and then SR2 is what clears
/// ADDR, so polling SR2 from a task races the handler's own address sequence
/// and can clear ADDR behind its back. This flag costs one atomic store per
/// transaction and cannot perturb the peripheral at all.
pub fn bus_busy() -> bool {
    IN_XFER.load(Ordering::Relaxed)
}

/// Set while the handler has a transaction open.
static IN_XFER: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

fn set_in_xfer(open: bool) {
    IN_XFER.store(open, Ordering::Relaxed);
}

/// Unwedge a bus whose master died mid-byte and left SDA held low.
///
/// A slave part-way through clocking out a zero holds SDA down and will not
/// release it until it sees more SCL edges, which a dead master never sends.
/// The cure is to become a master briefly: nine clock pulses free whoever is
/// holding the line, then a manual STOP returns everyone to idle.
///
/// PB8/PB9 are driven straight through the GPIO registers rather than through
/// `Flex`, because the Embassy driver owns those pins for the life of the
/// program and there is no way to borrow them back. Both are switched to
/// general-purpose open-drain and restored to alternate-function open-drain
/// afterwards; open-drain throughout means "driving high" is releasing the
/// line to the pull-ups rather than fighting whatever still holds it.
pub fn recover() {
    let regs = pac::I2C1;
    let gpio = pac::GPIOB;

    /* PB8 and PB9 are the low two nibbles of CRH. */

    const SCL: usize = 0;
    const SDA: usize = 1;
    const SCL_PIN: usize = 8;
    const SDA_PIN: usize = 9;

    cortex_m::interrupt::free(|_| {
        regs.cr1().modify(|w| w.set_pe(false));

        let saved = gpio.cr(1).read();

        gpio.cr(1).modify(|w| {
            for n in [SCL, SDA] {
                w.set_mode(n, gpio_vals::Mode::OUTPUT2MHZ);
                w.set_cnf_out(n, gpio_vals::CnfOut::OPEN_DRAIN);
            }
        });

        gpio.bsrr().write(|w| {
            w.set_bs(SCL_PIN, true);
            w.set_bs(SDA_PIN, true);
        });

        for _ in 0..9 {
            if gpio.idr().read().idr(SDA_PIN) == gpio_vals::Idr::HIGH {
                break;
            }

            gpio.brr().write(|w| w.set_br(SCL_PIN, true));
            cortex_m::asm::delay(HALF_BIT);
            gpio.bsrr().write(|w| w.set_bs(SCL_PIN, true));
            cortex_m::asm::delay(HALF_BIT);
        }

        /* STOP: SDA rises while SCL is high. */

        gpio.brr().write(|w| w.set_br(SDA_PIN, true));
        cortex_m::asm::delay(HALF_BIT);
        gpio.bsrr().write(|w| w.set_bs(SCL_PIN, true));
        cortex_m::asm::delay(HALF_BIT);
        gpio.bsrr().write(|w| w.set_bs(SDA_PIN, true));
        cortex_m::asm::delay(HALF_BIT);

        gpio.cr(1).write_value(saved);

        /* SWRST clears the internal state a mid-byte abort leaves behind. It
         * must be released before anything else is configured, and PE raised
         * last.
         */

        regs.cr1().modify(|w| w.set_swrst(true));
        cortex_m::asm::delay(HALF_BIT);
        regs.cr1().modify(|w| w.set_swrst(false));

        /* SWRST resets the whole peripheral, own-addresses and interrupt
         * enables included, so everything has to go back. Re-enabling PE and
         * ACK alone leaves a slave that answers no address and interrupts on
         * nothing.
         */

        configure();

        shared::set_flags(v2::irq::ERROR);
        diag::bump(v2::diag::RECOVER);

        let c = ctx();
        c.phase = Phase::Idle;
        c.selected = None;
        c.peeked = 0;
        c.hot = false;
        c.tx_done = false;
        c.rx_n = 0;
        set_in_xfer(false);
    });
}

/// Half a bit period of the recovery clock, in CPU cycles.
///
/// ~5us at 72MHz, so the recovery clock runs near 100kHz -- slow enough for
/// anything on the bus to follow.
const HALF_BIT: u32 = 72 * 5;
