//! The PMU task: the only thing in this firmware that touches I2C2.
//!
//! It exists as a task rather than as work done inside the I2C1 interrupt for
//! one reason: an AXP2101 transaction takes hundreds of microseconds at 100kHz,
//! and doing that from the slave interrupt would stretch SCL for the whole of
//! it while a host waited mid-byte. So the host never talks to the PMU. It
//! reads a cache this task refreshes, or posts a request this task performs.
//!
//! The bus is blocking, which means every transfer stalls the executor and
//! therefore the key scan. That is a deliberate trade: the alternative on this
//! part is DMA, and DMA1 channels 4 and 5 are shared between I2C2 and USART1,
//! which is the debug console. A refresh is three short transactions once a
//! second, and the I2C1 slave is an interrupt and does not care either way.

use embassy_futures::select::{select, Either};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::{Async, Blocking};
use embassy_time::{Duration, Instant, Timer};

use picocalc_proto::pmu::{self, Summary, Xfer, XferResult};
use picocalc_proto::v2;

use crate::axp2101::{self, Axp2101};
use crate::irq_line;
use crate::shared;

/// How often the task wakes to service requests.
///
/// This is the mailbox's worst-case turnaround, so it is the number a host
/// sees when it submits a transfer and polls for the result. Fast enough to
/// feel immediate, slow enough that the blocking bus is invisible in the key
/// scan.
const TICK_MS: u64 = 50;

/// How often the cached summary is rebuilt when nothing has happened.
///
/// Battery percentage moves on the scale of minutes; a second is already far
/// more often than anything needs. Events that matter -- VBUS in or out, the
/// cell being pulled, charging starting or finishing -- arrive as interrupts
/// and force a refresh immediately, so this interval never decides how fresh
/// anything a user notices is.
const REFRESH_MS: u64 = 1000;

/// How long after start-up the power button is ignored as a way to switch off.
///
/// Turning the board on is itself a press, and the chip starts counting the
/// long-press interrupt from the moment the button goes down -- not from the
/// moment the rails come up. The interrupt comes at a second and a half, so
/// anyone holding the button for the two or three seconds that switching a
/// handheld on feels like would otherwise be handed a long press a moment
/// after boot and be turned straight back off, which looks exactly like a
/// board that will not start.
///
/// Long enough to outlast that press; short enough that a deliberate one right
/// after boot is only slightly early.
const POWER_OFF_ARM_MS: u64 = 3000;

/// Consecutive failed refreshes before the PMU is declared offline.
///
/// One failure is a collision or a stretched clock. Five in a row, over five
/// seconds, is a chip that is not answering, and re-running [`Axp2101::configure`]
/// is the only thing that could help.
const OFFLINE_AFTER: u8 = 5;

/// How long to wait before trying to bring an absent PMU up again.
///
/// A board whose AXP2101 does not answer is not one this firmware can fix, and
/// retrying faster would only spend the key scan's time on it. The keyboard
/// keeps working throughout; only the battery reading is missing.
const RETRY_MS: u64 = 1000;

/// Read the PMU, publish a summary, and serve the host's requests.
#[embassy_executor::task]
pub async fn pmu_task(
    i2c: I2c<'static, Blocking, Master>,
    mut irq_pin: ExtiInput<'static, Async>,
) -> ! {
    let mut axp = Axp2101::new(i2c);

    let mut seq: u8 = 0;
    let mut fails: u8 = 0;
    let mut online = false;
    let mut since_refresh = REFRESH_MS;
    let started = Instant::now();

    loop {
        /* Bring the chip up, and keep trying if it is not there. A board with
         * no PMU response is not a board this firmware can fix, but it is one
         * the keyboard should keep working on, so nothing here is fatal.
         */

        if !online {
            if axp.present() && axp.configure().is_ok() {
                online = true;
                fails = 0;
                since_refresh = REFRESH_MS;
            }
            else {
                fails = fails.saturating_add(1);

                /* Say so rather than leaving the last good summary standing:
                 * with ONLINE clear and a failure count climbing, a host can
                 * tell "the PMU is not answering" from "the battery is flat",
                 * which are the same reading otherwise.
                 */

                shared::pmu::publish(Summary {
                    fails,
                    ..Summary::UNKNOWN
                });

                if fails == OFFLINE_AFTER {
                    shared::set_flags(v2::irq::ERROR);
                    irq_line::update();
                }

                Timer::after(Duration::from_millis(RETRY_MS)).await;
                continue;
            }
        }

        /* Wake on the attention line or on the tick, whichever comes first.
         * PC9 is open-drain and active low, so the interesting edge is the
         * falling one; a level that is already low when we get here is caught
         * by the explicit is_low() test below, which is what stops a missed
         * edge turning into an event nobody ever reads.
         */

        let woke_on_irq = matches!(
            select(
                irq_pin.wait_for_falling_edge(),
                Timer::after(Duration::from_millis(TICK_MS)),
            )
            .await,
            Either::First(()),
        );

        if !woke_on_irq {
            since_refresh += TICK_MS;
        }

        /* The line is a level, not a pulse, so an edge can be missed -- during
         * the blocking transfer below, or before this task first ran. Testing
         * the level as well is what stops a missed edge becoming an event
         * nobody ever reads. It is deliberately not enough on its own to force
         * a summary refresh: a line stuck low by a flag the chip will not clear
         * would then have us re-reading everything twenty times a second
         * forever.
         */

        let mut refresh_now = false;

        if woke_on_irq || irq_pin.is_low() {
            let armed = started.elapsed().as_millis() >= POWER_OFF_ARM_MS;

            match service_irq(&mut axp, armed) {
                Some(events) => refresh_now = events,
                None => fails = fails.saturating_add(1),
            }
        }

        if let Some((op, arg)) = shared::pmu::take_ctl() {
            let status = match axp.control(op, arg) {
                Ok(true) => pmu::status::OK,
                Ok(false) => pmu::status::BAD,
                Err(_) => pmu::status::NAK,
            };

            shared::pmu::set_ctl_state(op, status);

            if status == pmu::status::NAK {
                fails = fails.saturating_add(1);
            }

            /* REFRESH is the one opcode whose whole purpose is the side
             * effect, but any accepted control may have changed something the
             * summary reports, so all of them force one.
             */

            if status == pmu::status::OK {
                refresh_now = true;
            }
        }

        if let Some(x) = shared::pmu::take_request() {
            shared::pmu::set_result(perform(&mut axp, &x));
            shared::set_flags(v2::irq::MAILBOX_DONE);
            irq_line::update();
        }

        if refresh_now || since_refresh >= REFRESH_MS {
            since_refresh = 0;

            match axp.summary(seq.wrapping_add(1)) {
                Ok(s) => {
                    seq = seq.wrapping_add(1);
                    fails = 0;
                    shared::pmu::publish(s);
                }

                Err(_) => {
                    fails = fails.saturating_add(1);

                    /* Republish the last good summary with the failure count
                     * raised rather than replacing it with UNKNOWN. A host
                     * asking "how full is the battery" is better served by a
                     * one-second-old answer marked stale than by no answer.
                     */

                    let mut s = shared::pmu::summary();
                    s.fails = fails;
                    shared::pmu::publish(s);
                }
            }
        }

        if fails >= OFFLINE_AFTER {
            online = false;
            shared::set_flags(v2::irq::ERROR);
            irq_line::update();
        }
    }
}

/// Read and clear the chip's interrupt status, and translate it.
///
/// `None` if the bus transaction failed, otherwise whether anything was
/// actually pending -- which is what decides whether the summary is worth
/// rebuilding.
fn service_irq(axp: &mut Axp2101, allow_power_off: bool) -> Option<bool> {
    let bits = axp.take_irq().ok()?;

    if bits == 0 {
        return Some(false);
    }

    let mut flags = v2::irq::PMU_EVENT;

    if bits & (axp2101::irq::VBUS_INSERT | axp2101::irq::VBUS_REMOVE) != 0 {
        flags |= v2::irq::VBUS_CHANGED;
    }
    if bits & (axp2101::irq::CHG_START | axp2101::irq::CHG_DONE) != 0 {
        flags |= v2::irq::CHARGE_CHANGED;
    }
    if bits & (axp2101::irq::WARN_LEVEL1 | axp2101::irq::WARN_LEVEL2) != 0 {
        flags |= v2::irq::LOW_BATTERY;
    }

    /* Both edges of the power button are reported as one event. */

    if bits & (axp2101::irq::PKEY_SHORT | axp2101::irq::PKEY_LONG) != 0 {
        flags |= v2::irq::POWER_BUTTON;
    }

    /* Hold the button and the board turns off.
     *
     * The interrupt arrives after the time in the power-key register, which
     * is left at its reset value of a second and a half. That is shorter than
     * anything the chip's own power-off timer can be set to -- its shortest
     * is four seconds -- which is the whole reason this is done in firmware
     * rather than left to the hardware.
     *
     * The flags are published before the power goes, so a host watching for
     * POWER_BUTTON gets told; it does not get long, and nothing here waits
     * for it. Anything that must survive losing power at an arbitrary moment
     * has to be durable already.
     *
     * If this firmware is wedged and never gets here, the chip still cuts the
     * power on its own after six seconds. That backstop is why acting on the
     * interrupt is safe, and it is why the chip's timer is left alone.
     */

    if allow_power_off && bits & axp2101::irq::PKEY_LONG != 0 {
        shared::set_flags(flags);
        irq_line::update();

        let _ = axp.power_off();
        return Some(true);
    }

    shared::set_flags(flags);
    irq_line::update();

    Some(true)
}

/// Carry out a mailbox transfer that [`pmu::judge`] has already accepted.
fn perform(axp: &mut Axp2101, x: &Xfer) -> XferResult {
    let n = (x.len as usize).min(pmu::XFER_MAX_DATA);

    match x.op {
        pmu::xfer_op::READ => {
            let mut data = [0u8; pmu::XFER_MAX_DATA];

            match axp.read_into(x.reg, &mut data[..n]) {
                Ok(()) => XferResult {
                    status: pmu::status::OK,
                    len: n as u8,
                    data,
                },
                Err(_) => XferResult::bare(pmu::status::NAK),
            }
        }

        pmu::xfer_op::WRITE => match axp.write_from(x.reg, x.payload()) {
            Ok(()) => XferResult::bare(pmu::status::OK),
            Err(_) => XferResult::bare(pmu::status::NAK),
        },

        /* Unreachable: judge() refuses anything else before it is submitted.
         * Reported rather than ignored, because a request that reached here
         * with an opcode nobody recognises means the two sides disagree about
         * the protocol, and silence would hide that.
         */
        _ => XferResult::bare(pmu::status::BAD),
    }
}
