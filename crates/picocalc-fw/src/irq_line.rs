//! The PC10 attention line.
//!
//! Level, not pulse, and active low. Asserted exactly while
//! `(IRQ_FLAGS & IRQ_MASK) != 0`.
//!
//! **Level rather than pulse** because a pulse has an unfixable race between
//! "event queued" and "host reads": an event arriving while the host is
//! draining the FIFO either produces a second pulse the host is not yet
//! listening for, or none at all. A level has no such window -- events that
//! arrive mid-read stay queued, the line simply stays low, and the host loops
//! until it comes up.
//!
//! **Open-drain** because when `PICO_EN` is low the Pico is unpowered, and a
//! push-pull output would inject current into a dead pad through its
//! protection diodes. The pull-up lives on the host side.
//!
//! The pin is driven through the GPIO registers rather than a `Flex`, because
//! the line is updated from the I2C interrupt as well as the scan task and
//! there is nowhere to put a shared `Flex` that both can reach without a lock.

use embassy_stm32::pac;
use embassy_stm32::pac::gpio::vals::{CnfOut, Mode};

/// PC10.
const PORT_BIT: usize = 10;

/// PC10 is the third nibble of `GPIOC->CRH`.
const CR_INDEX: usize = 2;

/// Configure PC10 and release the line.
pub fn init() {
    let gpio = pac::GPIOC;

    /* Release before switching to an output, so the line is never briefly
     * asserted at boot -- a host watching for the level would take it as an
     * event that never happened.
     */

    gpio.bsrr().write(|w| w.set_bs(PORT_BIT, true));

    gpio.cr(1).modify(|w| {
        w.set_mode(CR_INDEX, Mode::OUTPUT2MHZ);
        w.set_cnf_out(CR_INDEX, CnfOut::OPEN_DRAIN);
    });
}

/// Drive the line from the current flags.
///
/// Cheap enough to call from the I2C interrupt: two register accesses and the
/// atomic loads behind [`crate::shared::attention`].
pub fn update() {
    let gpio = pac::GPIOC;

    if crate::shared::attention() {
        gpio.brr().write(|w| w.set_br(PORT_BIT, true));
    }
    else {
        gpio.bsrr().write(|w| w.set_bs(PORT_BIT, true));
    }
}
