//! The legacy `0x1F` protocol, served over Embassy's I2C slave driver.
//!
//! This is the A2 implementation: `listen()` asynchronously, then respond with
//! the *blocking* helpers. The async respond path on the v1 IP has an open
//! upstream defect (embassy#5287) where a write duplicates its second byte,
//! and the register-select phase of this protocol is exactly a write, so it
//! would be squarely in the blast radius.
//!
//! A later milestone replaces this whole task with a hand-rolled `I2C1_EV`
//! ISR, which is what makes the new protocol's lazy FIFO pop and 400kHz
//! operation possible. The dispatch below is deliberately kept separable so
//! that swap is contained.

use embassy_stm32::i2c::{I2c, SlaveCommandKind};
use embassy_stm32::mode::Async;
use embassy_stm32::i2c::MultiMaster;

use picocalc_proto::legacy::{self, RegId};

use crate::shared;

/// Longest write the legacy protocol ever sends: a register byte plus a value.
const MAX_WRITE: usize = 2;

/// Serve the legacy register protocol forever.
#[embassy_executor::task]
pub async fn i2c_task(mut slave: I2c<'static, Async, MultiMaster>) -> ! {
    let mut rx = [0u8; MAX_WRITE];

    loop {
        let cmd = match slave.listen().await {
            Ok(c) => c,
            Err(_) => continue,
        };

        match cmd.kind {
            SlaveCommandKind::Write => {
                let n = match slave.blocking_respond_to_write(&mut rx) {
                    Ok(n) => n,
                    Err(_) => continue,
                };

                if n > 0 {
                    handle_select(&rx[..n]);
                }
            }

            SlaveCommandKind::Read => {
                /* The reply was assembled when the register was selected.  A
                 * bare read therefore returns whatever the last selection
                 * left behind, which is the legacy behaviour clients rely on.
                 */

                let reply = shared::with(|s| s.latched);
                let _ = slave.blocking_respond_to_read(reply.as_bytes());
            }
        }
    }
}

/// Apply a register selection, and any write that came with it, then latch the
/// reply the master will read next.
fn handle_select(bytes: &[u8]) {
    let reg_byte = bytes[0];
    let is_write = legacy::is_write(reg_byte);
    let value = bytes.get(1).copied().unwrap_or(0);

    shared::with(|s| {
        /* Apply the write first: the legacy reply reports the value actually
         * stored, after quantisation, not the one that was sent.
         */

        if is_write {
            match RegId::from_u8(reg_byte) {
                Some(RegId::Bkl) => {
                    s.lcd_backlight = legacy::write_lcd_backlight(value);
                    s.lcd_bl_dirty = true;
                }
                Some(RegId::Bk2) => {
                    s.kbd_backlight = legacy::write_kbd_backlight(value);
                    s.kbd_bl_dirty = true;
                }
                _ => {}
            }
        }

        /* REG_ID_FIF is destructive: the pop happens when the register is
         * selected, and the popped event is what the following read returns.
         */

        let popped = if matches!(RegId::from_u8(reg_byte), Some(RegId::Fif)) {
            s.fifo.pop()
        }
        else {
            None
        };

        let mut snap = s.snapshot();
        snap.popped = popped;

        s.latched = legacy::reply(reg_byte, &snap);
    });
}
