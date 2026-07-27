//! Matrix scanning, debounce, and the backlight timers.

use embassy_stm32::gpio::{Flex, Input, Pull, Speed};
use embassy_stm32::timer::simple_pwm::SimplePwm;
use embassy_stm32::peripherals::{TIM1, TIM3};
use embassy_time::{Duration, Instant, Ticker};

use picocalc_proto::keymap::{BTN_BASE, NUM_BTNS, NUM_COLS, NUM_KEYS, NUM_ROWS};
use picocalc_proto::legacy;
use picocalc_proto::state::Action;

use crate::shared;

/// Scan period.  The stock firmware polls at 16ms; there is no reason to be
/// that slow, and halving it halves worst-case key latency.
const SCAN_MS: u64 = 8;

/// Consecutive agreeing scans required before a change is accepted.
///
/// The stock firmware has no debounce at all -- its `REG_ID_DEB` register is
/// declared and never used -- and relies on the 16ms poll being slower than
/// the switch bounce.  Two scans at 8ms gives the same 16ms settling with an
/// explicit mechanism.
const DEBOUNCE: u8 = 2;

/// Time for a driven column to settle before the rows are sampled.
///
/// The stock firmware reads immediately after driving the column.  With no
/// diodes and long FPC traces that is marginal, and it costs 8 x 2us per scan
/// to be sure.
const COL_SETTLE_US: u32 = 2;

/// Pins and state owned by the scan task.
pub struct Scanner {
    rows: [Input<'static>; NUM_ROWS],
    cols: [Flex<'static>; NUM_COLS],
    btns: [Input<'static>; NUM_BTNS],
    /// Per-key debounce counters.
    stable: [bool; NUM_KEYS],
    pending: [u8; NUM_KEYS],
}

impl Scanner {
    /// Claim the scan pins.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        rows: [Input<'static>; NUM_ROWS],
        cols: [Flex<'static>; NUM_COLS],
        btns: [Input<'static>; NUM_BTNS],
    ) -> Self {
        let mut s = Self {
            rows,
            cols,
            btns,
            stable: [false; NUM_KEYS],
            pending: [0; NUM_KEYS],
        };

        for c in s.cols.iter_mut() {
            c.set_high();
            c.set_as_input(Pull::None);
        }

        s
    }

    /// One raw pass over the whole keyboard.
    ///
    /// Columns are driven low one at a time and the rows read back; a pressed
    /// key pulls its row low.  Idle columns are left as inputs so that two
    /// keys in different columns cannot short driven outputs together.
    fn raw(&mut self, out: &mut [bool; NUM_KEYS], matrix: &mut [u8; 9]) {
        for c in 0..NUM_COLS {
            self.cols[c].set_as_output(Speed::Low);
            self.cols[c].set_low();
            cortex_m::asm::delay(COL_SETTLE_US * 72);

            let mut col_bits = 0xffu8;

            for r in 0..NUM_ROWS {
                let pressed = self.rows[r].is_low();
                out[r * NUM_COLS + c] = pressed;
                if pressed {
                    col_bits &= !(1 << r);
                }
            }

            matrix[c] = col_bits;

            self.cols[c].set_high();
            self.cols[c].set_as_input(Pull::None);
        }

        for b in 0..NUM_BTNS {
            let pressed = self.btns[b].is_low();
            out[BTN_BASE + b] = pressed;

            /* The legacy raw-matrix register packs buttons B1..B8 into bit 7
             * of each column byte.
             */

            if b < 8 {
                if pressed {
                    matrix[b] &= !(1 << 7);
                }
                else {
                    matrix[b] |= 1 << 7;
                }
            }
        }

        matrix[8] = 0xff;
    }

    /// Debounce a raw pass into the stable key states.
    fn debounce(&mut self, raw: &[bool; NUM_KEYS]) {
        for i in 0..NUM_KEYS {
            if raw[i] == self.stable[i] {
                self.pending[i] = 0;
                continue;
            }

            self.pending[i] += 1;
            if self.pending[i] >= DEBOUNCE {
                self.stable[i] = raw[i];
                self.pending[i] = 0;
            }
        }
    }
}

/// Joystick bits, for the legacy `0x0D` register.
fn js_bits(stable: &[bool; NUM_KEYS]) -> u8 {
    let mut js = 0xffu8;

    /* B9..B12 are right, up, down, left. */

    for (bit, b) in (8..12).enumerate() {
        if stable[BTN_BASE + b] {
            js &= !(1 << bit);
        }
    }

    /* The "fire" bit.  The stock firmware takes it from the switch at row 5,
     * column 2 -- the 'I' key -- although its comment says "enter key as
     * fire".  Enter is at row 4, column 1.  Preserved as-is; see the protocol
     * notes.
     */

    if stable[4 * NUM_COLS + 1] {
        js &= !(1 << 4);
    }

    js
}

/// The scan task: read the keyboard, run the state machine, drive the
/// backlights.
#[embassy_executor::task]
pub async fn scan_task(
    mut scanner: Scanner,
    mut lcd_pwm: SimplePwm<'static, TIM1>,
    mut kbd_pwm: SimplePwm<'static, TIM3>,
) -> ! {
    let mut ticker = Ticker::every(Duration::from_millis(SCAN_MS));
    let mut raw = [false; NUM_KEYS];
    let mut matrix = [0xffu8; 9];

    /* Apply the boot defaults so the panel is lit before anything talks to
     * us.  The stock firmware does the same in setup().
     */

    apply_lcd(&mut lcd_pwm, legacy::LCD_BACKLIGHT_STEP as u8 * 2);
    apply_kbd(&mut kbd_pwm, 0);

    loop {
        ticker.next().await;

        scanner.raw(&mut raw, &mut matrix);
        scanner.debounce(&raw);

        let now = Instant::now().as_millis() as u32;
        let stable = scanner.stable;
        let js = js_bits(&stable);

        /* Collect the actions first, then apply them outside the lock: the
         * backlight helpers touch timer registers and must not run with the
         * shared state borrowed.
         */

        let mut lcd_step = 0i32;
        let mut kbd_step = 0i32;

        shared::with(|s| {
            s.matrix = matrix;
            s.js_bits = js;

            let fifo = &mut s.fifo;
            let overflow_on =
                s.keyboard.cfg() & picocalc_proto::state::cfg::OVERFLOW_ON != 0;

            s.keyboard.process(now, &stable, &mut |action| match action {
                Action::Key(ev) => {
                    if overflow_on {
                        fifo.push_force(ev);
                    }
                    else {
                        fifo.push(ev);
                    }
                }
                Action::LcdBacklight(d) => lcd_step += d,
                Action::KbdBacklight(d) => kbd_step += d,
                Action::ShowBattery => { /* handled by the PMU task later */ }
                Action::LockChanged { .. } => {}
            });
        });

        if lcd_step != 0 {
            let v = shared::with(|s| {
                s.lcd_backlight = legacy::step_lcd_backlight(s.lcd_backlight, lcd_step);
                s.lcd_backlight
            });
            apply_lcd(&mut lcd_pwm, v);
        }

        if kbd_step != 0 {
            let v = shared::with(|s| {
                s.kbd_backlight = legacy::step_kbd_backlight(s.kbd_backlight, kbd_step);
                s.kbd_backlight
            });
            apply_kbd(&mut kbd_pwm, v);
        }

        /* Backlight writes arriving over I2C are applied here too, since this
         * task owns the timers.
         */

        let (lcd_dirty, lcd_v, kbd_dirty, kbd_v) = shared::with(|s| {
            let r = (s.lcd_bl_dirty, s.lcd_backlight, s.kbd_bl_dirty, s.kbd_backlight);
            s.lcd_bl_dirty = false;
            s.kbd_bl_dirty = false;
            r
        });

        if lcd_dirty {
            apply_lcd(&mut lcd_pwm, lcd_v);
        }

        if kbd_dirty {
            apply_kbd(&mut kbd_pwm, kbd_v);
        }
    }
}

fn apply_lcd(pwm: &mut SimplePwm<'static, TIM1>, value: u8) {
    pwm.ch1().set_duty_cycle_fraction(value as u32, 255);
}

fn apply_kbd(pwm: &mut SimplePwm<'static, TIM3>, value: u8) {
    pwm.ch3().set_duty_cycle_fraction(value as u32, 255);
}
