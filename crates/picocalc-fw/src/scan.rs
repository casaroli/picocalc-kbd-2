//! Matrix scanning, debounce, and the backlight timers.

use embassy_stm32::gpio::{Flex, Input, Level, Output, Pull, Speed};
use embassy_stm32::timer::simple_pwm::SimplePwm;
use embassy_stm32::peripherals::{TIM1, TIM3};
use embassy_time::{Duration, Instant, Ticker};

use picocalc_proto::keymap::{BTN_BASE, NUM_BTNS, NUM_COLS, NUM_KEYS, NUM_ROWS};
use picocalc_proto::state::Action;
use picocalc_proto::{legacy, pmu, v2, Keyboard};

use crate::shared::{self, Published, RING};
use crate::irq_line;

/// Scan period.  The stock firmware polls at 16ms; there is no reason to be
/// that slow, and halving it halves worst-case key latency.
const SCAN_MS: u64 = 8;

/// Indicator-LED flash timing, matching the stock firmware's
/// `flash_one_time()`: on for 400ms, off for 200ms, repeated.
const FLASH_ON_MS: u32 = 400;
const FLASH_OFF_MS: u32 = 200;

/// The battery indication, as a state machine rather than a delay loop.
///
/// The stock firmware blocks inside `flash_one_time()` for up to two seconds.
/// This task cannot: it is the only thing scanning the matrix, and stopping it
/// would drop every keystroke made while the LED is blinking.  So the flashes
/// are advanced one tick at a time and the scan keeps running underneath.
///
/// `resting` is the level the LED had when the flash started, restored at the
/// end.  The stock firmware does the same with its `restore_status`, and it
/// matters because nothing else owns this pin: whatever it was showing before
/// is what it must show after.
struct Flash {
    /// Half-cycles left.  Even means the LED is currently on, since the
    /// count runs down to zero and each flash is on-then-off.
    left: u8,
    /// When the current half-cycle ends, in the loop's millisecond clock.
    until: u32,
    /// Level to restore when the last half-cycle ends.
    resting: bool,
}

impl Flash {
    /// The number of flashes the stock firmware would show for `percent`:
    /// one below 33, two below 66, three to 100.  `None` when there is
    /// nothing to say -- no battery, or a percentage the PMU has not read.
    fn count(summary: &pmu::Summary) -> Option<u8> {
        if summary.flags & pmu::flags::BATT_PRESENT == 0
            || summary.percent == pmu::PERCENT_UNKNOWN
        {
            return None;
        }

        match summary.percent {
            0 => None,
            1..=32 => Some(1),
            33..=65 => Some(2),
            _ => Some(3),
        }
    }

    fn start(count: u8, resting: bool, now: u32) -> Self {
        Self {
            left: count * 2,
            until: now.wrapping_add(FLASH_ON_MS),
            resting,
        }
    }

    /// Advance to `now`.  Returns the level the LED should be at, and whether
    /// the animation is finished.
    fn poll(&mut self, now: u32) -> (bool, bool) {
        while self.left > 0 && now.wrapping_sub(self.until) < i32::MAX as u32 {
            self.left -= 1;
            if self.left > 0 {
                /* `left` counts half-cycles down to zero, so an even value is
                 * an on phase and an odd one the off phase that follows it.
                 */

                let ms = if self.left % 2 == 0 {
                    FLASH_ON_MS
                }
                else {
                    FLASH_OFF_MS
                };

                self.until = now.wrapping_add(ms);
            }
        }

        if self.left == 0 {
            (self.resting, true)
        }
        else {
            (self.left % 2 == 0, false)
        }
    }
}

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
    mut audio: Audio,
    mut indicator: Output<'static>,
) -> ! {
    let mut ticker = Ticker::every(Duration::from_millis(SCAN_MS));
    let mut raw = [false; NUM_KEYS];
    let mut matrix = [0xffu8; 9];

    /* The keyboard state machine lives here now rather than behind a mutex.
     * The I2C interrupt reads only what this task publishes, so nothing it
     * touches needs to be reachable from an interrupt.
     */

    let mut keyboard = Keyboard::new();
    let mut bl_lcd = legacy::LCD_BACKLIGHT_STEP as u8 * 2;
    let mut bl_key = 0u8;
    let mut led = 0u8;
    let mut audio_mode = v2::audio::MODE_OFF;

    /* When the PMU denylist was last armed, if it is armed. The arming itself
     * happens in the I2C interrupt and takes effect there and then; only the
     * expiry needs a clock, and this task already has one.
     */

    let mut unlocked_at: Option<u32> = None;

    /* The battery flash, while one is running.  See `Flash`. */

    let mut flash: Option<Flash> = None;

    /* Apply the boot defaults so the panel is lit before anything talks to
     * us.  The stock firmware does the same in setup().
     */

    apply_lcd(&mut lcd_pwm, bl_lcd);
    apply_kbd(&mut kbd_pwm, bl_key);

    loop {
        ticker.next().await;

        scanner.raw(&mut raw, &mut matrix);

        /* Keys the host is holding through Reg::KeyForce.  OR'd in before
         * the debounce so a forced key is indistinguishable downstream from
         * a real one, which is the point: it exercises the modifier layer
         * and the actions behind it, not just the event queue.
         */

        for (idx, r) in raw.iter_mut().enumerate() {
            *r |= shared::forced(idx);
        }

        scanner.debounce(&raw);

        let now = Instant::now().as_millis() as u32;
        let stable = scanner.stable;
        let js = js_bits(&stable);

        /* Requests the I2C interrupt left for us. Applied before the scan so
         * a chord in the same pass wins, which is what a user pressing keys
         * while a host writes would expect.
         */

        if let Some(v) = shared::take_request(&shared::REQ_BL_LCD) {
            bl_lcd = v;
            apply_lcd(&mut lcd_pwm, bl_lcd);
        }
        if let Some(v) = shared::take_request(&shared::REQ_BL_KEY) {
            bl_key = v;
            apply_kbd(&mut kbd_pwm, bl_key);
        }
        if let Some(v) = shared::take_request(&shared::REQ_LED) {
            led = v;
        }
        if let Some(v) = shared::take_request(&shared::REQ_LOCKS) {
            keyboard.set_locks(v & v2::locks::CAPS != 0, v & v2::locks::NUM != 0);
        }
        /* Honour a bootloader request before anything else this pass.
         *
         * This does not return: the magic word goes into the .uninit cell that
         * survives a reset, and the chip restarts into the ROM bootloader.
         * Doing it here rather than in the interrupt is what lets the host's
         * transaction finish first.
         */

        if shared::REQ_BOOTLOADER.load(core::sync::atomic::Ordering::Relaxed) {
            crate::bootloader::request();
        }

        if let Some(v) = shared::take_request(&shared::REQ_AUDIO) {
            if v2::audio::known(v) {
                audio_mode = v;
            }
            else {
                shared::set_flags(v2::irq::ERROR);
            }
        }

        /* Sense the jack and drive the amplifiers.
         *
         * Done every pass rather than on an interrupt: the detect contact is
         * a mechanical switch on the socket, so it bounces like any other, and
         * the scan loop already debounces at exactly the right rate. There is
         * nothing to be gained from hearing about a jack 8ms sooner.
         */

        let hp = audio.headphones();

        if hp != audio.was_present {
            audio.was_present = hp;
            shared::set_flags(v2::irq::HP_CHANGED);
        }

        let amp_on = audio.apply(audio_mode, hp);

        /* Expire the PMU unlock. Re-arming restarts the window rather than
         * extending the old one, which is what a host holding the guard open
         * across a sequence of writes would expect.
         */

        if shared::pmu::take_armed() {
            unlocked_at = Some(now);
        }

        if let Some(at) = unlocked_at {
            if now.wrapping_sub(at) >= pmu::UNLOCK_MS {
                shared::pmu::disarm();
                unlocked_at = None;
            }
        }

        let overflow_on =
            shared::CONFIG.load(core::sync::atomic::Ordering::Relaxed)
                & v2::cfg::OVERFLOW_OVERWRITE
                != 0;

        let mut lcd_step = 0i32;
        let mut kbd_step = 0i32;
        let mut pushed = false;
        let mut show_battery = false;

        keyboard.process(now, &stable, &mut |action| match action {
            Action::Key(ev) => {
                /* Open the latency interval before the push, and only when
                 * the ring was empty: this is the event that will assert the
                 * attention line, and it is the host's response to *this* one
                 * that is worth measuring.
                 */

                if RING.len() == 0 {
                    shared::latency::arm();
                }

                if overflow_on {
                    RING.push_force(ev);
                }
                else {
                    RING.push(ev);
                }
                pushed = true;
            }
            Action::LcdBacklight(d) => lcd_step += d,
            Action::KbdBacklight(d) => kbd_step += d,
            Action::ShowBattery => show_battery = true,
            Action::LockChanged { .. } => shared::set_flags(v2::irq::LOCK_CHANGED),
        });

        if lcd_step != 0 {
            bl_lcd = legacy::step_lcd_backlight(bl_lcd, lcd_step);
            apply_lcd(&mut lcd_pwm, bl_lcd);
        }

        if kbd_step != 0 {
            bl_key = legacy::step_kbd_backlight(bl_key, kbd_step);
            apply_kbd(&mut kbd_pwm, bl_key);
        }

        /* Alt+B: flash the charge level on D201, one to three times.
         *
         * A request while a flash is already running is ignored rather than
         * queued or restarted.  Holding the key repeats the release event,
         * and either alternative would turn that into an LED that never
         * settles.
         */

        if show_battery && flash.is_none() {
            if let Some(count) = Flash::count(&shared::pmu::summary()) {
                flash = Some(Flash::start(count, indicator.is_set_high(), now));
            }
        }

        if let Some(f) = flash.as_mut() {
            let (level, done) = f.poll(now);

            /* Active low: the LED is on when the pin is low. */

            indicator.set_level(if level { Level::Low } else { Level::High });

            if done {
                indicator.set_level(if f.resting {
                    Level::High
                }
                else {
                    Level::Low
                });
                flash = None;
            }
        }

        /* One short critical section, spanning a struct copy and nothing
         * else.  The old design held the lock across this whole loop body,
         * which is a lock the I2C interrupt would have waited behind while a
         * master was already clocking SCL.
         */

        shared::publish(Published {
            matrix,
            js_bits: js,
            mod_bits: keyboard.mod_bits(),
            capslock: keyboard.capslock(),
            numlock: keyboard.numlock(),
            bl_lcd,
            bl_key,
            led,
            audio: v2::audio::status(audio_mode, amp_on, hp),
            hp_present: hp,
        });

        if pushed {
            irq_line::update();
        }
    }
}

fn apply_lcd(pwm: &mut SimplePwm<'static, TIM1>, value: u8) {
    pwm.ch1().set_duty_cycle_fraction(value as u32, 255);
}

fn apply_kbd(pwm: &mut SimplePwm<'static, TIM3>, value: u8) {
    pwm.ch3().set_duty_cycle_fraction(value as u32, 255);
}

/// The amplifier enable and the headphone detect.
///
/// Both are absent from a `dev-swd` build: `PA_EN` is SWCLK, and giving it to
/// the debugger means the amplifiers are held off by that pin's pull-down for
/// the life of the program.  Sensing the jack would still work, but reporting
/// a jack while being unable to act on it is worse than saying nothing, so the
/// whole thing is `None` and `caps::AUDIO` is clear.
pub struct Audio {
    pa_en: Option<Output<'static>>,
    hp_det: Option<Input<'static>>,
    /// Previous jack state, for edge reporting.
    pub was_present: bool,
}

impl Audio {
    /// Claim the pins, or declare there are none.
    pub fn new(
        pa_en: Option<Output<'static>>,
        hp_det: Option<Input<'static>>,
    ) -> Self {
        Self {
            pa_en,
            hp_det,
            was_present: false,
        }
    }

    /// True if something is in the socket.
    ///
    /// **High means inserted**, which is the opposite of what the schematic
    /// suggests and was got wrong once here.  R507 is a 100k pull-up to ALDO4,
    /// so the obvious reading is that the jack pulls it down -- but the
    /// socket's detect contact is closed to ground while it is *empty* and
    /// opens when a plug lifts it, so the pull-up only wins once something is
    /// in.  Confirmed twice: the stock firmware drops `PA_EN` on HIGH
    /// (`check_hp_det()`), and this board reports HIGH with an empty socket.
    ///
    /// With no pin to read, report nothing inserted: that is the state in
    /// which the speakers are the right output, and the useful default for a
    /// board whose jack cannot be sensed.
    pub fn headphones(&self) -> bool {
        match &self.hp_det {
            Some(pin) => pin.is_high(),
            None => false,
        }
    }

    /// Drive `PA_EN` for a mode, and report what it ended up as.
    pub fn apply(&mut self, mode: u8, hp: bool) -> bool {
        let want = match mode {
            v2::audio::MODE_ON => true,
            v2::audio::MODE_AUTO => !hp,
            _ => false,
        };

        match &mut self.pa_en {
            Some(pin) => {
                pin.set_level(want.into());
                want
            }

            /* No pin, so no claim.  Reporting the requested state here would
             * tell a host the amplifiers are on while nothing drives them.
             */
            None => false,
        }
    }
}
