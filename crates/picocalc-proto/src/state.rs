//! The key state machine: debounced switch states in, key events out.
//!
//! This is a faithful port of `next_item_state()` and `transition_to()` from
//! the stock firmware's `keyboard.ino`, kept bug-compatible on purpose. It is
//! pure logic with an injected clock, so every quirk below is pinned by a host
//! test rather than discovered on hardware.
//!
//! # Deliberate deviation
//!
//! Release is handled in one scan rather than two. The stock firmware moves a
//! key to `Released`, emits the event, and only clears the modifier and frees
//! the tracking slot on the *following* scan. That leaves a modifier reading
//! as held for one extra scan period after the key came up, and leaves the
//! slot occupied across that gap.
//!
//! Nothing can sensibly depend on either: both are races against the scan
//! period, not observable protocol behaviour. Collapsing them removes a state
//! no client can see. The visible event sequence is unchanged.

use crate::event::{KeyEvent, KeyState};
use crate::keycode;
use crate::keymap::{self, Entry, Mod, MOD_COUNT, NUM_KEYS};

/// How long a key must be held before it starts repeating, in milliseconds.
pub const HOLD_TIME_MS: u32 = 300;

/// Interval between auto-repeats once holding, in milliseconds.
pub const REPEAT_TIME_MS: u32 = 100;

/// Number of keys that can be tracked simultaneously.
pub const KEY_LIST_SIZE: usize = 10;

/// LCD backlight step used by the Alt+`,` / Alt+`.` chords.
pub const LCD_BACKLIGHT_STEP: i32 = 16;

/// Keyboard backlight step used by the Alt+Space chord.
pub const KBD_BACKLIGHT_STEP: i32 = 32;

/// Config bits, mirroring `REG_ID_CFG`.
pub mod cfg {
    /// On overflow, overwrite the oldest event rather than dropping the new.
    pub const OVERFLOW_ON: u8 = 1 << 0;
    /// Raise an interrupt on FIFO overflow.
    pub const OVERFLOW_INT: u8 = 1 << 1;
    /// Raise an interrupt when caps lock toggles.
    pub const CAPSLOCK_INT: u8 = 1 << 2;
    /// Raise an interrupt when num lock toggles.
    pub const NUMLOCK_INT: u8 = 1 << 3;
    /// Raise an interrupt on a key event.
    pub const KEY_INT: u8 = 1 << 4;
    /// Reserved; not implemented by the stock firmware.
    pub const PANIC_INT: u8 = 1 << 5;
    /// Report modifiers as their own key events.
    pub const REPORT_MODS: u8 = 1 << 6;
    /// Let modifiers transform the reported character.
    pub const USE_MODS: u8 = 1 << 7;

    /// The value `reg_init()` installs at boot.
    pub const DEFAULT: u8 = OVERFLOW_INT | KEY_INT | REPORT_MODS | USE_MODS;
}

/// Something the state machine wants the firmware to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Emit a key event.
    Key(KeyEvent),
    /// Step the LCD backlight (Alt+`,` and Alt+`.`).
    LcdBacklight(i32),
    /// Step the keyboard backlight (Alt+Space).
    KbdBacklight(i32),
    /// Flash the battery level on the indicator LED (Alt+`B`).
    ShowBattery,
    /// Caps or num lock changed.
    LockChanged {
        /// Caps lock is now active.
        caps: bool,
        /// Num lock is now active.
        num: bool,
    },
}

#[derive(Clone, Copy)]
struct Slot {
    key: Option<u8>, /* flat scan index */
    state: KeyState,
    hold_start: u32,
    last_repeat: u32,
}

impl Slot {
    const EMPTY: Slot = Slot {
        key: None,
        state: KeyState::Idle,
        hold_start: 0,
        last_repeat: 0,
    };
}

/// The keyboard state machine.
pub struct Keyboard {
    slots: [Slot; KEY_LIST_SIZE],
    mods: [bool; MOD_COUNT],
    capslock: bool,
    numlock: bool,
    capslock_changed: bool,
    numlock_changed: bool,
    cfg: u8,
}

impl Default for Keyboard {
    fn default() -> Self {
        Self::new()
    }
}

impl Keyboard {
    /// A keyboard with the stock boot configuration.
    pub const fn new() -> Self {
        Self {
            slots: [Slot::EMPTY; KEY_LIST_SIZE],
            mods: [false; MOD_COUNT],
            capslock: false,
            numlock: false,
            capslock_changed: false,
            numlock_changed: false,
            cfg: cfg::DEFAULT,
        }
    }

    /// Replace the config byte.
    pub fn set_cfg(&mut self, cfg: u8) {
        self.cfg = cfg;
    }

    /// The current config byte.
    pub const fn cfg(&self) -> u8 {
        self.cfg
    }

    /// Caps lock state.
    pub const fn capslock(&self) -> bool {
        self.capslock
    }

    /// Num lock state.
    pub const fn numlock(&self) -> bool {
        self.numlock
    }

    /// Force the lock state.
    ///
    /// Exists for the new protocol's [`crate::v2::Reg::ModLock`] write, which
    /// lets a host restore the locks it had before a reboot. The chord that
    /// toggles them on the keyboard is unaffected.
    pub fn set_locks(&mut self, caps: bool, num: bool) {
        self.capslock = caps;
        self.numlock = num;
    }

    /// True if any modifier is currently held.
    pub fn any_mod_held(&self) -> bool {
        self.mods.iter().any(|m| *m)
    }

    /// The held modifiers as the bitmap [`crate::v2::mods`] describes.
    ///
    /// Bit `n` is the modifier whose [`Mod`] discriminant is `n`, so bit 0 is
    /// always clear.
    pub fn mod_bits(&self) -> u8 {
        let mut v = 0u8;
        for (i, held) in self.mods.iter().enumerate() {
            if *held {
                v |= 1 << i;
            }
        }
        v
    }

    fn has(&self, m: u8) -> bool {
        self.cfg & m != 0
    }

    /// Feed one debounced scan of every key and emit whatever follows.
    ///
    /// `pressed[i]` is the debounced state of the key at flat scan index `i`;
    /// see [`crate::keymap::entry`] for the indexing.
    pub fn process(
        &mut self,
        now_ms: u32,
        pressed: &[bool; NUM_KEYS],
        out: &mut dyn FnMut(Action),
    ) {
        for idx in 0..NUM_KEYS {
            let entry = keymap::entry(idx);
            if entry.is_empty() {
                continue;
            }

            /* Find the slot already tracking this key, if any. */

            let slot = self.slots.iter().position(|s| s.key == Some(idx as u8));

            let slot = match slot {
                Some(s) => s,
                None => {
                    if !pressed[idx] {
                        continue;
                    }

                    /* Newly pressed: claim a free slot.  If none is free the
                     * press is dropped, exactly as the stock firmware does.
                     */

                    match self.slots.iter().position(|s| s.key.is_none()) {
                        Some(free) => {
                            self.slots[free] = Slot {
                                key: Some(idx as u8),
                                state: KeyState::Idle,
                                hold_start: 0,
                                last_repeat: 0,
                            };
                            free
                        }
                        None => continue,
                    }
                }
            };

            self.advance(slot, entry, pressed[idx], now_ms, out);
        }
    }

    fn advance(
        &mut self,
        slot: usize,
        entry: Entry,
        pressed: bool,
        now_ms: u32,
        out: &mut dyn FnMut(Action),
    ) {
        match self.slots[slot].state {
            KeyState::Idle => {
                if !pressed {
                    return;
                }

                if let Some(m) = entry.modifier {
                    self.mods[m.index()] = true;
                }

                self.update_locks(out);

                self.emit(entry, KeyState::Pressed, out);
                self.slots[slot].state = KeyState::Pressed;
                self.slots[slot].hold_start = now_ms;
                self.slots[slot].last_repeat = 0;
            }

            KeyState::Pressed => {
                if now_ms.wrapping_sub(self.slots[slot].hold_start) > HOLD_TIME_MS {
                    self.emit(entry, KeyState::Hold, out);
                    self.slots[slot].state = KeyState::Hold;
                }
                else if !pressed {
                    self.release(slot, entry, out);
                }
            }

            KeyState::Hold => {
                if !pressed {
                    self.release(slot, entry, out);
                }
                else if now_ms.wrapping_sub(self.slots[slot].hold_start) > HOLD_TIME_MS
                    && now_ms.wrapping_sub(self.slots[slot].last_repeat) > REPEAT_TIME_MS
                {
                    self.emit(entry, KeyState::Hold, out);
                    self.slots[slot].last_repeat = now_ms;
                }
            }

            KeyState::Released => {
                /* Cleaned up immediately by release(); never observed here. */

                self.slots[slot] = Slot::EMPTY;
            }
        }
    }

    fn release(&mut self, slot: usize, entry: Entry, out: &mut dyn FnMut(Action)) {
        self.emit(entry, KeyState::Released, out);

        if let Some(m) = entry.modifier {
            self.mods[m.index()] = false;
        }

        self.slots[slot] = Slot::EMPTY;
    }

    /// The caps/num lock chords.
    ///
    /// Right shift + Alt turns caps lock on, left shift + Alt turns num lock
    /// on, and either shift on its own turns the corresponding lock off. The
    /// `*_changed` latches make each chord fire once per Alt press, and are
    /// cleared as soon as Alt is released.
    fn update_locks(&mut self, out: &mut dyn FnMut(Action)) {
        let shl = self.mods[Mod::ShiftL.index()];
        let shr = self.mods[Mod::ShiftR.index()];
        let alt = self.mods[Mod::Alt.index()];

        if !self.capslock_changed && shr && alt {
            self.capslock = true;
            self.capslock_changed = true;
        }

        if !self.numlock_changed && shl && alt {
            self.numlock = true;
            self.numlock_changed = true;
        }

        if !self.capslock_changed && (shl || shr) {
            self.capslock = false;
            self.capslock_changed = true;
        }

        if !self.numlock_changed && (shl || shr) {
            self.numlock = false;
            self.numlock_changed = true;
        }

        if !alt {
            self.capslock_changed = false;
            self.numlock_changed = false;
        }

        if self.capslock_changed || self.numlock_changed {
            out(Action::LockChanged {
                caps: self.capslock,
                num: self.numlock,
            });
        }
    }

    /// Apply the modifier transformation and emit, or swallow, the event.
    fn emit(&mut self, entry: Entry, next: KeyState, out: &mut dyn FnMut(Action)) {
        let mut chr = entry.chr;
        let mut output = true;

        if let Some(m) = entry.modifier {
            if self.has(cfg::REPORT_MODS) {
                chr = m.keycode();
            }
        }
        else {
            if chr == keycode::CAPS_LOCK && next == KeyState::Pressed {
                self.capslock = !self.capslock;
                self.capslock_changed = true;
            }

            if self.has(cfg::USE_MODS) {
                let shift =
                    self.mods[Mod::ShiftL.index()] || self.mods[Mod::ShiftR.index()];

                /* Num lock behaves as a sticky Alt, which is what makes the
                 * chords reachable one-handed.
                 */

                let alt = self.mods[Mod::Alt.index()] || self.numlock;

                if shift && !chr.is_ascii_uppercase() {
                    /* Note this can yield 0 for a key with no symbol, which
                     * suppresses the event.  Shift+Backspace types nothing.
                     */

                    chr = entry.symb;
                }
                else if self.capslock && chr.is_ascii_uppercase() {
                    /* Leave it uppercase. */
                }
                else if alt {
                    if matches!(chr, b',' | b'.' | b' ' | b'B') {
                        output = false;
                    }

                    if chr == b'I' {
                        output = true;
                        chr = keycode::INSERT;
                    }

                    if next == KeyState::Released {
                        match chr {
                            b',' => out(Action::LcdBacklight(-LCD_BACKLIGHT_STEP)),
                            b'.' => out(Action::LcdBacklight(LCD_BACKLIGHT_STEP)),
                            b' ' => out(Action::KbdBacklight(KBD_BACKLIGHT_STEP)),
                            b'B' => out(Action::ShowBattery),
                            _ => {}
                        }
                    }
                }
                else if !shift && chr.is_ascii_uppercase() {
                    chr = chr.to_ascii_lowercase();
                }
            }
        }

        if chr == 0 || !output {
            return;
        }

        /* Auto-repeat is delivered as a repeated Pressed for keys that should
         * repeat, and as a repeated Hold for everything else.  A client that
         * only acts on Pressed therefore gets correct typing for free.
         */

        let reported = if next == KeyState::Hold && keycode::repeats_as_pressed(chr) {
            KeyState::Pressed
        }
        else {
            next
        };

        out(Action::Key(KeyEvent::new(reported, chr)));
    }
}
