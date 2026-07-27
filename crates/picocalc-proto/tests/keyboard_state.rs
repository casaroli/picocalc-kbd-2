//! Behavioural tests for the key state machine.
//!
//! These pin the quirks of the stock firmware that clients depend on. Each
//! cites the `keyboard.ino` behaviour it reproduces.

use picocalc_proto::event::{KeyEvent, KeyState};
use picocalc_proto::keycode;
use picocalc_proto::keymap::{self, Mod, BTN_BASE, NUM_KEYS};
use picocalc_proto::state::{Action, Keyboard, HOLD_TIME_MS, REPEAT_TIME_MS};

/// A scan array with nothing pressed.
fn none() -> [bool; NUM_KEYS] {
    [false; NUM_KEYS]
}

/// Flat index of a matrix position, 1-based like the M<row><col> designators.
fn m(row: usize, col: usize) -> usize {
    (row - 1) * keymap::NUM_COLS + (col - 1)
}

/// Flat index of side button B<n>.
fn b(n: usize) -> usize {
    BTN_BASE + n - 1
}

/// Drive one scan and collect the actions.
fn step(kb: &mut Keyboard, t: u32, pressed: &[bool; NUM_KEYS]) -> Vec<Action> {
    let mut acts = Vec::new();
    kb.process(t, pressed, &mut |a| acts.push(a));
    acts
}

/// Just the key events from a set of actions.
fn keys(acts: &[Action]) -> Vec<KeyEvent> {
    acts.iter()
        .filter_map(|a| match a {
            Action::Key(k) => Some(*k),
            _ => None,
        })
        .collect()
}

/// Press and release a key, returning every key event produced.
fn tap(kb: &mut Keyboard, idx: usize, held: &[usize]) -> Vec<KeyEvent> {
    let mut p = none();
    for h in held {
        p[*h] = true;
    }

    let mut out = Vec::new();

    p[idx] = true;
    out.extend(keys(&step(kb, 0, &p)));

    p[idx] = false;
    out.extend(keys(&step(kb, 10, &p)));

    out
}

/// Unshifted letters arrive lowercase. `keyboard.ino:185-187`
#[test]
fn letters_are_lowercased() {
    let mut kb = Keyboard::new();
    // M58 is 'A'.
    let ev = tap(&mut kb, m(5, 8), &[]);
    assert_eq!(ev[0], KeyEvent::new(KeyState::Pressed, b'a'));
    assert_eq!(ev[1], KeyEvent::new(KeyState::Released, b'a'));
}

/// Shift keeps letters uppercase, because the shift branch only rewrites
/// non-letters. `keyboard.ino:145-146`
#[test]
fn shift_keeps_letters_uppercase() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[b(3)] = true; // left shift
    step(&mut kb, 0, &p);

    p[m(5, 8)] = true; // 'A'
    let ev = keys(&step(&mut kb, 1, &p));
    assert!(ev.contains(&KeyEvent::new(KeyState::Pressed, b'A')));
}

/// Shift on a non-letter selects the symbol column. `keyboard.ino:145-146`
#[test]
fn shift_selects_the_symbol() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[b(4)] = true; // right shift
    step(&mut kb, 0, &p);

    p[m(1, 7)] = true; // '3' / '#'
    let ev = keys(&step(&mut kb, 1, &p));
    assert!(ev.contains(&KeyEvent::new(KeyState::Pressed, b'#')));
}

/// A key with no symbol yields 0 under shift, which suppresses the event
/// entirely.  Shift+Backspace types nothing at all.
#[test]
fn shift_on_a_key_without_a_symbol_types_nothing() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[b(3)] = true;
    step(&mut kb, 0, &p);

    p[m(2, 1)] = true; // Backspace, symb == 0
    let ev = keys(&step(&mut kb, 1, &p));
    assert!(
        !ev.iter().any(|e| e.code == keycode::BACKSPACE),
        "expected the event to be suppressed, got {ev:?}"
    );
}

/// Caps lock toggles on press and keeps letters uppercase.
/// `keyboard.ino:131-138,147-149`
#[test]
fn capslock_toggles_and_holds_case() {
    let mut kb = Keyboard::new();
    assert!(!kb.capslock());

    tap(&mut kb, m(2, 3), &[]); // Caps Lock key
    assert!(kb.capslock());

    let ev = tap(&mut kb, m(5, 8), &[]); // 'A'
    assert_eq!(ev[0].code, b'A', "caps lock should keep it uppercase");

    tap(&mut kb, m(2, 3), &[]);
    assert!(!kb.capslock());
}

/// Modifiers are reported as their own events when REPORT_MODS is set, which
/// it is by default. `keyboard.ino:103-126`
#[test]
fn modifiers_are_reported() {
    let mut kb = Keyboard::new();
    let ev = tap(&mut kb, b(2), &[]); // Ctrl
    assert_eq!(ev[0], KeyEvent::new(KeyState::Pressed, keycode::MOD_CTRL));
    assert_eq!(ev[1], KeyEvent::new(KeyState::Released, keycode::MOD_CTRL));
}

/// Ctrl does not produce a control code -- the letter comes through as an
/// ordinary character, and translating it is the host's job.
#[test]
fn ctrl_does_not_produce_control_codes() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[b(2)] = true; // Ctrl held
    step(&mut kb, 0, &p);

    p[m(6, 6)] = true; // 'C'
    let ev = keys(&step(&mut kb, 1, &p));
    assert!(ev.contains(&KeyEvent::new(KeyState::Pressed, b'c')));
    assert!(!ev.iter().any(|e| e.code == 0x03));
}

/// Right shift + Alt turns caps lock on. `keyboard.ino:215-238`
#[test]
fn shift_alt_sets_capslock() {
    let mut kb = Keyboard::new();
    let mut p = none();

    p[b(1)] = true; // Alt
    step(&mut kb, 0, &p);
    p[b(4)] = true; // + right shift
    step(&mut kb, 1, &p);
    assert!(kb.capslock(), "ShiftR+Alt should set caps lock");
}

/// Clearing a lock with a lone shift takes *two* presses, not one.
///
/// The `*_changed` latch is still set from the chord when the clearing checks
/// run, so the first press after Alt is released only resets the latch -- that
/// reset is the last thing `update_locks()` does. The lock actually clears on
/// the next press. This is unintuitive but it is what the stock firmware does,
/// so it is preserved. `keyboard.ino:215-238`
#[test]
fn clearing_a_lock_needs_a_second_shift_press() {
    let mut kb = Keyboard::new();
    let mut p = none();

    p[b(1)] = true;
    step(&mut kb, 0, &p);
    p[b(4)] = true;
    step(&mut kb, 1, &p);
    assert!(kb.capslock());

    p = none();
    step(&mut kb, 2, &p); // release everything

    p[b(3)] = true; // first lone shift: only resets the latch
    step(&mut kb, 3, &p);
    assert!(kb.capslock(), "the first press must not clear it yet");

    p[b(3)] = false;
    step(&mut kb, 4, &p);

    p[b(3)] = true; // second lone shift: now it clears
    step(&mut kb, 5, &p);
    assert!(!kb.capslock(), "the second press should clear caps lock");
}

/// Left shift + Alt turns num lock on, and num lock then behaves as a sticky
/// Alt. `keyboard.ino:220-223`, `:142`
#[test]
fn numlock_acts_as_sticky_alt() {
    let mut kb = Keyboard::new();
    let mut p = none();

    p[b(1)] = true; // Alt
    step(&mut kb, 0, &p);
    p[b(3)] = true; // + left shift
    step(&mut kb, 1, &p);
    assert!(kb.numlock());

    // With everything released, Alt+I's rewrite should still apply.
    p = none();
    step(&mut kb, 2, &p);

    let ev = tap(&mut kb, m(5, 2), &[]); // 'I'
    assert!(
        ev.iter().any(|e| e.code == keycode::INSERT),
        "num lock should make 'I' behave as Alt+I, got {ev:?}"
    );
}

/// Alt + `,` / `.` / Space / `B` are swallowed and drive the backlights and
/// the battery flash on release. `keyboard.ino:150-184`
#[test]
fn alt_chords_are_swallowed_and_act_on_release() {
    for (idx, want) in [
        (m(7, 2), Action::LcdBacklight(-16)),   // ','
        (m(5, 1), Action::LcdBacklight(16)),    // '.'
        (m(7, 7), Action::KbdBacklight(32)),    // ' '
        (m(7, 5), Action::ShowBattery),         // 'B'
    ] {
        let mut kb = Keyboard::new();
        let mut p = none();

        p[b(1)] = true; // Alt
        step(&mut kb, 0, &p);

        p[idx] = true;
        let down = step(&mut kb, 1, &p);
        assert!(keys(&down).is_empty(), "chord key must not type anything");

        p[idx] = false;
        let up = step(&mut kb, 2, &p);
        assert!(keys(&up).is_empty(), "chord key must not type on release");
        assert!(up.contains(&want), "expected {want:?}, got {up:?}");
    }
}

/// Alt+I is rewritten to Insert and is *not* swallowed.
/// `keyboard.ino:156-159`
#[test]
fn alt_i_becomes_insert() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[b(1)] = true;
    step(&mut kb, 0, &p);

    p[m(5, 2)] = true; // 'I'
    let ev = keys(&step(&mut kb, 1, &p));
    assert_eq!(ev[0], KeyEvent::new(KeyState::Pressed, keycode::INSERT));
}

/// Holding a printable key repeats it as further Pressed events, not Hold.
/// `keyboard.ino:196-203,262-267`
#[test]
fn printable_keys_repeat_as_pressed() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[m(5, 8)] = true; // 'A'

    let first = keys(&step(&mut kb, 0, &p));
    assert_eq!(first[0].state, KeyState::Pressed);

    // Cross the hold threshold: the stock firmware relabels this as Pressed.
    let hold = keys(&step(&mut kb, HOLD_TIME_MS + 1, &p));
    assert_eq!(hold[0], KeyEvent::new(KeyState::Pressed, b'a'));

    // And it keeps repeating on the repeat interval.
    let rep = keys(&step(
        &mut kb,
        HOLD_TIME_MS + 1 + REPEAT_TIME_MS + 1,
        &p,
    ));
    assert_eq!(rep[0], KeyEvent::new(KeyState::Pressed, b'a'));
}

/// A non-repeating key emits Hold instead. `keyboard.ino:196-203`
#[test]
fn non_printable_keys_repeat_as_hold() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[m(1, 5)] = true; // F1

    assert_eq!(keys(&step(&mut kb, 0, &p))[0].state, KeyState::Pressed);

    let hold = keys(&step(&mut kb, HOLD_TIME_MS + 1, &p));
    assert_eq!(hold[0], KeyEvent::new(KeyState::Hold, keycode::F1));
}

/// The empty matrix position M78 has no key and must never emit anything.
#[test]
fn the_missing_key_is_inert() {
    let mut kb = Keyboard::new();
    let mut p = none();
    p[m(7, 8)] = true;
    assert!(keys(&step(&mut kb, 0, &p)).is_empty());
}

/// Arrow buttons carry a shifted page-up/page-down alternative.
#[test]
fn arrows_and_their_shifted_forms() {
    let mut kb = Keyboard::new();
    let ev = tap(&mut kb, b(10), &[]); // Up
    assert_eq!(ev[0].code, keycode::UP);

    let mut p = none();
    p[b(3)] = true;
    step(&mut kb, 0, &p);
    p[b(10)] = true;
    let ev = keys(&step(&mut kb, 1, &p));
    assert!(ev.contains(&KeyEvent::new(KeyState::Pressed, keycode::PAGE_UP)));
}

/// Every modifier button maps to the modifier the layout says it does.
#[test]
fn button_layout() {
    assert_eq!(keymap::BUTTONS[0].modifier, Some(Mod::Alt));
    assert_eq!(keymap::BUTTONS[1].modifier, Some(Mod::Ctrl));
    assert_eq!(keymap::BUTTONS[2].modifier, Some(Mod::ShiftL));
    assert_eq!(keymap::BUTTONS[3].modifier, Some(Mod::ShiftR));
    assert_eq!(keymap::BUTTONS[4].chr, b'0');
    assert_eq!(keymap::BUTTONS[11].chr, keycode::LEFT);
}

/// More simultaneous keys than there are tracking slots must not panic; the
/// excess presses are simply dropped, as in the stock firmware.
#[test]
fn more_keys_than_slots_is_survivable() {
    let mut kb = Keyboard::new();
    let mut p = none();
    for i in 0..20 {
        p[i] = true;
    }

    let acts = step(&mut kb, 0, &p);
    assert!(!keys(&acts).is_empty());
    step(&mut kb, 1, &p);
}
