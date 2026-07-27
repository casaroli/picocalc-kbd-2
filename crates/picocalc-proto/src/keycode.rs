//! Keycodes, as defined by the stock firmware's `keyboard.h`.
//!
//! Printable ASCII passes through unchanged; everything else uses the codes
//! below. Note the gaps: F10 is `0x90` rather than `0x8A`, and `0xB2`, `0xB3`
//! and `0xD3` are unassigned.

/// Joystick / auxiliary button codes (`0x01`..=`0x07`, `0x11`, `0x12`).
pub mod joy {
    /// Joystick up.
    pub const UP: u8 = 0x01;
    /// Joystick down.
    pub const DOWN: u8 = 0x02;
    /// Joystick left.
    pub const LEFT: u8 = 0x03;
    /// Joystick right.
    pub const RIGHT: u8 = 0x04;
    /// Joystick centre.
    pub const CENTER: u8 = 0x05;
    /// Auxiliary button left 1.
    pub const BTN_LEFT1: u8 = 0x06;
    /// Auxiliary button right 1.
    pub const BTN_RIGHT1: u8 = 0x07;
    /// Auxiliary button left 2.
    pub const BTN_LEFT2: u8 = 0x11;
    /// Auxiliary button right 2.
    pub const BTN_RIGHT2: u8 = 0x12;
}

/// Backspace.
pub const BACKSPACE: u8 = 0x08;
/// Tab.
pub const TAB: u8 = 0x09;
/// Enter / newline.
pub const ENTER: u8 = 0x0A;

/// Alt modifier.
pub const MOD_ALT: u8 = 0xA1;
/// Left shift.
pub const MOD_SHL: u8 = 0xA2;
/// Right shift.
pub const MOD_SHR: u8 = 0xA3;
/// Sym modifier. Declared by the firmware but no physical key maps to it.
pub const MOD_SYM: u8 = 0xA4;
/// Ctrl modifier.
pub const MOD_CTRL: u8 = 0xA5;

/// Escape.
pub const ESC: u8 = 0xB1;
/// Cursor left.
pub const LEFT: u8 = 0xB4;
/// Cursor up.
pub const UP: u8 = 0xB5;
/// Cursor down.
pub const DOWN: u8 = 0xB6;
/// Cursor right.
pub const RIGHT: u8 = 0xB7;

/// Caps lock.
pub const CAPS_LOCK: u8 = 0xC1;

/// Break / Pause.
pub const BREAK: u8 = 0xD0;
/// Insert.
pub const INSERT: u8 = 0xD1;
/// Home.
pub const HOME: u8 = 0xD2;
/// Delete.
pub const DEL: u8 = 0xD4;
/// End.
pub const END: u8 = 0xD5;
/// Page up.
pub const PAGE_UP: u8 = 0xD6;
/// Page down.
pub const PAGE_DOWN: u8 = 0xD7;

/// F1.
pub const F1: u8 = 0x81;
/// F2.
pub const F2: u8 = 0x82;
/// F3.
pub const F3: u8 = 0x83;
/// F4.
pub const F4: u8 = 0x84;
/// F5.
pub const F5: u8 = 0x85;
/// F6.
pub const F6: u8 = 0x86;
/// F7.
pub const F7: u8 = 0x87;
/// F8.
pub const F8: u8 = 0x88;
/// F9.
pub const F9: u8 = 0x89;
/// F10. Note the gap: this is `0x90`, not `0x8A`.
pub const F10: u8 = 0x90;

/// Power button.
pub const POWER: u8 = 0x91;

/// True if this key is a modifier (`0xA1`..=`0xA5`).
pub const fn is_modifier(code: u8) -> bool {
    matches!(code, MOD_ALT | MOD_SHL | MOD_SHR | MOD_SYM | MOD_CTRL)
}

/// True if auto-repeat for this key is reported as [`crate::KeyState::Pressed`]
/// rather than [`crate::KeyState::Hold`].
///
/// This mirrors the condition in the stock firmware's `transition_to()`:
/// printable ASCII plus Enter, Tab, Del, Backspace and the four arrows repeat
/// as `Pressed`; everything else (F-keys, Esc, modifiers, Home/End/PgUp/PgDn)
/// emits `Hold` repeatedly.
///
/// A client that only acts on `Pressed` therefore gets correct typing
/// behaviour for free, which is exactly what the stock Pico-side driver does.
pub const fn repeats_as_pressed(code: u8) -> bool {
    matches!(code, 0x20..=0x7F)
        || matches!(code, ENTER | TAB | DEL | BACKSPACE | UP | DOWN | LEFT | RIGHT)
}
