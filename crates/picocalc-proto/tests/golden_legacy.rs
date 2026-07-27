//! Golden byte-vectors for the legacy `0x1F` protocol.
//!
//! Each test names the behaviour it pins and cites the stock-firmware source
//! it was derived from, under `PicoCalc/Code/picocalc_keyboard/`. These are
//! the acceptance criteria for the rewrite: if one of these changes, a
//! shipping third-party driver breaks.

use picocalc_proto::event::{KeyEvent, KeyState};
use picocalc_proto::keycode;
use picocalc_proto::legacy::*;

fn snap() -> Snapshot {
    Snapshot {
        matrix: [0xFF; 9],
        js_bits: 0xFF,
        ..Default::default()
    }
}

/// #1 -- every reply is 2 bytes except `0x0C`, which is 10.
/// `picocalc_keyboard.ino:133,179`
#[test]
fn reply_lengths() {
    let s = snap();
    for reg in [0x01u8, 0x04, 0x05, 0x08, 0x09, 0x0A, 0x0B, 0x0D, 0x0E, 0x02, 0x99] {
        assert_eq!(reply(reg, &s).as_bytes().len(), 2, "reg {reg:#04x}");
    }
    assert_eq!(reply(0x0C, &s).as_bytes().len(), 10);
}

/// #3 -- the write bit is `0x80`, and it does not change which register is
/// selected. `reg.h:52`
#[test]
fn write_mask_is_transparent_to_decode() {
    assert!(is_write(0x8A));
    assert!(!is_write(0x0A));
    assert_eq!(RegId::from_u8(0x8A), Some(RegId::Bk2));
    assert_eq!(RegId::from_u8(0x0A), Some(RegId::Bk2));
}

/// #4 -- version is `[0x00, 0x16]` and must stay that way; clients gate on it.
/// `picocalc_keyboard.ino:136-139`
#[test]
fn version_is_pinned() {
    assert_eq!(reply(0x01, &snap()).as_bytes(), &[0x00, 0x16]);
}

/// #5 -- declared-but-unimplemented registers, and anything unknown, reply
/// `[0, 0]`. `picocalc_keyboard.ino:204-209`
#[test]
fn unimplemented_and_unknown_reply_zeros() {
    let s = snap();
    for reg in [0x02u8, 0x03, 0x06, 0x07, 0x00, 0x0F, 0x42, 0x7F] {
        assert_eq!(reply(reg, &s).as_bytes(), &[0, 0], "reg {reg:#04x}");
    }
}

/// #6 -- `REG_ID_KEY` packs count, caps and num into byte 0; byte 1 is always 0.
/// `picocalc_keyboard.ino:170-175`
#[test]
fn key_status_packing() {
    let mut s = snap();
    s.fifo_count = 5;
    assert_eq!(reply(0x04, &s).as_bytes(), &[5, 0]);

    s.capslock = true;
    assert_eq!(reply(0x04, &s).as_bytes(), &[5 | 0x20, 0]);

    s.numlock = true;
    assert_eq!(reply(0x04, &s).as_bytes(), &[5 | 0x20 | 0x40, 0]);

    // The count field is 5 bits; a full 31-deep FIFO still fits.
    s.capslock = false;
    s.numlock = false;
    s.fifo_count = 31;
    assert_eq!(reply(0x04, &s).as_bytes(), &[31, 0]);
}

/// #7 -- LCD backlight quantises to 16 and clamps to `[16, 240]`.
/// **It can never reach 0.** `backlight.ino:26-35`
#[test]
fn lcd_backlight_quantisation() {
    // (input, stored)
    let cases = [
        (0u8, 16u8),   // lower clamp: off is not reachable
        (1, 16),
        (15, 16),
        (16, 16),
        (17, 16),      // truncating division
        (31, 16),
        (32, 32),
        (100, 96),
        (200, 192),
        (240, 240),
        (250, 240),    // quantises to 240, upper clamp is a no-op here
        (255, 240),
    ];
    for (input, want) in cases {
        assert_eq!(write_lcd_backlight(input), want, "write {input}");
        let s = Snapshot { lcd_backlight: want, ..snap() };
        assert_eq!(reply(0x85, &s).as_bytes(), &[0x05, want], "reply for {input}");
    }
}

/// #8 -- keyboard backlight quantises to 32, maps `<32` to 0, and `>240` to 0.
///
/// The `>240 -> 0` wrap is what makes the Alt+Space chord cycle back to off,
/// but it is **not reachable from an I²C write**: a `u8` write quantises to at
/// most `(255/32)*32 = 224`, which is not `> 240`. Writing 250 yields 224.
/// `backlight.ino:40-48`
#[test]
fn kbd_backlight_quantisation_and_wrap() {
    let cases = [
        (0u8, 0u8),
        (31, 0),   // below one step: off
        (32, 32),
        (63, 32),
        (64, 64),
        (224, 224),
        (240, 224), // 240/32 = 7 -> 224
        (250, 224), // NOT 0 -- the wrap is unreachable by writing
        (255, 224),
    ];
    for (input, want) in cases {
        assert_eq!(write_kbd_backlight(input), want, "write {input}");
    }

    // The chord path is where the wrap actually fires: Alt+Space steps by +32
    // and 224 + 32 = 256, which quantises to 256 and is > 240.
    assert_eq!(step_kbd_backlight(0, 32), 32);
    assert_eq!(step_kbd_backlight(192, 32), 224);
    assert_eq!(step_kbd_backlight(224, 32), 0, "the Alt+Space wrap to off");
}

/// The LCD chord path steps by 16 and saturates rather than wrapping.
/// `keyboard.ino:174-176`
#[test]
fn lcd_backlight_chord_saturates() {
    assert_eq!(step_lcd_backlight(240, 16), 240);
    assert_eq!(step_lcd_backlight(16, -16), 16, "cannot step below the floor");
    assert_eq!(step_lcd_backlight(64, -16), 48);
}

/// #9 -- `REG_ID_FIF` returns `[state, keycode]`, state first, and `[0, 0]`
/// when empty. `picocalc_keyboard.ino:140-144`
#[test]
fn fifo_reply_is_state_then_code() {
    let mut s = snap();
    assert_eq!(reply(0x09, &s).as_bytes(), &[0, 0], "empty FIFO");

    s.popped = Some(KeyEvent::new(KeyState::Pressed, b'a'));
    assert_eq!(reply(0x09, &s).as_bytes(), &[1, b'a']);

    s.popped = Some(KeyEvent::new(KeyState::Released, keycode::MOD_CTRL));
    assert_eq!(reply(0x09, &s).as_bytes(), &[3, 0xA5]);

    // A client reading these into a little-endian u16 sees state | code << 8.
    // This is what the in-tree i2ckbd.c driver does.
    let bytes = reply(0x09, &s);
    let b = bytes.as_bytes();
    let word = u16::from_le_bytes([b[0], b[1]]);
    assert_eq!(word, 0xA503, "PicoMite's ctrl-release constant");
}

/// #10 -- which keys report auto-repeat as `Pressed` rather than `Hold`.
/// `keyboard.ino:196-203`
#[test]
fn repeat_relabelling() {
    for c in [b'a', b'Z', b'0', b' ', b'~', 0x7F] {
        assert!(keycode::repeats_as_pressed(c), "printable {c:#04x}");
    }
    for c in [
        keycode::ENTER,
        keycode::TAB,
        keycode::DEL,
        keycode::BACKSPACE,
        keycode::UP,
        keycode::DOWN,
        keycode::LEFT,
        keycode::RIGHT,
    ] {
        assert!(keycode::repeats_as_pressed(c), "nav {c:#04x}");
    }
    for c in [
        keycode::F1,
        keycode::F10,
        keycode::ESC,
        keycode::MOD_ALT,
        keycode::MOD_CTRL,
        keycode::HOME,
        keycode::END,
        keycode::PAGE_UP,
        keycode::PAGE_DOWN,
        keycode::CAPS_LOCK,
    ] {
        assert!(!keycode::repeats_as_pressed(c), "non-repeating {c:#04x}");
    }
}

/// #11 -- battery is percent in `[6:0]` with charging in bit 7, and 0 also
/// means "no battery". `picocalc_keyboard.ino:164-169`, `sync_bat()`
#[test]
fn battery_encoding() {
    let mut s = snap();
    s.battery = 92;
    assert_eq!(reply(0x0B, &s).as_bytes(), &[0x0B, 92]);

    s.battery = 92 | BAT_CHARGING;
    assert_eq!(reply(0x0B, &s).as_bytes(), &[0x0B, 0xDC]);
    assert_eq!(s.battery & 0x7F, 92);
    assert_ne!(s.battery & BAT_CHARGING, 0);
}

/// #12 -- the raw matrix reply is the register id then `m[0..9]`, with
/// `m[8] == 0xFF`. `keyboard.ino:304-313,345,402`
#[test]
fn matrix_reply_layout() {
    let mut s = snap();
    // Column 2, row 3 pressed: bit 3 of m[2] clear. Button B3 pressed: bit 7.
    s.matrix[2] = 0xFF & !(1 << 3) & !(1 << 7);
    let r = reply(0x0C, &s);
    let b = r.as_bytes();
    assert_eq!(b.len(), 10);
    assert_eq!(b[0], 0x0C);
    assert_eq!(b[3], 0x77, "m[2] with row 3 and button bit cleared");
    assert_eq!(b[9], 0xFF, "m[8] is always 0xFF");
}

/// #13 -- joystick bits. `keyboard.ino:305,366-371`
#[test]
fn joystick_reply() {
    let mut s = snap();
    s.js_bits = 0xFF & !(1 << 1); // B10 = up pressed, active low
    assert_eq!(reply(0x0D, &s).as_bytes(), &[0x0D, 0xFD]);
}

/// #14 -- `REG_ID_OFF` replies `[0x0E, 0x01]`, and the shutdown delay has a
/// 6 second floor that **any** write triggers, including a write of 0.
/// `picocalc_keyboard.ino:186-195`, `:304-308`
#[test]
fn power_off_semantics() {
    assert_eq!(reply(0x0E, &snap()).as_bytes(), &[0x0E, 0x01]);
    assert_eq!(reply(0x8E, &snap()).as_bytes(), &[0x0E, 0x01]);

    assert_eq!(off_delay_secs(0), 6, "a write of 0 still shuts down");
    assert_eq!(off_delay_secs(5), 6);
    assert_eq!(off_delay_secs(6), 6);
    assert_eq!(off_delay_secs(30), 30);
}

/// #18 -- FIFO depth. `conf_app.h:7`
#[test]
fn fifo_depth() {
    assert_eq!(FIFO_SIZE, 31);
    assert!(FIFO_SIZE <= KEY_COUNT_MASK as usize, "count must fit in 5 bits");
}

/// The register byte with the write bit set selects the same register, so a
/// write is followed by a readable reply built from the post-write value.
#[test]
fn write_then_reply_uses_post_write_value() {
    let stored = write_lcd_backlight(200);
    let s = Snapshot { lcd_backlight: stored, ..snap() };
    assert_eq!(reply(0x05 | WRITE_MASK, &s).as_bytes(), &[0x05, 192]);
}
