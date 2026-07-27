//! The PicoCalc key layout.
//!
//! Transcribed from the stock firmware's `keyboard.ino`. The matrix is 7 rows
//! by 8 columns with no diodes, plus 12 individually wired side buttons.
//!
//! Each entry carries a base character and a "symbol" character reached with
//! shift. An entry with no symbol has `symb == 0`, and that is load-bearing:
//! shifting such a key yields 0, which suppresses the event entirely. Shift +
//! Backspace therefore produces nothing at all on this keyboard.

use crate::keycode;

/// Matrix rows, wired to PA0..PA6.
pub const NUM_ROWS: usize = 7;

/// Matrix columns, wired to PC0..PC7.
pub const NUM_COLS: usize = 8;

/// Individually wired side buttons, on PB0..PB7 and PB12..PB15.
pub const NUM_BTNS: usize = 12;

/// Total addressable keys: the matrix, then the buttons.
pub const NUM_KEYS: usize = NUM_ROWS * NUM_COLS + NUM_BTNS;

/// Index of the first button in a `[bool; NUM_KEYS]` scan array.
pub const BTN_BASE: usize = NUM_ROWS * NUM_COLS;

/// A modifier, or `None` for an ordinary key.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Mod {
    /// Symbol modifier. Declared by the firmware; no physical key maps to it.
    Sym = 1,
    /// Alt.
    Alt = 2,
    /// Left shift.
    ShiftL = 3,
    /// Right shift.
    ShiftR = 4,
    /// Ctrl.
    Ctrl = 5,
}

impl Mod {
    /// The keycode reported for this modifier when `REPORT_MODS` is set.
    pub const fn keycode(self) -> u8 {
        match self {
            Mod::Sym => keycode::MOD_SYM,
            Mod::Alt => keycode::MOD_ALT,
            Mod::ShiftL => keycode::MOD_SHL,
            Mod::ShiftR => keycode::MOD_SHR,
            Mod::Ctrl => keycode::MOD_CTRL,
        }
    }

    pub(crate) const fn index(self) -> usize {
        self as usize
    }
}

/// Number of distinct modifier slots, including the unused zero slot.
pub(crate) const MOD_COUNT: usize = 6;

/// One key's definition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry {
    /// Base character or keycode. `0` means "no key here".
    pub chr: u8,
    /// Character produced with shift. `0` suppresses the event.
    pub symb: u8,
    /// Modifier, if this key is one.
    pub modifier: Option<Mod>,
}

impl Entry {
    const fn c(chr: u8) -> Self {
        Self { chr, symb: 0, modifier: None }
    }

    const fn cs(chr: u8, symb: u8) -> Self {
        Self { chr, symb, modifier: None }
    }

    const fn m(modifier: Mod) -> Self {
        Self { chr: 0, symb: 0, modifier: Some(modifier) }
    }

    const fn none() -> Self {
        Self { chr: 0, symb: 0, modifier: None }
    }

    /// True if this position has no key wired to it.
    pub const fn is_empty(&self) -> bool {
        self.chr == 0 && self.modifier.is_none()
    }
}

/// The 7x8 matrix, indexed `[row][col]`.
///
/// Switch designators are `M<row+1><col+1>`, so `MATRIX[0][0]` is M11.  Note
/// that M78 does not exist -- row 7 has only seven switches.
pub static MATRIX: [[Entry; NUM_COLS]; NUM_ROWS] = [
    [
        Entry::cs(keycode::F5, keycode::F10),
        Entry::cs(keycode::F4, keycode::F9),
        Entry::cs(keycode::F3, keycode::F8),
        Entry::cs(keycode::F2, keycode::F7),
        Entry::cs(keycode::F1, keycode::F6),
        Entry::cs(b'`', b'~'),
        Entry::cs(b'3', b'#'),
        Entry::cs(b'2', b'@'),
    ],
    [
        Entry::c(keycode::BACKSPACE),
        Entry::cs(keycode::DEL, keycode::END),
        Entry::c(keycode::CAPS_LOCK),
        Entry::cs(keycode::TAB, keycode::HOME),
        Entry::cs(keycode::ESC, keycode::BREAK),
        Entry::cs(b'4', b'$'),
        Entry::c(b'E'),
        Entry::c(b'W'),
    ],
    [
        Entry::c(b'P'),
        Entry::cs(b'=', b'+'),
        Entry::cs(b'-', b'_'),
        Entry::cs(b'\\', b'|'),
        Entry::cs(b'/', b'?'),
        Entry::c(b'R'),
        Entry::c(b'S'),
        Entry::cs(b'1', b'!'),
    ],
    [
        Entry::cs(keycode::ENTER, keycode::INSERT),
        Entry::cs(b'8', b'*'),
        Entry::cs(b'7', b'&'),
        Entry::cs(b'6', b'^'),
        Entry::cs(b'5', b'%'),
        Entry::c(b'F'),
        Entry::c(b'X'),
        Entry::c(b'Q'),
    ],
    [
        Entry::cs(b'.', b'>'),
        Entry::c(b'I'),
        Entry::c(b'U'),
        Entry::c(b'Y'),
        Entry::c(b'T'),
        Entry::c(b'V'),
        Entry::cs(b';', b':'),
        Entry::c(b'A'),
    ],
    [
        Entry::c(b'L'),
        Entry::c(b'K'),
        Entry::c(b'J'),
        Entry::c(b'H'),
        Entry::c(b'G'),
        Entry::c(b'C'),
        Entry::cs(b'\'', b'"'),
        Entry::c(b'Z'),
    ],
    [
        Entry::c(b'O'),
        Entry::cs(b',', b'<'),
        Entry::c(b'M'),
        Entry::c(b'N'),
        Entry::c(b'B'),
        Entry::c(b'D'),
        Entry::c(b' '),
        Entry::none(),
    ],
];

/// The 12 side buttons, B1..B12 in order.
pub static BUTTONS: [Entry; NUM_BTNS] = [
    Entry::m(Mod::Alt),
    Entry::m(Mod::Ctrl),
    Entry::m(Mod::ShiftL),
    Entry::m(Mod::ShiftR),
    Entry::cs(b'0', b')'),
    Entry::cs(b'9', b'('),
    Entry::cs(b']', b'}'),
    Entry::cs(b'[', b'{'),
    Entry::c(keycode::RIGHT),
    Entry::cs(keycode::UP, keycode::PAGE_UP),
    Entry::cs(keycode::DOWN, keycode::PAGE_DOWN),
    Entry::c(keycode::LEFT),
];

/// Look up a key by its flat scan index.
///
/// Indices `0..56` are the matrix in row-major order, matching the stock
/// firmware's `row * NUM_OF_COLS + col`. Indices `56..68` are the buttons.
pub fn entry(index: usize) -> Entry {
    if index < BTN_BASE {
        MATRIX[index / NUM_COLS][index % NUM_COLS]
    } else if index < NUM_KEYS {
        BUTTONS[index - BTN_BASE]
    } else {
        Entry::none()
    }
}
