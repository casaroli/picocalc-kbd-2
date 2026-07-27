//! Key events as they cross the wire.

/// State byte of a key event.
///
/// These values are fixed by the legacy protocol: `REG_ID_FIF` returns
/// `[state, keycode]` and `0` doubles as the "FIFO empty" sentinel, which is
/// why [`KeyState::Idle`] is never actually enqueued.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum KeyState {
    /// Not a real event; on the wire this means "FIFO empty".
    Idle = 0,
    /// Key went down. Auto-repeat is also delivered as `Pressed` for keys
    /// that repeat -- see [`crate::keycode::repeats_as_pressed`].
    Pressed = 1,
    /// Key held past the hold threshold, for keys that do not auto-repeat.
    Hold = 2,
    /// Key went up.
    Released = 3,
}

impl KeyState {
    /// Decode a wire byte. Anything outside `0..=3` is rejected.
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Idle),
            1 => Some(Self::Pressed),
            2 => Some(Self::Hold),
            3 => Some(Self::Released),
            _ => None,
        }
    }
}

/// One key event: a state and a keycode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeyEvent {
    /// Press / hold / release.
    pub state: KeyState,
    /// Keycode, see [`crate::keycode`].
    pub code: u8,
}

impl KeyEvent {
    /// Build an event.
    pub const fn new(state: KeyState, code: u8) -> Self {
        Self { state, code }
    }

    /// The two bytes `REG_ID_FIF` returns, in wire order.
    ///
    /// Note the order: **state first, keycode second**. Clients that read
    /// these into a little-endian `u16` therefore see `state | code << 8`.
    pub const fn to_legacy_bytes(self) -> [u8; 2] {
        [self.state as u8, self.code]
    }

    /// The value returned when the FIFO is empty.
    pub const EMPTY: [u8; 2] = [0, 0];
}
