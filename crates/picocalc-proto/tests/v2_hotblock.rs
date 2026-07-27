//! Wire-format tests for the new `0x1E` protocol's hot block.

use picocalc_proto::event::{KeyEvent, KeyState};
use picocalc_proto::v2::*;

fn block(count: u8, evs: &[KeyEvent]) -> HotBlock {
    let mut events = [KeyEvent::new(KeyState::Idle, 0); BURST_MAX];
    events[..evs.len()].copy_from_slice(evs);
    HotBlock {
        s0: count | s0::IRQ_PENDING,
        s1: s1::CAPSLOCK | s1::CHARGING,
        seq: 0x2A,
        count,
        events,
    }
}

#[test]
fn hot_block_is_twenty_bytes() {
    assert_eq!(HOT_BLOCK_LEN, 20);
    assert_eq!(BURST_MAX, 8);
    assert_eq!(block(0, &[]).encode().len(), 20);
}

#[test]
fn round_trips() {
    let evs = [
        KeyEvent::new(KeyState::Pressed, b'h'),
        KeyEvent::new(KeyState::Released, b'h'),
        KeyEvent::new(KeyState::Pressed, b'i'),
    ];
    let b = block(3, &evs);
    let wire = b.encode();
    let back = HotBlock::decode(&wire).expect("valid states decode");
    assert_eq!(back, b);
    assert_eq!(back.valid(), &evs);
}

/// Unused slots encode as `00 00`, which is the legacy "empty" sentinel -- so
/// a host that misreads the count still sees nothing rather than garbage.
#[test]
fn unused_slots_are_the_empty_sentinel() {
    let wire = block(1, &[KeyEvent::new(KeyState::Pressed, b'x')]).encode();
    assert_eq!(&wire[4..6], &[1, b'x']);
    assert!(wire[6..].iter().all(|&b| b == 0), "tail must be zeroed");
}

/// `count` is clamped on read, so a corrupt header cannot cause an over-read.
#[test]
fn valid_clamps_a_bogus_count() {
    let mut b = block(0, &[]);
    b.count = 99;
    assert_eq!(b.valid().len(), BURST_MAX);
}

#[test]
fn rejects_an_invalid_state_byte() {
    let mut wire = block(1, &[KeyEvent::new(KeyState::Pressed, b'x')]).encode();
    wire[4] = 7; // not a KeyState
    assert!(HotBlock::decode(&wire).is_none());
}

/// The two protocols must not collide on the bus, and the identity register
/// has to be distinguishable from the legacy version reply.
#[test]
fn addresses_and_identity() {
    assert_ne!(ADDRESS, picocalc_proto::legacy::ADDRESS);
    assert_eq!(ADDRESS, 0x1E);
    assert_eq!(&WHO_AM_I[..3], b"PKB");
}

/// `KEY_AVAILABLE` is a derived level bit, so it must be bit 0 of the flags
/// word and must also be visible in the hot-block header without a second
/// transaction.
#[test]
fn irq_key_available_is_level_bit_zero() {
    assert_eq!(irq::KEY_AVAILABLE, 1);
    let b = block(3, &[]);
    assert_ne!(b.s0 & s0::IRQ_PENDING, 0);
    assert_eq!(b.s0 & s0::COUNT_MASK, 3);
}
