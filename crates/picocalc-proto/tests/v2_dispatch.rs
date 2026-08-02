//! Register dispatch for the new `0x1E` protocol.
//!
//! The rule these pin down is that an unanswerable register is **refused**
//! rather than answered with zeros. The legacy protocol answers everything,
//! which is why probing it tells a host nothing; here a reply is a promise,
//! and `Reg::Caps` is only worth reading because of it.
//!
//! Refusal is a dispatch-level verdict, not a wire-level NACK -- see
//! [`picocalc_proto::v2::read`] for why the transport cannot express one.

use picocalc_proto::event::{KeyEvent, KeyState};
use picocalc_proto::v2::*;

fn snap() -> Snapshot {
    Snapshot {
        fifo_count: 3,
        seq: 0x2A,
        irq_flags: irq::KEY_AVAILABLE,
        irq_mask: irq::KEY_AVAILABLE,
        config: cfg::USE_MODS,
        scan_cfg: [8, 16, 44, 10],
        caps: caps::LEGACY_1F_PRESENT | caps::BURST_EVENTS,
        capslock: true,
        mod_bits: mods::CTRL,
        matrix: [0xFF; 9],
        js_bits: 0xFF,
        bl_lcd: 200,
        bl_key: 40,
        ..Snapshot::default()
    }
}

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

#[test]
fn identity_registers_have_their_documented_widths() {
    let s = snap();
    assert_eq!(read(Reg::WhoAmI as u8, &s).unwrap().as_bytes(), &WHO_AM_I);
    assert_eq!(read(Reg::FwVersion as u8, &s).unwrap().as_bytes().len(), 6);
    assert_eq!(read(Reg::Caps as u8, &s).unwrap().as_bytes().len(), 4);
}

/// The capability bitmap is little-endian, and it comes from the snapshot
/// rather than a constant so a `dev-swd` build can honestly clear
/// `PICO_EN_CONTROLLABLE`.
#[test]
fn caps_is_little_endian_and_comes_from_the_snapshot() {
    let mut s = snap();
    s.caps = 0x0403_0201;
    assert_eq!(
        read(Reg::Caps as u8, &s).unwrap().as_bytes(),
        &[0x01, 0x02, 0x03, 0x04]
    );
}

// ---------------------------------------------------------------------------
// A reply is a promise
// ---------------------------------------------------------------------------

#[test]
fn an_unknown_register_nacks() {
    let s = snap();
    for reg in [0x14u8, 0x15, 0x50, 0x7D] {
        assert!(Reg::from_u8(reg).is_none(), "{reg:#04x} should not decode");
        assert!(read(reg, &s).is_none(), "{reg:#04x} should NACK");
    }
}

/// The registers that exist in the map but are not built yet must NACK too,
/// or the capability probe would be answering for features that do not work.
#[test]
fn an_unimplemented_register_nacks() {
    let s = snap();
    for reg in [
        Reg::PowerCtl,
        Reg::PowerState,
        Reg::Scratch,
        Reg::Rtc,
        Reg::PanicInfo,
        Reg::LogRead,
    ] {
        assert!(read(reg as u8, &s).is_none(), "{reg:?} should NACK");
    }
}

/// Some registers exist, are implemented, and still refuse to be read, because
/// reading them would mean answering a question they do not have.
#[test]
fn the_write_only_registers_nack_reads() {
    let s = snap();
    for reg in [Reg::ProtoCtl, Reg::PmuXfer, Reg::Unlock, Reg::KeyInject] {
        assert!(read(reg as u8, &s).is_none(), "{reg:?} should NACK");
    }
}

#[test]
fn proto_ctl_is_write_only() {
    assert!(read(Reg::ProtoCtl as u8, &snap()).is_none());
    assert_eq!(
        write(Reg::ProtoCtl as u8, &[proto_ctl::DISABLE_LEGACY]),
        Some(Write::ProtoCtl(proto_ctl::DISABLE_LEGACY))
    );
}

/// Reads ignore the write bit, so a host that ORs it in by habit still gets
/// the register it asked for.
#[test]
fn the_write_bit_is_masked_off_when_reading() {
    let s = snap();
    let plain = read(Reg::Status as u8, &s).unwrap();
    let marked = read(Reg::Status as u8 | WRITE_MASK, &s).unwrap();
    assert_eq!(plain, marked);
    assert!(is_write(Reg::Status as u8 | WRITE_MASK));
    assert!(!is_write(Reg::Status as u8));
}

// ---------------------------------------------------------------------------
// The hot-block header
// ---------------------------------------------------------------------------

#[test]
fn status_is_the_hot_block_header() {
    let s = snap();
    let hdr = read(Reg::Status as u8, &s).unwrap();
    assert_eq!(hdr.as_bytes(), &s.header());
    assert_eq!(hdr.as_bytes().len(), 4);
}

/// `KeyEvents` returns the header alone from here: the events are appended by
/// the ISR straight out of the ring, because popping them is a side effect
/// that must not happen until the master clocks the bytes.
#[test]
fn key_events_returns_only_the_header() {
    let s = snap();
    assert_eq!(
        read(Reg::KeyEvents as u8, &s).unwrap().as_bytes(),
        &s.header()
    );
}

#[test]
fn the_burst_count_clamps_but_the_fifo_count_saturates_separately() {
    let mut s = snap();
    s.fifo_count = 31;
    assert_eq!(s.burst_count(), BURST_MAX as u8);
    assert_eq!(s.s0() & s0::COUNT_MASK, 31);

    /* COUNT_MASK is 6 bits, so a deeper FIFO than the legacy 31 saturates
     * rather than wrapping into the flag bits.
     */
    s.fifo_count = 200;
    assert_eq!(s.s0() & s0::COUNT_MASK, s0::COUNT_MASK);
    assert_eq!(s.s0() & !s0::COUNT_MASK & !s0::IRQ_PENDING, 0);
}

#[test]
fn irq_pending_tracks_the_mask_not_the_flags() {
    let mut s = snap();
    s.irq_flags = irq::PMU_EVENT;

    s.irq_mask = 0;
    assert_eq!(s.s0() & s0::IRQ_PENDING, 0, "masked off");

    s.irq_mask = irq::PMU_EVENT;
    assert_ne!(s.s0() & s0::IRQ_PENDING, 0, "unmasked");
}

#[test]
fn status_bytes_compose_from_the_snapshot() {
    let mut s = snap();
    s.numlock = true;
    s.charging = true;
    s.hp_present = true;
    s.mod_bits = 0;

    let s1v = s.s1();
    assert_ne!(s1v & s1::CAPSLOCK, 0);
    assert_ne!(s1v & s1::NUMLOCK, 0);
    assert_ne!(s1v & s1::CHARGING, 0);
    assert_ne!(s1v & s1::HP_PRESENT, 0);
    assert_eq!(s1v & s1::ANY_MOD, 0, "no modifier held");
    assert_eq!(s1v & s1::VBUS, 0);

    s.mod_bits = mods::ALT;
    assert_ne!(s.s1() & s1::ANY_MOD, 0);
}

#[test]
fn overflow_shows_in_the_header() {
    let mut s = snap();
    assert_eq!(s.s0() & s0::OVERFLOW, 0);
    s.overflowed = true;
    assert_ne!(s.s0() & s0::OVERFLOW, 0);
}

// ---------------------------------------------------------------------------
// Key state
// ---------------------------------------------------------------------------

#[test]
fn key_state_layout() {
    let mut s = snap();
    s.matrix = [1, 2, 3, 4, 5, 6, 7, 8, 9];
    s.js_bits = 0xAB;
    s.mod_bits = mods::CTRL | mods::ALT;
    s.numlock = true;

    let b = read(Reg::KeyState as u8, &s).unwrap();
    let b = b.as_bytes();
    assert_eq!(b.len(), 12);
    assert_eq!(&b[..9], &s.matrix);
    assert_eq!(b[9], 0xAB);
    assert_eq!(b[10], mods::CTRL | mods::ALT);
    assert_eq!(b[11], locks::CAPS | locks::NUM);
}

/// Reading key state must not disturb the FIFO -- it is the register a host
/// polls when it wants the picture without consuming events.
#[test]
fn mod_lock_mirrors_the_key_state_tail() {
    let s = snap();
    let ks = read(Reg::KeyState as u8, &s).unwrap();
    let ml = read(Reg::ModLock as u8, &s).unwrap();
    assert_eq!(ml.as_bytes(), &ks.as_bytes()[10..12]);
}

// ---------------------------------------------------------------------------
// Writes
// ---------------------------------------------------------------------------

#[test]
fn writes_decode() {
    assert_eq!(
        write(Reg::IrqFlags as u8, &[0x01, 0x08]),
        Some(Write::ClearIrqFlags(0x0801))
    );
    assert_eq!(
        write(Reg::IrqMask as u8, &[0xFF, 0x00]),
        Some(Write::SetIrqMask(0x00FF))
    );
    assert_eq!(
        write(Reg::Config as u8, &[0x03, 0x00]),
        Some(Write::SetConfig(cfg::USE_MODS | cfg::REPORT_MODS))
    );
    assert_eq!(
        write(Reg::ScanCfg as u8, &[8, 16, 44, 10]),
        Some(Write::SetScanCfg([8, 16, 44, 10]))
    );
    assert_eq!(write(Reg::BlLcd as u8, &[0]), Some(Write::SetBlLcd(0)));
    assert_eq!(write(Reg::BlKey as u8, &[255]), Some(Write::SetBlKey(255)));
    assert_eq!(
        write(Reg::FifoCtl as u8, &[fifo_ctl::FLUSH]),
        Some(Write::FifoCtl(fifo_ctl::FLUSH))
    );
}

/// A short payload is refused outright. Acting on half a `u16` would leave the
/// mask in a state neither side asked for, and the master cannot tell.
#[test]
fn a_truncated_write_is_refused() {
    assert_eq!(write(Reg::IrqMask as u8, &[0xFF]), None);
    assert_eq!(write(Reg::IrqMask as u8, &[]), None);
    assert_eq!(write(Reg::ScanCfg as u8, &[8, 16, 44]), None);
    assert_eq!(write(Reg::BlLcd as u8, &[]), None);
}

/// Trailing bytes are ignored rather than refused -- a master that pads a
/// write still gets the effect it asked for.
#[test]
fn a_padded_write_takes_the_leading_bytes() {
    assert_eq!(
        write(Reg::IrqMask as u8, &[0x34, 0x12, 0xFF, 0xFF]),
        Some(Write::SetIrqMask(0x1234))
    );
}

/// The modifier byte reflects physical keys, so only the lock byte of
/// `ModLock` is writable. Accepting a modifier value would be a lie the next
/// scan overwrites.
#[test]
fn mod_lock_writes_only_the_locks() {
    assert_eq!(
        write(Reg::ModLock as u8, &[mods::CTRL, locks::CAPS]),
        Some(Write::SetLocks(locks::CAPS))
    );
    assert_eq!(write(Reg::ModLock as u8, &[mods::CTRL]), None);
}

#[test]
fn a_read_only_or_unimplemented_register_refuses_writes() {
    for reg in [
        Reg::WhoAmI,
        Reg::FwVersion,
        Reg::Caps,
        Reg::Status,
        Reg::KeyEvents,
        Reg::KeyState,
        Reg::PmuSummary,
        Reg::Scratch,
    ] {
        assert_eq!(write(reg as u8, &[0, 0, 0, 0]), None, "{reg:?}");
    }
    assert_eq!(write(0x50, &[0]), None, "unknown register");
}

// ---------------------------------------------------------------------------
// Reply mechanics
// ---------------------------------------------------------------------------

/// An over-read must not walk off the end of the buffer, and what it yields
/// has to be harmless: `PAD` is zero, so trailing bytes of a hot read decode
/// as more empty events rather than plausible keycodes.
#[test]
fn a_reply_pads_with_zero_and_never_exceeds_max() {
    assert_eq!(PAD, 0);
    assert_eq!(Reply::EMPTY.as_bytes().len(), 0);

    let long = [0xAAu8; MAX_REPLY + 8];
    let r = Reply::new(&long);
    assert_eq!(r.as_bytes().len(), MAX_REPLY);

    let one = Reply::one(0x5A);
    assert_eq!(one.as_bytes(), &[0x5A]);
}

/// The hot block is the widest thing the ISR ever clocks out, so the reply
/// buffer is sized by it.
#[test]
fn max_reply_covers_every_implemented_register() {
    let s = snap();
    assert_eq!(MAX_REPLY, HOT_BLOCK_LEN);
    for reg in 0x00u8..=0x7F {
        if let Some(r) = read(reg, &s) {
            assert!(r.as_bytes().len() <= MAX_REPLY, "{reg:#04x} too wide");
        }
    }
}

// ---------------------------------------------------------------------------
// Latency
// ---------------------------------------------------------------------------

/// The firmware is the only thing that can see both ends of the key-to-host
/// interval, so this register is how the number gets out. It found a real
/// defect the first time it was read: a mean of 5.5ms against a floor of
/// 583us, which was events falling through to a background poll.
#[test]
fn latency_round_trips() {
    let l = Latency {
        last_us: 683,
        min_us: 578,
        max_us: 947,
        count: 179,
        sum_us: 124_328,
    };

    assert_eq!(Latency::decode(&l.encode()), l);
    assert_eq!(l.encode().len(), latency::LEN);
    assert_eq!(l.mean_us(), Some(694));
}

/// The empty state has to be distinguishable from a fast host, which is why
/// `min` starts at the top of the range rather than at zero.
#[test]
fn an_unmeasured_latency_says_so() {
    let l = Latency::default();

    assert_eq!(l, Latency::EMPTY);
    assert_eq!(l.min_us, latency::NO_MIN);
    assert_eq!(l.mean_us(), None);
}

#[test]
fn latency_reads_from_the_snapshot_and_any_write_resets_it() {
    let mut s = snap();
    s.latency = Latency {
        last_us: 0x0201,
        ..Latency::EMPTY
    };

    let r = read(Reg::Latency as u8, &s).unwrap();
    assert_eq!(&r.as_bytes()[..2], &[0x01, 0x02]);

    assert_eq!(write(Reg::Latency as u8, &[0]), Some(Write::ResetLatency));
    assert_eq!(write(Reg::Latency as u8, &[0xff]), Some(Write::ResetLatency));
}

// ---------------------------------------------------------------------------
// Audio
// ---------------------------------------------------------------------------

#[test]
fn the_audio_status_byte_composes_and_decomposes() {
    let v = audio::status(audio::MODE_AUTO, true, false);

    assert_ne!(v & audio::AMP_ON, 0);
    assert_eq!(v & audio::HP_PRESENT, 0);
    assert_eq!(audio::mode_of(v), audio::MODE_AUTO);

    let v = audio::status(audio::MODE_OFF, false, true);
    assert_eq!(v & audio::AMP_ON, 0);
    assert_ne!(v & audio::HP_PRESENT, 0);
    assert_eq!(audio::mode_of(v), audio::MODE_OFF);
}

/// The mode field is two bits, so it must not bleed into the status bits when
/// a host writes something out of range.
#[test]
fn an_out_of_range_audio_mode_cannot_corrupt_the_status_bits() {
    let v = audio::status(0xff, false, false);
    assert_eq!(v & (audio::AMP_ON | audio::HP_PRESENT), 0);
    assert!(!audio::known(audio::mode_of(0xff) + 1));
}

#[test]
fn every_named_audio_mode_is_known() {
    for m in [audio::MODE_OFF, audio::MODE_ON, audio::MODE_AUTO] {
        assert!(audio::known(m), "{m} should be known");
    }
    assert!(!audio::known(3));
}

#[test]
fn audio_reads_from_the_snapshot_and_writes_decode() {
    let mut s = snap();
    s.audio = audio::status(audio::MODE_AUTO, true, true);

    assert_eq!(read(Reg::Audio as u8, &s).unwrap().as_bytes(), &[s.audio]);
    assert_eq!(
        write(Reg::Audio as u8, &[audio::MODE_AUTO]),
        Some(Write::SetAudio(audio::MODE_AUTO))
    );
}

// ---------------------------------------------------------------------------
// Bootloader entry
// ---------------------------------------------------------------------------

/// Entering the bootloader over I2C exists because the alternative is a serial
/// lead on an internal header, and a lead that has to be right is a lead that
/// is sometimes wrong. It is guarded because it stops the co-processor being
/// one until somebody flashes it.
#[test]
fn the_bootloader_opcode_decodes_with_and_without_an_argument() {
    assert_eq!(
        write(Reg::PowerCtl as u8, &[power_op::BOOTLOADER]),
        Some(Write::PowerCtl {
            op: power_op::BOOTLOADER,
            arg: 0
        })
    );
    assert_eq!(
        write(Reg::PowerCtl as u8, &[power_op::BOOTLOADER, 0x99]),
        Some(Write::PowerCtl {
            op: power_op::BOOTLOADER,
            arg: 0x99
        })
    );
}

/// Decoding is not permission. Every other power opcode decodes here too and
/// is refused by the firmware, which is where the unlock is checked.
#[test]
fn power_ctl_still_refuses_to_be_read() {
    assert!(read(Reg::PowerCtl as u8, &snap()).is_none());
}

// ---------------------------------------------------------------------------
// Key injection
// ---------------------------------------------------------------------------

#[test]
fn key_inject_decodes_a_press_and_a_release() {
    assert_eq!(
        write(Reg::KeyInject as u8, &[KeyState::Pressed as u8, 0xB5]),
        Some(Write::KeyInject(KeyEvent::new(KeyState::Pressed, 0xB5)))
    );

    assert_eq!(
        write(Reg::KeyInject as u8, &[KeyState::Released as u8, 0xB5]),
        Some(Write::KeyInject(KeyEvent::new(KeyState::Released, 0xB5)))
    );
}

/// Zero is the legacy "FIFO empty" sentinel, so an injected Idle event would
/// read as the end of the queue and hide everything behind it.
#[test]
fn key_inject_refuses_idle() {
    assert_eq!(write(Reg::KeyInject as u8, &[KeyState::Idle as u8, 0x41]), None);
}

#[test]
fn key_inject_refuses_a_bad_state_or_a_short_write() {
    assert_eq!(write(Reg::KeyInject as u8, &[4, 0x41]), None);
    assert_eq!(write(Reg::KeyInject as u8, &[0xFF, 0x41]), None);
    assert_eq!(write(Reg::KeyInject as u8, &[KeyState::Pressed as u8]), None);
    assert_eq!(write(Reg::KeyInject as u8, &[]), None);
}

#[test]
fn key_force_pads_a_short_write_with_none() {
    /* Key 0 is a real index, so the padding cannot be zero. */

    assert_eq!(
        write(Reg::KeyForce as u8, &[0]),
        Some(Write::KeyForce([0, FORCE_NONE, FORCE_NONE, FORCE_NONE]))
    );

    assert_eq!(
        write(Reg::KeyForce as u8, &[56, 52]),
        Some(Write::KeyForce([56, 52, FORCE_NONE, FORCE_NONE]))
    );
}

#[test]
fn key_force_releases_everything_and_ignores_the_tail() {
    assert_eq!(
        write(Reg::KeyForce as u8, &[FORCE_NONE]),
        Some(Write::KeyForce([FORCE_NONE; FORCE_LEN]))
    );

    let over = [7u8; FORCE_LEN + 3];
    assert_eq!(
        write(Reg::KeyForce as u8, &over),
        Some(Write::KeyForce([7u8; FORCE_LEN]))
    );
}
