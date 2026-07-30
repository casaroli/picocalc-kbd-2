//! The PMU registers, `0x20`-`0x23`, and the guard in front of them.
//!
//! The interesting property here is not the encoding, it is the refusal. A
//! mailbox write that reaches the AXP2101's DCDC1 enable powers down the
//! co-processor that would have to undo it, so [`judge`] deciding correctly is
//! the difference between an error code and a handheld that has to be opened
//! up. These tests pin that decision, including the ways round it that an
//! auto-incrementing register file makes possible.

use picocalc_proto::pmu::*;
use picocalc_proto::v2::{self, Reg, Snapshot, Write};

// ---------------------------------------------------------------------------
// The cached summary
// ---------------------------------------------------------------------------

fn full() -> Summary {
    Summary {
        flags: flags::ONLINE
            | flags::BATT_PRESENT
            | flags::CHARGING
            | flags::VBUS_PRESENT
            | flags::VBUS_GOOD
            | flags::BATFET,
        chg_state: chg::CC,
        percent: 73,
        seq: 9,
        vbat_mv: 3912,
        vbus_mv: 5011,
        vsys_mv: 4102,
        fails: 0,
    }
}

#[test]
fn a_summary_round_trips() {
    let s = full();
    assert_eq!(Summary::decode(&s.encode()), s);
}

#[test]
fn the_summary_is_twelve_bytes_and_little_endian() {
    let e = full().encode();
    assert_eq!(e.len(), SUMMARY_LEN);
    assert_eq!(&e[4..6], &3912u16.to_le_bytes());
    assert_eq!(&e[6..8], &5011u16.to_le_bytes());
    assert_eq!(&e[8..10], &4102u16.to_le_bytes());
}

/// The default must not read as a statement about the battery. A derived
/// `Default` would claim trickle-charging at zero percent, which is a thing a
/// host would act on; `UNKNOWN` says nothing, which is the truth before the
/// first refresh.
#[test]
fn the_default_summary_says_nothing() {
    let s = Summary::default();
    assert_eq!(s, Summary::UNKNOWN);
    assert_eq!(s.percent, PERCENT_UNKNOWN);
    assert_eq!(s.chg_state, chg::UNKNOWN);
    assert!(!s.has(flags::ONLINE));
}

/// The legacy register has seven bits for the percentage and one for charging,
/// and no way at all to say "no battery" -- so an unknown percentage has to
/// become zero rather than `0xFF`, which a client would read as 127%.
#[test]
fn the_legacy_byte_folds_charging_in_and_clamps_the_unknown() {
    assert_eq!(full().legacy_byte(), 73 | 0x80);

    let idle = Summary {
        flags: flags::ONLINE | flags::BATT_PRESENT,
        percent: 42,
        ..Summary::UNKNOWN
    };
    assert_eq!(idle.legacy_byte(), 42);

    assert_eq!(Summary::UNKNOWN.legacy_byte(), 0);
}

// ---------------------------------------------------------------------------
// Dispatch
// ---------------------------------------------------------------------------

fn snap() -> Snapshot {
    Snapshot {
        pmu: full(),
        pmu_ctl: [ctl_op::CHG_LED, status::OK],
        pmu_xfer: XferResult {
            status: status::OK,
            len: 2,
            data: [0xAB, 0xCD, 0, 0],
        },
        ..Snapshot::default()
    }
}

#[test]
fn the_pmu_registers_read_back_what_the_snapshot_holds() {
    let s = snap();

    assert_eq!(
        v2::read(Reg::PmuSummary as u8, &s).unwrap().as_bytes(),
        &full().encode()
    );
    assert_eq!(
        v2::read(Reg::PmuCtl as u8, &s).unwrap().as_bytes(),
        &[ctl_op::CHG_LED, status::OK]
    );
    assert_eq!(
        v2::read(Reg::PmuXferResult as u8, &s).unwrap().as_bytes(),
        &[status::OK, 2, 0xAB, 0xCD, 0, 0]
    );
}

/// Every implemented register has to fit the one buffer the firmware clocks
/// out of, or a reply would be silently truncated on the wire.
#[test]
fn the_pmu_replies_fit_the_reply_buffer() {
    assert!(SUMMARY_LEN <= v2::MAX_REPLY);
    assert!(XFER_RESULT_LEN <= v2::MAX_REPLY);
}

#[test]
fn control_writes_decode_with_and_without_an_argument() {
    assert_eq!(
        v2::write(Reg::PmuCtl as u8, &[ctl_op::CHG_LED, chg_led::ON]),
        Some(Write::PmuCtl {
            op: ctl_op::CHG_LED,
            arg: chg_led::ON
        })
    );

    /* REFRESH takes no argument, so requiring one would make the simplest
     * opcode the awkward one.
     */

    assert_eq!(
        v2::write(Reg::PmuCtl as u8, &[ctl_op::REFRESH]),
        Some(Write::PmuCtl {
            op: ctl_op::REFRESH,
            arg: 0
        })
    );
}

#[test]
fn the_unlock_register_takes_the_magic_and_nothing_else() {
    assert_eq!(
        v2::write(Reg::Unlock as u8, &unlock::MAGIC),
        Some(Write::Unlock)
    );
    assert_eq!(v2::write(Reg::Unlock as u8, &[0x50, 0x4B, 0x55]), None);
    assert_eq!(v2::write(Reg::Unlock as u8, b"XXXX"), None);
}

/// A malformed submission still decodes, so that the host learns about it from
/// `status::BAD` at `0x23` rather than from a raised error flag that says
/// nothing about which write caused it.
#[test]
fn a_malformed_submission_still_decodes() {
    let w = v2::write(Reg::PmuXfer as u8, &[xfer_op::WRITE, 0x69, 99]);

    let Some(Write::PmuXfer { xfer, body_len }) = w
    else {
        panic!("should decode");
    };

    assert_eq!(body_len, 3);
    assert_eq!(judge(&xfer, body_len, false), status::BAD);
}

// ---------------------------------------------------------------------------
// The guard
// ---------------------------------------------------------------------------

fn submit(body: &[u8], unlocked: bool) -> u8 {
    let x = Xfer::decode(body).expect("decodes");
    judge(&x, body.len(), unlocked)
}

#[test]
fn an_ordinary_read_and_write_are_accepted() {
    assert_eq!(submit(&[xfer_op::READ, 0x00, 2], false), status::OK);
    assert_eq!(submit(&[xfer_op::WRITE, 0x69, 1, 0x05], false), status::OK);
}

/// Reads are never denied: reading a PMU register cannot change anything, and
/// a host that can see the whole register file can write drivers for the parts
/// this firmware does not model.
#[test]
fn reads_are_never_denied() {
    for reg in DENIED_WRITE {
        assert_eq!(
            submit(&[xfer_op::READ, reg, 1], false),
            status::OK,
            "reading {reg:#04x} should be allowed"
        );
    }
}

#[test]
fn every_denied_register_is_denied() {
    for reg in DENIED_WRITE {
        assert_eq!(
            submit(&[xfer_op::WRITE, reg, 1, 0x00], false),
            status::DENIED,
            "writing {reg:#04x} should be refused"
        );
    }
}

/// The registers that would take the board somewhere it cannot come back from.
/// Named individually rather than derived from `DENIED_WRITE`, so that removing
/// one from the list breaks a test that says why it was there.
#[test]
fn the_unrecoverable_registers_are_on_the_list() {
    for (reg, why) in [
        (0x10u8, "COMMON_CONFIG: bit 0 is soft-off, bit 1 a chip reset"),
        (0x12, "BATFET_CTRL: disconnects the cell from the system"),
        (0x1A, "LOW_BAT_WARN_SET: the low nibble is auto-shutdown"),
        (0x24, "VOFF_SET: set it high and VSYS goes away"),
        (0x25, "PWROK_SEQU_CTRL: PWROK is the STM32's own NRST"),
        (0x63, "ITERM_CHG_SET_CTRL: charge termination on a lithium cell"),
        (0x80, "DC_ONOFF_DVM_CTRL: bit 0 is DCDC1, which is MCU_3V3"),
        (0x82, "DC_VOL0_CTRL: DCDC1's voltage, likewise"),
    ] {
        assert!(write_denied(reg), "{reg:#04x} must be denied -- {why}");
    }
}

/// The AXP2101 auto-increments, so a write that starts one register early runs
/// straight into a denied one without ever naming it. Checking only the first
/// register would leave the whole list bypassable by accident.
#[test]
fn a_write_cannot_run_into_a_denied_register() {
    /* 0x0F is allowed; 0x10 is not. Four bytes from 0x0F reaches it. */

    assert!(!write_denied(0x0F));
    assert_eq!(submit(&[xfer_op::WRITE, 0x0F, 1, 0], false), status::OK);
    assert_eq!(
        submit(&[xfer_op::WRITE, 0x0F, 4, 0, 0, 0, 0], false),
        status::DENIED
    );

    /* And the same one short of DCDC1's voltage register. */

    assert_eq!(
        submit(&[xfer_op::WRITE, 0x80, 3, 0, 0, 0], false),
        status::DENIED
    );
}

/// A range that would run past the end of the register file is not a way in
/// either: it must not wrap round to `0x00` and start again.
#[test]
fn a_range_at_the_top_of_the_file_does_not_wrap() {
    assert!(!range_denied(0xFE, 4));
}

#[test]
fn unlocking_lifts_the_denial_and_nothing_else() {
    assert_eq!(submit(&[xfer_op::WRITE, 0x10, 1, 0x01], true), status::OK);

    /* Still refuses what was malformed rather than merely forbidden. */

    assert_eq!(submit(&[xfer_op::WRITE, 0x10, 0], true), status::BAD);
    assert_eq!(submit(&[xfer_op::WRITE, 0x10, 9, 1], true), status::BAD);
    assert_eq!(submit(&[0x77, 0x10, 1, 1], true), status::BAD);
}

/// A write claiming four bytes and supplying two must be refused, not
/// truncated: acting on it would send the AXP2101 two bytes of whatever was
/// left in the buffer, to registers the host never named.
#[test]
fn a_write_shorter_than_it_claims_is_refused() {
    assert_eq!(
        submit(&[xfer_op::WRITE, 0x69, 4, 0x01, 0x02], false),
        status::BAD
    );
    assert_eq!(
        submit(&[xfer_op::WRITE, 0x69, 2, 0x01, 0x02], false),
        status::OK
    );
}

/// A read does not carry a payload, so it is judged on its length alone.
#[test]
fn a_read_needs_no_payload_but_needs_a_sane_length() {
    assert_eq!(submit(&[xfer_op::READ, 0x00, 4], false), status::OK);
    assert_eq!(submit(&[xfer_op::READ, 0x00, 0], false), status::BAD);
    assert_eq!(
        submit(&[xfer_op::READ, 0x00, (XFER_MAX_DATA + 1) as u8], false),
        status::BAD
    );
}

#[test]
fn a_submission_too_short_to_have_a_shape_does_not_decode() {
    assert_eq!(Xfer::decode(&[]), None);
    assert_eq!(Xfer::decode(&[xfer_op::READ]), None);
    assert_eq!(Xfer::decode(&[xfer_op::READ, 0x00]), None);
    assert!(Xfer::decode(&[xfer_op::READ, 0x00, 1]).is_some());
}

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

#[test]
fn a_result_round_trips() {
    let r = XferResult {
        status: status::OK,
        len: 3,
        data: [1, 2, 3, 0],
    };
    assert_eq!(XferResult::decode(&r.encode()), r);
    assert_eq!(XferResult::default(), XferResult::IDLE);
}

/// `3` is the value a host checks for when it wants to know that the guard,
/// rather than the bus, refused it. Pinned because it is an external contract.
#[test]
fn denied_is_three() {
    assert_eq!(status::DENIED, 3);
}

#[test]
fn every_named_control_opcode_is_known() {
    for op in [
        ctl_op::NOP,
        ctl_op::CHG_LED,
        ctl_op::CHG_ENABLE,
        ctl_op::VBUS_CUR_LIMIT,
        ctl_op::CHG_CURRENT,
        ctl_op::CHG_VOLTAGE,
        ctl_op::REFRESH,
    ] {
        assert!(ctl_known(op), "{op:#04x} should be known");
    }

    assert!(!ctl_known(0x7F));
}
