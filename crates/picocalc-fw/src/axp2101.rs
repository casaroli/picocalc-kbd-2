//! The AXP2101 PMU, on I2C2 as `PB10`/`PB11`.
//!
//! Everything here is reimplemented from the register map rather than ported,
//! so each offset is a place a silent bug could hide in something that controls
//! lithium charging. The bit positions and the derived predicates below were
//! taken from `lewisxhe/XPowersLib`, which is what the stock ClockworkPi
//! firmware uses, so that "the same as stock" is a claim with a reference
//! behind it rather than a hope.
//!
//! The parts of the chip this firmware deliberately does not touch are as
//! important as the parts it does. It never writes a rail's enable or voltage:
//! DCDC1 is `MCU_3V3` and ALDO/BLDO feed the panel and the Pico's own
//! regulator, all of them configured correctly by the time we run, and the only
//! thing writing them could achieve is to switch off the board. See
//! [`picocalc_proto::pmu`] for the denylist that keeps a host from doing it
//! either.

use embassy_stm32::i2c::{Error, I2c, Master};
use embassy_stm32::mode::Blocking;

use picocalc_proto::pmu::{self, Summary};

/// The chip's fixed I²C address.
pub const ADDRESS: u8 = pmu::AXP2101_ADDRESS;

/// Value of [`reg::IC_TYPE`] on a genuine AXP2101.
pub const CHIP_ID: u8 = 0x4A;

/// Percentage at or below which [`pmu::flags::LOW_BATT`] is reported.
///
/// 20%, which is what the stock firmware's `LOW_BAT_VAL` uses to start blinking
/// D201. Distinct from the chip's own warning-interrupt threshold below.
const LOW_BATT_PCT: u8 = 20;

/// Percentage at which the chip raises its level-1 warning interrupt.
const WARN_PCT: u8 = 5;

/// Percentage at which the chip powers the system off **by itself**, or zero
/// for never.
///
/// Deliberately zero. The stock firmware sets this to 1% and additionally polls
/// the gauge and calls `shutdown()` after four consecutive readings of zero.
/// Both are gauge-based, and the gauge is an estimate that has to learn the
/// cell: an uncalibrated one reading low would power the handheld off, and on a
/// board with no cell fitted at all -- how this one is usually run -- there is
/// no correct reading for it to make.
///
/// The over-discharge protection here is [`VSYS_FLOOR_CODE`] instead. That is a
/// voltage the chip measures rather than a percentage it infers, it is enforced
/// in hardware with no firmware in the loop, and with no battery present it is
/// simply never reached. Revisit when the power milestone has a reason to trust
/// the gauge.
const SHUTDOWN_PCT: u8 = 0;

/// [`reg::VOFF_SET`] code for a 2.8V system floor: 2600mV plus 100mV per count.
const VSYS_FLOOR_CODE: u8 = ((2800u16 - 2600) / 100) as u8;


/// Register offsets. Names follow the datasheet.
#[allow(dead_code)]
pub mod reg {
    /// Power status 1: VBUS good, BATFET, battery present.
    pub const STATUS1: u8 = 0x00;
    /// Power status 2: charge state, charger direction, VBUS path.
    pub const STATUS2: u8 = 0x01;
    /// Chip identification.
    pub const IC_TYPE: u8 = 0x03;
    /// Common configuration; bit 0 is soft-off and **bit 1 is a chip reset**.
    pub const COMMON_CONFIG: u8 = 0x10;
    /// VBUS input current limit, bits 2:0.
    pub const INPUT_CUR_LIMIT: u8 = 0x16;
    /// Charger and gauge watchdog control; bit 1 enables cell charging.
    pub const CHARGE_GAUGE_WDT_CTRL: u8 = 0x18;
    /// Low-battery warning and shutdown thresholds.
    pub const LOW_BAT_WARN_SET: u8 = 0x1A;
    /// System power-down voltage.
    pub const VOFF_SET: u8 = 0x24;
    /// Power-key timing: bits 1:0 press-on, 3:2 press-off, 5:4 long-press IRQ.
    pub const IRQ_OFF_ON_LEVEL_CTRL: u8 = 0x27;
    /// Which ADC channels are converted.
    pub const ADC_CHANNEL_CTRL: u8 = 0x30;
    /// First ADC result register: VBAT high byte.
    pub const ADC_RESULT: u8 = 0x34;
    /// Interrupt enables, three consecutive registers.
    pub const INTEN1: u8 = 0x40;
    /// Interrupt status, three consecutive registers. Write-1-to-clear.
    pub const INTSTS1: u8 = 0x48;
    /// TS pin behaviour.
    pub const TS_PIN_CTRL: u8 = 0x50;
    /// Constant-current charge current.
    pub const ICC_CHG_SET: u8 = 0x62;
    /// Charge target voltage, bits 2:0.
    pub const CV_CHG_VOL_SET: u8 = 0x64;
    /// Battery detection enable.
    pub const BAT_DET_CTRL: u8 = 0x68;
    /// Charge indicator LED.
    pub const CHGLED_SET_CTRL: u8 = 0x69;
    /// Fuel gauge percentage.
    pub const BAT_PERCENT: u8 = 0xA4;
}

/// Bits of [`reg::STATUS1`].
mod status1 {
    pub const VBUS_GOOD: u8 = 1 << 5;
    pub const BATFET: u8 = 1 << 4;
    pub const BATT_PRESENT: u8 = 1 << 3;
}

/// Bits of [`reg::STATUS2`].
mod status2 {
    /// Charge direction, bits 7:6. `01` is charging, `10` discharging.
    pub const DIRECTION_SHIFT: u8 = 5;
    /// Set while the VBUS path is *not* supplying the system.
    pub const VBUS_PATH_OFF: u8 = 1 << 3;
    /// Charge state, bits 2:0.
    pub const CHG_STATE_MASK: u8 = 0x07;
}

/// Interrupt bits, as one 24-bit word: `INTSTS1` is bits 0-7, `INTSTS2` bits
/// 8-15, `INTSTS3` bits 16-23.
pub mod irq {
    /// SOC dropped to warning level 1.
    pub const WARN_LEVEL1: u32 = 1 << 6;
    /// SOC dropped to warning level 2.
    pub const WARN_LEVEL2: u32 = 1 << 7;
    /// Power key long press.
    pub const PKEY_LONG: u32 = 1 << 10;
    /// Power key short press.
    pub const PKEY_SHORT: u32 = 1 << 11;
    /// Battery removed.
    pub const BAT_REMOVE: u32 = 1 << 12;
    /// Battery inserted.
    pub const BAT_INSERT: u32 = 1 << 13;
    /// VBUS removed.
    pub const VBUS_REMOVE: u32 = 1 << 14;
    /// VBUS inserted.
    pub const VBUS_INSERT: u32 = 1 << 15;
    /// Charging started.
    pub const CHG_START: u32 = 1 << 19;
    /// Charging finished.
    pub const CHG_DONE: u32 = 1 << 20;

    /// What this firmware asks to be told about.
    ///
    /// Temperature and over-current faults are left masked: the TS pin has no
    /// thermistor on this board (R103 is a bare 10k), and the chip acts on the
    /// electrical faults itself whether or not anyone is listening.
    pub const ENABLED: u32 = WARN_LEVEL1
        | WARN_LEVEL2
        | PKEY_LONG
        | PKEY_SHORT
        | BAT_REMOVE
        | BAT_INSERT
        | VBUS_REMOVE
        | VBUS_INSERT
        | CHG_START
        | CHG_DONE;
}

/// The PMU, and the I2C2 master that reaches it.
pub struct Axp2101 {
    i2c: I2c<'static, Blocking, Master>,
}

impl Axp2101 {
    /// Take the bus.
    pub fn new(i2c: I2c<'static, Blocking, Master>) -> Self {
        Self { i2c }
    }

    /// Read one register.
    pub fn read(&mut self, reg: u8) -> Result<u8, Error> {
        let mut b = [0u8; 1];
        self.read_into(reg, &mut b)?;
        Ok(b[0])
    }

    /// Read consecutive registers. The chip auto-increments.
    pub fn read_into(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error> {
        self.i2c.blocking_write_read(ADDRESS, &[reg], buf)
    }

    /// Write one register.
    pub fn write(&mut self, reg: u8, val: u8) -> Result<(), Error> {
        self.i2c.blocking_write(ADDRESS, &[reg, val])
    }

    /// Write consecutive registers, at most [`pmu::XFER_MAX_DATA`] of them.
    pub fn write_from(&mut self, reg: u8, data: &[u8]) -> Result<(), Error> {
        let mut buf = [0u8; 1 + pmu::XFER_MAX_DATA];
        let n = data.len().min(pmu::XFER_MAX_DATA);
        buf[0] = reg;
        buf[1..1 + n].copy_from_slice(&data[..n]);
        self.i2c.blocking_write(ADDRESS, &buf[..1 + n])
    }

    /// Read-modify-write the bits of `mask` to `val`.
    fn update(&mut self, reg: u8, mask: u8, val: u8) -> Result<(), Error> {
        let old = self.read(reg)?;
        let new = (old & !mask) | (val & mask);

        if new == old {
            return Ok(());
        }

        self.write(reg, new)
    }

    /// True if the chip is there and identifies itself correctly.
    pub fn present(&mut self) -> bool {
        matches!(self.read(reg::IC_TYPE), Ok(id) if id == CHIP_ID)
    }

    /// Bring the PMU into the state this firmware wants.
    ///
    /// Every write is either a measurement the summary needs or a protection
    /// the board should have had from boot. Nothing here changes a rail.
    pub fn configure(&mut self) -> Result<(), Error> {
        /* The TS pin has no thermistor -- R103 is a bare 10k -- so leaving
         * temperature measurement on would let the charger refuse to charge
         * over a reading that means nothing. Park the pin as a fixed input and
         * take its channel out of the ADC scan, exactly as the stock firmware
         * does.
         */

        self.update(reg::TS_PIN_CTRL, 0x1F, 0x10)?;

        /* ADC channels: VBAT (0), VBUS (2), VSYS (3). TS (1) stays off. */

        self.update(reg::ADC_CHANNEL_CTRL, 0x0F, 0x0D)?;

        /* Detect whether a cell is actually connected, so the summary can say
         * "no battery" rather than "zero percent".
         */

        self.update(reg::BAT_DET_CTRL, 0x01, 0x01)?;

        /* VSYS floor 2.8V, as stock. Below this the PMU stops trying. The
         * field is 2600mV plus 100mV per count.
         */

        self.update(reg::VOFF_SET, 0x07, VSYS_FLOOR_CODE)?;

        /* Warning interrupt at WARN_PCT; gauge-based power-off left disabled.
         * See SHUTDOWN_PCT for why the protection is a voltage instead.
         */

        self.write(
            reg::LOW_BAT_WARN_SET,
            ((WARN_PCT - 5) << 4) | (SHUTDOWN_PCT & 0x0F),
        )?;

        /* Let the charger drive its own indicator. */

        self.set_chg_led(pmu::chg_led::BY_CHARGER)?;

        /* IRQ_OFF_ON_LEVEL_CTRL is deliberately left as it comes up.
         *
         * Its reset value is 0x16: the long-press interrupt at 1.5 seconds
         * (bits 5:4), the chip's own power-off at 6 seconds (bits 3:2), and
         * power-on at 1 second (bits 1:0). Holding the button for a second and
         * a half is what turns the board off, and pmu::service_irq() is where
         * that happens.
         *
         * The chip's 6 seconds is the part worth not touching. It cuts the
         * power with no software involved, so it still works when this
         * firmware does not -- which is exactly what a power button is for.
         * Shortening the interrupt is a preference; that backstop is what
         * makes acting on the interrupt safe in the first place.
         */

        /* Interrupts: mask everything, clear whatever is stale, then enable
         * only what irq::ENABLED names. Clearing before enabling matters -- the
         * chip has been running since the cell went in, and every event since
         * then is still latched.
         */

        self.write_from(reg::INTEN1, &[0, 0, 0])?;
        self.clear_irq()?;
        self.write_from(
            reg::INTEN1,
            &[
                irq::ENABLED as u8,
                (irq::ENABLED >> 8) as u8,
                (irq::ENABLED >> 16) as u8,
            ],
        )?;

        /* Deliberately NOT setting the VBUS input current limit.
         *
         * The reset default carries the whole board -- Pico, panel, both
         * backlight boosts and PSRAM -- with no cell fitted, measured
         * 2026-07-28, and the stock firmware never sets it either. Lowering it
         * would throttle charging; raising it would let the board pull more
         * than a 500mA port can give. A host that knows what it is plugged into
         * can set it through pmu::ctl_op::VBUS_CUR_LIMIT.
         */

        Ok(())
    }

    /// Read everything the cached summary is built from.
    ///
    /// Three transactions, not ten: the two status registers are adjacent, and
    /// the ADC results are one eight-byte auto-incrementing read.
    pub fn summary(&mut self, seq: u8) -> Result<Summary, Error> {
        let mut st = [0u8; 2];
        self.read_into(reg::STATUS1, &mut st)?;

        let mut adc = [0u8; 8];
        self.read_into(reg::ADC_RESULT, &mut adc)?;

        let batt_present = st[0] & status1::BATT_PRESENT != 0;
        let vbus_good = st[0] & status1::VBUS_GOOD != 0;
        let vbus_present = st[1] & status2::VBUS_PATH_OFF == 0 && vbus_good;
        let charging = (st[1] >> status2::DIRECTION_SHIFT) == 0x01;
        let chg_state = st[1] & status2::CHG_STATE_MASK;

        /* The gauge register reads as garbage with no cell attached, so the
         * presence bit gates it rather than being reported alongside it.
         */

        let percent = if batt_present {
            match self.read(reg::BAT_PERCENT)? {
                p if p <= 100 => p,
                _ => pmu::PERCENT_UNKNOWN,
            }
        }
        else {
            pmu::PERCENT_UNKNOWN
        };

        let mut flags = pmu::flags::ONLINE;

        if batt_present {
            flags |= pmu::flags::BATT_PRESENT;
        }
        if charging {
            flags |= pmu::flags::CHARGING;
        }
        if vbus_present {
            flags |= pmu::flags::VBUS_PRESENT;
        }
        if vbus_good {
            flags |= pmu::flags::VBUS_GOOD;
        }
        if st[0] & status1::BATFET != 0 {
            flags |= pmu::flags::BATFET;
        }
        if chg_state == pmu::chg::DONE {
            flags |= pmu::flags::CHARGE_DONE;
        }
        if percent != pmu::PERCENT_UNKNOWN && percent <= LOW_BATT_PCT {
            flags |= pmu::flags::LOW_BATT;
        }

        Ok(Summary {
            flags,
            chg_state,
            percent,
            seq,
            /* VBAT is 13 bits, VBUS and VSYS 14. All three are 1mV per count,
             * so the raw value is already millivolts.
             */
            vbat_mv: if batt_present {
                h_l(adc[0] & 0x1F, adc[1])
            }
            else {
                0
            },
            vbus_mv: if vbus_present {
                h_l(adc[4] & 0x3F, adc[5])
            }
            else {
                0
            },
            vsys_mv: h_l(adc[6] & 0x3F, adc[7]),
            fails: 0,
        })
    }

    /// Read and clear the three interrupt status registers.
    ///
    /// Read *and* clear together, because anything between the two is an event
    /// acknowledged but never reported.
    pub fn take_irq(&mut self) -> Result<u32, Error> {
        let mut s = [0u8; 3];
        self.read_into(reg::INTSTS1, &mut s)?;

        let bits =
            s[0] as u32 | ((s[1] as u32) << 8) | ((s[2] as u32) << 16);

        if bits != 0 {
            /* Write-1-to-clear, and only the bits actually seen: writing 0xFF
             * would also clear an event that arrived between the read and here.
             */

            self.write_from(reg::INTSTS1, &s)?;
        }

        Ok(bits)
    }

    /// Clear every latched interrupt.
    pub fn clear_irq(&mut self) -> Result<(), Error> {
        self.write_from(reg::INTSTS1, &[0xFF, 0xFF, 0xFF])
    }

    /// Turn the whole board off.
    ///
    /// Bit 0 of `COMMON_CONFIG` is the PMU's soft-off: every rail goes,
    /// including `MCU_3V3`, so this does not return if it works. Bit 1 of the
    /// same register is a chip reset and is emphatically not what is wanted
    /// here -- the two are one bit apart and only one of them is a power
    /// button.
    ///
    /// Nothing is synced first. A host that cares about its filesystem should
    /// be watching for `v2::irq::POWER_BUTTON`, which is raised before this
    /// is called.
    pub fn power_off(&mut self) -> Result<(), Error> {
        self.update(reg::COMMON_CONFIG, 0x01, 0x01)
    }

    /// Set the charge indicator LED, `mode` from [`pmu::chg_led`].
    ///
    /// Bit 0 enables the LED at all, bits 2:1 choose who drives it -- `00` the
    /// charger, `10` this register -- and bits 5:4 are the manual output.
    fn set_chg_led(&mut self, mode: u8) -> Result<(), Error> {
        if mode == pmu::chg_led::BY_CHARGER {
            return self.update(reg::CHGLED_SET_CTRL, 0x07, 0x01);
        }

        self.update(reg::CHGLED_SET_CTRL, 0x37, 0x05 | (mode << 4))
    }

    /// Apply a [`pmu::ctl_op`].
    ///
    /// Returns `Ok(false)` for an argument the opcode cannot take, which is a
    /// refusal rather than a bus failure and is reported as such.
    pub fn control(&mut self, op: u8, arg: u8) -> Result<bool, Error> {
        match op {
            pmu::ctl_op::NOP | pmu::ctl_op::REFRESH => Ok(true),

            pmu::ctl_op::CHG_LED => {
                if arg > pmu::chg_led::BY_CHARGER {
                    return Ok(false);
                }
                self.set_chg_led(arg)?;
                Ok(true)
            }

            /* Bit 1 of 0x18, *not* of COMMON_CONFIG: bit 1 there is a chip
             * reset, and reaching for the obvious register would have taken
             * the whole board down instead of pausing the charger.
             */
            pmu::ctl_op::CHG_ENABLE => {
                let bit = if arg != 0 { 0x02 } else { 0x00 };
                self.update(reg::CHARGE_GAUGE_WDT_CTRL, 0x02, bit)?;
                Ok(true)
            }

            pmu::ctl_op::VBUS_CUR_LIMIT => {
                if arg > pmu::vbus_limit::MA_2000 {
                    return Ok(false);
                }
                self.update(reg::INPUT_CUR_LIMIT, 0x07, arg)?;
                Ok(true)
            }

            /* 0 is "no charging"; 4..=19 are 100mA to 1000mA. Codes 1..=3 are
             * reserved and are refused rather than passed through, because a
             * reserved value in a charge-current register is not a setting the
             * datasheet describes.
             */
            pmu::ctl_op::CHG_CURRENT => {
                if matches!(arg, 1..=3) || arg > 19 {
                    return Ok(false);
                }
                self.update(reg::ICC_CHG_SET, 0x1F, arg)?;
                Ok(true)
            }

            /* 1..5 are 4.0V, 4.1V, 4.2V, 4.35V and 4.4V. Zero is reserved and
             * anything above 5 is out of range; both would be a charge target
             * the cell in this board should never see.
             */
            pmu::ctl_op::CHG_VOLTAGE => {
                if arg == 0 || arg > 5 {
                    return Ok(false);
                }
                self.update(reg::CV_CHG_VOL_SET, 0x07, arg)?;
                Ok(true)
            }

            _ => Ok(false),
        }
    }
}

/// Recombine a split ADC result. The high byte is already masked by the caller,
/// because the two channel widths differ.
const fn h_l(hi: u8, lo: u8) -> u16 {
    ((hi as u16) << 8) | lo as u16
}
