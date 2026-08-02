//! PicoCalc keyboard co-processor firmware.
//!
//! Replaces the stock ClockworkPi BIOS on the STM32F103R8T6. This milestone
//! serves the legacy `0x1F` register protocol bug-compatibly, so PicoMite,
//! MicroPython, FUZIX and picocalc-nx keep working unmodified; the new
//! event-driven protocol at `0x1E` comes next.
//!
//! Size budget is 64KB of flash. The spike that gated this project measured
//! the Embassy baseline at 10.7KB, leaving ample room, but `core::fmt` must
//! stay out: pulling it in costs 10-20KB. That means no `unwrap()` on
//! `Result`, no `panic!` with a message, and a panic handler that ignores
//! `PanicInfo` entirely.

#![no_std]
#![no_main]

mod axp2101;
mod bootloader;
mod i2c1;
mod irq_line;
mod pmu;
mod ring;
mod scan;
mod shared;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{
    AfioRemap, AfioRemapBool, AfioRemapNotApplicable, Flex, Input, Level, Output,
    OutputType, Pull, Speed,
};
use embassy_stm32::i2c::{
    Address, AddrMask, Config as I2cConfig, I2c, OwnAddresses, SlaveAddrConfig, OA2,
};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{Config as UartConfig, Uart};
use embassy_stm32::{bind_interrupts, dma, exti, peripherals, usart};

use picocalc_proto::legacy;
use picocalc_proto::v2;

use scan::Scanner;

/* I2C1_EV and I2C1_ER are deliberately absent: `i2c1` defines them itself.
 * Binding them here would install Embassy's handlers and collide at link time
 * with the hand-rolled ones.
 */

bind_interrupts!(struct Irqs {
    DMA1_CHANNEL4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_CHANNEL5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    EXTI9_5 => exti::InterruptHandler<embassy_stm32::interrupt::typelevel::EXTI9_5>;
    USART1 => usart::InterruptHandler<peripherals::USART1>;
});

/// Production panic handler.
///
/// Ignores `PanicInfo` deliberately: formatting it would drag in `core::fmt`,
/// which is a third of the flash budget. A later milestone stashes a reason
/// code in the backup registers so the host can read it back over I2C after
/// the reset.
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi();
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    /* Before anything else: if the last boot asked for the ROM bootloader,
     * hand over now, while the chip is still effectively in reset state.
     */

    unsafe { bootloader::check() };

    /* Then undo whatever the ROM bootloader left behind.  With BOOT0 tied
     * high the bootloader runs on every reset and the application can only be
     * started with its Go command, which jumps here with the bootloader's
     * clocks and peripherals still live.  A no-op after a real reset.
     */

    unsafe { bootloader::deinit_rom_state() };

    let mut cfg = embassy_stm32::Config::default();
    {
        use embassy_stm32::rcc::*;

        /* 8MHz HSE (X201) -> PLL x9 -> 72MHz.  APB1 lands at 36MHz, which is
         * what the I2C peripheral must be told its clock is.
         */

        cfg.rcc.hse = Some(Hse {
            freq: Hertz(8_000_000),
            mode: HseMode::Oscillator,
        });
        cfg.rcc.pll = Some(Pll {
            src: PllSource::HSE,
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL9,
        });
        cfg.rcc.sys = Sysclk::PLL1_P;
        cfg.rcc.ahb_pre = AHBPrescaler::DIV1;
        cfg.rcc.apb1_pre = APBPrescaler::DIV2;
        cfg.rcc.apb2_pre = APBPrescaler::DIV1;

        /* Deliberately NOT enabling the LSE here.
         *
         * embassy's backup-domain init spins on LSERDY with no timeout, so a
         * 32.768kHz crystal that is slow to start, or not oscillating, hangs
         * the firmware inside embassy_stm32::init() -- before the LED, the
         * backlight or I2C come up, leaving a board with no sign of life and
         * nothing to debug with.
         *
         * X202 is fitted and the sleep milestone will want it for an RTC
         * alarm to wake from STOP, but nothing needs it yet, so it stays off
         * until there is a reason to take that risk.
         */
    }

    /* PA13 is PICO_EN and PA14 is PA_EN, which are also SWDIO and SWCLK.
     * Taking them costs SWD; the `dev-swd` feature gives it back at the price
     * of the speaker amplifiers, since SWCLK's pull-down holds PA_EN low.
     */

    #[cfg(feature = "dev-swd")]
    {
        cfg.swj = embassy_stm32::gpio::SwjCfg::SwdOnly;
    }
    #[cfg(not(feature = "dev-swd"))]
    {
        cfg.swj = embassy_stm32::gpio::SwjCfg::Disabled;
    }

    let p = embassy_stm32::init(cfg);

    /* Claim PICO_EN immediately.
     *
     * At reset PA13 is SWDIO with an internal pull-up, so PICO_EN reads high
     * and the Pico is already running by the time we get here.  The stock
     * firmware drives it low as the first statement of setup() and only
     * raises it again ~500ms later, which hard-resets a Pico that was running
     * perfectly well.  Do not do that: drive it high and leave it there.
     */

    /* The pins below are leaked deliberately.
     *
     * `main` returns as soon as it has spawned the tasks, and embassy's
     * `Drop for Flex` calls `set_as_disconnected()` -- no drive, no pull. For
     * PICO_EN that means the U102 load switch gates off and **the Pico loses
     * power a few microseconds after boot**. It hid for a whole milestone
     * because the Pico usually has its own USB propping it up; with that
     * unplugged it presents as a Pico that will not answer SWD, while the
     * STM32 sits there answering its console perfectly.
     *
     * Forgetting them is the whole fix: the pin configuration stays exactly as
     * set, for the life of the program, which is what "this pin is an output
     * that must never change" actually means here.
     */

    #[cfg(not(feature = "dev-swd"))]
    {
        let pico_en = Output::new(p.PA13, Level::High, Speed::Low);
        core::mem::forget(pico_en);

    }

    /* Indicator LED, active low.  Owned by the scan task, which flashes the
     * charge level on it for Alt+B; it was leaked here until that had an
     * owner to belong to.
     */

    let indicator = Output::new(p.PC13, Level::Low, Speed::Low);

    /* Audio: the amplifier enable and the headphone detect.
     *
     * PA_EN starts low, and stays low until a host asks for otherwise.
     * Enabling an amplifier makes a noise -- the rail steps and the coil moves
     * -- and doing that on every boot is not firmware's decision to take on
     * behalf of someone who may be in a quiet room.
     *
     * HP_DET needs no internal pull: R507 is a 100k pull-up to ALDO4 and the
     * jack's detect contact pulls it down, so low means inserted.
     */

    #[cfg(not(feature = "dev-swd"))]
    let audio = scan::Audio::new(
        Some(Output::new(p.PA14, Level::Low, Speed::Low)),
        Some(Input::new(p.PC12, Pull::None)),
    );

    /* PA14 is SWCLK here and belongs to the debugger, whose pull-down holds
     * the amplifiers off regardless.  Sensing a jack we could not act on would
     * be worse than reporting nothing, so neither pin is taken.
     */

    #[cfg(feature = "dev-swd")]
    let audio = scan::Audio::new(None, None);

    // --- I2C1: the link to the Pico ------------------------------------
    //
    // PB8/PB9 need AFIO I2C1_REMAP, which the pin traits express as
    // AfioRemapBool<true>.  Both own-address registers are populated: OA1
    // serves the legacy protocol and OA2 the new one, so a host can detect
    // which firmware it is talking to by probing 0x1E.
    //
    // Embassy's driver is used only to configure the peripheral -- pins,
    // remap, clock, CR2.FREQ, OAR1/OAR2 -- and is then leaked, because the
    // hand-rolled ISR in `i2c1` owns it from that point on.  It is built
    // blocking so that no interrupt binding is required; the ones that matter
    // are installed by `i2c1::init()`.
    //
    // Leaking rather than storing it is deliberate: dropping the driver would
    // run the RCC guard and switch the peripheral's clock off underneath the
    // ISR, and there is nothing to be gained from being able to.

    let i2c1 = I2c::new_blocking::<_, AfioRemapBool<true>>(
        p.I2C1,
        p.PB8,
        p.PB9,
        I2cConfig::default(),
    );

    let slave = i2c1.into_slave_multimaster(SlaveAddrConfig {
        addr: OwnAddresses::Both {
            oa1: Address::SevenBit(legacy::ADDRESS),
            oa2: OA2 {
                addr: v2::ADDRESS,
                mask: AddrMask::NOMASK, /* ignored on the v1 IP */
            },
        },
        general_call: false,
    });

    core::mem::forget(slave);

    shared::CAPS.store(shared::caps_bits(), core::sync::atomic::Ordering::Relaxed);

    /* Start the cycle counter before anything can want to read it. */

    shared::latency::init();

    irq_line::init();
    i2c1::init();

    // --- I2C2: the AXP2101 PMU -----------------------------------------
    //
    // Blocking on purpose.  On the F1, DMA1 channels 4 and 5 are shared
    // between I2C2 and USART1, and USART1 is the debug console.
    //
    // The timeout is cut from the driver's one-second default to 10ms.  A
    // blocking transfer stalls the executor, and therefore the key scan, for
    // as long as it takes; a second of that on a bus with a stuck SDA would
    // look exactly like a firmware hang.  10ms is two orders of magnitude
    // longer than any transaction here needs.

    let mut pmu_cfg = I2cConfig::default();
    pmu_cfg.timeout = embassy_time::Duration::from_millis(10);

    let pmu_i2c: I2c<'_, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master> =
        I2c::new_blocking::<_, AfioRemapNotApplicable>(
            p.I2C2,
            p.PB10,
            p.PB11,
            pmu_cfg,
        );

    /* PC9 is the AXP2101's IRQ pin: open-drain, active low, and with no
     * pull-up on the board, so it needs the STM32's internal one -- the same
     * arrangement as PC10 into the Pico, and the same trap if it is skipped.
     *
     * EXTI lines are shared by pin number across ports, so taking EXTI9 here
     * is what stops PA9 or PB9 ever having one.  Nothing else wants it: PA9 is
     * the console's TX and PB9 is I2C1's SDA.
     */

    let pmu_irq = ExtiInput::new(p.PC9, p.EXTI9, Pull::Up, Irqs);

    // --- Backlights ----------------------------------------------------

    let lcd_pin = PwmPin::new(p.PA8, OutputType::PushPull);
    let mut lcd_pwm = SimplePwm::new::<AfioRemap<0>>(
        p.TIM1,
        Some(lcd_pin),
        None,
        None,
        None,
        Hertz(10_000),
        Default::default(),
    );
    lcd_pwm.ch1().enable();

    /* PC8 is TIM3_CH3 only under the TIM3 *full* remap, which moves the
     * channels to PC6..PC9.
     */

    let kbd_pin = PwmPin::new(p.PC8, OutputType::PushPull);
    let mut kbd_pwm = SimplePwm::new::<AfioRemap<3>>(
        p.TIM3,
        None,
        None,
        Some(kbd_pin),
        None,
        Hertz(10_000),
        Default::default(),
    );
    kbd_pwm.ch3().enable();

    // --- Key scan pins -------------------------------------------------
    //
    // Rows and buttons are inputs with pull-ups; a press pulls them low.
    // Columns start as inputs and are driven low one at a time, so two keys
    // in different columns can never short two driven outputs together.

    let rows = [
        Input::new(p.PA0, Pull::Up),
        Input::new(p.PA1, Pull::Up),
        Input::new(p.PA2, Pull::Up),
        Input::new(p.PA3, Pull::Up),
        Input::new(p.PA4, Pull::Up),
        Input::new(p.PA5, Pull::Up),
        Input::new(p.PA6, Pull::Up),
    ];

    let cols = [
        Flex::new(p.PC0),
        Flex::new(p.PC1),
        Flex::new(p.PC2),
        Flex::new(p.PC3),
        Flex::new(p.PC4),
        Flex::new(p.PC5),
        Flex::new(p.PC6),
        Flex::new(p.PC7),
    ];

    let btns = [
        Input::new(p.PB0, Pull::Up),
        Input::new(p.PB1, Pull::Up),
        Input::new(p.PB2, Pull::Up),
        Input::new(p.PB3, Pull::Up),
        Input::new(p.PB4, Pull::Up),
        Input::new(p.PB5, Pull::Up),
        Input::new(p.PB6, Pull::Up),
        Input::new(p.PB7, Pull::Up),
        Input::new(p.PB12, Pull::Up),
        Input::new(p.PB13, Pull::Up),
        Input::new(p.PB14, Pull::Up),
        Input::new(p.PB15, Pull::Up),
    ];

    let scanner = Scanner::new(rows, cols, btns);

    // --- USART1 debug console ------------------------------------------
    //
    // Only reaches the CH340 when DIP 1 is ON, which also asserts BOOT0, so
    // in practice this is for an adapter on J702.

    let uart = Uart::new::<_, _, _, AfioRemapBool<false>>(
        p.USART1,
        p.PA10,
        p.PA9,
        p.DMA1_CH4, /* USART1_TX */
        p.DMA1_CH5, /* USART1_RX */
        Irqs,
        UartConfig::default(),
    );

    // --- Go ------------------------------------------------------------

    if let Ok(t) = scan::scan_task(scanner, lcd_pwm, kbd_pwm, audio, indicator) {
        spawner.spawn(t);
    }

    if let Ok(t) = i2c1_watchdog_task() {
        spawner.spawn(t);
    }

    if let Ok(t) = pmu::pmu_task(pmu_i2c, pmu_irq) {
        spawner.spawn(t);
    }

    if let Ok(uart) = uart {
        if let Ok(t) = console_task(uart) {
            spawner.spawn(t);
        }
    }
}

/// Watch for a wedged I2C bus and unwedge it.
///
/// A master that dies mid-byte leaves SDA held low by whichever device was
/// driving the current bit, and nothing on the bus can recover from that on
/// its own -- the holder is waiting for SCL edges that will never come. The
/// symptom on our side is BUSY stuck set.
///
/// BUSY alone is not enough to act on: a 20-byte hot block at 10kHz holds the
/// bus for around 18ms quite legitimately. So the test is BUSY *and* no byte
/// having moved across several polls, which at any supported bus speed is
/// orders of magnitude longer than a byte takes.
#[embassy_executor::task]
async fn i2c1_watchdog_task() -> ! {
    /* 3 x 5ms of no movement, plus the recovery itself, comfortably inside
     * the 50ms the gate asks for.
     */

    /* 40 x 5ms: a transaction must be open and not one byte may move for a
     * fifth of a second.
     *
     * Deliberately far longer than the 50ms the gate asks for, and the trade
     * is worth making. Recovery is a SWRST: it resets the whole peripheral and
     * destroys whatever transaction is in flight, so a false positive corrupts
     * traffic that was working, while a slow true positive merely delays a bus
     * that is already dead and staying dead.
     *
     * That is not caution, it is measurement. Instrumentation counted the
     * earlier thresholds firing 9 times and then 1945 times across single
     * soaks, and every bad reply in both runs was one of those recoveries
     * landing on a live transaction. A fifth of a second is still thousands of
     * byte times at any supported speed, so nothing legitimate reaches it.
     */

    const POLL_MS: u64 = 5;
    const STRIKES: u8 = 40;

    let mut last = 0u32;
    let mut strikes = 0u8;

    loop {
        embassy_time::Timer::after(embassy_time::Duration::from_millis(POLL_MS)).await;

        let now = i2c1::PROGRESS.load(core::sync::atomic::Ordering::Relaxed);

        if i2c1::bus_busy() && now == last {
            strikes += 1;

            if strikes >= STRIKES {
                i2c1::recover();
                strikes = 0;
            }
        }
        else {
            strikes = 0;
        }

        last = now;
    }
}

/// The USART1 console.
///
/// Announces itself so that a bare serial adapter on J702 is enough to tell
/// whether this firmware is running -- there is otherwise no visible sign,
/// since the backlight is only as bright as the PWM we set and the keyboard
/// gives nothing away.
///
/// It then watches for the bootloader trigger. That is what lets DIP 1 stay
/// off permanently: send the word and the MCU resets into the ROM bootloader
/// on the very same wire, ready for stm32flash.
#[embassy_executor::task]
async fn console_task(mut uart: Uart<'static, embassy_stm32::mode::Async>) -> ! {
    const BANNER: &[u8] =
        b"\r\npicocalc-kbd: up. legacy 0x1F ready. send BOOTLOADER to flash.\r\n";

    let _ = uart.blocking_write(BANNER);

    let mut matcher = bootloader::TriggerMatcher::new();
    let mut byte = [0u8; 1];

    loop {
        if uart.read(&mut byte).await.is_err() {
            continue;
        }

        if matcher.feed(byte[0]) {
            let _ = uart.blocking_write(b"\r\nentering bootloader\r\n");
            let _ = uart.blocking_flush();
            bootloader::request();
        }
    }
}
