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

mod bootloader;
mod fifo;
mod i2c_legacy;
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
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{Config as UartConfig, Uart};
use embassy_stm32::{bind_interrupts, dma, exti, i2c, peripherals, usart};

use picocalc_proto::legacy;
use picocalc_proto::v2;

use scan::Scanner;

bind_interrupts!(struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    DMA1_CHANNEL4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_CHANNEL5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    DMA1_CHANNEL6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
    DMA1_CHANNEL7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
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

    #[cfg(not(feature = "dev-swd"))]
    let _pico_en = Output::new(p.PA13, Level::High, Speed::Low);

    /* PA_EN enables the speaker amplifiers.  Held low until the headphone
     * detect and PMU work lands, so nothing pops on boot.
     */

    #[cfg(not(feature = "dev-swd"))]
    let _pa_en = Output::new(p.PA14, Level::Low, Speed::Low);

    /* Indicator LED, active low. */

    let _led = Output::new(p.PC13, Level::Low, Speed::Low);

    // --- I2C1: the link to the Pico ------------------------------------
    //
    // PB8/PB9 need AFIO I2C1_REMAP, which the pin traits express as
    // AfioRemapBool<true>.  Both own-address registers are populated: OA1
    // serves the legacy protocol and OA2 the new one, so a host can detect
    // which firmware it is talking to by probing 0x1E.

    let i2c1 = I2c::new::<_, _, _, AfioRemapBool<true>>(
        p.I2C1,
        p.PB8,
        p.PB9,
        p.DMA1_CH6,
        p.DMA1_CH7,
        Irqs,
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

    // --- I2C2: the AXP2101 PMU -----------------------------------------
    //
    // Blocking on purpose.  On the F1, DMA1 channels 4 and 5 are shared
    // between I2C2 and USART1, and USART1 is the debug console.

    let _pmu: I2c<'_, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master> =
        I2c::new_blocking::<_, AfioRemapNotApplicable>(
            p.I2C2,
            p.PB10,
            p.PB11,
            I2cConfig::default(),
        );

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

    if let Ok(t) = scan::scan_task(scanner, lcd_pwm, kbd_pwm) {
        spawner.spawn(t);
    }

    if let Ok(t) = i2c_legacy::i2c_task(slave) {
        spawner.spawn(t);
    }

    if let Ok(uart) = uart {
        if let Ok(t) = console_task(uart) {
            spawner.spawn(t);
        }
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
