//! Entering the STM32 ROM bootloader without touching DIP 1.
//!
//! `BOOT0` is only sampled at reset, and on this board it is wired to DIP 1,
//! which is on the back of the mainboard and awkward to reach on an assembled
//! machine. Worse, DIP 1 ON *also* re-routes the CH340 away from the Pico, so
//! the switch cannot simply be left on.
//!
//! The ROM bootloader itself does not check `BOOT0` -- that pin only decides
//! what the reset vector aliases to. So jumping to system memory directly puts
//! us in the bootloader with `BOOT0` still low.
//!
//! The jump is done the robust way, in two stages. Rather than tearing down a
//! running system and hoping the bootloader copes, a magic value is written to
//! a RAM location that survives reset and the MCU is reset normally. Very
//! early on the next boot, before clocks or peripherals are touched, the flag
//! is seen and the jump happens from what is effectively reset state -- which
//! is exactly the environment the bootloader expects. Trying to jump from a
//! running system with the PLL up and DMA in flight is how this goes wrong.
//!
//! With the J702 adapter on PA9/PA10 this makes `USART1` both the console and
//! the flashing port, reachable with DIP 1 off:
//!
//! ```text
//! (send the magic string on USART1)
//! stm32flash -w firmware.bin -v -S 0x08000000 /dev/cu.usbmodem*
//! ```

use core::mem::MaybeUninit;
use core::ptr::addr_of_mut;

/// Start of system memory on STM32F1, where the ROM bootloader lives.
const SYSTEM_MEMORY: u32 = 0x1fff_f000;

/// Written to [`BOOT_FLAG`] to request the bootloader on the next boot.
const MAGIC: u32 = 0xb007_10ad;

/// The string that triggers it, matched anywhere in the `USART1` stream.
pub const TRIGGER: &[u8] = b"BOOTLOADER";

/// Survives reset because `.uninit` is neither zeroed nor initialised by the
/// runtime startup code.
#[link_section = ".uninit.PICOCALC_BOOT_FLAG"]
static mut BOOT_FLAG: MaybeUninit<u32> = MaybeUninit::uninit();

/// Request the ROM bootloader and reset immediately.
///
/// Never returns.
pub fn request() -> ! {
    unsafe {
        addr_of_mut!(BOOT_FLAG).write_volatile(MaybeUninit::new(MAGIC));
    }

    cortex_m::peripheral::SCB::sys_reset()
}

/// If the bootloader was requested before the last reset, enter it now.
///
/// Must be called as early as possible, before clocks or peripherals are
/// configured. Returns normally if no request is pending.
///
/// # Safety
///
/// Only call once, at the very top of `main`, before `embassy_stm32::init`.
pub unsafe fn check() {
    let flag = addr_of_mut!(BOOT_FLAG).read_volatile();

    if flag.assume_init() != MAGIC {
        /* Not a request.  Clear it so that a random power-on pattern cannot
         * masquerade as one later.
         */

        addr_of_mut!(BOOT_FLAG).write_volatile(MaybeUninit::new(0));
        return;
    }

    /* Consume the request before jumping, so a bootloader that is later
     * exited, or a flash that fails halfway, does not leave us stuck in a
     * loop that can only be broken with the DIP switch.
     */

    addr_of_mut!(BOOT_FLAG).write_volatile(MaybeUninit::new(0));

    jump()
}

/// Hand control to the ROM bootloader. Never returns.
unsafe fn jump() -> ! {
    let sp = (SYSTEM_MEMORY as *const u32).read_volatile();
    let entry = ((SYSTEM_MEMORY + 4) as *const u32).read_volatile();

    cortex_m::interrupt::disable();

    /* Park the systick and make sure nothing is pending.  Coming from a fresh
     * reset there should be nothing to clear, but this costs a handful of
     * instructions and removes a whole class of "it worked from reset but not
     * after a warm boot" failures.
     */

    let p = cortex_m::Peripherals::steal();
    p.SYST.csr.write(0);
    p.SYST.rvr.write(0);
    p.SYST.cvr.write(0);

    for i in 0..8 {
        p.NVIC.icer[i].write(0xffff_ffff);
        p.NVIC.icpr[i].write(0xffff_ffff);
    }

    /* The bootloader uses interrupts, and expects to start with its own stack
     * pointer from its vector table.
     */

    cortex_m::interrupt::enable();

    /* asm::bootstrap sets MSP and jumps in one go.  Writing MSP from Rust and
     * then calling through a function pointer is undefined behaviour: the
     * compiler is entitled to have already used the old stack.
     */

    cortex_m::asm::bootstrap(sp as *const u32, entry as *const u32)
}

/// Undo whatever the ROM bootloader left configured.
///
/// # Why this exists
///
/// With `BOOT0` tied high the ROM bootloader runs on **every** reset, so the
/// only way to start the application is the bootloader's own Go command
/// (`stm32flash -g`). That jumps straight to the reset vector with the
/// bootloader's clocks, peripherals and interrupts still live -- a state
/// `embassy_stm32::init()` does not expect and previously faulted on, leaving
/// a board that looked bricked.
///
/// The fix is to put the machine back the way a real reset would have left it
/// before Embassy looks at it. Called unconditionally: after a genuine reset
/// every write below is a no-op onto a register already holding its reset
/// value, so there is no need to detect how we got here -- and no way to get
/// that detection wrong.
///
/// # Safety
///
/// Only call at the very top of `main`, before `embassy_stm32::init`. Every
/// peripheral is reset, so nothing may be configured or in flight.
pub unsafe fn deinit_rom_state() {
    use embassy_stm32::pac;
    use embassy_stm32::pac::rcc::vals::Sw;

    cortex_m::interrupt::disable();

    let rcc = pac::RCC;

    /* HSI first, and selected, so the PLL and HSE can be stopped from under
     * whatever the bootloader was running on.
     */

    rcc.cr().modify(|w| w.set_hsion(true));
    while !rcc.cr().read().hsirdy() {}

    rcc.cfgr().write(|w| w.set_sw(Sw::HSI));
    while rcc.cfgr().read().sws() != Sw::HSI {}

    rcc.cr().modify(|w| {
        w.set_pllon(false);
        w.set_csson(false);
        w.set_hseon(false);
    });
    rcc.cr().modify(|w| w.set_hsebyp(false));

    /* No clock interrupts pending, and none enabled. */

    rcc.cir().write_value(pac::rcc::regs::Cir(0));

    /* Pulse every peripheral through reset. The bootloader leaves at least
     * USART1 configured; resetting the lot is both cheaper and more reliable
     * than enumerating what any given ROM revision happens to touch.
     */

    rcc.apb1rstr().write_value(pac::rcc::regs::Apb1rstr(!0));
    rcc.apb1rstr().write_value(pac::rcc::regs::Apb1rstr(0));
    rcc.apb2rstr().write_value(pac::rcc::regs::Apb2rstr(!0));
    rcc.apb2rstr().write_value(pac::rcc::regs::Apb2rstr(0));

    rcc.apb1enr().write_value(pac::rcc::regs::Apb1enr(0));
    rcc.apb2enr().write_value(pac::rcc::regs::Apb2enr(0));

    /* AHBENR's reset value is not zero: FLITF and SRAM are on, and turning
     * off the flash interface we are executing from would be terminal.
     */

    rcc.ahbenr().write_value(pac::rcc::regs::Ahbenr(0x14));

    let p = cortex_m::Peripherals::steal();

    p.SYST.csr.write(0);
    p.SYST.rvr.write(0);
    p.SYST.cvr.write(0);

    for i in 0..8 {
        p.NVIC.icer[i].write(0xffff_ffff);
        p.NVIC.icpr[i].write(0xffff_ffff);
    }

    /* Entered by a jump rather than a reset, so VTOR still points wherever the
     * bootloader left it. Everything from here -- Embassy's interrupts, the
     * I2C1 handlers -- depends on it pointing at our own table.
     */

    p.SCB.vtor.write(0x0800_0000);

    cortex_m::interrupt::enable();
}

/// Matches [`TRIGGER`] in a byte stream, one byte at a time.
pub struct TriggerMatcher {
    at: usize,
}

impl Default for TriggerMatcher {
    fn default() -> Self {
        Self::new()
    }
}

impl TriggerMatcher {
    /// A matcher at the start of the pattern.
    pub const fn new() -> Self {
        Self { at: 0 }
    }

    /// Feed one byte. Returns true when the whole trigger has been seen.
    pub fn feed(&mut self, byte: u8) -> bool {
        if byte == TRIGGER[self.at] {
            self.at += 1;
            if self.at == TRIGGER.len() {
                self.at = 0;
                return true;
            }
        }
        else {
            /* Restart, but allow this byte to begin a fresh match so that
             * "BBOOTLOADER" still triggers.
             */

            self.at = usize::from(byte == TRIGGER[0]);
        }

        false
    }
}
