# picocalc-kbd

Rust/Embassy firmware for the STM32F103R8T6 keyboard co-processor in the
[ClockworkPi PicoCalc](https://www.clockworkpi.com/picocalc).

The PicoCalc's keyboard, both backlights and its battery are not wired to the
Pico socket. They belong to this co-processor, which also fronts an AXP2101
PMU that the application processor cannot address at all. Anything that reads
a key or a battery voltage goes through here.

This replaces the stock firmware. It speaks the stock I2C protocol at address
`0x1F`, so existing clients keep working unchanged, and adds a second protocol
at `0x1E` for hosts that want more than the original offers.

## What it adds over the stock firmware

* **Burst key reads.** One transaction returns a header and up to eight queued
  events, instead of one event per two-phase transaction with a 16 ms wait.
* **An attention line.** PC10 is asserted while events are pending, so a host
  polls only when there is something to collect. Measured key-to-host latency
  is 695 µs mean, 947 µs worst case.
* **A cached PMU summary.** Charge state, capacity, and battery, VBUS and VSYS
  voltages in one 12-byte read, plus a guarded mailbox for arbitrary AXP2101
  transfers.
* **Audio control.** The speaker amplifiers and headphone-jack detection.
* **Bootloader entry over I2C.** The co-processor can be put into its ROM
  bootloader without a serial escape from the running firmware, which is the
  path that fails when the firmware is what is broken.
* **Key injection.** A host can push a synthetic key event into the FIFO and
  exercise its whole keyboard path with nothing pressed.

## Documentation

* [`docs/i2c-protocol.md`](docs/i2c-protocol.md) — the register map, the
  transaction format, and the two injection registers
* [`docs/keymap.md`](docs/keymap.md) — the matrix, the buttons, and what the
  Shift and Alt layers do

## Layout

| | |
|---|---|
| `crates/picocalc-proto` | the wire protocol, dependency-free, host-testable |
| `crates/picocalc-fw`    | the firmware itself, Embassy on `thumbv7m-none-eabi` |

`picocalc-proto` is compiled both into the firmware and into host unit tests,
so it carries no HAL, no allocator and no target assumption. That is what
makes the protocol testable without hardware.

## Building

```sh
cargo test     # host tests for the protocol crate
cargo fw       # release firmware for thumbv7m-none-eabi
cargo fw-dev   # same, but keeps SWD on PA13/PA14 (costs the speakers)
```

`cargo test` acts on the protocol crate only: the firmware crate is excluded
from `default-members` because it cannot compile for the host.

## Flashing

The co-processor is flashed over USART1. With a running firmware that
implements the bootloader opcode, no DIP-switch change or physical escape is
needed:

```sh
arm-none-eabi-objcopy -O binary \
    target/thumbv7m-none-eabi/release/picocalc-fw out/picocalc-fw.bin
```

then drive the reset-into-bootloader, write and verify, and `Go`. The first
`stm32flash` attempt after the trigger fails with `Failed to init device`,
because the tail of the trigger's reply is still in the port buffer and is
read as the handshake response; retry once.

`out/` holds the current image and rollback points.

## Provenance

This is an independent implementation. No source file from the projects below
is present in this repository.

What it inherits is the **design of the I2C register protocol**: register
numbers, configuration and interrupt bits, the key-event FIFO, and the key
codes. That protocol originates in
**[bbq10kbd_i2c_sw](https://github.com/solderparty/bbq10kbd_i2c_sw)** by
**arturo182**, firmware for the Solder Party BB Q10 BlackBerry keyboard,
which is **MIT licensed, Copyright (c) 2020 arturo182**.

It reached the PicoCalc through
[ClockworkPi's keyboard firmware](https://github.com/clockworkpi/PicoCalc),
which ported it from SAMD/ASF to Arduino on the STM32F103 and extended the
register map. That repository carries no licence and no copyright notice.

See [NOTICE](NOTICE) for the full attribution.

## Licence

MIT. See [LICENSE](LICENSE).
