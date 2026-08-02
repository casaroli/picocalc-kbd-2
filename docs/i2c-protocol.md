# I2C protocol

The co-processor serves two addresses.

| Address | Protocol |
|---|---|
| `0x1F` | the stock ClockworkPi register protocol, unchanged |
| `0x1E` | this firmware's protocol, described below |

**Detection is a probe of `0x1E`.** A NACK means stock firmware; anything
else means this one. Nothing else needs to be configured.

## Bus

| | |
|---|---|
| Master | the Pico, I2C1 (GP6 SDA, GP7 SCL) |
| Slave | STM32F103R8T6, PB9 SDA / PB8 SCL |
| Pull-ups | 4.7k to the Pico's own 3V3 rail |
| Attention line | GP9 <- STM32 PC10, asserted while events are pending |
| Host wake | GP8 -> STM32 PC11 |

## Transactions

Unlike the legacy protocol there is no mandatory inter-phase delay and
repeated START is supported, so a poll is a single transaction:

```
START | 0x1E+W | reg | START | 0x1E+R | data... | STOP
```

A write sets bit 7 of the register byte:

```
START | 0x1E+W | reg|0x80 | data... | STOP
```

A read of a register that does not exist, or of one that is write-only or
not implemented, is **NACKed** rather than answered with zeros. A host can
therefore probe for a capability and get an honest answer.

Reading with no register selected returns the hot block, which is the same
as reading `0x08`.

## Registers

| Reg | Name | Description |
|---|---|---|
| `0x00` | WhoAmI | Identity, 4 bytes. See `WHO_AM_I`. |
| `0x01` | FwVersion | Firmware version, 6 bytes. |
| `0x02` | Caps | Capability bitmap, 4 bytes LE. See `caps`. |
| `0x03` | Status | Hot-block header only, non-destructive. 4 bytes. |
| `0x04` | IrqFlags | Pending interrupt flags, 2 bytes. Write-1-to-clear. See `irq`. |
| `0x05` | IrqMask | Which flags drive the attention line, 2 bytes. |
| `0x06` | Config | Behaviour flags, 2 bytes. See `cfg`. |
| `0x07` | ScanCfg | `debounce_ms, period_ms, hold_ms, repeat_ms`. |
| `0x08` | KeyEvents | Explicit alias of the hot read, `HOT_BLOCK_LEN` bytes. |
| `0x09` | KeyState | Debounced matrix + buttons + mods, 12 bytes. No FIFO interaction. |
| `0x0A` | ModLock | Modifier and lock state, 2 bytes. Writable to force locks. |
| `0x0B` | FifoCtl | FIFO control, 1 byte: `0x01` flush, `0x02` clear overflow. |
| `0x0C` | KeyInject | Push a synthetic key event into the FIFO, 2 bytes: `state, code`. Write-only. See `caps::KEY_INJECT`.  The event is indistinguishable from a real one once it is in the ring, which is the point: it lets a host exercise its keyboard path with no finger on the keyboard. |
| `0x0D` | KeyForce | Hold keys down from the host: up to four (`FORCE_LEN`) key indices, each `0xFF` (`FORCE_NONE`) for an empty slot, applied to every scan.  Write-only. See `caps::KEY_FORCE`.  Unlike `Reg::KeyInject`, which appends a finished event to the queue, this injects at the matrix and the event is produced by the scanner exactly as a real press would be.  It is therefore the only way to exercise the modifier layer -- Alt+B, the backlight steps -- from a host. |
| `0x0E` | Latency | Key-to-host latency statistics, `latency::LEN` bytes. See `latency`. Any write resets them. |
| `0x0F` | Diag | Diagnostic counters, `DIAG_LEN` bytes. See `diag`. |
| `0x10` | BlLcd | LCD backlight, linear 0-255. **0 is truly off**, unlike legacy. |
| `0x11` | BlKey | Keyboard backlight, linear 0-255. |
| `0x12` | Led | Indicator LED mode. |
| `0x13` | Audio | Audio amp enable / headphone status. |
| `0x20` | PmuSummary | Cached PMU summary, 12 bytes. |
| `0x21` | PmuCtl | PMU control opcode + argument. |
| `0x22` | PmuXfer | Submit an asynchronous AXP2101 transfer. |
| `0x23` | PmuXferResult | Collect the result of a `Reg::PmuXfer`. |
| `0x30` | PowerCtl | Power control opcode. See `power_op`. |
| `0x31` | PowerState | Power state, 6 bytes. |
| `0x32` | Scratch | 64 bytes of STM32 SRAM that survive a `PICO_EN` rail cut. |
| `0x33` | Rtc | LSE-backed epoch. The only clock that survives the rail cut. |
| `0x40` | PanicInfo | Backup-register panic info, 8 bytes. Survives an MCU reset. |
| `0x41` | LogRead | Drain the firmware log ring. |
| `0x7E` | ProtoCtl | `0x01` disable the legacy address, `0x02` re-enable. |
| `0x7F` | Unlock | Magic unlock arming privileged PMU writes for one second. |

## The hot block

`0x08`, or a bare read, returns a 4-byte header followed by up to eight
2-byte key events:

```
byte 0   status: FIFO count in bits 0-4, caps lock bit 5, num lock bit 6
byte 1   number of events that follow
byte 2   pending IRQ flags, low byte
byte 3   pending IRQ flags, high byte
then     [state, keycode] x N
```

Reading it **consumes** the events it returns. `0x03` returns the same
header and consumes nothing.

Key event states are `1` pressed, `2` held, `3` released. `0` is the legacy
"queue empty" sentinel and is never enqueued.

## Testing without a keyboard

Two registers exist so a host can exercise its own keyboard path with
nothing pressed. They inject at different ends and are not
interchangeable:

| Reg | Injects at | Reaches |
|---|---|---|
| `0x0C` KeyInject | the output queue | the host's driver, bridge, terminal |
| `0x0D` KeyForce | the matrix, before debounce | all of the above **and** the firmware's own modifier layer |

`KeyInject` takes `state, code` and appends a finished event. It cannot
produce Alt+B or a backlight step, because those are decided by the state
machine it bypasses.

`KeyForce` takes up to four key indices, `0xFF` for an empty slot, and holds
them down until the next write. A short write is padded with `0xFF`, so one
byte holds a key and two hold a modifier plus a key. Key indices are
`row * 8 + col` for the matrix and `56 + n` for the buttons; see
`keymap.md`.

### Driving it

The two-slot form fits a 16-bit write, which is what most host I2C tools
offer. The value is little-endian, so the low byte is the first slot:

```sh
# Alt is 56 (0x38), B is 52 (0x34), so Alt+B is 0x34 << 8 | 0x38
i2c set -b 1 -a 0x1e -r 0x8d -w 16 0x3438     # both held
i2c set -b 1 -a 0x1e -r 0x8d -w 16 0xffff     # both released
```

`0x8D` is `0x0D | WRITE_MASK`. Note that `0x0000` is **not** a release: it
holds key index 0 twice. Releasing is `0xFFFF`.

The backlight registers make the result observable without a display:
`0x10` and `0x11` move in steps of 16 and 32 as Alt+`.`, Alt+`,` and
Alt+space are injected.

### Two things that will catch you out

**A held key repeats.** The scanner applies auto-repeat to a forced key
exactly as it would to a real one, so holding a printable key for longer
than the repeat threshold produces a stream of characters, not one. The
combinations the modifier layer consumes -- Alt+`,`, Alt+`.`, Alt+space,
Alt+`B` -- produce no character, so they are unaffected.

**The action fires on release, not on press.** Whatever latency the host
has in issuing the second write is latency before the effect, not before
the key is seen.

