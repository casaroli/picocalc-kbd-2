# Keymap

Key indices are `row * 8 + col` for the matrix and `56 + n` for the
buttons. They are what `KeyForce` (`0x0D`) takes; see `i2c-protocol.md`.

Each cell shows the unshifted key and, after a slash, the shifted one where
they differ. *Italics* are modifiers, which produce no character.

## Matrix

| idx | col 0 | col 1 | col 2 | col 3 | col 4 | col 5 | col 6 | col 7 |
|---|---|---|---|---|---|---|---|---|
| **0** | F5 / F10 | F4 / F9 | F3 / F8 | F2 / F7 | F1 / F6 | `` ` `` / `~` | `3` / `#` | `2` / `@` |
| **8** | BACKSPACE | DEL / END | CAPS_LOCK | TAB / HOME | ESC / BREAK | `4` / `$` | `E` | `W` |
| **16** | `P` | `=` / `+` | `-` / `_` | `\` / `\|` | `/` / `?` | `R` | `S` | `1` / `!` |
| **24** | ENTER / INSERT | `8` / `*` | `7` / `&` | `6` / `^` | `5` / `%` | `F` | `X` | `Q` |
| **32** | `.` / `>` | `I` | `U` | `Y` | `T` | `V` | `;` / `:` | `A` |
| **40** | `L` | `K` | `J` | `H` | `G` | `C` | `'` / `"` | `Z` |
| **48** | `O` | `,` / `<` | `M` | `N` | `B` | `D` | space | -- |

Index 55 does not exist: the last row has seven switches.

## Buttons

| idx | key |
|---|---|
| **56** | *Alt* |
| **57** | *Ctrl* |
| **58** | *ShiftL* |
| **59** | *ShiftR* |
| **60** | `0` / `)` |
| **61** | `9` / `(` |
| **62** | `]` / `}` |
| **63** | `[` / `{` |
| **64** | RIGHT |
| **65** | UP / PAGE_UP |
| **66** | DOWN / PAGE_DOWN |
| **67** | LEFT |

## Modifier layer

With `CFG_USE_MODS` set, which is the default, Alt and Shift change what a
key produces. **Shift is tried first**, so a combination that Shift already
claims never reaches the Alt layer.

### Shift

Substitutes the second value in the table above, for any key whose
unshifted code is outside `A`-`Z`. So beyond the obvious punctuation:

| Combination | Produces |
|---|---|
| Shift + F1 .. F5 | F6 .. F10 |
| Shift + Esc | Break / Pause |
| Shift + Tab | Home |
| Shift + Del | End |
| Shift + Up / Down | Page Up / Page Down |

Shift on a letter gives the capital, and Caps Lock does the same.

### Alt

Alt, **or Num Lock**, selects the alternate layer. Four of its combinations
are consumed by the firmware and produce no key event at all:

| Combination | Effect |
|---|---|
| Alt + `,` | panel backlight down, step 16, floor 16 |
| Alt + `.` | panel backlight up, step 16, ceiling 240 |
| Alt + space | keyboard backlight up, step 32, wraps to off past 240 |
| Alt + `B` | flash the charge level on the indicator LED |

Alt + `I` produces Insert. Everything else falls through unchanged.

These act on **release**, not press. And because Shift is tried first,
Alt+Shift+`,` is `<` -- it does not dim the panel.

The battery flash is once below 33%, twice below 66%, three times to 100,
each flash 400ms on and 200ms off. Nothing is shown when no battery is
connected or the charge is unknown.

D201 **rests lit**: the pin is active low and boots low, in this firmware
and in the stock one. The flash restores whatever level it found, as the
stock `flash_one_time()` does with its `restore_status`, so what is
actually seen is the light going *out* for 200ms between 400ms lit
intervals -- not a dark LED blinking on.

The flash does not block the scan. The stock firmware sits in a delay loop
for up to two seconds and drops anything typed during it; here it is a
state machine advanced one scan tick at a time. A second Alt+B arriving
while one is running is ignored rather than queued, because holding the key
repeats the release and either alternative gives an LED that never settles.

A held key auto-repeats, but none of the four combinations above produce a
character, so they fire once on the release that ends the hold.
