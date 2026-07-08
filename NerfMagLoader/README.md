# Nerf Mag Loader Controller

Firmware for an Arduino Nano + GRBL "HW-702" CNC shield + FYSETC S2209
(TMC2209) stepstick, driving a nerf-dart loader stepper with an I2C 1602
LCD, a rotary encoder, and a start button with an integral LED.

## Libraries needed

- `LiquidCrystal_I2C` (Arduino Library Manager)
- `Wire` and `EEPROM` (bundled with the IDE)

AccelStepper is **not** used — see "Why not AccelStepper" below.

## Wiring

| Signal | Nano pin | Notes |
|---|---|---|
| STEP | D5 | X-axis driver socket |
| DIR | D2 | X-axis driver socket |
| ENABLE | D8 | shared enable line, all sockets on the shield |
| Encoder CLK | D9 | |
| Encoder DT | D12 | |
| Encoder SW (push) | A0 | |
| Start button | A1 | |
| Start LED (green) | D13 | |
| LCD SDA/SCL | A4/A5 | hardware I2C, via the shield's dedicated I2C header |

These are the pins carried over from your original sketch, which I'm
treating as the set you already confirmed this specific HW-702 clone
exposes — I could not find an official schematic for this board despite
searching, only the generic CNC-shield-v4 pin family it's cloned from. If
the motor doesn't turn, **first try swapping D5/D2** (STEP/DIR) — that's
the one assumption I can't verify without your actual schematic, since
clone boards occasionally swap which axis header maps to which pin pair.
Everything else (shared D8 enable, A4/A5 I2C) is true on essentially every
CNC-shield-v4-family board regardless of clone.

## TMC2209 mode: microstepping and spreadCycle

You said all three jumpers under the driver socket are removed. On a
TMC2209 (unlike an A4988) that matters differently than you'd expect:

The socket's MS1/MS2/MS3 pins feed the driver's MS1, MS2, and SPREAD
pins directly. All three have **internal pull-downs** on the TMC2209.
With no jumper installed, they float to their pull-down default — they
are not "grounded" by the jumper, they're grounded (electrically LOW) by
*not* having the jumper connect them to 5V. So right now, floating:

| Pin | State (floating) | Effect |
|---|---|---|
| MS1 | LOW | — |
| MS2 | LOW | MS1=LOW,MS2=LOW → **1/8 microstepping** (1600 steps/rev) |
| SPREAD (MS3) | LOW | **stealthChop**, not spreadCycle |

Full MS1/MS2 table (standalone, no UART) for reference:

| MS2 | MS1 | Microsteps |
|---|---|---|
| LOW | LOW | 1/8 |
| LOW | HIGH | 1/32 |
| HIGH | LOW | 1/64 |
| HIGH | HIGH | 1/16 |

Note there's no full/half/quarter-step option in TMC2209 standalone mode
— 1/8 (today's floating default) is already the coarsest resolution
available, so microstepping can't be reduced further without extra logic
(UART) you said you want to avoid.

**To get spreadCycle** (which you want for reliable high speed — stealthChop
tends to lose sync/stall silently above a few hundred RPM), the SPREAD
pin needs to be bridged to VIO (the module's own 5V logic rail), not
Arduino 5V directly. This is a physical mod: locate the SPREAD/MS3 pad on
the S2209 module (check silkscreen — FYSETC labels it on the V4.0 PCB) and
run a short jumper wire from it to the adjacent VIO pin. Verify with a
multimeter which pad is VIO before bridging, and do this with power off.
Firmware can't do this for you — standalone mode has no register access
without UART.

The firmware assumes `MICROSTEPPING = 8` (`NerfMagLoader.ino`, near the
top). If you later add wires to change MS1/MS2, update that constant to
match the table above.

## Why not AccelStepper

At 1/8 microstepping, 200 full steps/rev, a 10 rev/s load speed is
200 × 8 × 10 = **16,000 steps/sec**. AccelStepper (and most software-timed
step libraries) top out around 3-4kHz on a 16MHz AVR because it
recomputes a trapezoidal speed profile in floating point on every single
step call. That's not fast enough for your stated top speed.

Instead this sketch drives Timer1 directly: a compare-match ISR does
nothing but toggle the STEP pin and count down (cheap enough to sustain
well past 16kHz), while `loop()` reprograms the timer's period every
iteration along a simple linear accel/cruise/decel ramp. You get the
smooth start/stop you had before, but it can actually reach the speeds
you asked for.

## Behavior

- **LCD**: `MagSize: NN` / `LoadSpeed: N.N`, arrow to the left of whichever
  field the encoder edits. Encoder click moves the arrow. MagSize is
  1-70, LoadSpeed is 0.0-10.0 in 0.5 steps.
- **EEPROM**: MagSize/LoadSpeed are only written when the start button is
  pressed *and* a value actually changed since the last save (EEPROM.put
  only rewrites changed bytes regardless, but the change-check avoids
  even touching the EEPROM lib on every press). Lifetime cycle count adds
  MagSize to a running total and saves after every completed load.
- **Lifetime view**: hold the encoder button 2s to switch to "Lifetime
  cycles" / total, hold 2s again to go back. Editing is disabled in this
  view.
- **Start button**: enables the driver, turns on the green LED, spins the
  motor forward at LoadSpeed rev/s for exactly MagSize revolutions, then
  disables the driver and turns off the LED. No reverse/unload — that
  was in your original sketch but wasn't in the new spec, so it's gone;
  say the word if you still want it back.
- **Easter egg**: pressing the start button and the encoder button within
  ~300ms of each other plays roughly 22 seconds of "A Cruel Angel's
  Thesis" on the stepper (via `tone()` on the STEP pin), alternating
  direction each note so the loader oscillates in place instead of
  wandering off from its home position. **The melody in `SONG[]` is a
  best-effort transcription from memory, not verified against sheet
  music** — I found a MuseScore transcription
  (musescore.com/rockut/zankoku-na-tenshi-no-thesis-evangelion) but
  couldn't extract exact notes through it from here. Treat the array as a
  starting point; it's plain `{frequency_Hz, duration_ms}` pairs, easy to
  replace with a real transcription.

## EEPROM layout

| Address | Size | Contents |
|---|---|---|
| 0 | 1 byte | magic value (0xA5), detects first boot / blank EEPROM |
| 1 | 2 bytes | MagSize (int) |
| 3 | 2 bytes | LoadSpeed × 10 (int, avoids float storage drift) |
| 7 | 4 bytes | lifetime cycle count (unsigned long) |

## Known open question

I couldn't find a real schematic for the "HW-702" board specifically —
only the generic CNC-shield-v4 family it's cloned from, whose pin
breakout varies a bit between manufacturers. If any of the breakout pins
(D9/D12/A0/A1/D13) turn out not to be wired the way your original sketch
assumed, that's the first thing to re-check with a multimeter against
your specific board.
