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

The S2209 V4.0's control header is **EN, MS1, MS2, TX, RX, CK, STEP, DIR**
— confirmed by physically checking the board. Note what's *not* there:
no SPREAD/SPI pin. Unlike the earlier V3.x SilentStepStick design (which
breaks SPREAD out to a header pin, sometimes mislabeled "SPI" since the
TMC2209 doesn't actually have an SPI interface), this revision moves
spreadCycle/stealthChop selection to a pair of solder pads on the
underside of the PCB instead — one pad traces to VIO, one to GND, and you
bridge the driver's SPREAD net to whichever you want. Leaving both
unbridged floats it to the TMC2209's internal pull-down, which defaults
to stealthChop.

Current wiring: MS1 and MS2 are both bridged to VIO on the underside of
the driver socket (a mod already in place, not something this firmware
controls) → **1/16 microstepping** (3200 steps/rev). Full table for
reference, in case that ever changes:

| MS2 | MS1 | Microsteps |
|---|---|---|
| LOW | LOW | 1/8 |
| LOW | HIGH | 1/32 |
| HIGH | LOW | 1/64 |
| HIGH | HIGH | 1/16 |

There's no full/half/quarter-step option in TMC2209 standalone mode —
1/8 is the coarsest resolution the MS pins can select.

**spreadCycle**: bridge the SPREAD solder pad to its VIO-side pad (power
off, verify with a multimeter first) to get spreadCycle instead of the
default stealthChop. Firmware can't do this — standalone mode has no
register access without UART, so it's a one-time physical decision. See
"Picking a microstepping / chopper combo" below for whether it's worth
doing for your speed range.

**CK pin**: this is the TMC2209's external clock input. It's not used by
this firmware and shouldn't be left floating — tie it to GND so it can't
pick up noise the driver might interpret as a clock signal.

The firmware's `MICROSTEPPING` constant (`NerfMagLoader.ino`, near the
top) is set to `16` to match the current MS1/MS2 wiring. If you rewire
MS1/MS2, update it to match the table above.

## Picking a microstepping / chopper combo

Your target operating range is ~3-5 rev/s (4 ideal), with 10 rev/s as an
occasional test ceiling. Two things worth knowing:

- **The mechanical commutation rate is what actually drives torque/back-EMF
  behavior, and it doesn't depend on microstepping.** 200 full steps/rev is
  fixed by the motor; at 4 rev/s that's 800 full-step-equivalents/sec
  regardless of whether you're feeding the driver 1/8, 1/16, or 1/64
  pulses. Microstepping only changes how many pulses *you* have to send
  for the same rotation — it doesn't add real torque-producing steps.
- **The TMC2209's MicroPlyer interpolates any input microstep setting up
  to 256 microsteps internally** (enabled by default in standalone mode),
  so motion smoothness at 1/16 should already be close to what you'd get
  feeding it more pulses directly — you're not leaving meaningful
  smoothness on the table by staying at 1/16.

Given that, and that "torque/loudness disappointing above 4.5 rev/s in
stealthChop" is the textbook stealthChop symptom — it regulates by
voltage-mode PWM with no current feedback, so once back-EMF at speed
outpaces what it can compensate for, it just quietly loses torque instead
of complaining — the fix is spreadCycle, not more microstepping.
spreadCycle chops on an actual current threshold with fast/slow decay, so
it holds torque properly through your whole 3-10 rev/s range at the cost
of being louder (which, for what it's worth, should also make the Easter
egg noticeably more audible — stealthChop actively suppresses the
vibration/noise a "singing stepper" relies on).

**Recommendation: bridge SPREAD to VIO, leave MS1/MS2 at 1/16.** No
reason to chase finer microstepping (1/32, 1/64) — it roughly doubles
your required step-pulse rate for the same RPM (1/32 at 10 rev/s ≈
64kHz) for no real torque benefit under spreadCycle, since the actual
current waveform per full step doesn't change. If it's still noisier than
you'd like even after fixing the torque falloff, that's spreadCycle's
inherent trade-off, not a microstepping problem — the other lever at that
point is the VREF current-limit trimpot, worth checking (just don't set
it above the motor's rated current) if torque is still lacking after the
mode switch.

## Why not AccelStepper

At 1/16 microstepping, 200 full steps/rev, a 10 rev/s load speed is
200 × 16 × 10 = **32,000 steps/sec**. AccelStepper (and most software-timed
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
  Thesis" on the stepper (via `tone()` on the STEP pin), spinning forward
  continuously the whole time — this mode is only ever triggered on
  purpose, so unlike a real load cycle there's no attempt to track drift
  or return to a start position. `tone()`'s frequency is literally the
  motor's step rate, so playing notes at their natural pitch barely spins
  the motor; `SONG_FREQ_MULT` (currently 4, i.e. up two octaves)
  transposes the whole melody up so it spins hard and reads clearly
  instead of limping through each note — raise or lower it once you've
  heard it on real hardware. **The melody in `SONG[]` is a best-effort
  transcription from memory, not verified against sheet music** — I tried
  a MuseScore transcription
  (musescore.com/rockut/zankoku-na-tenshi-no-thesis-evangelion) and a
  Hooktheory analysis but couldn't get usable note data out of either
  from here. Treat the array as a starting point; it's plain
  `{frequency_Hz, duration_ms}` pairs, easy to replace with a real
  transcription.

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
