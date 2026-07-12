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
| IR break-beam (sensored mode) | D10 | INPUT_PULLUP; NO/NC via `SENSOR_ACTIVE_LOW` |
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

Current wiring: **MS1 → GND, MS2 → GND → 1/8 microstepping** (1600
steps/rev) — the coarsest option, chosen for top speed (see below). Full
table for reference, in case that ever changes — note there's no 1/2-step
option; 1/8/16/32/64 is the complete set TMC2209 standalone mode can
select:

| MS2 | MS1 | Microsteps |
|---|---|---|
| LOW | LOW | 1/8 |
| LOW | HIGH | 1/32 |
| HIGH | LOW | 1/64 |
| HIGH | HIGH | 1/16 |

**spreadCycle is enabled** (SPREAD pad bridged to VIO). Firmware can't
control this — standalone mode has no register access without UART, so
it's a one-time physical decision, already made.

**CK pin**: this is the TMC2209's external clock input. It's not used by
this firmware and shouldn't be left floating — tie it to GND so it can't
pick up noise the driver might interpret as a clock signal.

The firmware's `MICROSTEPPING` constant (`NerfMagLoader.ino`, near the
top) is set to `8` to match the current MS1/MS2 wiring. If you rewire
MS1/MS2, update it to match the table above.

## Why 1/8, and why it maximizes top speed

Counterintuitive if you haven't hit this before: the *coarsest*
microstepping setting gives the *highest* achievable RPM, not the finest.
It's easy to read "largest microstepping" as "largest N in 1/N" and pick
1/64 — that's backwards for speed.

Two facts combine to make 1/8 the right call here:

- **Torque under spreadCycle doesn't depend on microstepping.** The real
  torque-producing commutation rate is 200 full steps/rev × RPS, fixed by
  the motor regardless of what you feed the MS pins. Microstepping only
  changes how many pulses *you* have to send for the same rotation — more
  microsteps buys smoothness at low speed, not torque.
- **The Nano's pulse-generation rate is the actual ceiling on top speed.**
  This sketch's Timer1 ISR can sustain tens of kHz, but it's not
  infinite, and finer microstepping burns through that headroom fast: at
  10 rev/s, 1/8 needs 16,000 steps/sec, 1/16 needs 32,000, 1/64 needs
  128,000 — the last one leaves almost no slack in the ISR.

So with no torque cost to going coarser, 1/8 is strictly better for top
speed: it needs 1/8 the pulse rate of 1/64 for the same RPM, which is the
whole game once torque is off the table as a reason to stay finer. The
"torque/loudness disappointing above 4.5 rev/s" symptom you saw earlier
was pure stealthChop rolling off with back-EMF at speed — voltage-mode
PWM with no current feedback, so it just quietly loses torque once
back-EMF outpaces what it can compensate for. That's now fixed by
spreadCycle, independent of the microstepping choice.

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

- **LCD**: `MagSize: NN` / `LoadSpd: N.N`, arrow to the left of whichever
  field the encoder edits. Encoder click moves the arrow. MagSize is
  1-70, LoadSpd is 0.0-10.0 in 0.5 steps. (The label is abbreviated in
  both modes: the full "LoadSpeed" plus "10.0" would collide with the
  column sensored mode's scroll arrow uses, and the modes should match.)
- **EEPROM**: MagSize/LoadSpeed are only written when the start button is
  pressed *and* a value actually changed since the last save (EEPROM.put
  only rewrites changed bytes regardless, but the change-check avoids
  even touching the EEPROM lib on every press). Lifetime cycle count adds
  MagSize to a running total and saves after every completed load.
- **Lifetime view**: hold the encoder button 2s to switch to "Lifetime
  cycles" / total, hold 2s again to go back. Editing is disabled in this
  view. Pressing the start button here (instead of starting a load) opens
  a "Wipe lifetime?" / "Yes    No" confirm screen — rotate to move the
  arrow (defaults to No), **press the start button to confirm**. Yes
  zeroes the count and saves it; No just returns to the lifetime view
  unchanged. The encoder click deliberately does nothing on this screen —
  the big button both opens and confirms the wipe.
- **Screen transitions always do a full `lcd.clear()`** before redrawing
  (Normal ↔ Lifetime ↔ wipe-confirm, and in/out of the Easter egg).
  Editing a value or moving the arrow within the same screen doesn't —
  those fields are fixed-width so a full clear would just add flicker for
  no benefit.
- **Start button**: enables the driver, turns on the green LED, spins the
  motor forward at LoadSpd rev/s for exactly MagSize revolutions, then
  disables the driver and turns off the LED. Pressing start again during
  a run cancels it immediately (both modes); the lifetime counter keeps
  only the revolutions that fully completed — a partial revolution
  doesn't count. No reverse/unload — that was in your original sketch
  but wasn't in the new spec, so it's gone; say the word if you still
  want it back.
- **Easter egg**: pressing the start button and the encoder button within
  ~300ms of each other plays the `SONG[]` melody on the stepper (via
  `tone()` on the STEP pin), spinning forward continuously the whole
  time — this mode is only ever triggered on purpose, so unlike a real
  load cycle there's no attempt to track drift or return to a start
  position. `tone()`'s frequency is literally the motor's step rate, so
  playing notes at their natural pitch barely spins the motor;
  `SONG_FREQ_MULT` (currently 4, i.e. up two octaves) transposes the
  whole melody up so it spins hard and reads clearly. The melody in
  `SONG[]` was keyed in from a user-supplied kalimba letter tab
  (kalimbatabs.net) — sung intro plus first verse stanza, ~28s at
  128 BPM. Kalimba tabs don't notate rhythm, so durations were assigned
  by ear; tweak any entry that feels off, shorten by deleting verse
  lines or raising `TEMPO_BPM`.

## Easter egg: extending or fixing the tune

The table format makes edits cheap — here's the workflow used to enter
the current melody, same as you'd use to extend it (e.g. adding the
chorus) or correct it:

1. **Find a letter-note transcription.** Easiest formats:
   - Kalimba letter tabs, e.g. kalimbatabs.net (search the site for
     "cruel angel thesis") — kalimbas are diatonic so these tabs are
     plain letters with degree marks, no accidentals to worry about.
   - Piano letter notes, e.g. pianoletternotes.blogspot.com — same idea,
     letters grouped by line with octave numbers.
   - Or licensed sheet music (musicnotes.com has an official simplified
     arrangement in C minor) if you read notation.
2. **Map each symbol to a `NOTE_x` constant.** The table in the sketch
   covers G3–A5 including sharps. Kalimba-tab convention: a bare letter
   (`A`) is the middle octave → `NOTE_A4`; one degree mark (`A°` or
   `A'`) is one octave up → `NOTE_A5`; letters below the middle octave
   are usually written plain on kalimba tabs since the instrument
   starts at its root — if a note sounds an octave off when you play
   it, drop or raise that entry by one octave and it'll be obvious.
   Piano letter notes usually carry explicit octave numbers (`a5`,
   `d5`) which map directly (`NOTE_A5`, `NOTE_D5`).
3. **Pick durations by ear.** `QN` (quarter), `EN` (eighth), `HN`
   (half), `DQN`/`DHN` (dotted), `WN` (whole), `SN` (sixteenth), and
   `{REST, x}` for silences. Letter tabs don't notate rhythm precisely,
   so listen to the song and match: syllable-per-beat words are `QN`,
   quick pickups are `EN`, held line-ending notes are `HN`/`DHN`. Set
   `TEMPO_BPM` once to match the overall speed (the real song's main
   section is commonly cited around ~128 BPM; the sung intro is slower
   and freer, so if you transcribe the intro, expect to slow the tempo
   or lengthen its durations).

If you paste the letter notes you're reading into a message, I can
format them into the `SONG[]` array for you — transforming a source you
supply is fine, I just can't be the source.

**About chords**: one stepper is one voice — it physically can't play
two frequencies at once, so real chords are off the table no matter
what the code does. The standard workaround is *arpeggiation*: spell a
chord's notes as consecutive fast `{note, SN}` entries so the ear
infers the harmony. That works with the existing table format with no
code changes — where your source shows a chord (kalimba tabs put
simultaneous notes in parentheses), either just keep the top note (the
melody — most recognizable option), or expand the chord into 2-4
sixteenth-note entries rolling bottom-to-top. Chord *progressions*
(the named chords themselves, like "i–VI–VII in a minor key," a
pattern this song's chorus is commonly analyzed as following) aren't
copyrightable, so tab sites and the Hooktheory theorytab page for the
song can tell you exactly which chords go where if you want to build
arpeggio fills between melody phrases.

## Sensored mode

Hold the start button while powering on to boot into sensored mode (the
LCD shows "Sensored mode" briefly, then an `S` sits in the top-right of
the main menu). Reboot without holding it to get back to normal mode.
Normal mode's behavior is completely unchanged; everything below only
exists while the `S` is showing.

**What it does**: instead of magSize back-to-back rotations, each
rotation waits for the IR break-beam to report a dart in position. The
reading must hold steady through the configurable **Delay** (0.0–3.0s in
0.1 steps) — if the beam clears mid-delay it's treated as a false trip
and the wait starts over. Then the motor makes exactly one rotation at
LoadSpeed and goes back to waiting. After magSize darts, the run ends
like a normal one (driver off, LED off). The driver stays *enabled*
between rotations so holding torque keeps the wheel parked.

**Canceling**: pressing the start button during a run ends it early —
useful if the hopper runs dry. This works identically in both modes. The
lifetime counter gets the number of rotations that actually completed
(on a full run that equals magSize), so counts reflect darts really
loaded.

**The Delay setting** lives on a second settings screen. Navigation, all
with the encoder click: MagSize → LoadSpeed → Delay screen → back to
MagSize. The main menu shows a down-arrow in the bottom-right (custom
glyph — the LCD ROM has no arrows) to hint there's more below, and the
Delay screen shows an up-arrow top-right pointing back to the main menu.
Rotate to change Delay like any other value. It saves to EEPROM the same
way MagSize/LoadSpeed do — written on start-button press, only if
changed. MagSize and LoadSpd are shared between modes, not duplicated.

**Note on first boot after flashing this version**: the Delay EEPROM
slot didn't exist in older firmware, so an already-initialized EEPROM
reads it as 0.0s. Set it once on the Delay screen and start a run (or
just press start) to persist it.

**NO/NC**: `SENSOR_ACTIVE_LOW` near the top of the sketch selects which
electrical level means "dart present". Typical break-beam receivers are
open-collector and pull LOW when the beam is broken → `true` (default).
If your module idles the other way, or your geometry means a dart
*unblocks* the beam, set it `false`. The pin uses the internal pullup, so
open-collector sensors need no external resistor. If D10 isn't actually
broken out on your HW-702 clone, change `PIN_SENSOR` — A2/A3 are the
next-best candidates.

## EEPROM layout

| Address | Size | Contents |
|---|---|---|
| 0 | 1 byte | magic value (0xA5), detects first boot / blank EEPROM |
| 1 | 2 bytes | MagSize (int) |
| 3 | 2 bytes | LoadSpeed × 10 (int, avoids float storage drift) |
| 7 | 4 bytes | lifetime cycle count (unsigned long) |
| 11 | 2 bytes | Delay × 10 (int, sensored-mode confirm delay) |

## Known open question

I couldn't find a real schematic for the "HW-702" board specifically —
only the generic CNC-shield-v4 family it's cloned from, whose pin
breakout varies a bit between manufacturers. If any of the breakout pins
(D9/D12/A0/A1/D13) turn out not to be wired the way your original sketch
assumed, that's the first thing to re-check with a multimeter against
your specific board.
