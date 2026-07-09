/*
 * Nerf Mag Loader Controller
 * Arduino Nano + GRBL "HW-702" CNC shield + FYSETC S2209 (TMC2209) stepstick
 * I2C 1602 LCD, KY-040 style rotary encoder w/ push, momentary start
 * button w/ integral LED.
 *
 * See README.md in this folder for wiring assumptions, the TMC2209
 * jumper/microstep table, and the spreadCycle hardware mod.
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>

// ----------------------------------------------------------------------
// Pin map
//
// STEP/DIR/ENABLE go to the shield's X-axis driver socket (shared ENABLE
// line, common to all sockets on every CNC shield v3/v4 clone). The rest
// are the breakout pins this board actually exposes, carried over from
// pin numbers already confirmed reachable on this specific board. If the
// motor spins the wrong way or won't step at all, swap PIN_STEP/PIN_DIR
// first -- that's the one mapping that can't be confirmed without the
// exact HW-702 schematic.
// ----------------------------------------------------------------------
const uint8_t PIN_STEP      = 5;
const uint8_t PIN_DIR       = 2;
const uint8_t PIN_ENABLE    = 8;   // active LOW on the shield / TMC2209

const uint8_t PIN_ENC_CLK   = 9;
const uint8_t PIN_ENC_DT    = 12;
const uint8_t PIN_ENC_SW    = A0;
const uint8_t PIN_START_BTN = A1;
const uint8_t PIN_START_LED = 13;  // green status LED inside the start button

// ----------------------------------------------------------------------
// Motor / motion constants
// ----------------------------------------------------------------------
const int FULL_STEPS_PER_REV = 200;   // standard NEMA17
// MS1 -> GND, MS2 -> GND -> 1/8 microstepping: the *coarsest* option
// TMC2209 standalone mode offers (1/8, 1/16, 1/32, 1/64 via MS1/MS2 --
// no 1/2-step option). Coarsest = fewest pulses/rev = highest achievable
// RPM before the Nano's pulse generator becomes the limit, and torque
// under spreadCycle doesn't depend on microstepping, so there's no
// downside for this application. If you rewire MS1/MS2, update this to
// match (see the microstep table in README.md).
const int MICROSTEPPING = 8;
const long STEPS_PER_REV = (long)FULL_STEPS_PER_REV * MICROSTEPPING; // 1600

// Direct drive, no gearbox between motor and loader wheel.
const float GEAR_RATIO = 1.0;

// ----------------------------------------------------------------------
// Value ranges
// ----------------------------------------------------------------------
const int MAG_SIZE_MIN = 1;
const int MAG_SIZE_MAX = 70;
// Load speed stored as tenths of a rev/s (0..100 => 0.0..10.0) so edits
// and EEPROM storage never drift the way repeated float math can.
const int LOAD_SPEED_X10_MIN = 0;
const int LOAD_SPEED_X10_MAX = 100;
const int LOAD_SPEED_X10_STEP = 5; // 0.5 rev/s per detent

// ----------------------------------------------------------------------
// EEPROM layout
// ----------------------------------------------------------------------
const int EE_MAGIC_ADDR      = 0;              // 1 byte
const int EE_MAGSIZE_ADDR    = EE_MAGIC_ADDR + 1;      // int, 2 bytes
const int EE_LOADSPEEDX10_ADDR = EE_MAGSIZE_ADDR + 2;  // int, 2 bytes
const int EE_LIFETIME_ADDR   = EE_LOADSPEEDX10_ADDR + 2; // unsigned long, 4 bytes
const uint8_t EE_MAGIC_VALUE = 0xA5;

// ----------------------------------------------------------------------
// LCD
// ----------------------------------------------------------------------
LiquidCrystal_I2C lcd(0x27, 16, 2); // change to 0x3F if the display stays blank

// ----------------------------------------------------------------------
// Rotary encoder - full-step quadrature state table (Ben Buxton style,
// public domain). Debounced by construction: noise only wobbles between
// transient states and never fires a direction unless a full detent
// transition completes.
// ----------------------------------------------------------------------
#define R_START     0x0
#define R_CW_FINAL  0x1
#define R_CW_BEGIN  0x2
#define R_CW_NEXT   0x3
#define R_CCW_BEGIN 0x4
#define R_CCW_FINAL 0x5
#define R_CCW_NEXT  0x6
#define DIR_CW      0x10
#define DIR_CCW     0x20

const uint8_t ENC_TABLE[7][4] = {
  {R_START,    R_CW_BEGIN,  R_CCW_BEGIN, R_START},
  {R_CW_NEXT,  R_START,     R_CW_FINAL,  R_START | DIR_CW},
  {R_CW_NEXT,  R_CW_BEGIN,  R_START,     R_START},
  {R_CW_NEXT,  R_CW_BEGIN,  R_CW_FINAL,  R_START},
  {R_CCW_NEXT, R_START,     R_CCW_BEGIN, R_START},
  {R_CCW_NEXT, R_CCW_FINAL, R_START,     R_START | DIR_CCW},
  {R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START},
};

volatile uint8_t encState = R_START;
volatile int encDelta = 0;

// ----------------------------------------------------------------------
// Timer1-driven step pulse generator.
//
// AccelStepper (and any other software-polled stepper library) tops out
// around 3-4kHz on a 16MHz AVR because it recomputes a trapezoidal
// profile in floating point on every single step. Even at the coarsest
// 1/8 microstepping, a 10 rev/s load speed is 16,000 steps/sec, well
// past that. Instead, Timer1 fires an ISR that only
// toggles the STEP pin and counts down -- cheap enough to sustain tens
// of kHz -- while the main loop reprograms the timer's period every few
// milliseconds along a simple linear accel/cruise/decel ramp. This is
// the actual reason this sketch doesn't use AccelStepper.
// ----------------------------------------------------------------------
volatile long stepsRemaining = 0;
volatile bool moveActive = false;

void stepTimerSetFrequency(float stepsPerSec) {
  if (stepsPerSec < 1.0) stepsPerSec = 1.0;
  long prescaler = 1;
  uint8_t csBits = (1 << CS10);
  unsigned long ocr = (unsigned long)(F_CPU / stepsPerSec) - 1;
  if (ocr > 65535UL) {
    prescaler = 8;
    csBits = (1 << CS11);
    ocr = (unsigned long)(F_CPU / (prescaler * stepsPerSec)) - 1;
  }
  if (ocr > 65535UL) {
    prescaler = 64;
    csBits = (1 << CS11) | (1 << CS10);
    ocr = (unsigned long)(F_CPU / (prescaler * stepsPerSec)) - 1;
  }
  if (ocr > 65535UL) ocr = 65535UL;

  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | csBits; // CTC mode
  OCR1A = (uint16_t)ocr;
}

void stepTimerStart(long steps, float startFreq) {
  noInterrupts();
  stepsRemaining = steps;
  moveActive = true;
  interrupts();
  stepTimerSetFrequency(startFreq);
  TCNT1 = 0;
  TIMSK1 |= (1 << OCIE1A);
}

ISR(TIMER1_COMPA_vect) {
  if (stepsRemaining > 0) {
    PORTD |= (1 << PD5);   // PIN_STEP (D5) HIGH
    __asm__ __volatile__("nop\n\t nop\n\t nop\n\t nop\n\t");
    PORTD &= ~(1 << PD5);  // PIN_STEP (D5) LOW
    stepsRemaining--;
    if (stepsRemaining == 0) {
      TIMSK1 &= ~(1 << OCIE1A);
      moveActive = false;
    }
  }
}

// Non-blocking linear ramp driving stepTimerSetFrequency() from loop().
struct RampState {
  bool active = false;
  unsigned long startMs = 0;
  float startFreq = 0;
  float cruiseFreq = 0;
  unsigned long accelMs = 0;
  unsigned long decelMs = 0;
};
RampState ramp;

const unsigned long RAMP_TIME_MS = 300;
const float STEP_START_FREQ = 400.0; // safe NEMA17 pull-in rate, no ramp needed below this

void beginRampedMove(long steps, float cruiseFreq) {
  float startFreq = min(STEP_START_FREQ, cruiseFreq);
  float estTotalMs = (steps / cruiseFreq) * 1000.0;
  unsigned long accelMs = RAMP_TIME_MS;
  if (estTotalMs < accelMs * 2) accelMs = (unsigned long)(estTotalMs / 2);
  if (accelMs < 1) accelMs = 1;

  ramp.active = true;
  ramp.startMs = millis();
  ramp.startFreq = startFreq;
  ramp.cruiseFreq = cruiseFreq;
  ramp.accelMs = accelMs;
  ramp.decelMs = accelMs;

  stepTimerStart(steps, startFreq);
}

void serviceRamp() {
  if (!ramp.active) return;
  if (!moveActive) { ramp.active = false; return; }

  unsigned long elapsed = millis() - ramp.startMs;
  long remaining;
  noInterrupts();
  remaining = stepsRemaining;
  interrupts();

  float freq;
  if (elapsed < ramp.accelMs) {
    freq = ramp.startFreq + (ramp.cruiseFreq - ramp.startFreq) * ((float)elapsed / ramp.accelMs);
  } else {
    float remainMs = (remaining / ramp.cruiseFreq) * 1000.0;
    if (remainMs < ramp.decelMs) {
      float f = remainMs / ramp.decelMs;
      freq = ramp.startFreq + (ramp.cruiseFreq - ramp.startFreq) * f;
    } else {
      freq = ramp.cruiseFreq;
    }
  }
  if (freq < ramp.startFreq) freq = ramp.startFreq;
  if (freq > ramp.cruiseFreq) freq = ramp.cruiseFreq;
  stepTimerSetFrequency(freq);
}

// ----------------------------------------------------------------------
// App state
// ----------------------------------------------------------------------
enum ViewMode { VIEW_NORMAL, VIEW_LIFETIME, VIEW_CONFIRM_WIPE };
ViewMode viewMode = VIEW_NORMAL;

int magSize = 15;
int loadSpeedX10 = 10; // 1.0 rev/s
int savedMagSize = 15;
int savedLoadSpeedX10 = 10;
unsigned long lifetimeCount = 0;

int selectedRow = 0; // 0 = MagSize, 1 = LoadSpeed
bool confirmWipeSelectYes = false; // VIEW_CONFIRM_WIPE selection, defaults to No

bool loading = false;
bool songPlaying = false;

bool lcdDirtyRow0 = true;
bool lcdDirtyRow1 = true;

// Button/encoder-switch debounce + combo detection
bool startBtnDebounced = false;
bool encBtnDebounced = false;
unsigned long startBtnDownAt = 0;
unsigned long encBtnDownAt = 0;
bool encLongPressHandled = false;
bool comboTriggered = false;

const unsigned long DEBOUNCE_MS = 25;
const unsigned long LONG_PRESS_MS = 2000;
const unsigned long COMBO_WINDOW_MS = 300;

// ----------------------------------------------------------------------
// Setup
// ----------------------------------------------------------------------
void setup() {
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, HIGH); // disabled at boot
  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_DIR, LOW);

  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_START_BTN, INPUT_PULLUP);
  pinMode(PIN_START_LED, OUTPUT);
  digitalWrite(PIN_START_LED, LOW);

  loadSettings();

  lcd.init();
  lcd.backlight();

  // Pin change interrupt for the encoder (D8-D13 group covers D9 & D12)
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT1) | (1 << PCINT4); // D9, D12
}

ISR(PCINT0_vect) {
  uint8_t pinState = (digitalRead(PIN_ENC_DT) << 1) | digitalRead(PIN_ENC_CLK);
  encState = ENC_TABLE[encState & 0x0F][pinState];
  uint8_t result = encState & 0x30;
  if (result == DIR_CW) encDelta++;
  else if (result == DIR_CCW) encDelta--;
}

int readEncoderDelta() {
  int d;
  noInterrupts();
  d = encDelta;
  encDelta = 0;
  interrupts();
  return d;
}

// ----------------------------------------------------------------------
// EEPROM
// ----------------------------------------------------------------------
void loadSettings() {
  if (EEPROM.read(EE_MAGIC_ADDR) != EE_MAGIC_VALUE) {
    magSize = 15;
    loadSpeedX10 = 10;
    lifetimeCount = 0;
    EEPROM.write(EE_MAGIC_ADDR, EE_MAGIC_VALUE);
    EEPROM.put(EE_MAGSIZE_ADDR, magSize);
    EEPROM.put(EE_LOADSPEEDX10_ADDR, loadSpeedX10);
    EEPROM.put(EE_LIFETIME_ADDR, lifetimeCount);
  } else {
    EEPROM.get(EE_MAGSIZE_ADDR, magSize);
    EEPROM.get(EE_LOADSPEEDX10_ADDR, loadSpeedX10);
    EEPROM.get(EE_LIFETIME_ADDR, lifetimeCount);
    magSize = constrain(magSize, MAG_SIZE_MIN, MAG_SIZE_MAX);
    loadSpeedX10 = constrain(loadSpeedX10, LOAD_SPEED_X10_MIN, LOAD_SPEED_X10_MAX);
  }
  savedMagSize = magSize;
  savedLoadSpeedX10 = loadSpeedX10;
}

void saveSettingsIfChanged() {
  if (magSize != savedMagSize || loadSpeedX10 != savedLoadSpeedX10) {
    EEPROM.put(EE_MAGSIZE_ADDR, magSize);       // EEPROM.put only writes changed bytes
    EEPROM.put(EE_LOADSPEEDX10_ADDR, loadSpeedX10);
    savedMagSize = magSize;
    savedLoadSpeedX10 = loadSpeedX10;
  }
}

void saveLifetimeCount() {
  EEPROM.put(EE_LIFETIME_ADDR, lifetimeCount);
}

// ----------------------------------------------------------------------
// LCD rendering
// ----------------------------------------------------------------------
void markDirty() { lcdDirtyRow0 = true; lcdDirtyRow1 = true; }

// Switches to a different screen (not just a value/arrow change within the
// current one) and always clears first -- different screens' content
// doesn't line up character-for-character, so a partial redraw over old
// content can leave stray characters behind.
//
// Takes uint8_t instead of ViewMode: the Arduino IDE auto-generates
// function prototypes above where the enum is defined, so a ViewMode
// parameter makes the generated prototype reference a type the compiler
// hasn't seen yet ("variable or field 'switchToView' declared void").
void switchToView(uint8_t newMode) {
  lcd.clear();
  viewMode = (ViewMode)newMode;
  markDirty();
}

void renderNormalView() {
  if (lcdDirtyRow0) {
    char buf[17];
    snprintf(buf, sizeof(buf), "%cMagSize: %2d", selectedRow == 0 ? '>' : ' ', magSize);
    lcd.setCursor(0, 0);
    lcd.print(buf);
    lcd.print(loading ? '*' : ' ');
    lcdDirtyRow0 = false;
  }
  if (lcdDirtyRow1) {
    char buf[17];
    int whole = loadSpeedX10 / 10;
    int frac = loadSpeedX10 % 10;
    // %2d keeps the field width constant (" 9.5" vs "10.0") so a shrinking
    // value can't leave a stray character behind from the previous draw.
    snprintf(buf, sizeof(buf), "%cLoadSpeed: %2d.%d", selectedRow == 1 ? '>' : ' ', whole, frac);
    lcd.setCursor(0, 1);
    lcd.print(buf);
    lcdDirtyRow1 = false;
  }
}

void renderLifetimeView() {
  if (lcdDirtyRow0) {
    lcd.setCursor(0, 0);
    lcd.print("Lifetime cycles ");
    lcdDirtyRow0 = false;
  }
  if (lcdDirtyRow1) {
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16lu", lifetimeCount);
    lcd.setCursor(0, 1);
    lcd.print(buf);
    lcdDirtyRow1 = false;
  }
}

void renderConfirmWipeView() {
  if (lcdDirtyRow0) {
    lcd.setCursor(0, 0);
    lcd.print("Wipe lifetime? ");
    lcdDirtyRow0 = false;
  }
  if (lcdDirtyRow1) {
    char buf[17];
    snprintf(buf, sizeof(buf), "%cYes        %cNo",
             confirmWipeSelectYes ? '>' : ' ', confirmWipeSelectYes ? ' ' : '>');
    lcd.setCursor(0, 1);
    lcd.print(buf);
    lcdDirtyRow1 = false;
  }
}

void updateDisplay() {
  if (viewMode == VIEW_NORMAL) renderNormalView();
  else if (viewMode == VIEW_LIFETIME) renderLifetimeView();
  else renderConfirmWipeView();
}

// ----------------------------------------------------------------------
// Motor control
// ----------------------------------------------------------------------
void enableDriver() {
  digitalWrite(PIN_ENABLE, LOW);
}
void disableDriver() {
  digitalWrite(PIN_ENABLE, HIGH);
}

void startLoadCycle() {
  saveSettingsIfChanged();

  if (loadSpeedX10 <= 0) return; // nothing to do at 0 rev/s

  long totalSteps = (long)magSize * GEAR_RATIO * STEPS_PER_REV;
  float cruiseFreq = (loadSpeedX10 / 10.0) * GEAR_RATIO * STEPS_PER_REV;

  digitalWrite(PIN_DIR, LOW); // forward
  enableDriver();
  digitalWrite(PIN_START_LED, HIGH);
  loading = true;
  markDirty();

  beginRampedMove(totalSteps, cruiseFreq);
}

void finishLoadCycle() {
  disableDriver();
  digitalWrite(PIN_START_LED, LOW);
  loading = false;

  lifetimeCount += magSize;
  saveLifetimeCount();
  markDirty();
}

void serviceMotor() {
  if (!loading) return;
  serviceRamp();
  if (!moveActive) {
    finishLoadCycle();
  }
}

// ----------------------------------------------------------------------
// Easter egg song engine.
//
// Melody pitches were entered from a user-supplied kalimba letter tab
// (kalimbatabs.net, Cruel Angel Thesis opening): bare letters map to
// octave 4, degree-marked (X°) to octave 5. Rhythm isn't notated in
// kalimba tabs, so the durations here were assigned by ear against the
// song's phrasing -- tweak any that feel off. Covers the sung intro
// (two phrases) plus the first verse stanza, ~28s at the set tempo;
// delete verse lines or raise TEMPO_BPM to shorten.
//
// Notation: each entry is {pitch, duration}. Pitches are standard
// note-name constants (NOTE_A4 = 440Hz etc.; REST = silence). Durations
// are musical lengths derived from TEMPO_BPM: WN/HN/QN/EN/SN = whole/
// half/quarter/eighth/sixteenth, DQN/DHN = dotted quarter/half. Change
// TEMPO_BPM to speed the whole song up or down without touching notes.
//
// tone()'s output frequency doubles as the motor's step rate, so playing
// notes at natural pitch only spins the motor a few tenths of a rev/sec
// -- quiet and weak. SONG_FREQ_MULT transposes everything up (same tune,
// higher and louder) so it spins hard and reads clearly. This mode is
// only ever triggered deliberately, so unlike a real load cycle there's
// no need to track drift back to a home position -- it just spins
// forward the whole time.
//
// One motor = one voice: chords can't be played as simultaneous notes.
// If you want harmony implied, the standard trick is arpeggiation --
// spelling a chord's notes as fast sequential SN entries. See README.
// ----------------------------------------------------------------------

// Standard equal-temperament pitches, Hz (A4 = 440)
#define REST      0
#define NOTE_G3 196
#define NOTE_GS3 208
#define NOTE_A3 220
#define NOTE_AS3 233
#define NOTE_B3 247
#define NOTE_C4 262
#define NOTE_CS4 277
#define NOTE_D4 294
#define NOTE_DS4 311
#define NOTE_E4 330
#define NOTE_F4 349
#define NOTE_FS4 370
#define NOTE_G4 392
#define NOTE_GS4 415
#define NOTE_A4 440
#define NOTE_AS4 466
#define NOTE_B4 494
#define NOTE_C5 523
#define NOTE_CS5 554
#define NOTE_D5 587
#define NOTE_DS5 622
#define NOTE_E5 659
#define NOTE_F5 698
#define NOTE_FS5 740
#define NOTE_G5 784
#define NOTE_GS5 831
#define NOTE_A5 880

const int TEMPO_BPM = 128;         // one knob for overall song speed
const int QN  = 60000 / TEMPO_BPM; // quarter note, ms
const int HN  = 2 * QN;            // half
const int WN  = 4 * QN;            // whole
const int EN  = QN / 2;            // eighth
const int SN  = QN / 4;            // sixteenth
const int DQN = QN + EN;           // dotted quarter
const int DHN = HN + QN;           // dotted half

struct Note { int freq; int durMs; };

const Note SONG[] = {
  // Intro phrase 1: A C° D° C° | D° D° D° | G° F° E° D° | E°
  {NOTE_A4, QN}, {NOTE_C5, QN}, {NOTE_D5, QN}, {NOTE_C5, QN},
  {NOTE_D5, QN}, {NOTE_D5, QN}, {NOTE_D5, HN},
  {NOTE_G5, QN}, {NOTE_F5, QN}, {NOTE_E5, QN}, {NOTE_D5, QN},
  {NOTE_E5, WN},
  {REST, QN},
  // Intro phrase 2: E° G° A° | D° C° G° G° | E° G° G° | (A+A°)
  {NOTE_E5, QN}, {NOTE_G5, QN}, {NOTE_A5, DHN},
  {NOTE_D5, QN}, {NOTE_C5, QN}, {NOTE_G5, QN}, {NOTE_G5, QN},
  {NOTE_E5, QN}, {NOTE_G5, QN}, {NOTE_G5, QN},
  {NOTE_A4, SN}, {NOTE_A5, WN},   // (A+A°) rolled bottom-to-top: the
                                  // arpeggiation trick for chords on a
                                  // one-voice instrument
  {REST, HN},
  // Verse: C° G G C° C° D° G G
  {NOTE_C5, EN}, {NOTE_G4, EN}, {NOTE_G4, EN}, {NOTE_C5, EN},
  {NOTE_C5, EN}, {NOTE_D5, EN}, {NOTE_G4, EN}, {NOTE_G4, QN},
  {REST, EN},
  // G E° F° E° D° C° D° E° F° E° A
  {NOTE_G4, EN}, {NOTE_E5, EN}, {NOTE_F5, EN}, {NOTE_E5, EN},
  {NOTE_D5, EN}, {NOTE_C5, EN}, {NOTE_D5, EN}, {NOTE_E5, EN},
  {NOTE_F5, EN}, {NOTE_E5, EN}, {NOTE_A4, QN},
  {REST, EN},
  // A B C° C° B B
  {NOTE_A4, EN}, {NOTE_B4, EN}, {NOTE_C5, QN},
  {NOTE_C5, EN}, {NOTE_B4, EN}, {NOTE_B4, QN},
  // C° D° F° E° D° C°
  {NOTE_C5, EN}, {NOTE_D5, EN}, {NOTE_F5, EN}, {NOTE_E5, EN},
  {NOTE_D5, EN}, {NOTE_C5, QN},
  // E° E° D° C° D° | A A B B
  {NOTE_E5, EN}, {NOTE_E5, EN}, {NOTE_D5, EN}, {NOTE_C5, EN},
  {NOTE_D5, QN},
  {NOTE_A4, EN}, {NOTE_A4, EN}, {NOTE_B4, EN}, {NOTE_B4, HN},
};
const int SONG_LEN = sizeof(SONG) / sizeof(SONG[0]);
const int SONG_FREQ_MULT = 4; // 2 octaves up; raise/lower to taste

void playEasterEgg() {
  songPlaying = true;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("A Cruel Angel's");
  lcd.setCursor(0, 1);
  lcd.print("Thesis...");

  digitalWrite(PIN_DIR, LOW); // forward, full send
  enableDriver();
  digitalWrite(PIN_START_LED, HIGH);

  for (int i = 0; i < SONG_LEN; i++) {
    if (SONG[i].freq > 0) {
      tone(PIN_STEP, SONG[i].freq * SONG_FREQ_MULT, SONG[i].durMs);
    }
    delay(SONG[i].durMs + 20);
  }
  noTone(PIN_STEP);
  digitalWrite(PIN_STEP, LOW);

  disableDriver();
  digitalWrite(PIN_START_LED, LOW);
  readEncoderDelta(); // discard any spins that landed during the song
  songPlaying = false;
  lcd.clear(); // wipe the "A Cruel Angel's / Thesis..." screen fully --
               // its content is longer than the normal view's shortest
               // fields, so a partial redraw could leave stray characters
  markDirty();
}

// ----------------------------------------------------------------------
// Buttons: debounce, long-press, and simultaneous-press combo detection
// ----------------------------------------------------------------------
void handleButtons() {
  unsigned long now = millis();

  static unsigned long startRawChangeAt = 0, encRawChangeAt = 0;
  static bool startRawLast = false, encRawLast = false;

  bool startRaw = (digitalRead(PIN_START_BTN) == LOW);
  bool encRaw = (digitalRead(PIN_ENC_SW) == LOW);

  if (startRaw != startRawLast) { startRawChangeAt = now; startRawLast = startRaw; }
  if (encRaw != encRawLast) { encRawChangeAt = now; encRawLast = encRaw; }

  bool startNow = startBtnDebounced;
  bool encNow = encBtnDebounced;
  if (now - startRawChangeAt > DEBOUNCE_MS) startNow = startRaw;
  if (now - encRawChangeAt > DEBOUNCE_MS) encNow = encRaw;

  // Rising edges (press)
  if (startNow && !startBtnDebounced) startBtnDownAt = now;
  if (encNow && !encBtnDebounced) { encBtnDownAt = now; encLongPressHandled = false; }

  // Combo detection: both currently down, press times within the window
  if (startNow && encNow && !comboTriggered && !loading && !songPlaying) {
    if (labs((long)(startBtnDownAt - encBtnDownAt)) <= (long)COMBO_WINDOW_MS) {
      comboTriggered = true;
      startBtnDebounced = startNow;
      encBtnDebounced = encNow;
      playEasterEgg();
      // fall through to edge bookkeeping below
    }
  }

  if (!comboTriggered && !loading && !songPlaying) {
    // Encoder long-press -> toggle Normal/Lifetime (no meaning on the
    // wipe-confirm screen, so it's excluded)
    if (viewMode != VIEW_CONFIRM_WIPE && encNow && !encLongPressHandled &&
        (now - encBtnDownAt >= LONG_PRESS_MS)) {
      switchToView(viewMode == VIEW_NORMAL ? VIEW_LIFETIME : VIEW_NORMAL);
      selectedRow = 0;
      encLongPressHandled = true;
    }

    // Encoder short click (release before long-press fired)
    if (!encNow && encBtnDebounced && !encLongPressHandled) {
      if (viewMode == VIEW_NORMAL) {
        selectedRow = (selectedRow + 1) % 2; // move the arrow
        markDirty();
      } else if (viewMode == VIEW_CONFIRM_WIPE) {
        if (confirmWipeSelectYes) {
          lifetimeCount = 0;
          saveLifetimeCount();
        }
        switchToView(VIEW_LIFETIME); // No, or Yes after wiping, both land here
      }
    }

    // Start button release -> begin load cycle, or open the wipe-confirm
    // screen if we're looking at the lifetime count
    if (!startNow && startBtnDebounced) {
      if (viewMode == VIEW_NORMAL && !loading) {
        startLoadCycle();
      } else if (viewMode == VIEW_LIFETIME) {
        confirmWipeSelectYes = false; // default to No
        switchToView(VIEW_CONFIRM_WIPE);
      }
    }
  }

  if (!startNow && !encNow) comboTriggered = false;

  startBtnDebounced = startNow;
  encBtnDebounced = encNow;
}

// ----------------------------------------------------------------------
// Encoder rotation -> edit MagSize/LoadSpeed, or move the Yes/No selector
// on the wipe-confirm screen. Does nothing on the plain lifetime view.
// ----------------------------------------------------------------------
void handleEncoderEdits() {
  if (loading || songPlaying) { readEncoderDelta(); return; }

  int delta = readEncoderDelta();
  if (delta == 0) return;

  if (viewMode == VIEW_NORMAL) {
    if (selectedRow == 0) {
      magSize = constrain(magSize + delta, MAG_SIZE_MIN, MAG_SIZE_MAX);
      lcdDirtyRow0 = true;
    } else {
      loadSpeedX10 = constrain(loadSpeedX10 + delta * LOAD_SPEED_X10_STEP,
                                LOAD_SPEED_X10_MIN, LOAD_SPEED_X10_MAX);
      lcdDirtyRow1 = true;
    }
  } else if (viewMode == VIEW_CONFIRM_WIPE) {
    confirmWipeSelectYes = !confirmWipeSelectYes; // only two options, any detent flips it
    lcdDirtyRow1 = true;
  }
}

// ----------------------------------------------------------------------
// Main loop
// ----------------------------------------------------------------------
void loop() {
  handleButtons();
  handleEncoderEdits();
  serviceMotor();
  updateDisplay();
}
