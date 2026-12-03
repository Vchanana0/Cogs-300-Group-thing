/*
  Shy Creature - BURROW Arduino (Uno R3): the muscle
  TWO-WINCH VERSION: one motor at each end of the track, each winding its own line
  tied to the gantry.
    HOME motor (in the burrow)  winds in -> pulls the cat toward home
    FAR motor (far end)         winds in -> pulls the cat toward your hand
  Whichever motor is pulling, the other one lets its line out, running a bit SLOWER
  (HOME_/FAR_RELEASE_ASSIST) so it helps without fighting and the lines stay tight.

  The speed sensor sits on the HOME motor, so position = how much line the home
  spool has let out. It takes orders from the cat Arduino over ONE data wire.

  WIRING
    Link from cat:   cat pin 1 (TX) -> pin 4 here, and cat GND <-> GND here
    L298N side A:    HOME motor on OUT1/OUT2; pin 10 -> ENA, pin 8 -> IN1, pin 7 -> IN2
    L298N side B:    FAR motor on OUT3/OUT4 (two long wires along the base);
                     pin 9 -> ENB, pin 12 -> IN3, pin 11 -> IN4
                     (pull BOTH jumper caps off ENA and ENB)
    L298N power:     6 V supply + -> 12V terminal, 6 V supply - -> GND terminal, Arduino GND -> GND
    Speed sensors:   HOME motor D0 -> pin 2, FAR motor D0 -> pin 3 (both VCC -> 5V, GND -> GND)
    Home IR sensor:  OUT -> pin 6, VCC -> 5V, GND -> GND (at the burrow, aimed where the cat stops)

  KEEPING THE MOTORS IN STEP: both spools have a speed sensor. While one motor winds in, the
  other lets out, and the burrow adjusts the letting-out motor every 50 ms so both spools
  move the same amount of line. The line stays tight and neither motor fights the other.
    This board is powered by USB.

  MESSAGES FROM THE CAT (one per line, about every 50 ms, 19200 baud)
    V<n>   drive at power n (-255..255): + = toward the far end (your hand), - = toward home
    G<n>   go to the n cm mark (measured from home) and wait there
    H<n>   go home at power n, then press gently into the stop block and reset position to 0
    S      stop (both motors brake, holding the lines tight)
    #...   debug text from the cat: ignored
  If no message arrives for 300 ms it stops (wire unplugged or the cat reset).

  On power-up it homes itself first: it pulls into the stop block and sets position = 0.

  FIRST RUN: set TEST_MODE to 1, upload, open the Serial Monitor at 115200 baud.
*/

#include <SoftwareSerial.h>

// ===================== Pins =====================
const int PIN_ENCODER = 2;   // speed sensor D0 (interrupt pin), on the HOME motor
const int PIN_FAR_ENCODER = 3;   // FAR motor's speed sensor D0 (the other interrupt pin)
const int PIN_HOME_IR = 6;       // IR sensor at the burrow: sees the cat when it's home
const int PIN_LINK_RX = 4;   // from the cat's pin 1
const int PIN_LINK_TX = 5;   // not connected (the burrow never talks back)
// HOME motor, L298N side A
const int PIN_ENA = 10;
const int PIN_IN1 = 8;
const int PIN_IN2 = 7;
// FAR motor, L298N side B
const int PIN_ENB = 9;       // PWM is fine on 9 and 10 because this board has no servos
const int PIN_IN3 = 12;
const int PIN_IN4 = 11;

// ===================== Set-up switches =====================
#define TEST_MODE 0                 // 1 = check encoder, motors and link by hand (see testLoop)

const bool HOME_MOTOR_REVERSED = false;  // flip if the HOME motor lets line OUT when told to wind IN
const bool FAR_MOTOR_REVERSED  = false;  // flip if the FAR motor lets line OUT when told to wind IN
const long LINK_BAUD = 19200;            // must match the cat
const int  HOME_IR_ACTIVE = LOW;         // most IR modules read LOW when they see something; flip if not

// The motor letting line out runs at this fraction of the pulling motor's power.
// Each motor has its own number, because the two motors don't behave exactly alike:
//   HOME_RELEASE_ASSIST = the burrow motor, letting out while the cat moves toward your hand
//   FAR_RELEASE_ASSIST  = the far motor, letting out while the cat moves toward home
// That motor's line goes slack -> lower its number (0 = it just coasts).
// The pulling motor struggles or hums -> raise the OTHER motor's number (keep below 1.0).
// These are now just the STARTING POINT: the speed sensors correct them on the fly (SYNC_GAIN).
const float HOME_RELEASE_ASSIST = 0.18;
const float FAR_RELEASE_ASSIST  = 0.12;

// Keeping the two spools in step:
//   the letting-out motor gets SYNC_GAIN extra power for every cm it falls behind
//   the winding motor (and less when it gets ahead). Bigger = tighter, but can jitter.
const float SYNC_GAIN = 60.0;
const float SYNC_WARN_CM = 8.0;   // lines this far out of step -> warning (a line slipped or jumped)

// The letting-out motor aims to pay out just a LITTLE more line than the other winds in:
const float RELEASE_LEAD_CM  = 0.3;  // how far ahead it aims to be (a touch of extra line)
const float SLACK_LIMIT_CM   = 1.0;  // if it gets this far ahead, it stops letting out until the other catches up
// It also learns how much power each motor really needs to let out at the right rate:
const float SYNC_LEARN_GAIN  = 40.0; // how fast it learns (power per cm, per second)
const float SYNC_LEARN_MAX   = 150.0;// the most it can learn up or down from the RELEASE_ASSIST start

// What "stop" does to the motors:
//   false = let them spin freely (coast): easy to move by hand, no resistance
//   true  = brake (short the motor wires): holds the cat firmly, but feels locked
const bool BRAKE_WHEN_STOPPED = false;

// ===================== Position (encoder on the HOME motor) =====================
// MEASURE IT: in TEST_MODE, zero, then move the gantry exactly 10 cm with "f" or "b";
// COUNTS_PER_CM = pulses / 10. Re-measure if you change the spool or the line.
const float COUNTS_PER_CM   = 10.73;  // measured: 322 pulses over 30 cm (HOME motor)
// FAR motor's sensor: same as the home one if the spools and discs match.
// MEASURE IT in TEST_MODE: zero, move 30 cm, FAR_COUNTS_PER_CM = far pulses / 30.
const float FAR_COUNTS_PER_CM = 10.73;
const float TRACK_LENGTH_CM = 75.0;   // home (0) to where it should stop at the far end
const float END_MARGIN_CM   = 2.0;    // stop this short of the far end

// "Go to" trips (G orders from the cat, e.g. G55 = go to the 55 cm mark)
const int   GOTO_PWM          = 200;  // power for the trip
const int   GOTO_SLOW_PWM     = 200;  // slower for the last few cm
const float GOTO_SLOW_CM      = 5.0;  // start slowing this far from the mark
const float GOTO_TOLERANCE_CM = 1.0;  // this close = arrived, stop
const float GOTO_RESTART_CM   = 3.0;  // pushed this far off the mark after arriving = move back
const float HOME_SLOW_CM    = 3.0;    // the last few cm home are taken slowly...
const int   HOME_SEAT_PWM   = 200;    // ...pressing gently into the stop block to re-zero
const int   BOOT_HOME_PWM   = 255;    // power used to find home at power-up
const unsigned long STALL_MS        = 300;   // no pulses this long while pulling = at the stop block
const unsigned long HOME_TIMEOUT_MS = 15000; // give up homing after this long (a slow trip from the far end of 75 cm needs room)
const unsigned long DEBOUNCE_US     = 1000;  // ignore sensor flicker shorter than 1 ms

// ===================== Motors =====================
// BURST_DRIVE: full-power bursts every 50 ms, speed set by burst length. Works even if the
// motors won't turn at low PWM. If TEST_MODE shows they run smoothly at lower PWM, set false.
const bool BURST_DRIVE = false;
const unsigned long MIN_BURST_MS = 15;   // shortest burst that moves it (burst mode)
const int MIN_PWM = 200;                 // lowest PWM that moves it (normal mode)

// ===================== Timing =====================
const unsigned long TICK_MS     = 50;
const unsigned long WATCHDOG_MS = 300;

// ===================== Motor helper =====================
struct Motor {
  int en, inA, inB;
  bool reversed;
  bool on;                 // a burst is running
  unsigned long offAtMs;   // when the burst ends
};
Motor homeMotor = {PIN_ENA, PIN_IN1, PIN_IN2, HOME_MOTOR_REVERSED, false, 0};
Motor farMotor  = {PIN_ENB, PIN_IN3, PIN_IN4, FAR_MOTOR_REVERSED,  false, 0};

// ===================== State =====================
enum Mode { STOPPED, VELOCITY, GOING_HOME, GOING_TO };
Mode mode = GOING_HOME;
bool booting = true;       // homing at power-up: ignore the cat until it's done
bool seating = true;       // in the slow final pull into the stop block
bool homeDone = false;     // finished a trip home; ignore repeated H until a new order
int  cmdPower = 0;         // -255..255 for VELOCITY, 0..255 for GOING_HOME
float gotoTargetCm = 0;    // where a G order wants the cat
bool  gotoArrived = false; // reached it (stays put until pushed off by GOTO_RESTART_CM)

SoftwareSerial link(PIN_LINK_RX, PIN_LINK_TX);
char lineBuf[16];
byte lineLen = 0;
char lastLine[16] = "";

volatile long encCount = 0;             // signed position in pulses (+ = line let out = away from home)
volatile int8_t encDir = 1;             // +1 / -1: which way the gantry was last told to move
volatile unsigned long pulseTotal = 0;  // every pulse, either direction (stall checks and TEST_MODE)
volatile unsigned long lastPulseUs = 0;

// FAR motor's sensor, counted the same way: + = the cat moved toward your hand
volatile long farCount = 0;
volatile int8_t farDir = 1;
volatile unsigned long farTotal = 0;
volatile unsigned long farLastPulseUs = 0;
bool syncWarned = false;
float learnHome = 0;   // learned power correction for the HOME motor letting out
float learnFar  = 0;   // learned power correction for the FAR motor letting out

unsigned long lastTickMs = 0, lastMsgMs = 0, lastPrintMs = 0;
unsigned long seatStartMs = 0, lastMoveMs = 0, lastTotal = 0;
unsigned long seatStartTotal = 0;      // pulse count when the pull into the stop block began
int testPwm = 255;

// ===================== Encoder =====================
void onEncoder() {
  unsigned long t = micros();
  if (t - lastPulseUs < DEBOUNCE_US) return;
  lastPulseUs = t;
  encCount += encDir;
  pulseTotal++;
}

long readCount() {
  noInterrupts(); long c = encCount; interrupts();
  return c;
}

unsigned long readTotal() {
  noInterrupts(); unsigned long t = pulseTotal; interrupts();
  return t;
}

void zeroCount() {                 // zeroes BOTH spools (the cat is at a known spot)
  noInterrupts(); encCount = 0; farCount = 0; interrupts();
  syncWarned = false;
}

float positionCm() { return readCount() / COUNTS_PER_CM; }

void onFarEncoder() {
  unsigned long t = micros();
  if (t - farLastPulseUs < DEBOUNCE_US) return;
  farLastPulseUs = t;
  farCount += farDir;
  farTotal++;
}

long readFarCount() {
  noInterrupts(); long c = farCount; interrupts();
  return c;
}

unsigned long readFarTotal() {
  noInterrupts(); unsigned long t = farTotal; interrupts();
  return t;
}

float farPositionCm() { return readFarCount() / FAR_COUNTS_PER_CM; }

// How far the two spools disagree about where the cat is, in cm.
// + = the far spool says further out than the home spool.
float syncLagCm() { return farPositionCm() - positionCm(); }

bool catAtHome() { return digitalRead(PIN_HOME_IR) == HOME_IR_ACTIVE; }

// ===================== Motors =====================
// action: +1 = wind line in (pull the gantry toward this motor), -1 = let line out
void motorSpin(Motor &m, int action, int pwm) {
  bool a = (action > 0) != m.reversed;
  digitalWrite(m.inA, a ? HIGH : LOW);
  digitalWrite(m.inB, a ? LOW : HIGH);
  analogWrite(m.en, pwm);
}

void motorCoast(Motor &m) {
  digitalWrite(m.inA, LOW);
  digitalWrite(m.inB, LOW);
  analogWrite(m.en, 0);
  m.on = false;
}

void motorBrake(Motor &m) {
  digitalWrite(m.inA, HIGH);
  digitalWrite(m.inB, HIGH);
  analogWrite(m.en, 255);
  m.on = false;
}

void brakeAll() {           // every stop goes through here
  if (BRAKE_WHEN_STOPPED) {
    motorBrake(homeMotor);
    motorBrake(farMotor);
  } else {
    motorCoast(homeMotor);
    motorCoast(farMotor);
  }
}

// One motor's share of a tick. mag: 0..255 (0 = coast).
void motorTick(Motor &m, int action, int mag, unsigned long now) {
  if (mag <= 0) { motorCoast(m); return; }
  mag = constrain(mag, 0, 255);
  if (BURST_DRIVE) {
    unsigned long onMs = MIN_BURST_MS + (unsigned long)(mag / 255.0 * (TICK_MS - MIN_BURST_MS));
    motorSpin(m, action, 255);
    m.on = true;
    m.offAtMs = (onMs >= TICK_MS) ? now + TICK_MS + 20 : now + onMs;
  } else {
    motorSpin(m, action, MIN_PWM + (long)mag * (255 - MIN_PWM) / 255);
  }
}

// power: -255..255, + = toward your hand, - = toward home. Call once per tick.
// The motor on the side it's moving toward winds in; the other lets out, slower.
// The winding motor runs at the asked-for power. The letting-out motor starts from its
// RELEASE_ASSIST share and is corrected by the speed sensors so it pays out exactly as much
// line as the other winds in: behind -> more power, ahead -> less (down to coasting).
void drive(int power, unsigned long now) {
  if (power == 0) { brakeAll(); return; }
  int mag = constrain(abs(power), 0, 255);
  float lag = syncLagCm();             // + = the letting-out motor is behind (line getting tight)
  // err > 0: needs to let out more.  err < 0: it's further ahead than the small lead it aims for.
  float err = lag + RELEASE_LEAD_CM;
  float dt = TICK_MS / 1000.0;
  bool tooSlack = (lag < -SLACK_LIMIT_CM);   // letting-out motor too far ahead -> it waits

  if (power < 0) {                 // toward home: home winds in, far lets out
    encDir = -1;
    farDir = -1;
    learnFar = constrain(learnFar + SYNC_LEARN_GAIN * err * dt, -SYNC_LEARN_MAX, SYNC_LEARN_MAX);
    int release = (int)(mag * FAR_RELEASE_ASSIST + SYNC_GAIN * err + learnFar);
    if (tooSlack) release = 0;          // far has let out enough: wait for home to catch up
    motorTick(homeMotor, +1, mag, now);
    motorTick(farMotor, -1, constrain(release, 0, 255), now);
  } else {                         // toward your hand: far winds in, home lets out
    encDir = 1;
    farDir = 1;
    learnHome = constrain(learnHome + SYNC_LEARN_GAIN * err * dt, -SYNC_LEARN_MAX, SYNC_LEARN_MAX);
    int release = (int)(mag * HOME_RELEASE_ASSIST + SYNC_GAIN * err + learnHome);
    if (tooSlack) release = 0;          // home has let out enough: wait for far to catch up
    motorTick(farMotor, +1, mag, now);
    motorTick(homeMotor, -1, constrain(release, 0, 255), now);
  }
  if (!syncWarned && fabs(lag) > SYNC_WARN_CM) {
    syncWarned = true;
    Serial.println(F("! The two spools disagree by more than 8 cm - a line may have slipped,"));
    Serial.println(F("  or FAR_COUNTS_PER_CM doesn't match. It re-syncs next time the cat gets home."));
  }
}

void endBursts(unsigned long now) {
  if (homeMotor.on && (long)(now - homeMotor.offAtMs) >= 0) motorCoast(homeMotor);
  if (farMotor.on  && (long)(now - farMotor.offAtMs)  >= 0) motorCoast(farMotor);
}

// ===================== Link from the cat =====================
void startHome(unsigned long now) {
  mode = GOING_HOME;
  seating = false;
  seatStartMs = now;
}

void handleLine(unsigned long now) {
  strncpy(lastLine, lineBuf, sizeof(lastLine) - 1);
  char kind = lineBuf[0];
  if (kind != 'V' && kind != 'H' && kind != 'S' && kind != 'G') return;   // debug text (#) or noise
  int n = atoi(lineBuf + 1);
  lastMsgMs = now;
  if (TEST_MODE || booting) return;

  if (kind == 'V') {
    homeDone = false;
    cmdPower = constrain(n, -255, 255);
    mode = VELOCITY;
  } else if (kind == 'G') {
    homeDone = false;
    float t = constrain((float)n, 0.0, TRACK_LENGTH_CM - END_MARGIN_CM);
    if (mode != GOING_TO || fabs(t - gotoTargetCm) > 0.5) gotoArrived = false;   // a new trip
    gotoTargetCm = t;
    mode = GOING_TO;
  } else if (kind == 'H') {
    cmdPower = constrain(abs(n), 0, 255);
    if (homeDone) mode = STOPPED;            // already home from this order
    else if (mode != GOING_HOME) startHome(now);
  } else {                                   // 'S'
    homeDone = false;
    if (mode != GOING_HOME) mode = STOPPED;  // a trip home always finishes
  }
}

void readLink(unsigned long now) {
  while (link.available()) {
    char c = link.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) { lineBuf[lineLen] = 0; handleLine(now); lineLen = 0; }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;   // too long: garbage, start over
    }
  }
}

// ===================== Going home =====================
// Pull home at the cat's power, then pull gently until the encoder stops (stop block),
// then set position = 0. This keeps the position honest even if a few pulses were missed.
void updateHome(unsigned long now) {
  if (catAtHome()) {               // the IR sees the cat: it's home
    brakeAll();
    zeroCount();
    Serial.println(F("Home: IR sees the cat - position set to 0"));
    homeDone = true;
    booting = false;
    seating = false;
    mode = STOPPED;
    return;
  }
  if (!seating) {
    if (positionCm() > HOME_SLOW_CM) { drive(-cmdPower, now); return; }
    seating = true;
    seatStartMs = now;
    lastMoveMs = now;
    seatStartTotal = readTotal();
  }
  drive(-(booting ? BOOT_HOME_PWM : HOME_SEAT_PWM), now);
  bool stalled  = (now - seatStartMs > 200) && (now - lastMoveMs > STALL_MS);
  bool timedOut = (now - seatStartMs > HOME_TIMEOUT_MS);
  if (stalled || timedOut) {
    brakeAll();
    zeroCount();
    if (timedOut) Serial.println(F("! Homing timed out - is the stop block there? Is the sensor seeing the disc?"));
    else if (readTotal() == seatStartTotal) {
      Serial.println(F("! No encoder pulses at all - the motors may not be turning, or the speed sensor"));
      Serial.println(F("  isn't seeing the disc (D0 -> pin 2, VCC -> 5V, GND -> GND). Position set to 0 anyway."));
    }
    else Serial.println(F("Home: stop block reached, but the IR never saw the cat - check the IR sensor. Position set to 0"));
    homeDone = true;
    booting = false;
    seating = false;
    mode = STOPPED;
  }
}

// ===================== Debug =====================
const char* modeName() {
  if (booting) return "BOOT_HOMING";
  switch (mode) {
    case STOPPED:    return "STOPPED";
    case VELOCITY:   return "VELOCITY";
    case GOING_HOME: return "GOING_HOME";
    case GOING_TO:   return "GOING_TO";
  }
  return "?";
}

void debugPrint(unsigned long now) {
  if (now - lastPrintMs < 250) return;
  lastPrintMs = now;
  Serial.print(modeName());
  Serial.print(F("  pos="));      Serial.print(positionCm(), 1);
  if (mode == GOING_TO) { Serial.print(F(" cm  target=")); Serial.print(gotoTargetCm, 0); }
  else                  { Serial.print(F(" cm  cmd="));    Serial.print(cmdPower); }
  Serial.print(F("  lag="));      Serial.print(syncLagCm(), 1);
  Serial.print(F("  last msg=")); Serial.println(lastLine);
}

// ===================== Test mode =====================
// Type in the Serial Monitor (115200), then Enter:
//   f / b   = move the cat toward your hand / toward home for 0.5 s, BOTH motors kept in step
//             by the speed sensors (exactly like the real thing; repeat to keep going)
//   hw / hr = HOME motor alone: wind in / let out for 0.5 s
//   fw / fr = FAR motor alone:  wind in / let out for 0.5 s
//   a number 0-255 = power for all of the above      s = stop      z = zero all counters
// Checks:
//   1) "hw" should wind line ONTO the home spool (else HOME_MOTOR_REVERSED = true).
//      "fw" should wind line ONTO the far spool  (else FAR_MOTOR_REVERSED = true).
//   2) Turn each spool by hand: "pulses" (home) and "far pulses" should both go up.
//   3) Zero, move exactly 30 cm with f:
//        COUNTS_PER_CM = pulses / 30,  FAR_COUNTS_PER_CM = far pulses / 30.
//   4) Hold f, then b: both lines stay tight and "lag" stays within about +/-1 cm.
//      Lag keeps growing -> FAR_COUNTS_PER_CM is off. Jittery -> lower SYNC_GAIN.
//   5) With the cat running, "last msg" should change constantly (V0, S, ...).
unsigned long testStopAtMs = 0;
int  testDrive = 0;            // f / b: power being driven through drive() (+ = toward your hand)
bool testTowardHome = false;   // the running test command pulls the cat toward home
unsigned long testTickMs = 0;

void testLoop(unsigned long now) {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    bool ran = true;
    bool blocked = false;      // asked to pull toward home while the IR already sees the cat
    if (s == "f")       { testDrive = testPwm; }
    else if (s == "b")  { if (catAtHome()) { blocked = true; ran = false; } else testDrive = -testPwm; }
    else if (s == "hw") { if (catAtHome()) { blocked = true; ran = false; }
                          else { testDrive = 0; encDir = -1; motorSpin(homeMotor, +1, testPwm); motorCoast(farMotor); } }
    else if (s == "hr") { testDrive = 0; encDir = 1;  motorSpin(homeMotor, -1, testPwm); motorCoast(farMotor); }
    else if (s == "fw") { testDrive = 0; farDir = 1;  motorSpin(farMotor, +1, testPwm);  motorCoast(homeMotor); }
    else if (s == "fr") { testDrive = 0; farDir = -1; motorSpin(farMotor, -1, testPwm);  motorCoast(homeMotor); }
    else {
      ran = false;
      if (s == "s") { testDrive = 0; brakeAll(); testStopAtMs = 0; testTowardHome = false; }
      else if (s == "z") {
        zeroCount();
        noInterrupts(); pulseTotal = 0; farTotal = 0; interrupts();
      }
      else if (s.length() > 0 && isDigit(s[0])) { testPwm = constrain(s.toInt(), 0, 255); }
    }
    if (blocked) {
      testDrive = 0;
      brakeAll();
      testStopAtMs = 0;
      testTowardHome = false;
      Serial.println(F("Home IR sees the cat - won't pull it further toward home"));
    }
    if (ran) {
      testStopAtMs = now + 500;
      testTowardHome = (s == "b" || s == "hw");
    }
    Serial.print(F("power = ")); Serial.println(testPwm);
  }

  // f / b run through drive() every tick, so the speed sensors keep the motors in step
  if (testDrive != 0 && now - testTickMs >= TICK_MS) {
    testTickMs = now;
    drive(testDrive, now);
  }

  if (testStopAtMs && (long)(now - testStopAtMs) >= 0) {
    testDrive = 0;
    brakeAll();
    testStopAtMs = 0;
    testTowardHome = false;
  }

  // pulling toward home and the IR now sees the cat: it's home, stop both motors
  if (testTowardHome && catAtHome()) {
    testDrive = 0;
    brakeAll();
    zeroCount();
    testStopAtMs = 0;
    testTowardHome = false;
    Serial.println(F("Home IR sees the cat - stopped both motors, position set to 0"));
  }

  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    Serial.print(F("pulses="));         Serial.print(readTotal());
    Serial.print(F("  far pulses="));   Serial.print(readFarTotal());
    Serial.print(F("  pos="));          Serial.print(positionCm(), 1);
    Serial.print(F("  far pos="));      Serial.print(farPositionCm(), 1);
    Serial.print(F("  lag="));          Serial.print(syncLagCm(), 1);
    Serial.print(F("  learned home/far=")); Serial.print((int)learnHome); Serial.print('/'); Serial.print((int)learnFar);
    Serial.print(F(" cm  home IR="));   Serial.print(catAtHome() ? F("SEES CAT") : F("clear"));
    Serial.print(F("  last msg from cat=")); Serial.println(lastLine);
  }
}

// ===================== Setup and loop =====================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  link.begin(LINK_BAUD);

  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ENCODER, INPUT);
  pinMode(PIN_HOME_IR, INPUT);
  brakeAll();
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER), onEncoder, RISING);
  pinMode(PIN_FAR_ENCODER, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_FAR_ENCODER), onFarEncoder, RISING);

  unsigned long now = millis();
  lastTickMs = lastMsgMs = seatStartMs = lastMoveMs = now;

#if TEST_MODE
  booting = false;
  mode = STOPPED;
  Serial.println(F("BURROW TEST MODE (two winches): f / b / hw / hr / fw / fr / s / z / number"));
#else
  Serial.println(F("Burrow: finding home..."));   // booting + seating = pull into the stop block
#endif
}

void loop() {
  unsigned long now = millis();

  readLink(now);
  endBursts(now);

#if TEST_MODE
  testLoop(now);
  return;
#endif

  if (now - lastTickMs < TICK_MS) return;
  lastTickMs = now;

  // stall tracking: did any pulse arrive since the last tick?
  unsigned long total = readTotal();
  if (total != lastTotal) { lastTotal = total; lastMoveMs = now; }

  // lost the cat? stop (but finish homing at power-up)
  if (!booting && mode != STOPPED && now - lastMsgMs > WATCHDOG_MS) {
    mode = STOPPED;
    Serial.println(F("! No messages from the cat - stopped"));
  }

  switch (mode) {
    case STOPPED:
      brakeAll();
      break;

    case VELOCITY: {
      float pos = positionCm();
      int p = cmdPower;
      if (p > 0 && pos >= TRACK_LENGTH_CM - END_MARGIN_CM) p = 0;   // far end
      if (p < 0 && catAtHome()) { zeroCount(); p = 0; }            // IR sees the cat: home, re-sync
      if (p < 0 && pos <= 0) p = 0;                                 // home by the count
      drive(p, now);
      break;
    }

    case GOING_HOME:
      updateHome(now);
      break;

    case GOING_TO: {                    // drive to the mark, then wait there
      float pos = positionCm();
      float err = gotoTargetCm - pos;   // + = the mark is further out
      if (gotoArrived && fabs(err) > GOTO_RESTART_CM) gotoArrived = false;
      if (!gotoArrived && fabs(err) <= GOTO_TOLERANCE_CM) {
        gotoArrived = true;
        Serial.print(F("Arrived at the ")); Serial.print(gotoTargetCm, 0); Serial.println(F(" cm mark"));
      }
      int p = 0;
      if (!gotoArrived) {
        int mag = (fabs(err) > GOTO_SLOW_CM) ? GOTO_PWM : GOTO_SLOW_PWM;
        p = (err > 0) ? mag : -mag;
      }
      if (p > 0 && pos >= TRACK_LENGTH_CM - END_MARGIN_CM) p = 0;   // far end
      if (p < 0 && catAtHome()) { zeroCount(); p = 0; }            // IR sees the cat: home
      if (p < 0 && pos <= 0) p = 0;
      drive(p, now);
      break;
    }
  }

  debugPrint(now);
}
