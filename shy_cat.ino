/*
  Shy Creature - CAT Arduino (Uno R3): the brain

  Rides on the gantry. Reads the ultrasonic eyes and the touch pad, runs the
  behaviour stack and trust, moves the tail and body servos, and sends motor
  orders to the burrow Arduino over ONE data wire.

  Behaviour stack (higher in the list overrides lower):
    1. Flee            - a lunge inside the comfort distance, or a touch before full trust
                         -> turn, run into the burrow, hide 2.4 s, trust - 1.5
    2. Accept petting  - a touch at full trust -> hold still, wag fast
    3. Keep distance   - hand within 50 cm -> PD control on (comfort - hand distance)
    4. Act like a cat  - no hand for 2 s -> settle at the IDLE_SPOT_CM mark, then sit, wander,
                         look around, swish its tail, pounce, and now and then nap in the burrow

  WIRING
    HC-SR04:     VCC -> 5V, Trig -> pin 4, Echo -> pin 3, GND -> GND
    TTP223:      VCC -> 5V, SIG -> pin 2, GND -> GND
    Tail servo:  signal -> A1, red -> buck OUT+ (6 V), brown -> GND
    Body servo:  signal -> A0, red -> buck OUT+ (6 V), brown -> GND
    Power:       9 V battery A -> barrel jack
                 9 V battery B -> buck converter IN (set OUT to 6 V BEFORE connecting servos)
    Link:        pin 1 (TX) -> burrow pin 4, and GND <-> burrow GND
    All grounds join: Arduino, buck OUT-, both servos, link.

  MESSAGES TO THE BURROW (one every 50 ms)
    V<n>  drive at power n (-255..255): + = toward your hand, - = toward home
    H<n>  go home at power n
    G<n>  go to the n cm mark (from home) and wait there
    S     stop
  The link uses this board's Serial port, so the Serial Monitor (19200 baud) shows exactly
  what is sent. Debug lines start with # so the burrow ignores them.
  If an upload ever fails, unplug the link wire from pin 1, upload, plug it back in.

  FIRST RUN: set TEST_MODE to 1 to check the sensors (Serial Monitor at 19200 baud).
*/

#include <Servo.h>

// The link to the burrow always leaves from pin 1 (TX).
// Uno R3: pin 1 is the Serial port, shared with USB (debug lines also go down the link, marked #).
// Uno R4: pin 1 is Serial1, separate from USB (debug lines stay on USB).
// This picks the right one automatically.
#if defined(ARDUINO_ARCH_RENESAS)
  #define LINK Serial1
#else
  #define LINK Serial
#endif

// ===================== Pins =====================
const int PIN_BODY_SERVO = A0;
const int PIN_TAIL_SERVO = A1;
const int PIN_TOUCH      = 2;
const int PIN_ECHO       = 3;
const int PIN_TRIG       = 4;
// pin 1 (TX) = link to the burrow

// ===================== Set-up switches =====================
#define TEST_MODE        0          // 1 = motor stays stopped, just print the sensors
#define PERSONALITY_CALM 0          // 0 = skittish (high P, low D), 1 = calm (lower P, more D)

const long LINK_BAUD   = 19200;     // must match the burrow
const int  TOUCH_LEVEL = HIGH;      // TTP223 reads HIGH when touched

// ===================== Motor orders (power 0-1) =====================
const float CREEP_POWER = 0.9;      // top power creeping toward you
const float HOME_POWER  = 0.9;      // calm walk home
const float FLEE_POWER  = 1.0;      // running away
// How long to keep saying "go home" before hiding / turning back out. The burrow stops the
// moment its IR sees the cat, so too long is harmless (it just waits inside a bit longer);
// too short and the cat turns back out before it gets home.
// Set for the 75 cm track: time a full trip home from the far end and add about 1 s.
const unsigned long FLEE_RUN_MS = 5000;   // full-power run home
const unsigned long WALK_RUN_MS = 8000;   // calm walk home (HOME_POWER)
// At power-up the cat doesn't know where it is, so it walks home first. It waits this long
// before starting, so the burrow is listening.
const unsigned long STARTUP_WAIT_MS = 500;

// ===================== PD gains: personality from gain =====================
// Output is motor power from 0 to 1. e.g. KP 0.08 -> 10 cm too close = 80% power.
#if PERSONALITY_CALM
const float KP = 0.04;      // power per cm of error
const float KD = 0.010;     // power per cm/s of hand speed
#else
const float KP = 0.08;
const float KD = 0.003;
#endif
const float DEADBAND_CM = 1.5;

// ===================== Servo angles =====================
const int BODY_FACE_HAND = 0;       // facing out, toward your hand
const int BODY_FACE_HOME = 180;     // facing the burrow
const int TAIL_TUCKED    = 30;      // scared / low trust
const int TAIL_UP        = 140;     // happy / full trust
// Being petted (touch pad on, full trust): fast wag between these two angles
const int WAG_LOW        = 45;
const int WAG_HIGH       = 135;
const unsigned long WAG_PERIOD_MS = 200;    // time for each swing (servo needs ~150 ms for 90 deg)
// Earning trust (comfort distance shrinking as your hand approaches patiently): slow sweep
const int SWEEP_LOW      = 60;
const int SWEEP_HIGH     = 120;
const unsigned long SWEEP_PERIOD_MS = 1500; // one full sweep there and back
const unsigned long SWEEP_HOLD_MS   = 500;  // keep sweeping this long after trust stops rising

// ===================== Trust and comfort (from the paper prototype) =====================
const float TRUST_MAX            = 5.0;
const float PET_TRUST            = 4.5;   // touching allowed from here
const float COMFORT_START_CM     = 24.0;  // comfort = 24 - 4 x trust
const float COMFORT_PER_TRUST    = 4.0;
const float COMFORT_PET_CM       = 1.0;
const float TRUST_GAIN_PER_SEC   = 0.45;
const float CALM_SPEED_CM_S      = 20.0;  // hand slower than this earns trust...
const float CALM_BAND_CM         = 5.0;   // ...while within 5 cm of the comfort edge
const float LUNGE_SPEED_CM_S     = 50.0;
const float LUNGE_COST           = 1.5;
const float TRUST_FORGET_PER_SEC = 0.1;   // forgets you when nobody's around (0 = never)
const float PET_HOLD_CM          = 5.0;   // at full trust: creeps to 5 cm, never backs away

// ===================== Sensing and timing =====================
const float DETECT_RANGE_CM          = 50.0;
const unsigned long ECHO_TIMEOUT_US  = 6000;
const unsigned long TICK_MS          = 50;
const unsigned long NO_HAND_HOME_MS  = 2000;  // no hand this long -> go out to the waiting spot
const float IDLE_SPOT_CM             = 55.0;  // the waiting spot: cm out from home (track is 75 cm)

// ===================== Idle: acting like a real cat when nobody's around =====================
// It picks a random action, does it, then picks another. A hand or a touch ends it at once.
const float IDLE_MIN_CM   = 20.0;               // wanders between these marks (cm from home)
const float IDLE_MAX_CM   = 65.0;
const unsigned long NAP_AFTER_MS = 45000;       // alone this long -> sometimes goes home for a nap
const unsigned long NAP_MIN_MS   = 20000;       // nap length
const unsigned long NAP_MAX_MS   = 40000;
const float POUNCE_POWER  = 0.85;               // a quick dash forward...
const unsigned long POUNCE_MS = 300;            // ...this long
const int LOOK_MIN_DEG    = 25;                 // looking around: turns this far to the side...
const int LOOK_MAX_DEG    = 70;
const int LOOK_BACK_DEG   = 140;                // ...or sometimes glances back at the burrow
const unsigned long SWISH_PERIOD_MS = 2500;     // lazy tail swish (slower than the trust sweep)
// How often each action is picked (out of 100). Nap is extra, only after NAP_AFTER_MS alone.
const int CHANCE_SIT = 30, CHANCE_WANDER = 25, CHANCE_LOOK = 20, CHANCE_SWISH = 15;   // pounce = the rest
const unsigned long HIDE_MS          = 2400;
const unsigned long HOME_PAUSE_MS    = 500;
const unsigned long PET_RELEASE_MS   = 500;
const float BODY_SLOW_STEP_DEG       = 12;
const unsigned long TURN_SETTLE_MS   = 250;

// ===================== State =====================
enum State { STARTUP, ACTIVE, TURN_TO_HOME, RUN_HOME, HIDING, TURN_OUT, PETTING };
State state = STARTUP;        // first thing it does: walk home

Servo bodyServo;
Servo tailServo;

float trust = 0;
bool  fleeing = false;
bool  atHome = false;        // unknown until the start-up trip home

float rawBuf[3] = {999, 999, 999};
int   rawIdx = 0;
bool  handPresent = false;
float handCm = 999;
float approachSpeed = 0;     // cm/s, + = hand getting closer

float bodyAngle  = BODY_FACE_HAND;
float bodyTarget = BODY_FACE_HAND;
unsigned long bodyMovedMs = 0;
int tailWritten = -1;
bool touchedNow = false;            // touch pad right now
unsigned long lastTrustGainMs = 0;  // last time trust went up (comfort distance shrank)

// idle actions
enum IdleAct { IDLE_NONE, IDLE_SETTLE, IDLE_SIT, IDLE_WANDER, IDLE_LOOK, IDLE_SWISH, IDLE_POUNCE, IDLE_NAP };
IdleAct idleAct = IDLE_NONE;
unsigned long idleActStartMs = 0;   // when the current action started
unsigned long idleActMs = 0;        // how long it lasts
unsigned long idleSinceMs = 0;      // when it was last left alone
float idleSpotCm = IDLE_SPOT_CM;    // where it thinks it is (the last mark it asked for)
float idleTargetCm = IDLE_SPOT_CM;  // where it's walking to
int   lookPhase = 0;                // 0 turning away, 1 looking, 2 turning back
bool  napping = false;
unsigned long napUntilMs = 0;
int   idleTail = 0;                 // 0 = mood, 1 = lazy swish, 2 = tucked (napping), 3 = up (pounce)

unsigned long lastTickMs = 0, lastHandMs = 0, lastTouchMs = 0;
unsigned long runStartMs = 0, hideStartMs = 0, lastPrintMs = 0;
unsigned long startMs = 0;

// ===================== Link to the burrow =====================
void sendDrive(float power) {
  int v = (int)(power * 255);
  v = constrain(v, -255, 255);
  LINK.print('V');
  LINK.println(v);
  if (v > 0) atHome = false;
}

void sendGoTo(float cm) {
  LINK.print('G');
  LINK.println((int)cm);
  atHome = false;
}

void sendHome(float power) {
  LINK.print('H');
  LINK.println((int)(power * 255));
}

void sendStop() {
  LINK.println('S');
}

// ===================== Sensors =====================
bool isTouched() { return digitalRead(PIN_TOUCH) == TOUCH_LEVEL; }

float readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return 999;
  return us / 58.0;
}

float median3(float a, float b, float c) {
  float t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

void resetHand() {
  rawBuf[0] = rawBuf[1] = rawBuf[2] = 999;
  handPresent = false;
  approachSpeed = 0;
}

void updateHand(unsigned long now, float dt) {
  rawBuf[rawIdx] = readUltrasonicCm();
  rawIdx = (rawIdx + 1) % 3;
  float m = median3(rawBuf[0], rawBuf[1], rawBuf[2]);

  if (m <= DETECT_RANGE_CM) {
    if (!handPresent) {
      handCm = m;
      approachSpeed = 0;
    } else {
      float prev = handCm;
      handCm = 0.6 * m + 0.4 * handCm;
      float v = (prev - handCm) / dt;
      approachSpeed = 0.5 * v + 0.5 * approachSpeed;
    }
    handPresent = true;
    lastHandMs = now;
  } else {
    handPresent = false;
    approachSpeed = 0;
  }
}

float comfortCm() {
  if (trust >= PET_TRUST) return COMFORT_PET_CM;
  return COMFORT_START_CM - COMFORT_PER_TRUST * trust;
}

// ===================== Servos =====================
void setBodyTarget(int target, bool snap, unsigned long now) {
  bodyTarget = target;
  if (snap) {
    bodyAngle = target;
    bodyServo.write(target);
  }
  bodyMovedMs = now;
}

void updateBody(unsigned long now) {
  if (bodyAngle == bodyTarget) return;
  float diff = bodyTarget - bodyAngle;
  if (fabs(diff) <= BODY_SLOW_STEP_DEG) bodyAngle = bodyTarget;
  else bodyAngle += (diff > 0 ? BODY_SLOW_STEP_DEG : -BODY_SLOW_STEP_DEG);
  bodyServo.write((int)bodyAngle);
  bodyMovedMs = now;
}

bool bodyTurnDone(unsigned long now) {
  return bodyAngle == bodyTarget && now - bodyMovedMs >= TURN_SETTLE_MS;
}

void writeTail(int angle) {
  if (angle != tailWritten) {
    tailServo.write(angle);
    tailWritten = angle;
  }
}

// Tail shows mood:
//   being petted (touch pad on)            -> fast wag, WAG_LOW <-> WAG_HIGH (45 <-> 135)
//   scared (fleeing)                       -> tucked
//   earning trust (comfort shrinking)      -> slow sweep, SWEEP_LOW <-> SWEEP_HIGH
//   otherwise                              -> held higher the more it trusts you
void updateTail(unsigned long now) {
  bool earningTrust = (state == ACTIVE) && handPresent && lastTrustGainMs != 0
                      && (now - lastTrustGainMs < SWEEP_HOLD_MS);
  if (state == PETTING && touchedNow) {
    bool side = (now / WAG_PERIOD_MS) % 2;
    writeTail(side ? WAG_HIGH : WAG_LOW);
  } else if (fleeing) {
    writeTail(TAIL_TUCKED);
  } else if (earningTrust) {
    float phase = (now % SWEEP_PERIOD_MS) / (float)SWEEP_PERIOD_MS;   // 0..1 around the sweep
    float mid = (SWEEP_LOW + SWEEP_HIGH) / 2.0;
    float amp = (SWEEP_HIGH - SWEEP_LOW) / 2.0;
    writeTail((int)(mid + amp * sin(phase * 2 * PI)));
  } else if (state == ACTIVE && idleTail == 1) {          // idle: lazy swish
    float phase = (now % SWISH_PERIOD_MS) / (float)SWISH_PERIOD_MS;
    float mid = (SWEEP_LOW + SWEEP_HIGH) / 2.0;
    float amp = (SWEEP_HIGH - SWEEP_LOW) / 2.0;
    writeTail((int)(mid + amp * sin(phase * 2 * PI)));
  } else if (state == ACTIVE && idleTail == 2) {          // napping
    writeTail(TAIL_TUCKED);
  } else if (state == ACTIVE && idleTail == 3) {          // pounce
    writeTail(TAIL_UP);
  } else {
    writeTail(TAIL_TUCKED + (int)((TAIL_UP - TAIL_TUCKED) * trust / TRUST_MAX));
  }
}

// ===================== Behaviours =====================
// Flee and go home share one sequence: turn -> run home -> hide/pause -> turn back out
void startGoHome(bool flee, unsigned long now) {
  fleeing = flee;
  if (flee) {
    setBodyTarget(BODY_FACE_HOME, true, now);   // snap round and run at once
    runStartMs = now;
    state = RUN_HOME;
  } else {
    setBodyTarget(BODY_FACE_HOME, false, now);  // calm turn first, then walk
    state = TURN_TO_HOME;
  }
}

// ===================== Idle: acting like a real cat =====================
const char* idleName() {
  switch (idleAct) {
    case IDLE_NONE:   return "-";
    case IDLE_SETTLE: return "settle";
    case IDLE_SIT:    return "sit";
    case IDLE_WANDER: return "wander";
    case IDLE_LOOK:   return "look";
    case IDLE_SWISH:  return "swish";
    case IDLE_POUNCE: return "pounce";
    case IDLE_NAP:    return "nap";
  }
  return "?";
}

void startIdleAct(IdleAct a, unsigned long now) {
  idleAct = a;
  idleActStartMs = now;
  idleTail = 0;
  switch (a) {
    case IDLE_SETTLE:                  // after a visit: go back to the waiting spot
      idleTargetCm = IDLE_SPOT_CM;
      idleActMs = 8000;                // it doesn't know where the visit left it, so allow a full trip
      break;
    case IDLE_SIT:
      idleActMs = random(2000, 6000);
      break;
    case IDLE_WANDER:
      idleTargetCm = random((long)IDLE_MIN_CM, (long)IDLE_MAX_CM + 1);
      idleActMs = 2500 + (unsigned long)(fabs(idleTargetCm - idleSpotCm) * 150);
      break;
    case IDLE_LOOK:
      lookPhase = 0;
      setBodyTarget(random(100) < 25 ? LOOK_BACK_DEG : (int)random(LOOK_MIN_DEG, LOOK_MAX_DEG + 1), false, now);
      idleActMs = random(1000, 2500);  // how long it looks
      break;
    case IDLE_SWISH:
      idleTail = 1;
      idleActMs = random(2500, 5000);
      break;
    case IDLE_POUNCE:
      idleTail = 3;
      idleActMs = POUNCE_MS + 900;
      break;
    case IDLE_NAP:                     // walk home; the nap itself starts once it's back in ACTIVE
      napping = true;
      napUntilMs = 0;
      startGoHome(false, now);
      break;
    default:
      break;
  }
}

void pickNextIdle(unsigned long now) {
  if (now - idleSinceMs > NAP_AFTER_MS && random(100) < 35) { startIdleAct(IDLE_NAP, now); return; }
  long r = random(100);
  if (r < CHANCE_SIT)                                            startIdleAct(IDLE_SIT, now);
  else if (r < CHANCE_SIT + CHANCE_WANDER)                       startIdleAct(IDLE_WANDER, now);
  else if (r < CHANCE_SIT + CHANCE_WANDER + CHANCE_LOOK)         startIdleAct(IDLE_LOOK, now);
  else if (r < CHANCE_SIT + CHANCE_WANDER + CHANCE_LOOK + CHANCE_SWISH) startIdleAct(IDLE_SWISH, now);
  else if (idleSpotCm < IDLE_MAX_CM - 5)                         startIdleAct(IDLE_POUNCE, now);
  else                                                           startIdleAct(IDLE_SIT, now);
}

// Someone showed up (or it got touched): stop acting idle and face out again.
void endIdle(unsigned long now) {
  if (idleAct == IDLE_NONE && !napping) return;
  idleAct = IDLE_NONE;
  napping = false;
  idleTail = 0;
  if (bodyTarget != BODY_FACE_HAND) {
    setBodyTarget(BODY_FACE_HAND, false, now);
    resetHand();                       // readings taken while facing sideways are junk
  }
}

// One idle tick: sends exactly one order to the burrow.
void runIdle(unsigned long now) {
  unsigned long t = now - idleActStartMs;
  switch (idleAct) {
    case IDLE_NONE:                    // just left alone: settle at the waiting spot first
      idleSinceMs = now;
      startIdleAct(IDLE_SETTLE, now);
      sendGoTo(idleTargetCm);
      break;

    case IDLE_SETTLE:
    case IDLE_WANDER:                  // walk to the mark, then pick something else
      sendGoTo(idleTargetCm);
      if (t >= idleActMs) { idleSpotCm = idleTargetCm; pickNextIdle(now); }
      break;

    case IDLE_SIT:
    case IDLE_SWISH:                   // stay put (the tail does the swishing)
      sendGoTo(idleSpotCm);
      if (t >= idleActMs) pickNextIdle(now);
      break;

    case IDLE_LOOK:                    // turn away, look, turn back
      sendGoTo(idleSpotCm);
      if (lookPhase == 0 && bodyTurnDone(now)) { lookPhase = 1; idleActStartMs = now; }
      else if (lookPhase == 1 && t >= idleActMs) { lookPhase = 2; setBodyTarget(BODY_FACE_HAND, false, now); }
      else if (lookPhase == 2 && bodyTurnDone(now)) { resetHand(); pickNextIdle(now); }
      break;

    case IDLE_POUNCE:                  // quick dash, then freeze
      if (t < POUNCE_MS) sendDrive(POUNCE_POWER);
      else sendStop();
      if (t >= idleActMs) {
        idleSpotCm = constrain(idleSpotCm + 6, IDLE_MIN_CM, IDLE_MAX_CM);   // rough guess of how far it went
        pickNextIdle(now);
      }
      break;

    case IDLE_NAP:                     // back home after the walk: sleep, then wander out
      sendStop();
      idleTail = 2;
      if (napUntilMs == 0) napUntilMs = now + random(NAP_MIN_MS, NAP_MAX_MS);
      else if ((long)(now - napUntilMs) >= 0) {
        napping = false;
        idleSpotCm = 0;
        idleSinceMs = now;
        startIdleAct(IDLE_WANDER, now);
      }
      break;
  }
}

void runActive(unsigned long now, float dt, bool touched) {
  float comfort = comfortCm();

  // Looking around (idle): the eyes point sideways, so ignore them. Only a touch interrupts.
  if (idleAct == IDLE_LOOK) {
    if (!touched) { runIdle(now); return; }
    endIdle(now);
  }
  if (handPresent || touched) endIdle(now);   // someone's here: stop acting idle

  // 1. FLEE
  bool lunge    = handPresent && approachSpeed > LUNGE_SPEED_CM_S && handCm < comfort;
  bool startled = touched && trust < PET_TRUST;
  if (lunge || startled) {
    trust -= LUNGE_COST;
    if (trust < 0) trust = 0;
    startGoHome(true, now);
    sendHome(FLEE_POWER);
    return;
  }

  // 2. ACCEPT PETTING
  if (touched) {
    sendStop();
    lastTouchMs = now;
    state = PETTING;
    return;
  }

  // 3. KEEP DISTANCE
  if (handPresent) {
    if (fabs(approachSpeed) < CALM_SPEED_CM_S && fabs(comfort - handCm) < CALM_BAND_CM) {
      if (trust < TRUST_MAX) lastTrustGainMs = now;   // comfort distance is shrinking
      trust += TRUST_GAIN_PER_SEC * dt;
      if (trust > TRUST_MAX) trust = TRUST_MAX;
    }

    float target = (trust >= PET_TRUST) ? PET_HOLD_CM : comfort;
    float err = target - handCm;                 // + = hand too close
    float power = 0;
    if (fabs(err) > DEADBAND_CM) {
      float u = KP * err + KD * approachSpeed;   // + = needs to back away
      float mag = fabs(u);
      if (u > 0) { if (mag > 1.0) mag = 1.0;               power = -mag; }  // back away
      else       { if (mag > CREEP_POWER) mag = CREEP_POWER; power = mag; }  // creep closer
      if (trust >= PET_TRUST && power < 0) power = 0;  // trusts you: holds still
    }
    sendDrive(power);
    return;
  }

  // 4. NOBODY AROUND: act like a cat (settle at the waiting spot, then idle actions)
  if (now - lastHandMs > NO_HAND_HOME_MS) {
    trust -= TRUST_FORGET_PER_SEC * dt;
    if (trust < 0) trust = 0;
    runIdle(now);
  } else {
    sendStop();
  }
}

// ===================== Debug (lines start with # so the burrow ignores them) =====================
const char* stateName() {
  switch (state) {
    case STARTUP:      return "STARTUP";
    case ACTIVE:       return "ACTIVE";
    case TURN_TO_HOME: return "TURN_HOME";
    case RUN_HOME:     return fleeing ? "FLEE" : "WALK_HOME";
    case HIDING:       return "HIDING";
    case TURN_OUT:     return "TURN_OUT";
    case PETTING:      return "PETTING";
  }
  return "?";
}

void debugPrint(unsigned long now, bool touched) {
  if (now - lastPrintMs < 500) return;
  lastPrintMs = now;
  Serial.print(F("# "));        Serial.print(stateName());
  Serial.print(F(" hand="));
  if (handPresent) Serial.print(handCm, 1); else Serial.print(F("--"));
  Serial.print(F(" trust="));   Serial.print(trust, 2);
  Serial.print(F(" comfort=")); Serial.print(comfortCm(), 1);
  Serial.print(F(" touch="));   Serial.print(touched);
  Serial.print(F(" idle="));    Serial.println(idleName());
}

void testLoop(unsigned long now) {
  sendStop();
  if (now - lastPrintMs < 250) return;
  lastPrintMs = now;
  float d = readUltrasonicCm();
  Serial.print(F("# ultrasonic="));
  if (d >= 999) Serial.print(F("none")); else Serial.print(d, 1);
  Serial.print(F(" cm  touch="));
  Serial.println(isTouched() ? F("YES") : F("no"));
}

// ===================== Setup and loop =====================
void setup() {
  Serial.begin(LINK_BAUD);   // Serial Monitor (and the link itself on an Uno R3)
  LINK.begin(LINK_BAUD);     // the link on pin 1

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_TOUCH, INPUT);
  randomSeed(analogRead(A2));   // A2 is unconnected: electrical noise makes each run different

  bodyServo.attach(PIN_BODY_SERVO);
  tailServo.attach(PIN_TAIL_SERVO);
  bodyServo.write(BODY_FACE_HAND);
  writeTail(TAIL_TUCKED);
  delay(500);

  unsigned long now = millis();
  lastHandMs = lastTickMs = startMs = now;
  Serial.println(F("# Cat ready - walking home first so it knows where it is"));
}

void loop() {
  unsigned long now = millis();
  if (now - lastTickMs < TICK_MS) return;
  float dt = (now - lastTickMs) / 1000.0;
  if (dt > 0.2) dt = 0.2;
  lastTickMs = now;

#if TEST_MODE
  testLoop(now);
  return;
#endif

  bool touched = isTouched();
  touchedNow = touched;
  updateHand(now, dt);
  updateBody(now);

  // Exactly one message to the burrow every tick (it stops if it hears nothing for 300 ms)
  switch (state) {
    case STARTUP:
      // a stop first clears the burrow's "already home" memory, then the walk home starts
      sendStop();
      if (now - startMs >= STARTUP_WAIT_MS) startGoHome(false, now);
      break;

    case TURN_TO_HOME:
      sendStop();
      if (bodyTurnDone(now)) { runStartMs = now; state = RUN_HOME; }
      break;

    case RUN_HOME:
      sendHome(fleeing ? FLEE_POWER : HOME_POWER);
      if (now - runStartMs >= (fleeing ? FLEE_RUN_MS : WALK_RUN_MS)) {
        atHome = true;
        hideStartMs = now;
        state = HIDING;
      }
      break;

    case HIDING:
      sendStop();
      if (now - hideStartMs >= (fleeing ? HIDE_MS : HOME_PAUSE_MS)) {
        setBodyTarget(BODY_FACE_HAND, false, now);
        state = TURN_OUT;
      }
      break;

    case TURN_OUT:
      sendStop();
      if (bodyTurnDone(now)) {
        fleeing = false;
        resetHand();               // readings taken while turned away are junk
        lastHandMs = now;
        state = ACTIVE;
      }
      break;

    case PETTING:
      sendStop();
      if (touched) lastTouchMs = now;
      else if (now - lastTouchMs > PET_RELEASE_MS) state = ACTIVE;
      break;

    case ACTIVE:
      runActive(now, dt, touched);
      break;
  }

  updateTail(now);
  debugPrint(now, touched);
}
