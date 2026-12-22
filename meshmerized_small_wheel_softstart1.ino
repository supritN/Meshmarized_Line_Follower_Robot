#include <EEPROM.h>

// =====================================================================
// MAZE SOLVER - SPEED VERSION
//
// Base: your tested code (black line on white, 90 degree maze).
// Added (everything else is unchanged):
//   1. Separate DRY RUN and SOLVE RUN profiles. The DRY profile is
//      exactly your tested values. Only the SOLVE profile is faster.
//   2. Steering headroom fix (SOLVE only, see pidStep()).
//   3. "Straight boost": speeds up on long straights only.
//   4. Less dead time at junctions (shorter settle delays, no stop
//      when the stored move is 'S').
//   5. Optional braking pulse at the end of a turn and optional fast
//      ADC (both OFF by default).
//   6. NEW: automatic track-colour adaptation (white line on black <->
//      black line on white, also in the middle of a run). See the
//      "AUTO TRACK COLOUR" section below. AUTO_POLARITY 0 switches it
//      off and gives back exactly the old fixed-colour behaviour.
//
// WHY THE PID DOES NOT NEED TO "TAKE" SHARP TURNS
// In this maze every corner is 90 degrees. Corners are not followed
// by the PID at all: the junction logic (creep -> decide -> pivot)
// handles them. So the PID only has to hold a straight line steadily.
// A well damped straight-line PID + a junction routine that costs
// little time is what gives speed.
//
// HOW TO TUNE THE SOLVE PROFILE (one change at a time):
//   a) Set SOLVE_KD to 0, raise SOLVE_KP until the robot just starts
//      to wobble steadily, then use about 60% of that value.
//   b) Raise SOLVE_KD until the wobble disappears (too high = motors
//      buzz / robot becomes twitchy).
//   c) Raise SOLVE_BASE_SPEED by 10-15 and repeat (b). Faster means
//      more distance per control step, so Kd usually has to rise.
//   d) Only after that, raise SOLVE_BOOST, then SOLVE_TURN_SPEED.
// Goal: the robot is settled and straight when it reaches a junction.
// An angled approach is what causes wrong junction decisions.
// =====================================================================

// =========================
// SETTINGS
// =========================

#define TRACK_COLOR 0
// 1 = BLACK line on WHITE background
// 0 = WHITE line on BLACK background
// (finish box is the same colour as the line)
// With AUTO_POLARITY 1 this is only the STARTING guess.

// =====================================================================
// AUTO TRACK COLOUR
//
// WHAT IT DOES
// The robot works out for itself whether the line is black or white,
// and switches when the track colour changes during the run
// (white line on black  <->  black line on white).
//
// HOW IT KNOWS
// The line is always the MINORITY. While following a normal line only
// 1 to 3 of the 8 sensors are on it and the other 5 to 7 see the
// background. If the colours swap and the robot still uses the old
// rule, it suddenly sees "line" on 5 to 7 sensors, and the REAL line
// shows up as one small block of 1 to 3 "off" sensors, away from the
// outer sensors. looksLikeOtherPolarity() tests for exactly that.
// Real junctions and the finish box do not look like this for long:
// a crossbar is passed within a few ms, and the finish box makes ALL
// 8 sensors agree (no gap).
//
// WHERE IT IS CHECKED (two places, both need the picture to PERSIST)
//  1. In handleJunction(): a colour change makes the old rule see
//     "arms" on both sides, so it triggers the junction routine. After
//     the normal creep + confirmation roll (130 ms) the robot checks:
//     did at least 60 % of the frames AND the last frame look like
//     the other colour? Then it was a colour change, not a junction:
//     flip, record NO move, make NO turn, carry on following the line.
//     A real junction has been passed by then, so it does not match.
//  2. In loop() while line following (backup, for example during the
//     lockout after a junction): the picture must hold for FLIP_MS
//     with at least 80 % matching frames.
//
// SAFETY
//  - After a flip, no new flip for FLIP_COOLDOWN_MS (no ping-pong).
//  - A flip never consumes a stored move and never writes to the path,
//    so the saved path stays valid.
//
// TURN IT OFF: AUTO_POLARITY 0 = fixed colour, exactly as before.
// =====================================================================

#define AUTO_POLARITY      1   // 1 = adapt to colour changes
#define AUTO_START_DETECT  1   // 1 = also pick the colour at power-up
#define FLIP_MS            40  // PID-path: how long the picture must hold
#define FLIP_COOLDOWN_MS   400 // no second flip within this time
#define FLIP_LINE_MAX      3   // widest line (in sensors) you expect to see.
                               // Raise to 4 only if your line often covers
                               // 4 sensors (very wide line / big skew).
#define FLIP_SETTLE_MS     100 // extra rolling time (max) when the picture
                               // after a junction is still unclear, for
                               // example a colour boundary that crosses the
                               // sensor bar at an angle

// The colour the robot is using right now (true = black line on white)
bool blackLine = (TRACK_COLOR == 1);

// =========================
// SENSOR PINS
// Leftmost sensor = index 0 = A7, rightmost = index 7 = A0
// =========================

const byte sensorPins[8] = {
  A7, A6, A5, A4,
  A3, A2, A1, A0
};

const int threshold[8] = {
  280, 250, 250, 400,
  400, 200, 300, 150
};

// =========================
// MOTOR DRIVER
// =========================

#define PWMA 5
#define AIN1 7
#define AIN2 8

#define PWMB 6
#define BIN1 9
#define BIN2 10

#define STBY 4

// =========================
// MODE SWITCH
// D2 LOW  (switch to GND) = DRY RUN
// D2 HIGH (switch open)   = SOLVE RUN
// Uses the internal pull-up, so it never floats.
// Read ONCE at startup.
// =========================

#define MODE_SWITCH 2
bool dryRun = true;

// =========================
// LED
// =========================

#define FINISH_LED 13

// =========================
// FIXED SETTINGS (same in both modes)
//
// CREEP_SPEED / CREEP_MS / FINISH_CONFIRM_MS are deliberately NOT
// part of the profiles. They decide how far the robot rolls after
// touching a junction so the axle ends up over its centre. Keeping
// them identical in both modes keeps that tuned geometry identical.
// =========================

int SEARCH_SPEED = 80;
int CREEP_SPEED  = 100;

// How long to roll forward after first touching a junction so the
// wheel axle ends up over the junction centre (depends on how far
// your sensor bar is in front of the axle).
#define CREEP_MS 30

// After creeping, the robot keeps rolling this long. If at least
// WIDE_MIN sensors see the line for this whole time, it is standing
// in the finish box (a real crossing has already ended by then).
// The finish box must be longer than the creep distance + this.
#define FINISH_CONFIRM_MS 100
#define WIDE_MIN 8

// No line for this long (and the line was centred) = dead end.
#define DEADEND_MS 120

// Safety timeout for any turn.
#define TURN_TIMEOUT_MS 1500

// =====================================================================
// PROFILES
// DRY  = your tested values (do not change if you want the mapping run
//        to behave exactly as before).
// SOLVE = the fast run. Values below are STARTING POINTS, not tested.
// =====================================================================

// ---------- DRY RUN (unchanged from your tested code) ----------
#define DRY_BASE_SPEED     150
#define DRY_MAX_SPEED      190
#define DRY_TURN_SPEED     120
#define DRY_KP             0.045
#define DRY_KD             0.24
#define DRY_BOOST          0      // 0 = no straight boost
#define DRY_SETTLE_MS      30     // pause after stopping / after a turn
#define DRY_LOCKOUT_MS     200    // ignore new junctions this long after one
#define DRY_STEER_SHIFT    0      // 0 = original clipping behaviour
#define DRY_TURN_BRAKE_MS  0

// ---------- SOLVE RUN (faster) ----------
#define SOLVE_BASE_SPEED     200
#define SOLVE_MAX_SPEED      255  // keep >= BASE + BOOST, with headroom
#define SOLVE_TURN_SPEED     130
#define SOLVE_KP             0.05
#define SOLVE_KD             0.35 // more speed -> more damping needed
#define SOLVE_BOOST          45   // extra PWM added on long straights
#define SOLVE_SETTLE_MS      15   // shorter pauses = less dead time
#define SOLVE_LOCKOUT_MS     150  // faster robot -> shorter lockout in
                                  // time still covers the same distance
#define SOLVE_STEER_SHIFT    1
#define SOLVE_TURN_BRAKE_MS  0    // try 10-15 if turns overshoot

// ---------- STRAIGHT BOOST SETTINGS ----------
// Boost is added only while the robot has been running with a small
// position error for a while. It grows linearly from 0 to BOOST over
// BOOST_RAMP_MS. Any larger error (wobble, approach to a junction
// that is not straight) drops it back to 0 instantly. Result: long
// straights are fast, short segments between close junctions stay
// at the controlled base speed (where a straight approach matters).
#define BOOST_ERR_LIMIT 700   // "small error" = within this (1000 = one
                              // sensor spacing)
#define BOOST_RAMP_MS   1500

// ---------- OPTIONAL: FASTER SENSOR LOOP (SOLVE only) ----------
// 1 = set the ADC clock prescaler to 32 so reading 8 sensors takes
// less time (default is 128, about 0.9 ms for 8 reads). The PID
// derivative is computed per loop, so a faster loop weakens it:
// raise SOLVE_KD if you turn this on and retune.
#define FAST_ADC_IN_SOLVE 0

// =========================
// ACTIVE SETTINGS (filled by applyProfile() in setup)
// =========================

int   BASE_SPEED;
int   MAX_SPEED;
int   TURN_SPEED;
float Kp;
float Kd;
int   BOOST_MAX;
int   settleMs;
int   lockoutMs;
bool  steerShift;
int   turnBrakeMs;

void applyProfile(bool dry) {

  if (dry) {

    BASE_SPEED  = DRY_BASE_SPEED;
    MAX_SPEED   = DRY_MAX_SPEED;
    TURN_SPEED  = DRY_TURN_SPEED;
    Kp          = DRY_KP;
    Kd          = DRY_KD;
    BOOST_MAX   = DRY_BOOST;
    settleMs    = DRY_SETTLE_MS;
    lockoutMs   = DRY_LOCKOUT_MS;
    steerShift  = DRY_STEER_SHIFT;
    turnBrakeMs = DRY_TURN_BRAKE_MS;

  } else {

    BASE_SPEED  = SOLVE_BASE_SPEED;
    MAX_SPEED   = SOLVE_MAX_SPEED;
    TURN_SPEED  = SOLVE_TURN_SPEED;
    Kp          = SOLVE_KP;
    Kd          = SOLVE_KD;
    BOOST_MAX   = SOLVE_BOOST;
    settleMs    = SOLVE_SETTLE_MS;
    lockoutMs   = SOLVE_LOCKOUT_MS;
    steerShift  = SOLVE_STEER_SHIFT;
    turnBrakeMs = SOLVE_TURN_BRAKE_MS;
  }
}

// =========================
// PID STATE
// =========================

long lastError = 0;

// =========================
// PATH
// =========================

#define MAX_PATH 150

char path[MAX_PATH];
int pathLength = 0;
int solveIndex = 0;

// =========================
// STATE
// =========================

unsigned long lastEventTime = 0;
unsigned long lostStart = 0;
bool lostActive = false;
unsigned long straightSince = 0;   // when the "small error" streak began
                                   // (0 = no streak). Used by the boost.

// ---- SOFT START (stops the front caster lifting) ----
// With the weight at the back, jumping straight to full speed from a
// standstill tips the robot back: the caster lifts, the sensors leave
// the line and the robot spins. So after power-up ONLY, the speed ramps
// from RAMP_START_SPEED up to the normal speed over RAMP_MS. It is not
// used anywhere else (not after turns, not at junctions).
//   Still lifts   -> RAMP_MS 500 or RAMP_START_SPEED 70
//   Starts too slow -> RAMP_MS 200 or RAMP_START_SPEED 110
unsigned long rampSince = 0;
#define RAMP_START_SPEED 90
#define RAMP_MS          300

// =========================
// EEPROM
// =========================

#define EEPROM_SIGNATURE 0x5A
#define EEPROM_SIGNATURE_ADDR 0
#define EEPROM_LENGTH_ADDR 1
#define EEPROM_PATH_ADDR 2

// =========================
// MOTOR CONTROL
// =========================

void leftMotor(int speed) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, speed);
  }
  else if (speed < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -speed);
  }
  else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }
}

void rightMotor(int speed) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, speed);
  }
  else if (speed < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -speed);
  }
  else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}

void motors(int left, int right) {

  digitalWrite(STBY, HIGH);

  leftMotor(left);
  rightMotor(right);
}

void stopMotors() {

  leftMotor(0);
  rightMotor(0);
}

// =========================
// SENSOR READING
// =========================

void readSensors(int raw[8], bool line[8]) {

  for (int i = 0; i < 8; i++) {

    raw[i] = analogRead(sensorPins[i]);

    if (blackLine)
      line[i] = raw[i] > threshold[i];
    else
      line[i] = raw[i] < threshold[i];
  }
}

int countOn(bool line[8]) {

  int n = 0;

  for (int i = 0; i < 8; i++) {
    if (line[i])
      n++;
  }

  return n;
}

// =========================
// AUTO TRACK COLOUR - helpers (explained near the top of the file)
// =========================

unsigned long flipSince = 0;       // start of the current "looks flipped"
                                   // window (0 = no window)
int flipFrames = 0;                // frames seen in that window
int flipHits = 0;                  // of those, frames that looked flipped
unsigned long lastFlipTime = 0;
bool everFlipped = false;
unsigned long lastWatch = 0;       // last time watchTrackColour() ran

// true if this frame looks like "the track colour changed":
//  - 5 to 7 sensors say "line" (the BACKGROUND, seen with the old rule)
//  - the 1 to 3 sensors that say "no line" form ONE block (the real
//    line) and that block does not touch the outer sensors 0 or 7
bool looksLikeOtherPolarity(bool line[8]) {

  int on = countOn(line);

  if (on < 8 - FLIP_LINE_MAX || on > 7)
    return false;

  int first = -1;
  int last  = -1;
  int off   = 0;

  for (int i = 0; i < 8; i++) {

    if (!line[i]) {

      off++;

      if (first < 0)
        first = i;

      last = i;
    }
  }

  if (last - first + 1 != off)       // gaps inside -> not one line
    return false;

  if (first < 1 || last > 6)         // touching the outer sensors
    return false;                    // -> more likely a junction / edge

  return true;
}

void resetFlipDetector() {

  flipSince = 0;
  flipFrames = 0;
  flipHits = 0;
}

bool flipAllowed() {

  return !everFlipped || (millis() - lastFlipTime > FLIP_COOLDOWN_MS);
}

void flipPolarity() {

  blackLine = !blackLine;

  everFlipped = true;
  lastFlipTime = millis();

  resetFlipDetector();

  lastError = 0;          // old error means nothing in the new colour
  straightSince = 0;      // boost starts again from zero
  lostActive = false;

  Serial.print("TRACK COLOUR -> ");
  Serial.println(blackLine ? "BLACK LINE" : "WHITE LINE");
}

// Called for every normal line-following frame (backup detector).
// Opens a window at the first "flipped looking" frame. When the window
// is FLIP_MS old, at least 80 % of its frames must have looked flipped.
void watchTrackColour(bool line[8]) {

  // a gap between calls means we were busy elsewhere (junction, turn):
  // old window data is no longer valid
  if (millis() - lastWatch > 10)
    resetFlipDetector();

  lastWatch = millis();

  bool evidence = looksLikeOtherPolarity(line);

  if (flipSince == 0) {

    if (!evidence)
      return;

    flipSince = millis();
    flipFrames = 0;
    flipHits = 0;
  }

  flipFrames++;

  if (evidence)
    flipHits++;

  if (millis() - flipSince >= FLIP_MS) {

    if (
      flipFrames >= 8 &&
      flipHits * 10 >= flipFrames * 8 &&
      flipAllowed()
    ) {

      flipPolarity();
      lastEventTime = millis();     // short lockout after the change

    } else {

      resetFlipDetector();
    }
  }
}

// At power-up: look at the raw readings for a moment. "High" means the
// sensor reads above its threshold (black surface). Few high sensors =
// black line on white; many high sensors = white line on black. Only
// switches when the picture is clear; otherwise TRACK_COLOR stays.
void detectStartColour() {

  int voteBlack = 0;
  int voteWhite = 0;

  for (int n = 0; n < 20; n++) {

    int high = 0;

    for (int i = 0; i < 8; i++) {

      if (analogRead(sensorPins[i]) > threshold[i])
        high++;
    }

    if (high >= 1 && high <= FLIP_LINE_MAX)
      voteBlack++;
    else if (high >= 8 - FLIP_LINE_MAX && high <= 7)
      voteWhite++;

    delay(2);
  }

  if (voteBlack >= 16)
    blackLine = true;
  else if (voteWhite >= 16)
    blackLine = false;

  Serial.print("START COLOUR: ");
  Serial.println(blackLine ? "BLACK LINE" : "WHITE LINE");
}

// =========================
// POSITION
// Weighted average of the sensor signals.
// 0 = line under the middle, negative = line to the left,
// positive = line to the right (1000 units = one sensor spacing).
// =========================

long getPosition(int raw[8]) {

  const long weights[8] = {
    -3500,
    -2500,
    -1500,
    -500,
     500,
    1500,
    2500,
    3500
  };

  long numerator = 0;
  long denominator = 0;

  for (int i = 0; i < 8; i++) {

    long signal;

    if (blackLine)
      signal = raw[i] - threshold[i];
    else
      signal = threshold[i] - raw[i];

    if (signal < 0)
      signal = 0;

    numerator += signal * weights[i];
    denominator += signal;
  }

  if (denominator == 0)
    return 0;

  return numerator / denominator;
}

// =========================
// PID LINE FOLLOWING (one step)
// =========================

void pidStep(int raw[8]) {

  long error = getPosition(raw);

  long derivative = error - lastError;

  float correction =
    Kp * error +
    Kd * derivative;

  // ---- straight boost ----
  // Only while the error stays small for a while. Long straight =
  // stable = safe to go faster. See BOOST_* settings above.
  int speedNow = BASE_SPEED;

  // soft start ramp (see SOFT START above)
  unsigned long since = millis() - rampSince;
  if (since < RAMP_MS)
    speedNow = RAMP_START_SPEED +
               (long)(BASE_SPEED - RAMP_START_SPEED) * since / RAMP_MS;

  if (BOOST_MAX > 0) {

    if (abs(error) < BOOST_ERR_LIMIT) {

      if (straightSince == 0)
        straightSince = millis();

      unsigned long held = millis() - straightSince;

      if (held > BOOST_RAMP_MS)
        held = BOOST_RAMP_MS;

      speedNow += (long)BOOST_MAX * held / BOOST_RAMP_MS;

    } else {

      straightSince = 0;     // wobble -> lose the boost at once
    }
  }

  // Positive error (line on the right) -> left wheel faster, right
  // wheel slower -> robot turns right.
  int leftSpeed  = speedNow + correction;
  int rightSpeed = speedNow - correction;

  // ---- steering headroom fix (SOLVE profile) ----
  // Problem with plain clipping: if the outer wheel wants more than
  // MAX_SPEED it is cut off while the inner wheel is not, so the
  // DIFFERENCE between the wheels (= how hard we steer) shrinks
  // exactly when strong steering is needed. Here we instead lower
  // BOTH wheels by the excess, so the requested steering difference
  // is kept and only the overall speed drops a little.
  if (steerShift) {

    int hi = max(leftSpeed, rightSpeed);

    if (hi > MAX_SPEED) {

      int excess = hi - MAX_SPEED;

      leftSpeed  -= excess;
      rightSpeed -= excess;
    }
  }

  leftSpeed  = constrain(leftSpeed,  -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  motors(leftSpeed, rightSpeed);

  lastError = error;
}

// =========================
// JUNCTION EDGE DETECTION
// A perpendicular arm must cover the two OUTERMOST sensors on a
// side, so normal wobble / curves do not trigger it.
// =========================

bool leftEdge(bool line[8]) {
  return line[0] && line[1];
}

bool rightEdge(bool line[8]) {
  return line[6] && line[7];
}

// =========================
// TURNS (two phase, sensor based)
// Phase 1: rotate until the centre sensors leave the line
//          (we start on the old line / crossbar, so stopping at the
//          first sight of a line would end the turn immediately)
// Phase 2: keep rotating until the centre sensors find a line
// Optional: a short opposite-direction pulse (turnBrakeMs) kills the
// spin momentum so a fast turn does not overshoot the line.
// =========================

void pivot(bool toLeft) {

  int raw[8];
  bool line[8];

  if (toLeft)
    motors(-TURN_SPEED, TURN_SPEED);
  else
    motors(TURN_SPEED, -TURN_SPEED);

  unsigned long t = millis();

  // Phase 1: leave the current line
  while (millis() - t < TURN_TIMEOUT_MS) {

    readSensors(raw, line);

    if (!(line[3] || line[4]))
      break;
  }

  // Phase 2: find the new line
  while (millis() - t < TURN_TIMEOUT_MS) {

    readSensors(raw, line);

    if (line[3] || line[4])
      break;
  }

  // optional braking pulse
  if (turnBrakeMs > 0) {

    if (toLeft)
      motors(TURN_SPEED, -TURN_SPEED);
    else
      motors(-TURN_SPEED, TURN_SPEED);

    delay(turnBrakeMs);
  }

  stopMotors();
  delay(settleMs);

  lastError = 0;
}

void turnLeft()  { pivot(true);  }
void turnRight() { pivot(false); }
void turnBack()  { pivot(true);  }   // spins ~180 deg to the line behind

// =========================
// PATH SIMPLIFICATION
// =========================

void simplifyPath() {

  if (pathLength < 3)
    return;

  char a = path[pathLength - 3];
  char b = path[pathLength - 2];
  char c = path[pathLength - 1];

  if (b != 'B')
    return;

  char result = 0;

  if (a == 'L' && c == 'L')
    result = 'S';

  else if (a == 'L' && c == 'S')
    result = 'R';

  else if (a == 'L' && c == 'R')
    result = 'B';

  else if (a == 'S' && c == 'L')
    result = 'R';

  else if (a == 'S' && c == 'S')
    result = 'B';

  else if (a == 'S' && c == 'R')
    result = 'L';

  else if (a == 'R' && c == 'L')
    result = 'B';

  else if (a == 'R' && c == 'S')
    result = 'L';

  else if (a == 'R' && c == 'R')
    result = 'S';

  if (result != 0) {

    pathLength -= 3;

    path[pathLength] = result;

    pathLength++;

    simplifyPath();
  }
}

// =========================
// ADD PATH
// =========================

void addPath(char move) {

  if (pathLength >= MAX_PATH)
    return;

  path[pathLength] = move;

  pathLength++;

  simplifyPath();
}

// =========================
// SAVE PATH
// =========================

void savePath() {

  EEPROM.update(
    EEPROM_SIGNATURE_ADDR,
    EEPROM_SIGNATURE
  );

  EEPROM.update(
    EEPROM_LENGTH_ADDR,
    pathLength
  );

  for (int i = 0; i < pathLength; i++) {

    EEPROM.update(
      EEPROM_PATH_ADDR + i,
      path[i]
    );
  }
}

// =========================
// LOAD PATH
// =========================

bool loadPath() {

  if (
    EEPROM.read(
      EEPROM_SIGNATURE_ADDR
    ) != EEPROM_SIGNATURE
  )
    return false;

  int length =
    EEPROM.read(
      EEPROM_LENGTH_ADDR
    );

  if (
    length <= 0 ||
    length > MAX_PATH
  )
    return false;

  pathLength = length;

  for (int i = 0; i < pathLength; i++) {

    path[i] =
      EEPROM.read(
        EEPROM_PATH_ADDR + i
      );
  }

  return true;
}

// =========================
// FINISH
// =========================

void finishRun() {

  stopMotors();

  if (dryRun)
    savePath();

  digitalWrite(FINISH_LED, HIGH);

  Serial.print("FINISH. Path: ");
  for (int i = 0; i < pathLength; i++)
    Serial.print(path[i]);
  Serial.println();

  while (true) {
    stopMotors();
  }
}

// =========================
// JUNCTION HANDLING
//
// 1. Remember which arms were seen at first touch
// 2. Creep forward so the axle is over the junction,
//    latching any arms seen on the way
// 3. Keep rolling for FINISH_CONFIRM_MS. If the sensors are
//    STILL (almost) all on the line -> FINISH BOX
// 4. Decide: left-hand rule (dry) or stored path (solve)
// 5. Stop only if we have to turn. In SOLVE with a stored 'S' the
//    robot just keeps rolling into the PID: no stop, no delay.
//    (DRY RUN always stops, exactly as in your tested code.)
// =========================

void handleJunction(bool line[8]) {

  bool left  = leftEdge(line);
  bool right = rightEdge(line);

  int raw[8];
  bool s[8];

  motors(CREEP_SPEED, CREEP_SPEED);

  // ---- creep phase ----
  unsigned long t = millis();

  while (millis() - t < CREEP_MS) {

    readSensors(raw, s);

    if (leftEdge(s))  left  = true;
    if (rightEdge(s)) right = true;
  }

  // ---- finish confirmation phase ----
  bool wideWholeTime = true;
  bool anySample = false;

#if AUTO_POLARITY
  int confirmFrames = 0;     // frames seen in the confirmation phase
  int confirmHits   = 0;     // of those, frames that looked like a
                             // colour change
#endif

  t = millis();

  while (millis() - t < FINISH_CONFIRM_MS) {

    readSensors(raw, s);
    anySample = true;

#if AUTO_POLARITY
    confirmFrames++;

    if (looksLikeOtherPolarity(s))
      confirmHits++;
#endif

    if (countOn(s) < WIDE_MIN)
      wideWholeTime = false;

    if (leftEdge(s))  left  = true;
    if (rightEdge(s)) right = true;
  }

  // final look with the axle over the junction
  readSensors(raw, s);
  bool straight = s[3] || s[4];

  if (anySample && wideWholeTime && countOn(s) >= WIDE_MIN) {

    finishRun();     // never returns
    return;
  }

#if AUTO_POLARITY
  // ---- was this a track COLOUR CHANGE instead of a junction? ----
  // After the 130 ms roll a real junction is behind the sensors. If
  // the frames STILL looked like "the other colour" (at least 60 % of
  // them, and the last one too), the robot is on a new colour, not at
  // a junction: flip, record nothing, turn nothing.
  bool flipNow =
    confirmFrames > 0 &&
    confirmHits * 10 >= confirmFrames * 6 &&
    looksLikeOtherPolarity(s);

  // A colour boundary that crosses the sensor bar at an ANGLE changes
  // the sensors one after another, so after 130 ms the picture can
  // still be half old / half new. If the last frame still shows 4 or
  // more "line" sensors (a real junction is normally down to 0 to 3
  // by now), keep rolling for up to FLIP_SETTLE_MS and decide when the
  // picture settles:
  //   10 frames in a row look like the other colour -> colour change
  //   25 frames in a row show 0 to 3 sensors        -> real junction
  if (!flipNow && countOn(s) >= 4) {

    int flipRun  = 0;
    int cleanRun = 0;

    unsigned long te = millis();

    while (millis() - te < FLIP_SETTLE_MS) {

      readSensors(raw, s);

      if (leftEdge(s))  left  = true;
      if (rightEdge(s)) right = true;

      if (looksLikeOtherPolarity(s)) {

        flipRun++;
        cleanRun = 0;

      } else {

        flipRun = 0;

        if (countOn(s) <= 3)
          cleanRun++;
        else
          cleanRun = 0;
      }

      if (flipRun >= 10) {
        flipNow = true;
        break;
      }

      if (cleanRun >= 25)
        break;
    }

    straight = s[3] || s[4];     // use the newest look
  }

  if (flipNow && flipAllowed()) {

    flipPolarity();

    Serial.println("(colour change, not a junction)");

    lastEventTime = millis();
    return;                // back to line following in the new colour
  }
#endif

  // ---- decide ----
  char move;

  if (dryRun) {

    if (left)
      move = 'L';
    else if (straight)
      move = 'S';       // only reachable when a right arm exists too
    else if (right)
      move = 'R';
    else
      move = 'B';

    addPath(move);

  } else {

    if (solveIndex < pathLength) {
      move = path[solveIndex];
      solveIndex++;
    } else {
      move = 'S';       // path finished, just keep following
    }
  }

  // ---- stop only when needed ----
  if (dryRun || move != 'S') {

    stopMotors();
    delay(settleMs);
  }

  Serial.print("JUNCTION ");
  Serial.println(move);

  if (move == 'L')
    turnLeft();
  else if (move == 'R')
    turnRight();
  else if (move == 'B')
    turnBack();
  // 'S' -> nothing to do, PID takes over

  lastError = 0;
  lastEventTime = millis();
  lostActive = false;
  straightSince = 0;       // boost starts from zero after every event
}

// =========================
// LOST LINE / DEAD END
// =========================

void deadEnd() {

  stopMotors();
  delay(settleMs);

  if (dryRun)
    addPath('B');

  Serial.println("DEAD END");

  turnBack();

  lostActive = false;
  lastEventTime = millis();
  straightSince = 0;
}

void handleLostLine() {

  if (!lostActive) {
    lostActive = true;
    lostStart = millis();
    straightSince = 0;
  }

  if (abs(lastError) >= 3000) {

    // Line was at the edge when lost -> spin back towards it
    if (lastError < 0)
      motors(-SEARCH_SPEED, SEARCH_SPEED);
    else
      motors(SEARCH_SPEED, -SEARCH_SPEED);

  } else {

    // Line was centred -> gap or dead end
    if (millis() - lostStart < DEADEND_MS)
      motors(SEARCH_SPEED, SEARCH_SPEED);
    else
      deadEnd();
  }
}

// =========================
// SETUP
// =========================

void setup() {

  Serial.begin(115200);

  for (int i = 0; i < 8; i++)
    pinMode(sensorPins[i], INPUT);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  pinMode(MODE_SWITCH, INPUT_PULLUP);

  pinMode(FINISH_LED, OUTPUT);

  digitalWrite(STBY, HIGH);
  digitalWrite(FINISH_LED, LOW);

  stopMotors();

  delay(200);

  dryRun = (digitalRead(MODE_SWITCH) == LOW);

  // pick DRY or SOLVE speeds / PID / timings
  applyProfile(dryRun);

#if AUTO_POLARITY && AUTO_START_DETECT
  detectStartColour();
#endif

#if FAST_ADC_IN_SOLVE
  if (!dryRun)
    ADCSRA = (ADCSRA & 0xF8) | 0x05;   // ADC prescaler 32
#endif

  if (dryRun) {

    pathLength = 0;
    solveIndex = 0;

    Serial.println("DRY RUN");

  } else {

    if (!loadPath()) {

      Serial.println("NO SAVED PATH");

      while (true) {

        digitalWrite(FINISH_LED, HIGH);
        delay(300);
        digitalWrite(FINISH_LED, LOW);
        delay(300);
      }
    }

    solveIndex = 0;

    Serial.println("SOLVE RUN");
  }

  delay(200);

  rampSince = millis();     // soft start from the very first move
}

// =========================
// LOOP
// =========================

void loop() {

  int raw[8];
  bool line[8];

  readSensors(raw, line);

  // 1. No line at all -> gap / dead end handling
  if (countOn(line) == 0) {

    handleLostLine();
    return;
  }

  lostActive = false;

  // 2. Perpendicular arm or finish box -> junction logic
  if (
    (leftEdge(line) || rightEdge(line)) &&
    (millis() - lastEventTime > (unsigned long)lockoutMs)
  ) {

    handleJunction(line);
    return;
  }

  // 3. Normal PID following
#if AUTO_POLARITY
  watchTrackColour(line);     // may flip the colour; pidStep then
#endif                        // already uses the new colour

  pidStep(raw);
}
