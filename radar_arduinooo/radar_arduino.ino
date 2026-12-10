// Smart Radar - Scan, Lock & Track (smooth version) - Arduino Uno
// HC-SR04 + SG90 Servo
//
// How it works:
//   1) SEARCHING: servo sweeps back and forth until it finds an object.
//   2) LOCKED   : servo stays STILL while the object is in front of it.
//                 When the object drifts out of the beam, the servo turns slowly
//                 in the direction the object was moving (no left/right shaking).
//   3) If the object is lost, it searches near the last position first,
//      then goes back to a full sweep.
//
// Output (only while locked, only the locked object):
//   time_s,angle,distance_cm,stamp_ms
//   time_s      = how long the object has been MOVING, in seconds
//                 (starts at 0 when it starts moving, back to 0 when it stops)
//   angle       = servo angle = where the object was at that moment
//   distance_cm = object distance at that moment (-1 = not seen for a moment)
//   stamp_ms    = Arduino millis() at the moment the distance was measured
//                 (the GUI uses it for exact time steps instead of PC arrival time)
// Max range limited to 150 cm
//
// CHANGES in this version (fixes "object is still but move time keeps counting"):
//   - Motion is judged on the MEDIAN of the last 5 readings, not on one noisy reading
//   - Distance must stay beyond the threshold for MOVE_CONFIRM samples in a row
//   - The servo turning to follow the object no longer counts as movement
//     (the equations of motion use distance only)
//   - MOVE_THRESHOLD_CM 1.5 -> 3.0, STOP_DELAY_MS 600 -> 1000
//
// CHANGES in the previous version:
//   - Every row now carries stamp_ms (accurate time base for velocity / acceleration)
//   - Motion detection compares against an ANCHOR distance, so slow movements
//     (less than the threshold per sample) are no longer missed
//   - One data row per measurement (was one every ~120 ms) -> about 2x more samples
//   - CSV header now matches the real columns (the old one listed 2 columns that
//     were never sent)

#include <Servo.h>

// Debug: true = prints readable messages, false = CSV only for the GUI
const bool DEBUG = false;

// Pin Configuration
const int TRIG_PIN  = 9;
const int ECHO_PIN  = 10;
const int SERVO_PIN = 11;

// Sweep Settings
const int MIN_ANGLE = 5;
const int MAX_ANGLE = 175;
const int STEP = 2;

// Timing Settings
const int SETTLE_MS = 20;
const unsigned long SAMPLE_PERIOD_MS = 30;
const int SERVO_STEP_MS = 12;               // ms per degree when moving (higher = slower/smoother)

// Sensor Settings
const float MAX_DISTANCE_CM = 150.0;
const unsigned long TIMEOUT_US = 9000UL;    // ~154 cm round trip
const float SOUND_SPEED = 0.0343;           // cm/us

// Lock & Track Settings
const int   MIN_HITS = 2;                   // consecutive angles with echo needed to lock
const float SAME_OBJECT_TOL_CM = 15.0;      // reading within this of last distance = same object
const int   FOLLOW_DEG = 2;                 // degrees the servo turns per step while following
const int   SWEEP_LIMIT = 10;               // how far to follow in the last direction before trying the other side
const int   CENTER_BIAS = 3;                // extra degrees after re-finding the object, to center the beam on it
const int   CONFIRM_MISSES = 2;             // missed readings in a row before checking the sides
const int   REACQ_RANGE = 30;               // search +/- this many degrees around last angle

// Logging Settings
const unsigned long LOG_INTERVAL_MS = 40;   // loop takes ~45 ms, so this prints one row per measurement
const unsigned long RELOCK_GRACE_MS = 3000; // re-found within this time = same object, movement time keeps counting
const bool LOG_ONLY_WHEN_MOVING = false;    // true = print rows only while the object is moving

// Motion Detection Settings
const float MOVE_THRESHOLD_CM = 3.0;        // filtered distance change (from the anchor) bigger than this = movement
const int   MOVE_CONFIRM = 3;               // samples in a row beyond the threshold before movement starts
const unsigned long STOP_DELAY_MS = 1000;   // no change for this long = movement ended

Servo radarServo;
int servoAngle = MIN_ANGLE;                 // current servo position

enum State { SEARCHING, LOCKED };
State state = SEARCHING;

// Search state
int scanAngle = MIN_ANGLE;
int scanDir = 1;
int hitCount = 0;
int firstHitAngle = 0;
int lastHitAngle = 0;

// Lock state
int lockedAngle = 90;
float lastDistance = -1.0;                  // last valid distance of the locked object
float refDistance = -1.0;                   // anchor for motion detection (moves only when a change is detected)
int missCount = 0;
int searchDir = 1;                          // direction the object was last moving (+1 / -1)
int sweptDeg = 0;                           // degrees turned since the object was last seen
int sweepLeg = 0;                           // 0 = last direction, 1 = other side, 2 = give up

// Lock timing state
unsigned long lockStart = 0;                // when the current track started (time_s = 0)
bool haveTrack = false;
unsigned long lastSeenMs = 0;               // last time the object was actually seen
int lastSeenAngle = 0;
unsigned long lastLogMs = 0;

// Motion state
float recent[5];                            // last valid distances (for the median filter)
int recentN = 0;
int recentIdx = 0;
int moveVotes = 0;                          // samples in a row beyond the threshold
bool moving = false;
unsigned long moveStart = 0;
unsigned long lastMoveSeen = 0;

// ---------- Motion filter ----------
void resetRecent() {
  recentN = 0;
  recentIdx = 0;
  moveVotes = 0;
}

void pushRecent(float d) {
  recent[recentIdx] = d;
  recentIdx = (recentIdx + 1) % 5;
  if (recentN < 5) recentN++;
}

float medianRecent() {
  float t[5];
  for (int i = 0; i < recentN; i++) t[i] = recent[i];
  for (int i = 1; i < recentN; i++) {       // insertion sort (max 5 values)
    float k = t[i];
    int j = i - 1;
    while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; }
    t[j + 1] = k;
  }
  return t[recentN / 2];
}

// ---------- Servo ----------
// moves 1 degree at a time so the motion is smooth (no jumps)
void moveSmooth(int target) {
  target = constrain(target, MIN_ANGLE, MAX_ANGLE);
  while (servoAngle != target) {
    servoAngle += (target > servoAngle) ? 1 : -1;
    radarServo.write(servoAngle);
    delay(SERVO_STEP_MS);
  }
}

// ---------- Sensor ----------
float pingOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, TIMEOUT_US);
  if (duration == 0) return -1.0;

  float d = (duration * SOUND_SPEED) / 2.0;
  if (d > MAX_DISTANCE_CM) return -1.0;
  return d;
}

// median of up to 3 valid readings (a missed reading doesn't ruin the result)
float measureDistanceCm() {
  float v[3];
  int n = 0;
  for (int i = 0; i < 3; i++) {
    float d = pingOnce();
    if (d >= 0) v[n++] = d;
    delay(10);
  }

  if (n == 0) return -1.0;
  if (n == 1) return v[0];
  if (n == 2) return (v[0] + v[1]) / 2.0;

  if (v[0] > v[1]) { float t = v[0]; v[0] = v[1]; v[1] = t; }
  if (v[1] > v[2]) { float t = v[1]; v[1] = v[2]; v[2] = t; }
  if (v[0] > v[1]) { float t = v[0]; v[0] = v[1]; v[1] = t; }
  return v[1];
}

bool isSameObject(float d) {
  if (d < 0) return false;
  if (lastDistance < 0) return true;
  return fabs(d - lastDistance) <= SAME_OBJECT_TOL_CM;
}

// ---------- Output ----------
void printReading(float timeSec, int angle, float distance, unsigned long stampMs) {
  if (DEBUG) {
    Serial.print(distance < 0 ? "[MISSING] " : (moving ? "[MOVING] " : "[STILL] "));
    Serial.print("angle=");
    Serial.print(angle);
    Serial.print(" deg  move_time=");
    Serial.print(timeSec, 2);
    Serial.print(" s  t=");
    Serial.print(stampMs);
    Serial.print(" ms");
    if (distance >= 0) {
      Serial.print("  distance=");
      Serial.print(distance, 1);
      Serial.print(" cm");
    }
    Serial.println();
  } else {
    Serial.print(timeSec, 2);
    Serial.print(",");
    Serial.print(angle);
    Serial.print(",");
    Serial.print(distance, 1);
    Serial.print(",");
    Serial.println(stampMs);
  }
}

// ---------- Lock / Release ----------
void lockOn(int angle) {
  lockedAngle = constrain(angle, MIN_ANGLE, MAX_ANGLE);
  moveSmooth(lockedAngle);
  delay(SETTLE_MS);
  lastDistance = measureDistanceCm();
  refDistance = lastDistance;
  resetRecent();
  missCount = 0;
  hitCount = 0;
  unsigned long now = millis();
  if (!haveTrack || now - lastSeenMs > RELOCK_GRACE_MS) {
    lockStart = now;                        // new object
    haveTrack = true;
    moving = false;                         // movement time starts from 0
  }                                         // else: same object found again, time keeps counting
  lastSeenMs = now;
  lastSeenAngle = lockedAngle;
  lastLogMs = 0;
  sweptDeg = 0;
  sweepLeg = 0;
  state = LOCKED;

  if (DEBUG) {
    Serial.print(">>> LOCKED on object at angle=");
    Serial.print(lockedAngle);
    Serial.print(", distance=");
    Serial.print(lastDistance, 1);
    Serial.println(" cm");
  }
}

void releaseLock() {
  if (DEBUG) {
    Serial.print(">>> Object lost. Tracked for ");
    Serial.print((lastSeenMs - lockStart) / 1000.0, 2);
    Serial.print(" s, last seen at angle=");
    Serial.print(lastSeenAngle);
    Serial.print(", distance=");
    Serial.print(lastDistance, 1);
    Serial.println(" cm. Searching again...");
  }
  state = SEARCHING;
  lastDistance = -1.0;
  refDistance = -1.0;
  resetRecent();
  missCount = 0;
  hitCount = 0;
  scanAngle = constrain(lockedAngle, MIN_ANGLE, MAX_ANGLE);
}

// search near the last known angle for the same object
bool reacquire() {
  int from = max(MIN_ANGLE, lockedAngle - REACQ_RANGE);
  int to   = min(MAX_ANGLE, lockedAngle + REACQ_RANGE);

  for (int a = from; a <= to; a += STEP) {
    moveSmooth(a);
    delay(SETTLE_MS);
    float d = pingOnce();
    if (isSameObject(d)) {
      lockedAngle = a;
      lastDistance = d;
      return true;
    }
  }
  return false;
}

// ---------- SEARCHING ----------
void searchStep() {
  moveSmooth(scanAngle);
  delay(SETTLE_MS);

  unsigned long t0 = millis();
  float d = pingOnce();

  if (d >= 0) {
    if (hitCount == 0) firstHitAngle = scanAngle;
    lastHitAngle = scanAngle;
    hitCount++;
  }

  int next = scanAngle + scanDir * STEP;
  bool edge = (next > MAX_ANGLE || next < MIN_ANGLE);

  // object ended (or sweep reached the edge): lock on its center
  if (hitCount >= MIN_HITS && (d < 0 || edge)) {
    lockOn((firstHitAngle + lastHitAngle) / 2);
    return;
  }

  if (d < 0) hitCount = 0;

  if (edge) {
    scanDir = -scanDir;
    next = scanAngle + scanDir * STEP;
    hitCount = 0;
  }
  scanAngle = next;

  if (DEBUG) {
    Serial.print("[SEARCHING] angle=");
    Serial.println(scanAngle);
  }

  while (millis() - t0 < SAMPLE_PERIOD_MS) { }
}

// ---------- LOCKED ----------
void trackStep() {
  unsigned long t0 = millis();

  // 1) measure straight ahead - the servo does NOT move while the object is seen
  float d = measureDistanceCm();
  unsigned long tMeas = t0 + (millis() - t0) / 2;   // time in the middle of the 3 pings
  bool found = isSameObject(d);

  if (found) {
    missCount = 0;
    sweptDeg = 0;
    sweepLeg = 0;
  } else {
    missCount++;
    d = -1.0;

    // 2) object drifted out of the beam: turn slowly, ONE direction only
    if (missCount >= CONFIRM_MISSES) {
      int limit = (sweepLeg == 0) ? SWEEP_LIMIT : 2 * SWEEP_LIMIT;
      if (sweptDeg >= limit) {              // nothing this way: try the other side
        sweepLeg++;
        searchDir = -searchDir;
        sweptDeg = 0;
      }

      if (sweepLeg >= 2) {
        // both sides tried: wider search, then give up
        if (reacquire()) {
          found = true;
          d = lastDistance;
          tMeas = millis();
          missCount = 0;
          sweptDeg = 0;
          sweepLeg = 0;
        } else {
          releaseLock();
          return;
        }
      } else {
        int a = constrain(lockedAngle + searchDir * FOLLOW_DEG, MIN_ANGLE, MAX_ANGLE);
        if (a == lockedAngle) {
          sweptDeg = 1000;                  // servo at its end: switch side next time
        } else {
          moveSmooth(a);
          lockedAngle = a;
          sweptDeg += FOLLOW_DEG;
          delay(SETTLE_MS);

          float d2 = pingOnce();
          tMeas = millis();
          if (isSameObject(d2)) {
            found = true;
            d = d2;
            missCount = 0;
            sweptDeg = 0;
            sweepLeg = 0;
            // we found it at the edge of the beam: turn a bit more to center on it
            lockedAngle = constrain(lockedAngle + searchDir * CENTER_BIAS, MIN_ANGLE, MAX_ANGLE);
            moveSmooth(lockedAngle);
          }
        }
      }
    }
  }

  // motion detection: the MEDIAN of the last 5 readings must stay away from the
  // anchor by more than the threshold for MOVE_CONFIRM samples in a row. The anchor
  // only moves when a change is detected, so slow movements add up until they
  // cross the threshold. Servo turns are ignored (equations use distance only).
  bool changed = false;
  if (found) {
    pushRecent(d);
    float f = medianRecent();
    if (refDistance < 0) {
      refDistance = f;
    } else if (fabs(f - refDistance) > MOVE_THRESHOLD_CM) {
      moveVotes++;
      if (moveVotes >= MOVE_CONFIRM) {
        changed = true;
        refDistance = f;
        moveVotes = 0;
      }
    } else {
      moveVotes = 0;
    }
    lastDistance = d;
    lastSeenMs = t0;
    lastSeenAngle = lockedAngle;
  }

  if (changed) {
    if (!moving) {
      moving = true;
      moveStart = t0;
    }
    lastMoveSeen = t0;
  } else if (moving && (t0 - lastMoveSeen > STOP_DELAY_MS)) {
    moving = false;
    if (DEBUG) {
      Serial.print(">>> Movement ended, duration = ");
      Serial.print((lastMoveSeen - moveStart) / 1000.0, 2);
      Serial.println(" s");
    }
  }

  // log: at this angle, the object had been moving for this long, at this distance
  unsigned long moveTime = moving ? (t0 - moveStart) : 0;
  if (t0 - lastLogMs >= LOG_INTERVAL_MS) {
    lastLogMs = t0;
    if (!LOG_ONLY_WHEN_MOVING || moving) {
      printReading(moveTime / 1000.0, lockedAngle, d, tMeas);
    }
  }

  while (millis() - t0 < SAMPLE_PERIOD_MS) { }
}

// ---------- Arduino ----------
void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  Serial.begin(9600);

  radarServo.attach(SERVO_PIN);
  servoAngle = MIN_ANGLE;
  radarServo.write(servoAngle);
  delay(500);

  if (DEBUG) {
    Serial.println("=== Debug mode: Scan, Lock & Track ===");
    Serial.print("Servo attached on pin ");
    Serial.println(SERVO_PIN);
  } else {
    Serial.println("time_s,angle,distance_cm,stamp_ms");
  }
}

void loop() {
  if (state == SEARCHING) {
    searchStep();
  } else {
    trackStep();
  }
}