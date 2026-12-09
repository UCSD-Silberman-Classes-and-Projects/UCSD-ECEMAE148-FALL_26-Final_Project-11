/*
  turret_nano.ino  -  Team 11 inspection robot turret (Arduino Nano)

  The "muscles" of the turret. The Pi (inspector node) sends one-line text commands
  over USB serial; the Nano moves the motors and replies when finished.

    Pi -> Nano                 Nano does                                   Nano replies
    HOME                       slowly turn into the mechanical stop,       READY
                               call that position known, go to straight
                               ahead, tilt level
    PAN 95                     pan to 95 deg (+ = left, 0 = straight)       DONE
    TILT 20                    tilt to 20 deg (+ = up, 0 = level)           DONE
    PAN 95 TILT 20             both at once                                DONE
    STATUS                     -                                           POS <pan> <tilt> <homed 0/1>
    RELEASE                    motors off to save battery (keeps position)  DONE
    SERVO 75                   (calibration) tilt servo to raw angle 0-180  # servo raw angle 75
    anything else              nothing                                     ERR <reason>

  Lines starting with '#' are just information for humans; the Pi ignores them.

  Pan:  NEMA 17 stepper, direct drive, through an L298N H-bridge (4 control pins).
        No position sensor: homing drives slowly into a mechanical stop and lets the
        motor skip steps against it. That's expected and harmless at low speed.
  Tilt: hobby servo.

  Libraries: AccelStepper (install from Library Manager), Servo (built in).
  Also runs on a Seeed XIAO ESP32-S3 (stand-in board): select "XIAO_ESP32S3", set
  Tools -> USB CDC On Boot -> Enabled, and install the ESP32Servo library. On the Pi it
  shows up as /dev/ttyACM0 instead of /dev/ttyUSB0. Its pins are set separately below.

  >>> CHECK BEFORE POWERING: the L298N does NOT limit motor current. Make sure the
  >>> supply voltage suits the motor's rated current / coil resistance (see team notes).
*/

#include <AccelStepper.h>
#if defined(ARDUINO_ARCH_ESP32)
  #include <ESP32Servo.h>                // ESP32 boards (XIAO ESP32-S3 stand-in)
#else
  #include <Servo.h>                     // Nano
#endif

// ============================== SETTINGS (fill in / tune on the real turret) ==============================
// Pins: L298N IN1..IN4 -> board pins. If the motor buzzes/jitters instead of turning, one coil's two wires
// are on the wrong OUT pair: each coil must be on OUT1+OUT2 or OUT3+OUT4.
#if defined(ARDUINO_ARCH_ESP32)
// XIAO ESP32-S3: use the pins as printed on the board (D0..D3 + D8). 3.3 V logic works with the L298N.
const int PIN_IN1 = D0;
const int PIN_IN2 = D1;
const int PIN_IN3 = D2;
const int PIN_IN4 = D3;
const int PIN_TILT_SERVO = D8;
#else
// Nano
const int PIN_IN1 = 8;
const int PIN_IN2 = 9;
const int PIN_IN3 = 10;
const int PIN_IN4 = 11;
const int PIN_TILT_SERVO = 6;
#endif

// Pan geometry
const float STEPS_PER_REV   = 200.0;   // 1.8 deg per step, direct drive (no gears)
const int   PAN_DIR         = 1;       // flip to -1 if "PAN 90" turns RIGHT (clockwise from above) instead of left
const float STOP_AT_DEG     = -180.0;  // where the mechanical stop is, measured from straight ahead (directly behind)
                                       //   (homing turns toward it, i.e. toward negative pan)
// The turret can turn almost a full circle, from just past the stop round to just before it.
// Angles the Pi asks for that fall on the far side of the stop are reached by going the other way round.
const float PAN_MIN_DEG     = STOP_AT_DEG + 5.0;     // never closer than 5 deg to the stop
const float PAN_MAX_DEG     = STOP_AT_DEG + 355.0;   // ...on either side of it
const float HOME_TRAVEL_DEG = 380.0;   // how far homing turns to be sure it reaches the stop

// Homing: false = "HOME" just takes the current direction as straight ahead (point the turret
// forward by hand before powering up). true = drive slowly into the hard stop to find it.
const bool  HOME_AGAINST_STOP = false;

// Pan speed (steps per second)
const float PAN_MAX_SPEED   = 80.0;    // steps/s (= 144 deg/s); 300 stalled the 5 V motor
const float PAN_ACCEL       = 100.0;   // gentle, so it doesn't skip steps
const float HOME_SPEED      = 80.0;    // slow and quiet into the stop
const bool  RELEASE_WHEN_IDLE = false; // true = also release after EVERY move. Keep false: the motors must hold
                                       // during a scan. The Pi sends RELEASE once a checkpoint is finished instead.

// Tilt servo
const int   TILT_LEVEL_ANGLE = 165;    // servo angle where the camera is level (measured on the turret)
const int   TILT_DIR         = -1;     // bigger servo angle = DOWN on our turret (measured): servo = 165 - tilt
const float TILT_MIN_DEG     = -15.0;  // down: servo 180 = the servo's own limit (the mount's bottom is further)
const float TILT_MAX_DEG     =  70.0;  // up: servo 95, 5 deg short of the top stop (servo 90)
const float SERVO_MS_PER_DEG = 3.0;    // rough servo speed, used to know when it has arrived

const long  BAUD = 115200;
// ==========================================================================================================

AccelStepper pan(AccelStepper::FULL4WIRE, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4);   // L298N: IN1/IN2 = coil A, IN3/IN4 = coil B
Servo tilt;

bool homed = false;
bool moving = false;               // a PAN/TILT command is in progress and DONE hasn't been sent
unsigned long servoDoneAt = 0;     // millis() when the servo should have arrived
float tiltNow = 0.0;
String line = "";

long degToSteps(float deg) { return lround(deg * STEPS_PER_REV / 360.0) * PAN_DIR; }
float stepsToDeg(long steps) { return steps * PAN_DIR * 360.0 / STEPS_PER_REV; }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Pan angle the Pi asked for -> the same direction within the turret's reachable range.
float panTarget(float deg) {
  while (deg < PAN_MIN_DEG) deg += 360.0;
  while (deg > PAN_MAX_DEG) deg -= 360.0;
  return clampf(deg, PAN_MIN_DEG, PAN_MAX_DEG);
}

void attachTilt() {
#if defined(ARDUINO_ARCH_ESP32)
  tilt.setPeriodHertz(50);              // standard 50 Hz servo signal
  tilt.attach(PIN_TILT_SERVO, 500, 2400);
#else
  tilt.attach(PIN_TILT_SERVO);
#endif
}

// Switch both motors off to save battery while driving between checkpoints: stepper coils off
// (~1 A saved), servo signal off (goes limp). The board still remembers where it is; the next
// PAN/TILT wakes both up. A hard knock while released can't be detected.
void releaseMotors() {
  pan.disableOutputs();
  if (tilt.attached()) tilt.detach();
  // Hold the signal pin LOW: a floating pin picks up noise, which a servo can read as
  // "go to the end" (seen on the turret: it drove itself all the way up).
  pinMode(PIN_TILT_SERVO, OUTPUT);
  digitalWrite(PIN_TILT_SERVO, LOW);
}
void releaseIdle() {                    // after a single move: only if RELEASE_WHEN_IDLE
  if (RELEASE_WHEN_IDLE) releaseMotors();
}

void setTilt(float deg) {
  if (!tilt.attached()) attachTilt();    // wake the servo up if it was released
  deg = clampf(deg, TILT_MIN_DEG, TILT_MAX_DEG);
  float change = fabs(deg - tiltNow);
  tiltNow = deg;
  tilt.write(TILT_LEVEL_ANGLE + TILT_DIR * (int)lround(deg));
  servoDoneAt = millis() + (unsigned long)(change * SERVO_MS_PER_DEG) + 150;
}

void doHome() {
  if (!HOME_AGAINST_STOP) {
    pan.enableOutputs();
    if (homed) {
      // Already know where straight ahead is (the board kept running while the Pi program restarted):
      // turn back to it instead of re-zeroing wherever the turret happens to point now.
      Serial.println(F("# already homed: turning back to straight ahead"));
      pan.moveTo(0);
      pan.runToPosition();
    } else {
      Serial.println(F("# homing: taking the current direction as straight ahead"));
      pan.setCurrentPosition(0);
    }
    setTilt(0);
    while ((long)(millis() - servoDoneAt) < 0) {}
    homed = true;
    releaseMotors();                     // idle until the first checkpoint
    Serial.println(F("READY"));
    return;
  }
  Serial.println(F("# homing: turning slowly into the stop"));
  pan.enableOutputs();
  pan.setMaxSpeed(HOME_SPEED);
  pan.setAcceleration(HOME_SPEED * 2);
  pan.setCurrentPosition(0);
  pan.moveTo(degToSteps(-HOME_TRAVEL_DEG));   // toward negative pan = toward the stop
  pan.runToPosition();                        // blocks; skips steps against the stop at the end
  pan.setCurrentPosition(degToSteps(STOP_AT_DEG));   // we now know where we are
  pan.setMaxSpeed(PAN_MAX_SPEED);
  pan.setAcceleration(PAN_ACCEL);
  pan.moveTo(0);                              // straight ahead
  pan.runToPosition();
  setTilt(0);
  while ((long)(millis() - servoDoneAt) < 0) {}
  homed = true;
  releaseIdle();
  Serial.println(F("READY"));
}

void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd.startsWith("#")) return;       // our own info lines echoed back by the host's serial port: ignore
  cmd.toUpperCase();

  if (cmd == "HOME") { moving = false; doHome(); return; }
  if (cmd == "RELEASE") { moving = false; releaseMotors(); Serial.println(F("DONE")); return; }
  if (cmd.startsWith("SERVO ")) {
    // Calibration only: move the tilt servo to a raw angle (0-180), ignoring the limits,
    // to find which angle is level and how far it can safely go up and down.
    int a = constrain(cmd.substring(6).toInt(), 0, 180);
    if (!tilt.attached()) attachTilt();
    tilt.write(a);              // stays powered until the next move finishes, so you can look at it
    Serial.print(F("# servo raw angle ")); Serial.println(a);
    return;
  }
  if (cmd == "STATUS") {
    Serial.print(F("POS ")); Serial.print(stepsToDeg(pan.currentPosition()), 1);
    Serial.print(' '); Serial.print(tiltNow, 1);
    Serial.print(' '); Serial.println(homed ? 1 : 0);
    return;
  }

  // PAN x / TILT y / PAN x TILT y : split into words, then read them in pairs
  String words[4];
  int n = 0, start = 0;
  while (start < (int)cmd.length() && n < 4) {
    int sp = cmd.indexOf(' ', start);
    if (sp < 0) sp = cmd.length();
    if (sp > start) words[n++] = cmd.substring(start, sp);
    start = sp + 1;
  }
  bool gotPan = false, gotTilt = false;
  float panDeg = 0, tiltDeg = 0;
  for (int k = 0; k + 1 < n; k += 2) {
    if (words[k] == "PAN")       { panDeg = words[k + 1].toFloat();  gotPan = true; }
    else if (words[k] == "TILT") { tiltDeg = words[k + 1].toFloat(); gotTilt = true; }
    else { Serial.print(F("ERR unknown command: ")); Serial.println(words[k]); return; }
  }
  if (n % 2 == 1) { Serial.println(F("ERR missing number")); return; }
  if (!gotPan && !gotTilt) { Serial.println(F("ERR nothing to do")); return; }
  if (gotPan && !homed)    { Serial.println(F("ERR not homed - send HOME first")); return; }

  if (gotPan) {
    pan.enableOutputs();
    pan.moveTo(degToSteps(panTarget(panDeg)));
  }
  if (gotTilt) setTilt(tiltDeg);
  moving = true;
}

void setup() {
  Serial.begin(BAUD);
  pan.setMaxSpeed(PAN_MAX_SPEED);
  pan.setAcceleration(PAN_ACCEL);
  attachTilt();
  setTilt(0);
  delay(600);                            // let the servo reach level, then release until the first command
  releaseMotors();
  Serial.println(F("# turret_nano ready - send HOME"));
}

void loop() {
  // 1. read characters; a full line = one command
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (line.length()) { handle(line); line = ""; } }
    else if (line.length() < 64) line += c;
  }
  // 2. keep the stepper moving (AccelStepper needs this called constantly)
  pan.run();
  // 3. when both motors have arrived, say so once
  if (moving && pan.distanceToGo() == 0 && (long)(millis() - servoDoneAt) >= 0) {
    moving = false;
    releaseIdle();
    Serial.println(F("DONE"));
  }
}
