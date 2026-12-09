// Arduino Motor Shield Rev3 – two linear actuators (Actuonix P16-S) driven by
// the pixel errors of the laser spot in the camera image.
// Serial: 9600 baud, line ending "New Line".
//
// Axes (image axes, not the physical orientation of the actuators):
//   x: Channel B (shield's B terminals, pins 13 / 11 / 8)
//   y: Channel A (shield's A terminals, pins 12 / 3 / 9)
//
// Input (one per line):
//   <error_x> <error_y>  errors in pixels, integer or decimal, e.g. "200 -35.7"
//                        both axes move at the same time
//   <error_x>            x only, e.g. "-35.7" (same protocol as the single-axis
//                        sketch actuator_control_error2); the y motor is stopped
//   s                    stop both motors immediately
//   Manual moves (same commands as motor_hold_2motors), A = x motor, B = y motor:
//   A e5000              extend A (x) for 5000 ms at PWM 255
//   B r4000 200          retract B (y) for 4000 ms at PWM 200
//   A e500, B r300       both motors together
//                        (lower case and "A r 2000" with a space also work;
//                         at most MAX_MANUAL_MS per move)
//   A line starting with a number is an error command, a line starting with
//   A or B a manual move, so the two can never be confused.
//   For each axis:
//     |error| <= DEADBAND   -> no movement
//     error >  DEADBAND     -> move in that axis' POSITIVE_DIR
//     error < -DEADBAND     -> move in the opposite direction
//
// Pulse length per axis (always at full speed):
//   Model of one pulse:  dx = GAIN_PX_PER_MS * (t - DEADZONE_MS)
//   Pulse for an error:  t  = DEADZONE_MS + LOOP_GAIN * |error| / GAIN_PX_PER_MS
//   rounded to whole ms and limited to MAX_PULSE_MS.
//   LOOP_GAIN is the fraction of the error corrected per step
//   (stable for 0 < LOOP_GAIN < 2; 0.5 is a safe start, 1 = whole error in one step).
//
// Replies (one per line, meant to be parsed by a program):
//   READY                 sent once after reset (opening the serial port resets the Uno)
//   OK x r 154 y e 80     two errors: pulses started, direction and duration ms per axis
//   OK x r 154 y none     ... "none" for an axis inside its deadband
//   OK x none y none      both inside the deadband, both motors are off (no DONE follows)
//   OK r 154 / OK none    reply to a single error (x only)
//   DONE                  all pulses of the last command have ended, motors are off
//   STOPPED               reply to "s", both motors are off
//   A Extending 5000 ms @ 255     manual move started (one line per motor,
//   B Retracting 4000 ms @ 200    same format as motor_hold_2motors)
//   A DONE                manual move of that motor has ended (brake on)
//   ERR <reason>          line rejected, nothing was changed
//
// Notes:
//   - A new error line replaces all running pulses (manual ones too). Only the
//     last command sends DONE. A command with no pulse at all stops both motors
//     (no DONE follows).
//   - A manual line replaces the running pulse of the motors it names; the
//     other motor keeps going. A pending error-command DONE is cancelled.
//   - Every pulse, manual or not, ends with the brake on.
//   - If a new pulse reverses the direction of a running motor, that motor
//     stops for REVERSE_PAUSE ms first, to protect the gearbox.

// ---------------- settings ----------------
struct Axis {
  char name;                           // 'x' or 'y'
  char motor;                          // 'A' or 'B': name in manual commands (as motor_hold)
  byte directionPin;
  byte pwmPin;
  byte brakePin;
  char positiveDir;                    // direction for error > 0: 'r' retract, 'e' extend
  float deadband;                      // px, |error| <= deadband -> no movement
  float gainPxPerMs;                   // px of laser movement per ms of pulse (measured)
  float deadzoneMs;                    // ms of each pulse that produce no movement (measured)
  float loopGain;                      // fraction of the error corrected per step
  unsigned long maxPulseMs;            // ms, longest pulse

  // state
  bool running;
  unsigned long startTime;
  unsigned long runTime;               // length of the running pulse, ms
  char currentDirection;               // 'e', 'r', or 0 when stopped
  bool manual;                         // the running pulse is a manual move ("A DONE" at the end)
};

//                 name motor dir pwm brake  +dir  deadband gain   deadzone loop  max   state (stopped)
Axis axisX = {     'x', 'A',  13, 11, 8,     'r',  0.5,     0.043, 38.0,    0.3,  2000,  false, 0, 0, 0, false };  // measured
Axis axisY = {     'y', 'B',  12, 3,  9,     'r',  0.5,     0.0043, 38.0,    0.2,  2000,  false, 0, 0, 0, false };  // NOT measured
// axisY: positiveDir is a guess and the gain / deadzone are copied from x.
// If y moves away from the target instead of towards it, swap 'r' and 'e'.

const int SPEED = 255;                 // PWM, full speed
const int REVERSE_PAUSE = 50;          // ms stop before changing direction
const unsigned long MAX_MANUAL_MS = 30000;   // longest manual move (guards against typos)
// ------------------------------------------

// One parsed manual move (defined up here: the Arduino IDE puts the function
// prototypes before the first function, and they use this type).
struct ManualMove {
  Axis *axis;
  char direction;                      // 'e' or 'r'
  unsigned long durationMs;
  byte pwm;
};

bool waitingDone = false;              // the last command started a pulse; DONE not yet sent

char buf[48];                          // incoming line
byte bufLen = 0;
bool bufOverflow = false;              // line was longer than the buffer

void setup() {
  setupAxis(axisX);
  setupAxis(axisY);

  Serial.begin(9600);
  Serial.println("READY");
}

void loop() {
  // collect characters until end of line
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufOverflow) {
        Serial.println("ERR line too long");
      } else if (bufLen > 0) {
        buf[bufLen] = '\0';
        handleLine(buf);
      }
      bufLen = 0;
      bufOverflow = false;
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    } else {
      bufOverflow = true;              // ignore the rest of this line
    }
  }

  // stop each motor when its pulse time has passed; DONE when both are off
  checkPulseEnd(axisX);
  checkPulseEnd(axisY);
  if (waitingDone && !axisX.running && !axisY.running) {
    waitingDone = false;
    Serial.println("DONE");
  }
}

char *skipSpaces(char *p) {
  while (*p == ' ' || *p == '\t') p++;
  return p;
}

// Parse one number at p; returns false if there is none. *next is set to the
// first character after it.
bool parseNumber(char *p, double *value, char **next) {
  char *end;
  *value = strtod(p, &end);
  if (end == p || isnan(*value) || isinf(*value)) return false;
  *next = end;
  return true;
}

void handleLine(char *line) {
  char *p = skipSpaces(line);
  if (*p == '\0') return;              // empty line, ignore

  // stop command
  if (tolower(*p) == 's' && *skipSpaces(p + 1) == '\0') {
    stopMotor(axisX);
    stopMotor(axisY);
    waitingDone = false;
    Serial.println("STOPPED");
    return;
  }

  // manual move: starts with a motor letter (A / B)
  if (findAxis(*p) != NULL) {
    handleManual(p);
    return;
  }

  // parse one or two errors (integer or decimal)
  double errorX, errorY = 0;
  char *rest;
  if (!parseNumber(p, &errorX, &rest)) {
    rejectLine(line);
    return;
  }
  rest = skipSpaces(rest);
  bool twoAxes = (*rest != '\0');
  if (twoAxes) {
    if (!parseNumber(rest, &errorY, &rest) || *skipSpaces(rest) != '\0') {
      rejectLine(line);
      return;
    }
  }

  // direction and pulse length per axis (0 = inside the deadband)
  char dirX = pulseDirection(axisX, errorX);
  char dirY = twoAxes ? pulseDirection(axisY, errorY) : 0;
  unsigned long durationX = dirX ? pulseLength(axisX, errorX) : 0;
  unsigned long durationY = dirY ? pulseLength(axisY, errorY) : 0;

  // motors that get no pulse stop now
  if (!dirX) stopMotor(axisX);
  if (!dirY) stopMotor(axisY);

  // reversing while moving: stop briefly first (short blocking pause;
  // incoming characters wait in the serial buffer meanwhile)
  bool reverse = false;
  if (dirX && axisX.running && axisX.currentDirection != dirX) { stopMotor(axisX); reverse = true; }
  if (dirY && axisY.running && axisY.currentDirection != dirY) { stopMotor(axisY); reverse = true; }
  if (reverse) delay(REVERSE_PAUSE);

  // start both pulses together
  if (dirX) startMotor(axisX, dirX, durationX, SPEED);
  if (dirY) startMotor(axisY, dirY, durationY, SPEED);
  waitingDone = (dirX || dirY);

  // reply
  if (twoAxes) {
    Serial.print("OK x ");
    printPulse(dirX, durationX);
    Serial.print(" y ");
    printPulse(dirY, durationY);
    Serial.println();
  } else {
    Serial.print("OK ");
    printPulse(dirX, durationX);
    Serial.println();
  }
}

// ---------------- manual moves (motor_hold commands) ----------------

// Axis for a motor letter A / B (either case), or NULL.
Axis *findAxis(char c) {
  c = toupper(c);
  if (c == axisX.motor) return &axisX;
  if (c == axisY.motor) return &axisY;
  return NULL;
}

// Parse one move such as "A e5000 244" or "a r 2000"; false if malformed.
bool parseManual(char *text, ManualMove *move) {
  char *p = skipSpaces(text);
  move->axis = findAxis(*p);
  if (move->axis == NULL) return false;
  p = skipSpaces(p + 1);

  char action = tolower(*p);
  if (action != 'e' && action != 'r') return false;
  move->direction = action;
  p = skipSpaces(p + 1);

  if (!isdigit(*p)) return false;
  char *end;
  move->durationMs = strtoul(p, &end, 10);
  if (move->durationMs == 0) return false;
  if (*end != '\0' && *end != ' ' && *end != '\t') return false;
  p = skipSpaces(end);

  move->pwm = SPEED;                   // default when PWM is omitted
  if (*p != '\0') {
    if (!isdigit(*p)) return false;
    unsigned long value = strtoul(p, &end, 10);
    if (*skipSpaces(end) != '\0') return false;
    move->pwm = (value > 255) ? 255 : value;
  }
  return true;
}

// "A e5000" or "A e5000 244, B r4000 200": start the moves, reply per motor.
void handleManual(char *line) {
  char *second = strchr(line, ',');
  if (second != NULL) {
    *second = '\0';
    second++;
    if (strchr(second, ',') != NULL) { Serial.println("ERR too many commands"); return; }
  }

  ManualMove moves[2];
  byte count = 1;
  if (!parseManual(line, &moves[0])) { Serial.println("ERR bad command"); return; }
  if (second != NULL) {
    if (!parseManual(second, &moves[1])) { Serial.println("ERR bad command"); return; }
    if (moves[0].axis == moves[1].axis) { Serial.println("ERR same motor twice"); return; }
    count = 2;
  }
  for (byte i = 0; i < count; i++) {
    if (moves[i].durationMs > MAX_MANUAL_MS) {
      Serial.print("ERR longer than ");
      Serial.print(MAX_MANUAL_MS);
      Serial.println(" ms");
      return;
    }
  }

  // a manual move cancels the DONE of a running error command
  waitingDone = false;

  // reversing while moving: stop briefly first (as for error commands)
  bool reverse = false;
  for (byte i = 0; i < count; i++) {
    Axis *a = moves[i].axis;
    if (a->running && a->currentDirection != moves[i].direction) { stopMotor(*a); reverse = true; }
  }
  if (reverse) delay(REVERSE_PAUSE);

  for (byte i = 0; i < count; i++) {
    startMotor(*moves[i].axis, moves[i].direction, moves[i].durationMs, moves[i].pwm);
    moves[i].axis->manual = true;
  }
  for (byte i = 0; i < count; i++) {
    Serial.print(moves[i].axis->motor);
    Serial.print(moves[i].direction == 'e' ? " Extending " : " Retracting ");
    Serial.print(moves[i].durationMs);
    Serial.print(" ms @ ");
    Serial.println(moves[i].pwm);
  }
}

// --------------------------------------------------------------------

void rejectLine(char *line) {
  Serial.print("ERR not a number ");
  Serial.println(line);
}

// 'e' or 'r' for an error outside the deadband, 0 inside it.
char pulseDirection(Axis &axis, double error) {
  if (fabs(error) <= axis.deadband) return 0;
  char opposite = (axis.positiveDir == 'r') ? 'e' : 'r';
  return (error > 0) ? axis.positiveDir : opposite;
}

// Pulse length in ms for an error outside the deadband.
unsigned long pulseLength(Axis &axis, double error) {
  double t = axis.deadzoneMs + axis.loopGain * fabs(error) / axis.gainPxPerMs;
  if (t > axis.maxPulseMs) t = axis.maxPulseMs;
  return (unsigned long)(t + 0.5);     // round to whole ms
}

// "r 154" for a pulse, "none" for no pulse.
void printPulse(char direction, unsigned long duration) {
  if (!direction) {
    Serial.print("none");
    return;
  }
  Serial.print(direction);
  Serial.print(" ");
  Serial.print(duration);
}

void setupAxis(Axis &axis) {
  pinMode(axis.directionPin, OUTPUT);
  pinMode(axis.pwmPin, OUTPUT);
  pinMode(axis.brakePin, OUTPUT);
  stopMotor(axis);
}

void checkPulseEnd(Axis &axis) {
  if (axis.running && millis() - axis.startTime >= axis.runTime) {
    bool wasManual = axis.manual;
    stopMotor(axis);
    if (wasManual) {                   // manual moves report per motor, like motor_hold
      Serial.print(axis.motor);
      Serial.println(" DONE");
    }
  }
}

void startMotor(Axis &axis, char direction, unsigned long duration, int pwm) {
  digitalWrite(axis.brakePin, LOW);    // release brake
  digitalWrite(axis.directionPin, direction == 'e' ? HIGH : LOW);
  analogWrite(axis.pwmPin, pwm);
  axis.manual = false;                 // handleManual sets it again for manual moves
  axis.runTime = duration;
  axis.startTime = millis();
  axis.running = true;
  axis.currentDirection = direction;
}

void stopMotor(Axis &axis) {
  analogWrite(axis.pwmPin, 0);
  digitalWrite(axis.brakePin, HIGH);   // brake on for a sudden stop
  axis.running = false;
  axis.currentDirection = 0;
  axis.manual = false;
}
