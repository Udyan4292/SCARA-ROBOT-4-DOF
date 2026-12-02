#include <AccelStepper.h>
#include <Servo.h>
#include <string.h>
#include <stdio.h>

// =====================================================
// SCARA ROBOT - SIMULTANEOUS, NON-BLOCKING HOMING
// =====================================================

// Motor STEP / DIR pins
AccelStepper J1(AccelStepper::DRIVER, 2, 5);
AccelStepper J2(AccelStepper::DRIVER, 3, 6);
AccelStepper Z (AccelStepper::DRIVER, 4, 7);

// Limit switches: COM -> GND, NO -> input, INPUT_PULLUP
const byte J1_LIMIT = 8;
const byte J2_LIMIT = 9;
const byte Z_LIMIT  = 10;
const byte SWITCH_PRESSED = LOW;
const unsigned long SWITCH_DEBOUNCE_MS = 25;
const unsigned long HOMING_INPUT_SETTLE_MS = 40;

// Confirmed homing directions
const int J1_SEEK_DIR = -1;  // Anticlockwise
const int J2_SEEK_DIR = +1;  // Reversed: observed to move toward the J2 home switch
const int Z_SEEK_DIR  = +1;  // Keep unchanged until physical direction is confirmed

// Homing distances
const long J1_MAX_SEEK = 50000;
const long J2_MAX_SEEK = 50000;
const long Z_MAX_SEEK  = 50000;

const long J1_SLOW_SEEK = 6250;
const long J2_SLOW_SEEK = 6250;
const long Z_SLOW_SEEK  = 6250;

// Backoff distances
const long J1_BACKOFF = 500;
const long J2_BACKOFF = 1100;
const long Z_BACKOFF  = 600;

// Homing speeds and accelerations
const float J1_HOME_SPEED = 200;
const float J2_HOME_SPEED = 800;
const float Z_HOME_SPEED  = 600;

const float J1_HOME_ACCEL = 100;
const float J2_HOME_ACCEL = 400;
const float Z_HOME_ACCEL  = 300;

// Output-shaft software limits (measured from each axis HOME zero).
// J1: 13.333333 pulses/degree; J2: 81.777778 pulses/degree.
// J1 +/-280 degrees; J2 +/-156 degrees at the robot joint output shafts.
const long J1_LIMIT_PULSES = 3733;
const long J2_LIMIT_PULSES = 12757;

// Gripper servo (MG90S signal on D11). It is attached on first G command.
const byte GRIPPER_SERVO_PIN = 11;
Servo gripperServo;
bool gripperAttached = false;
int gripperCurrentAngle = 90;

// Normal movement settings
float normalSpeed = 1000;
float normalAccel = 500;

bool homed = false;
bool homing = false;
bool moveDoneReported = true;
bool homingFailed = false;
bool homingInitialized = false;
unsigned long homingStartAt = 0;

char inputBuffer[32];
byte inputLength = 0;

enum HomePhase {
  HOME_IDLE,
  HOME_INITIAL_BACKOFF,
  HOME_FAST_SEEK,
  HOME_FAST_BACKOFF,
  HOME_SLOW_SEEK,
  HOME_FINAL_BACKOFF,
  HOME_DONE,
  HOME_FAILED
};

struct AxisHome {
  AccelStepper *motor;
  byte limitPin;
  int direction;
  long maxSeek;
  long slowSeek;
  long backoff;
  float speed;
  float acceleration;
  const char *name;
  HomePhase phase;

  // Non-blocking limit-switch debounce state.
  bool rawPressed;
  bool stablePressed;
  unsigned long rawChangedAt;
};

AxisHome axes[3] = {
  { &J1, J1_LIMIT, J1_SEEK_DIR, J1_MAX_SEEK, J1_SLOW_SEEK,
    J1_BACKOFF, J1_HOME_SPEED, J1_HOME_ACCEL, "J1", HOME_IDLE, false, false, 0 },
  { &J2, J2_LIMIT, J2_SEEK_DIR, J2_MAX_SEEK, J2_SLOW_SEEK,
    J2_BACKOFF, J2_HOME_SPEED, J2_HOME_ACCEL, "J2", HOME_IDLE, false, false, 0 },
  { &Z, Z_LIMIT, Z_SEEK_DIR, Z_MAX_SEEK, Z_SLOW_SEEK,
    Z_BACKOFF, Z_HOME_SPEED, Z_HOME_ACCEL, "Z", HOME_IDLE, false, false, 0 }
};

// Update a switch state without delay(). A raw transition must remain stable
// for SWITCH_DEBOUNCE_MS before it is accepted.
void updateSwitchState(AxisHome &a) {
  bool rawPressed = (digitalRead(a.limitPin) == SWITCH_PRESSED);

  if (rawPressed != a.rawPressed) {
    a.rawPressed = rawPressed;
    a.rawChangedAt = millis();
  }

  if (a.rawPressed != a.stablePressed &&
      (unsigned long)(millis() - a.rawChangedAt) >= SWITCH_DEBOUNCE_MS) {
    a.stablePressed = a.rawPressed;
  }
}

bool switchPressed(AxisHome &a) {
  return a.stablePressed;
}

void stopMotor(AccelStepper &motor) {
  // Immediately cancel the current target and stop issuing steps.
  motor.setCurrentPosition(motor.currentPosition());
}

void normalSettings() {
  J1.setMaxSpeed(normalSpeed);
  J1.setAcceleration(normalAccel);
  J2.setMaxSpeed(normalSpeed);
  J2.setAcceleration(normalAccel);
  Z.setMaxSpeed(normalSpeed);
  Z.setAcceleration(normalAccel);
}

void startAxisMove(AxisHome &a, long distance, float speed, float accel) {
  a.motor->setMaxSpeed(speed);
  a.motor->setAcceleration(accel);
  a.motor->moveTo(a.motor->currentPosition() + distance);
}

void startHomingAxes() {
  Serial.println(F("HOMING INPUTS AFTER SETTLE (LOW=pressed):"));

  for (byte i = 0; i < 3; i++) {
    AxisHome &a = axes[i];

    // Establish a clean debounce baseline after the input-settle interval.
    a.rawPressed = (digitalRead(a.limitPin) == SWITCH_PRESSED);
    a.stablePressed = a.rawPressed;
    a.rawChangedAt = millis();

    Serial.print(a.name);
    Serial.print(F(" switch="));
    Serial.println(a.stablePressed ? F("PRESSED") : F("RELEASED"));

    a.motor->setMaxSpeed(a.speed);
    a.motor->setAcceleration(a.acceleration);

    if (switchPressed(a)) {
      Serial.print(a.name);
      Serial.println(F(": switch already pressed; backing off"));
      startAxisMove(a, -(long)a.direction * a.backoff,
                    a.speed, a.acceleration);
      a.phase = HOME_INITIAL_BACKOFF;
    } else {
      Serial.print(a.name);
      Serial.println(F(": FAST SEEK started"));
      startAxisMove(a, (long)a.direction * a.maxSeek,
                    a.speed, a.acceleration);
      a.phase = HOME_FAST_SEEK;
    }
  }

  homingInitialized = true;
}

void beginHoming() {
  if (homing) {
    Serial.println(F("ERROR: HOMING ALREADY IN PROGRESS"));
    return;
  }

  homed = false;
  homing = true;
  homingFailed = false;
  homingInitialized = false;
  homingStartAt = millis();
  moveDoneReported = true;

  for (byte i = 0; i < 3; i++) {
    stopMotor(*axes[i].motor);
    axes[i].phase = HOME_IDLE;
  }

  Serial.println();
  Serial.println(F("=============================="));
  Serial.println(F("SIMULTANEOUS HOMING STARTED"));
  Serial.println(F("J1, J2 AND Z START AFTER INPUT SETTLE"));
  Serial.println(F("SWITCH DEBOUNCE: 25 ms"));
  Serial.println(F("=============================="));
}

void failHoming(AxisHome &a, const char *reason) {
  Serial.print(F("HOMING FAILED: "));
  Serial.print(a.name);
  Serial.print(F(" - "));
  Serial.println(reason);

  for (byte i = 0; i < 3; i++) {
    stopMotor(*axes[i].motor);
    axes[i].phase = HOME_FAILED;
  }

  homing = false;
  homed = false;
  homingFailed = true;
  normalSettings();
  Serial.println(F("All axes stopped. Check switches/clearance, then HOME again."));
}

void printAxisPosition(AxisHome &a, const __FlashStringHelper *message) {
  Serial.print(a.name);
  Serial.print(F(": "));
  Serial.print(message);
  Serial.print(F(" position="));
  Serial.print(a.motor->currentPosition());
  Serial.print(F(" switch="));
  Serial.println(switchPressed(a) ? F("PRESSED") : F("RELEASED"));
}

void runOneHomingAxis(AxisHome &a) {
  if (a.phase == HOME_DONE || a.phase == HOME_FAILED || a.phase == HOME_IDLE) {
    return;
  }

  updateSwitchState(a);

  // Pause step generation while a switch transition is being debounced.
  // This prevents continued travel during a possible contact bounce.
  bool switchTransitionPending = (a.rawPressed != a.stablePressed);
  if (!switchTransitionPending) {
    a.motor->run();
  }

  switch (a.phase) {
    case HOME_INITIAL_BACKOFF:
      if (a.motor->distanceToGo() == 0) {
        // Wait for any physical switch release to pass the debounce interval.
        if (a.rawPressed != a.stablePressed) {
          break;
        }
        if (switchPressed(a)) {
          printAxisPosition(a, F("initial backoff failed to release switch"));
          failHoming(a, "switch did not release during initial backoff");
          return;
        }
        printAxisPosition(a, F("initial backoff complete; FAST SEEK"));
        startAxisMove(a, (long)a.direction * a.maxSeek,
                      a.speed, a.acceleration);
        a.phase = HOME_FAST_SEEK;
      }
      break;

    case HOME_FAST_SEEK:
      if (switchPressed(a)) {
        stopMotor(*a.motor);
        printAxisPosition(a, F("stable FAST limit detected; backing off"));
        startAxisMove(a, -(long)a.direction * a.backoff,
                      a.speed, a.acceleration);
        a.phase = HOME_FAST_BACKOFF;
      } else if (a.motor->distanceToGo() == 0) {
        failHoming(a, "switch not detected within fast seek distance");
      }
      break;

    case HOME_FAST_BACKOFF:
      if (a.motor->distanceToGo() == 0) {
        // Do not evaluate the old stable state while a release is debouncing.
        if (a.rawPressed != a.stablePressed) {
          break;
        }
        if (switchPressed(a)) {
          printAxisPosition(a, F("fast backoff ended with switch pressed"));
          failHoming(a, "switch did not release after fast seek");
          return;
        }
        printAxisPosition(a, F("fast backoff complete; SLOW SEEK"));
        startAxisMove(a, (long)a.direction * a.slowSeek,
                      a.speed / 4.0, a.acceleration / 4.0);
        a.phase = HOME_SLOW_SEEK;
      }
      break;

    case HOME_SLOW_SEEK:
      if (switchPressed(a)) {
        stopMotor(*a.motor);
        printAxisPosition(a, F("stable SLOW limit detected; final backoff"));
        startAxisMove(a, -(long)a.direction * a.backoff,
                      a.speed / 4.0, a.acceleration / 4.0);
        a.phase = HOME_FINAL_BACKOFF;
      } else if (a.motor->distanceToGo() == 0) {
        failHoming(a, "switch not detected within slow seek distance");
      }
      break;

    case HOME_FINAL_BACKOFF:
      if (a.motor->distanceToGo() == 0) {
        // Confirm the released state is stable before establishing zero.
        if (a.rawPressed != a.stablePressed) {
          break;
        }
        if (switchPressed(a)) {
          printAxisPosition(a, F("final backoff ended with switch still pressed"));
          failHoming(a, "switch did not release after final backoff");
          return;
        }

        a.motor->setCurrentPosition(0);
        a.phase = HOME_DONE;
        printAxisPosition(a, F("ZERO ESTABLISHED"));
      }
      break;

    default:
      break;
  }
}

void runHoming() {
  if (!homing) return;

  if (!homingInitialized) {
    if ((unsigned long)(millis() - homingStartAt) >= HOMING_INPUT_SETTLE_MS) {
      startHomingAxes();
    }
    return;
  }

  // Each axis gets serviced on every loop iteration.
  // An axis waits in its own phase while the other axes continue.
  for (byte i = 0; i < 3; i++) {
    if (!homing) return; // Another axis may have caused a failure.
    runOneHomingAxis(axes[i]);
  }

  if (axes[0].phase == HOME_DONE &&
      axes[1].phase == HOME_DONE &&
      axes[2].phase == HOME_DONE) {
    normalSettings();
    homed = true;
    homing = false;
    Serial.println();
    Serial.println(F("=============================="));
    Serial.println(F("HOME POSITION REACHED"));
    Serial.println(F("STATUS: HOMED"));
    Serial.println(F("=============================="));
  }
}

void cancelHoming() {
  for (byte i = 0; i < 3; i++) {
    stopMotor(*axes[i].motor);
    axes[i].phase = HOME_IDLE;
  }
  homing = false;
  homingInitialized = false;
  homed = false;
  normalSettings();
  Serial.println(F("HOMING STOPPED"));
  Serial.println(F("HOME REQUIRED AGAIN"));
}

void handleCommand(char *commandText) {
  long p1, p2, pz;
  int speedValue, accelValue;

  if (strcmp(commandText, "HOME") == 0) {
    beginHoming();
    return;
  }

  if (strcmp(commandText, "STOP") == 0) {
    if (homing) {
      cancelHoming();
    } else {
      J1.stop();
      J2.stop();
      Z.stop();
      homed = false;
      Serial.println(F("STOPPING"));
      Serial.println(F("HOME REQUIRED AGAIN"));
    }
    return;
  }

  if (strcmp(commandText, "P") == 0 ||
      strncmp(commandText, "P ", 2) == 0) {
    if (homing) {
      Serial.println(F("ERROR: CANNOT MOVE WHILE HOMING"));
      return;
    }
    if (sscanf(commandText, "P %ld %ld %ld", &p1, &p2, &pz) == 3) {
      if (!homed) {
        Serial.println(F("ERROR: HOME FIRST"));
        return;
      }
      // Restored symmetric +/-280 degree output-shaft limits for J1 and J2.
      if (p1 < -J1_LIMIT_PULSES || p1 > J1_LIMIT_PULSES) {
        Serial.println(F("ERROR: J1 target exceeds +/-280 degree joint limit"));
        return;
      }
      if (p2 < -J2_LIMIT_PULSES || p2 > J2_LIMIT_PULSES) {
        Serial.println(F("ERROR: J2 target exceeds +/-156 degree joint limit"));
        return;
      }

      J1.moveTo(p1);
      J2.moveTo(p2);
      Z.moveTo(pz);
      moveDoneReported = false;
      Serial.println(F("TARGET RECEIVED"));
      return;
    }
  }

  // Gripper command: G <angle>, where angle is 0..180 degrees.
  // Servo is attached only when first commanded to avoid unexpected startup motion.
  int gripperAngle;
  if (sscanf(commandText, "G %d", &gripperAngle) == 1) {
    if (gripperAngle < 0 || gripperAngle > 180) {
      Serial.println(F("ERROR: GRIPPER ANGLE MUST BE 0..180"));
      return;
    }
    if (!gripperAttached) {
      gripperServo.attach(GRIPPER_SERVO_PIN);
      gripperAttached = true;
    }
    gripperCurrentAngle = gripperAngle;
    gripperServo.write(gripperCurrentAngle);
    Serial.print(F("GRIPPER POSITION: "));
    Serial.println(gripperCurrentAngle);
    return;
  }

  if (sscanf(commandText, "S %d %d", &speedValue, &accelValue) == 2) {
    if (homing) {
      Serial.println(F("ERROR: CANNOT CHANGE SPEED DURING HOMING"));
      return;
    }
    normalSpeed = constrain(speedValue, 100, 4000);
    normalAccel = constrain(accelValue, 50, 3000);
    normalSettings();
    Serial.println(F("MOTION SETTINGS UPDATED"));
    return;
  }

  if (strcmp(commandText, "STATUS") == 0) {
    Serial.print(F("STATUS: "));
    if (homing) Serial.println(F("HOMING"));
    else if (homed) Serial.println(F("HOMED"));
    else Serial.println(F("NOT HOMED"));
    Serial.print(F("POSITIONS: J1=")); Serial.print(J1.currentPosition());
    Serial.print(F(" J2=")); Serial.print(J2.currentPosition());
    Serial.print(F(" Z=")); Serial.println(Z.currentPosition());
    Serial.print(F("DISTANCE TO GO: J1=")); Serial.print(J1.distanceToGo());
    Serial.print(F(" J2=")); Serial.print(J2.distanceToGo());
    Serial.print(F(" Z=")); Serial.println(Z.distanceToGo());
    return;
  }

  if (strcmp(commandText, "SWITCHES") == 0) {
    Serial.print(F("LIMIT INPUTS (LOW=pressed): D8="));
    Serial.print(digitalRead(J1_LIMIT));
    Serial.print(F(" D9=")); Serial.print(digitalRead(J2_LIMIT));
    Serial.print(F(" D10=")); Serial.println(digitalRead(Z_LIMIT));
    return;
  }

  if (strcmp(commandText, "PING") == 0) {
    Serial.println(F("PONG - SCARA CONTROLLER READY"));
    return;
  }

  Serial.println(F("ERROR: UNKNOWN COMMAND"));
}

void setup() {
  Serial.begin(115200);

  pinMode(J1_LIMIT, INPUT_PULLUP);
  pinMode(J2_LIMIT, INPUT_PULLUP);
  pinMode(Z_LIMIT, INPUT_PULLUP);

  J1.setMinPulseWidth(5);
  J2.setMinPulseWidth(5);
  Z.setMinPulseWidth(5);

  normalSettings();

  Serial.println();
  Serial.println(F("SCARA ARDUINO READY"));
  Serial.println(F("BAUD RATE: 115200"));
  Serial.println(F("TYPE HOME TO START SIMULTANEOUS HOMING"));
  Serial.println(F("TYPE STATUS TO CHECK ROBOT"));
  Serial.println(F("TYPE SWITCHES TO READ D8/D9/D10 (LOW= PRESSED)"));
  Serial.println(F("J2 HOME DIRECTION: +1; Z HOME DIRECTION: +1"));
  Serial.println(F("LIMIT SWITCH DEBOUNCE: 25 ms"));
  Serial.println(F("TYPE PING TO TEST SERIAL COMMUNICATION"));
}

void loop() {
  // Serial remains responsive during homing, including STOP.
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (inputLength > 0) {
        inputBuffer[inputLength] = '\0';
        Serial.print(F("COMMAND RECEIVED: "));
        Serial.println(inputBuffer);
        handleCommand(inputBuffer);
        inputLength = 0;
      }
    } else if (inputLength < sizeof(inputBuffer) - 1) {
      inputBuffer[inputLength++] = c;
    } else {
      inputLength = 0;
      Serial.println(F("ERROR: COMMAND TOO LONG"));
    }
  }

  if (homing) {
    runHoming();
  } else {
    J1.run();
    J2.run();
    Z.run();
  }

  if (!homing &&
      !moveDoneReported &&
      J1.distanceToGo() == 0 &&
      J2.distanceToGo() == 0 &&
      Z.distanceToGo() == 0) {
    moveDoneReported = true;
    Serial.println(F("MOVE DONE"));
  }
}
