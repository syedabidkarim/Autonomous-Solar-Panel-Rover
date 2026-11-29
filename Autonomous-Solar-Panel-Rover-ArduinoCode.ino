#include <Servo.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <TM1637Display.h>

// ----------- 1. PIN CONFIGURATION ---------

// L298N Motor Driver
const int IN1 = 8;
const int IN2 = 7;
const int IN3 = 5;
const int IN4 = 4;

// Servos
const int PANEL_SERVO_PIN = 6;
const int CLEAN_SERVO_PIN = 12;

// Bluetooth JDY-31
const int BT_EN = 2;
SoftwareSerial bluetooth(10, 11);

// TM1637 Display
const int CLK_PIN = 9;
const int DIO_PIN = 13;

// LDR Sensors
const int BL = A0;
const int BR = A1;
const int TR = A2;
const int TL = A3;


// ----------- 2. OBJECTS -------------------

Servo panelServo;
Servo cleanServo;

Adafruit_INA219 ina219;
TM1637Display display(CLK_PIN, DIO_PIN);


// ----------- 3. TUNED STABILITY SETTINGS --

// Panel Tilt (Fast & Jitter-Free)
int panelAngle = 90;
const int MIN_PANEL_ANGLE   = 40;
const int MAX_PANEL_ANGLE   = 140;
const int TILT_DEADBAND     = 95;   // Wider deadband stops servo buzz/stall current
const int TILT_FAST_STEP    = 8;    // Big jump when far from light
const int TILT_FINE_STEP    = 3;    // Fine step when close to light
const int TILT_FAST_THRESH  = 220;  // Difference above which fast step triggers
const unsigned long TILT_INTERVAL = 180; // Fast 180ms update rate

// Cleaning Wiper
const int CLEAN_START = 0;
const int CLEAN_END   = 155;
const unsigned long CLEAN_STEP_DELAY = 650;
bool cleaning = false;
int cleanStage = 0;
unsigned long cleanStageStart = 0;

// Base RC Anti-Hunting Protection
const float MOVE_TRIGGER_THRESHOLD = 0.14;  // Needs strong 14% imbalance to move (prevents random wandering)
const float REARM_BALANCE_THRESH   = 0.08;  // Must settle below 8% imbalance to re-arm early
const float MIN_AVERAGE_LIGHT      = 520.0; // Ignore dim ambient shadows
const int   REQUIRED_SAMPLES       = 6;     // ~1.5s of consistent light before moving

// Movement Timings
const unsigned long SENSOR_INTERVAL      = 250;
const unsigned long POWER_INTERVAL       = 1000;
const unsigned long TRANSLATE_DURATION   = 800;   // Short controlled forward/back burst
const unsigned long PAUSE_BEFORE_TURN    = 750;   // Full stop before rotating
const unsigned long TURN_DURATION        = 400;   // Crisp turn (< 90 deg)
const unsigned long POST_TURN_SETTLE     = 600;   // Let chassis settle before energizing tilt servo
const unsigned long TILT_WINDOW_DURATION = 15000; // 15s stationary tilt optimization window
const unsigned long REARM_TIMEOUT        = 20000; // Cooldown before base can move again if light stays off-axis

// Bluetooth
const unsigned long MANUAL_TIMEOUT = 3500;
unsigned long lastManualCommandTime = 0;


// ----------- 4. STATE VARIABLES -----------

enum ControlMode {
  MANUAL_MODE,
  AUTO_MODE
};

ControlMode controlMode = AUTO_MODE;

enum AutoState {
  AUTO_IDLE,              // Monitoring Left/Right light safely
  AUTO_TRANSLATE,         // Step 1: Forward/Backward drive (servos locked)
  AUTO_PAUSE_BEFORE_TURN, // Step 2: 0.75s brake pause (servos locked)
  AUTO_PIVOT,             // Step 3: Turn toward light (servos locked)
  AUTO_POST_SETTLE,       // Step 4: 0.6s settle so motor current drops to 0 before servo moves
  AUTO_TILT_WINDOW        // Step 5: 15s stationary window for fast panel tilt tracking
};

AutoState autoState = AUTO_IDLE;

bool carMoving = false;
bool baseMoveArmed = true;
unsigned long lastMoveCompletedTime = 0;

int autonomousDirection = 0; // -1 = Left/Front brighter, +1 = Right/Rear brighter
int imbalanceCount = 0;
int imbalanceDirection = 0;

unsigned long autoStateStart = 0;
unsigned long lastTiltUpdate = 0;

// Filtered LDR values
float ldrTL = 0;
float ldrTR = 0;
float ldrBL = 0;
float ldrBR = 0;

float leftLight   = 0;
float rightLight  = 0;
float topLight    = 0;
float bottomLight = 0;
float sideError   = 0;

// INA219
float voltage    = 0;
float current_mA = 0;
float power_mW   = 0;
bool inaAvailable = false;

// Display & Serial Timers
unsigned long lastDisplayUpdate = 0;
int displayMode = 0;
unsigned long lastSensorUpdate = 0;
unsigned long lastSerialUpdate = 0;
unsigned long lastPowerUpdate  = 0;


// ----------- 5. MOTOR CONTROL -------------

void stopCar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  carMoving = false;
}

void moveForward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  carMoving = true;
}

void moveBackward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  carMoving = true;
}

void turnLeft() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  carMoving = true;
}

void turnRight() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  carMoving = true;
}

// True whenever motors are running OR settling (keeps servos strictly isolated from motor current)
bool isChassisBusy() {
  return carMoving ||
         autoState == AUTO_TRANSLATE ||
         autoState == AUTO_PAUSE_BEFORE_TURN ||
         autoState == AUTO_PIVOT ||
         autoState == AUTO_POST_SETTLE;
}


// ----------- 6. WIPER CLEANING ------------

void startCleaning() {
  if (isChassisBusy()) {
    return;
  }

  if (!cleaning) {
    stopCar();
    cleaning = true;
    cleanStage = 1;
    cleanStageStart = millis();
    cleanServo.write(CLEAN_END);
    Serial.println("CLEAN: Wiper started.");
  }
}

void updateCleaning() {
  if (!cleaning) {
    return;
  }

  if (isChassisBusy()) {
    cleanServo.write(CLEAN_START);
    cleaning = false;
    cleanStage = 0;
    return;
  }

  unsigned long now = millis();

  if (cleanStage == 1 && (now - cleanStageStart >= CLEAN_STEP_DELAY)) {
    cleanServo.write(CLEAN_START);
    cleanStage = 2;
    cleanStageStart = now;
  }
  else if (cleanStage == 2 && (now - cleanStageStart >= CLEAN_STEP_DELAY)) {
    cleanServo.write(CLEAN_END);
    cleanStage = 3;
    cleanStageStart = now;
  }
  else if (cleanStage == 3 && (now - cleanStageStart >= CLEAN_STEP_DELAY)) {
    cleanServo.write(CLEAN_START);
    cleanStage = 4;
    cleanStageStart = now;
  }
  else if (cleanStage == 4 && (now - cleanStageStart >= CLEAN_STEP_DELAY)) {
    cleaning = false;
    cleanStage = 0;
    Serial.println("CLEAN: Wiper complete.");
  }
}


// ----------- 7. FILTERED LDR READINGS -----

int readSmoothedPin(int pin) {
  long sum = 0;
  for (int i = 0; i < 4; i++) {
    sum += analogRead(pin);
  }
  return (int)(sum / 4);
}

void readLDRs() {
  // 4-sample average filters out motor/servo electrical noise spikes
  ldrTL = readSmoothedPin(TL);
  ldrTR = readSmoothedPin(TR);
  ldrBL = readSmoothedPin(BL);
  ldrBR = readSmoothedPin(BR);

  // Left-side (Front of RC) vs Right-side (Rear of RC)
  leftLight  = (ldrTL + ldrBL) / 2.0;
  rightLight = (ldrTR + ldrBR) / 2.0;

  // Top vs Bottom for panel elevation tilt
  topLight    = ldrTL + ldrTR;
  bottomLight = ldrBL + ldrBR;

  float totalLight = leftLight + rightLight;

  if (totalLight > 0) {
    sideError = (rightLight - leftLight) / totalLight;
  }
  else {
    sideError = 0;
  }
}


// ----------- 8. PANEL TILT TRACKING -------

void trackSun() {
  // Never run servos while chassis is moving, settling, cleaning, or in manual override
  if (isChassisBusy() || cleaning || controlMode == MANUAL_MODE) {
    return;
  }

  float averageLight = (leftLight + rightLight) / 2.0;
  if (averageLight < MIN_AVERAGE_LIGHT) {
    return;
  }

  if (millis() - lastTiltUpdate < TILT_INTERVAL) {
    return;
  }

  int difference = (int)(topLight - bottomLight);

  if (abs(difference) > TILT_DEADBAND) {
    // Use bigger step when far off-target, smaller step when close
    int stepSize = (abs(difference) > TILT_FAST_THRESH) ? TILT_FAST_STEP : TILT_FINE_STEP;

    if (difference > 0) {
      panelAngle -= stepSize;
    }
    else {
      panelAngle += stepSize;
    }

    int clampedAngle = constrain(panelAngle, MIN_PANEL_ANGLE, MAX_PANEL_ANGLE);

    // Only write to servo if angle actually changed (prevents unnecessary stall current)
    if (clampedAngle != panelAngle || abs(difference) > TILT_DEADBAND) {
      panelAngle = clampedAngle;
      panelServo.write(panelAngle);
    }

    lastTiltUpdate = millis();
  }
}


// ----------- 9. AUTONOMOUS ROVER ----------

void updateAutonomousRover() {
  if (controlMode != AUTO_MODE || cleaning) {
    return;
  }

  unsigned long currentTime = millis();

  // STATE 1: IDLE & ANTI-HUNTING GUARD
  if (autoState == AUTO_IDLE) {
    float averageLight = (leftLight + rightLight) / 2.0;

    if (averageLight < MIN_AVERAGE_LIGHT) {
      imbalanceCount = 0;
      imbalanceDirection = 0;
      return;
    }

    // Re-arm base movement ONLY after light becomes balanced OR 20s cooldown passes
    if (!baseMoveArmed) {
      if (abs(sideError) < REARM_BALANCE_THRESH ||
          (currentTime - lastMoveCompletedTime >= REARM_TIMEOUT)) {
        baseMoveArmed = true;
        imbalanceCount = 0;
        Serial.println("AUTO: Base movement re-armed.");
      }
      else {
        return; // Stay parked and let panel tilt handle fine tracking
      }
    }

    int currentDirection = 0;
    if (sideError > MOVE_TRIGGER_THRESHOLD) {
      currentDirection = 1;  // Right/Rear brighter
    }
    else if (sideError < -MOVE_TRIGGER_THRESHOLD) {
      currentDirection = -1; // Left/Front brighter
    }

    if (currentDirection == 0) {
      imbalanceCount = 0;
      imbalanceDirection = 0;
    }
    else {
      if (currentDirection != imbalanceDirection) {
        imbalanceDirection = currentDirection;
        imbalanceCount = 1;
      }
      else {
        imbalanceCount++;
      }

      if (imbalanceCount >= REQUIRED_SAMPLES) {
        autonomousDirection = imbalanceDirection;
        baseMoveArmed = false; // Lock out repeated moves until settled/balanced

        if (autonomousDirection == -1) {
          moveForward();
          Serial.println("AUTO: Step 1 -> Moving Forward.");
        }
        else {
          moveBackward();
          Serial.println("AUTO: Step 1 -> Moving Backward.");
        }

        autoState = AUTO_TRANSLATE;
        autoStateStart = currentTime;
        imbalanceCount = 0;
        imbalanceDirection = 0;
      }
    }
  }

  // STATE 2: TRANSLATE
  else if (autoState == AUTO_TRANSLATE) {
    if (currentTime - autoStateStart >= TRANSLATE_DURATION) {
      stopCar();
      autoState = AUTO_PAUSE_BEFORE_TURN;
      autoStateStart = currentTime;
    }
  }

  // STATE 3: 0.75s PAUSE BEFORE ROTATION
  else if (autoState == AUTO_PAUSE_BEFORE_TURN) {
    if (currentTime - autoStateStart >= PAUSE_BEFORE_TURN) {
      if (autonomousDirection == -1) {
        turnLeft();
        Serial.println("AUTO: Step 2 -> Rotating Left.");
      }
      else {
        turnRight();
        Serial.println("AUTO: Step 2 -> Rotating Right.");
      }
      autoState = AUTO_PIVOT;
      autoStateStart = currentTime;
    }
  }

  // STATE 4: ROTATE
  else if (autoState == AUTO_PIVOT) {
    if (currentTime - autoStateStart >= TURN_DURATION) {
      stopCar();
      autoState = AUTO_POST_SETTLE;
      autoStateStart = currentTime;
    }
  }

  // STATE 5: 0.6s ELECTRICAL & MECHANICAL SETTLE
  else if (autoState == AUTO_POST_SETTLE) {
    if (currentTime - autoStateStart >= POST_TURN_SETTLE) {
      autoState = AUTO_TILT_WINDOW;
      autoStateStart = currentTime;
      Serial.println("AUTO: Step 3 -> Base halted 15s, fast tilt active.");
    }
  }

  // STATE 6: 15-SECOND HALT FOR TILT SERVO
  else if (autoState == AUTO_TILT_WINDOW) {
    if (currentTime - autoStateStart >= TILT_WINDOW_DURATION) {
      autoState = AUTO_IDLE;
      lastMoveCompletedTime = currentTime;
      imbalanceCount = 0;
      imbalanceDirection = 0;
      Serial.println("AUTO: 15s tilt window done -> Returning to IDLE.");
    }
  }
}


// ----------- 10. INA219 POWER -----------

void readPower() {
  if (!inaAvailable) {
    return;
  }

  float busVoltage = ina219.getBusVoltage_V();
  float shuntVoltage = ina219.getShuntVoltage_mV();

  voltage = busVoltage + (shuntVoltage / 1000.0);
  current_mA = ina219.getCurrent_mA();

  if (current_mA < 0) {
    current_mA = 0;
  }

  power_mW = voltage * current_mA;
}


// ----------- 11. TM1637 DISPLAY -----------

void updateDisplay() {
  if (millis() - lastDisplayUpdate < 2000) {
    return;
  }

  lastDisplayUpdate = millis();

  if (displayMode == 0) {
    display.showNumberDec(constrain((int)(voltage * 100), 0, 9999), true);
  }
  else if (displayMode == 1) {
    display.showNumberDec(constrain((int)current_mA, 0, 9999), true);
  }
  else {
    display.showNumberDec(constrain((int)power_mW, 0, 9999), true);
  }

  displayMode = (displayMode + 1) % 3;
}


// ----------- 12. SERIAL MONITOR -----------

const char* getModeName() {
  if (cleaning) return "CLEANING";
  if (controlMode == MANUAL_MODE) return "MANUAL";
  return "AUTO";
}

const char* getStateName() {
  switch (autoState) {
    case AUTO_IDLE:              return baseMoveArmed ? "IDLE_ARMED" : "IDLE_LOCKED";
    case AUTO_TRANSLATE:         return "TRANSLATE";
    case AUTO_PAUSE_BEFORE_TURN: return "PAUSE_0.75S";
    case AUTO_PIVOT:             return "ROTATE";
    case AUTO_POST_SETTLE:       return "SETTLE";
    case AUTO_TILT_WINDOW:       return "HALT_15S_TILT";
  }
  return "UNKNOWN";
}

void updateSerialMonitor() {
  if (millis() - lastSerialUpdate < 1000) {
    return;
  }

  lastSerialUpdate = millis();

  Serial.print("TL:");   Serial.print((int)ldrTL);
  Serial.print(" TR:");  Serial.print((int)ldrTR);
  Serial.print(" BL:");  Serial.print((int)ldrBL);
  Serial.print(" BR:");  Serial.print((int)ldrBR);

  Serial.print(" | SideErr:"); Serial.print(sideError, 3);
  Serial.print(" | TiltDiff:"); Serial.print((int)(topLight - bottomLight));

  Serial.print(" | Mode:");  Serial.print(getModeName());
  Serial.print(" State:");   Serial.print(getStateName());
  Serial.print(" Angle:");   Serial.println(panelAngle);

  Serial.print("Voltage:");  Serial.print(voltage, 3);
  Serial.print(" V | Current:"); Serial.print(current_mA, 3);
  Serial.print(" mA | Power:");  Serial.print(power_mW, 3);
  Serial.println(" mW");
}


// ----------- 13. BLUETOOTH CONTROL --------

void enterManualMode() {
  if (controlMode != MANUAL_MODE) {
    controlMode = MANUAL_MODE;
    stopCar();
    autoState = AUTO_IDLE;
    imbalanceCount = 0;
    imbalanceDirection = 0;
    Serial.println("MODE: MANUAL");
  }
}

void updateManualTimeout() {
  if (controlMode == MANUAL_MODE &&
      millis() - lastManualCommandTime >= MANUAL_TIMEOUT) {
    stopCar();
    controlMode = AUTO_MODE;
    autoState = AUTO_IDLE;
    baseMoveArmed = true;
    imbalanceCount = 0;
    imbalanceDirection = 0;
    autonomousDirection = 0;
    Serial.println("MODE: AUTONOMOUS - Manual timeout");
  }
}

void bluetoothControl() {
  while (bluetooth.available()) {
    char command = bluetooth.read();

    if (command == 'z') {
      continue;
    }

    if (command == 'Z' || command == 'C' || command == 'c') {
      startCleaning();
      continue;
    }

    if (command != 'F' && command != 'f' &&
        command != 'B' && command != 'b' &&
        command != 'L' && command != 'l' &&
        command != 'R' && command != 'r' &&
        command != 'S' && command != 's') {
      continue;
    }

    lastManualCommandTime = millis();

    switch (command) {
      case 'F':
      case 'f':
        enterManualMode();
        moveForward();
        break;

      case 'B':
      case 'b':
        enterManualMode();
        moveBackward();
        break;

      case 'L':
      case 'l':
        enterManualMode();
        turnLeft();
        break;

      case 'R':
      case 'r':
        enterManualMode();
        turnRight();
        break;

      case 'S':
      case 's':
        enterManualMode();
        stopCar();
        break;
    }
  }
}


// ----------- 14. SETUP --------------------

void setup() {
  Serial.begin(9600);
  bluetooth.begin(9600);

  pinMode(BT_EN, OUTPUT);
  digitalWrite(BT_EN, HIGH);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopCar();

  panelServo.attach(PANEL_SERVO_PIN);
  cleanServo.attach(CLEAN_SERVO_PIN);

  panelServo.write(panelAngle);
  cleanServo.write(CLEAN_START);

  display.setBrightness(5);
  display.clear();

  if (ina219.begin()) {
    ina219.setCalibration_16V_400mA();
    inaAvailable = true;
    Serial.println("INA219 connected.");
  }
  else {
    inaAvailable = false;
    Serial.println("INA219 not detected.");
  }

  readLDRs();
  readPower();

  Serial.println("Solar Rover Ready.");
}


// ----------- 15. MAIN LOOP ----------------

void loop() {
  bluetoothControl();
  updateCleaning();
  updateManualTimeout();

  if (millis() - lastPowerUpdate >= POWER_INTERVAL) {
    lastPowerUpdate = millis();
    readPower();
  }

  if (millis() - lastSensorUpdate >= SENSOR_INTERVAL) {
    lastSensorUpdate = millis();
    readLDRs();
  }

  if (controlMode == AUTO_MODE) {
    trackSun();
    updateAutonomousRover();
  }

  updateDisplay();
  updateSerialMonitor();
}