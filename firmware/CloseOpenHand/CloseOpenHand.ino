#include <Arduino.h>
#include <Servo.h>
#include <EEPROM.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>

#define NUM_SERVOS 11

Servo motors[NUM_SERVOS];
const byte SERVO_PINS[NUM_SERVOS] = {2,3,4,5,6,7,8,9,10,11,12};

// Order: pinky, ring, middle, index, thumb.
// Entries are array indexes: D11 = index 9, D12 = index 10, etc.
const byte FINGER_MOTORS[5][2] = {
  {9,10}, {7,8}, {5,6}, {3,4}, {0,1}
};
const char* FINGER_NAMES[5] = {
  "Pinky", "Ring", "Middle", "Index", "Thumb"
};

// D4 (index 2) was repaired. Its values below are PLACEHOLDERS:
// find the real ones with the d4 / y / h commands, put them in here,
// then set D4_CALIBRATED = true.
const byte D4_INDEX = 2;
const bool D4_CALIBRATED = false;   // false: D4 is skipped by all-servo commands
const int D4_CAL_MIN = 0;           // range allowed for d4 / y / h calibration
const int D4_CAL_MAX = 180;

const int HOME[NUM_SERVOS] = {
  40,60, 60 /*D4 TODO*/ ,60,35,20,35,30,30,40,50
};
const int CLOSED[NUM_SERVOS] = {
  10,30, 30 /*D4 TODO*/ ,30,5,-10,5,0,0,10,20
};
const int OPENED[NUM_SERVOS] = {
  60,80, 80 /*D4 TODO*/ ,80,55,50,55,50,50,60,70
};

const int GRASP[NUM_SERVOS] = {
  22,  // D2
  42,  // D3
  30,  // D4  (-1 = keep current angle during grasp)
  39,  // D5
  14,  // D6
  0,   // D7
  5,   // D8
  0,   // D9
  0,   // D10
  10,  // D11
  20   // D12
};

// -1 means a smaller angle closes the motor's joint.
// Set a motor's direction to +1 if its installation is reversed.
const int8_t CLOSE_DIR[NUM_SERVOS] = {
  -1,-1,-1 /*D4 TODO*/,-1,-1,-1,-1,-1,-1,-1,-1
};

const int FINGER_INCREMENT = 3;
const int STEP_SIZE = 1;
const unsigned long STEP_DELAY_MS = 30;
const unsigned long SETTLE_MS = 250;
const unsigned long FIRST_HOME_MS = 850;

// Pair movement drives two servos together: verify supply for both.
const bool ALLOW_ALL_TOGETHER = true;  // Enable only after power verification.
const bool HOLD_AFTER_MOVE = false;     // true keeps motors powered and holding.

int currentAngle[NUM_SERVOS];          // Last commands; NOT sensor readings.
int targetAngle[NUM_SERVOS];
bool initialized[NUM_SERVOS] = {false};
bool homeReady = false;

enum MoveMode { IDLE, SEQUENTIAL, FINGER_PAIR, ALL_TOGETHER, SINGLE_JOINT };
MoveMode moveMode = IDLE;
enum Phase { MOVING, SETTLING };
Phase phase = MOVING;

bool active[NUM_SERVOS] = {false};
byte activeCount = 0;
int sequenceIndex = 0;
int selectedFinger = -1;
int selectedJoint = -1;
bool sequenceIsHome = false;
unsigned long nextUpdate = 0;

char inputBuffer[32];
byte inputLength = 0;

// Persistent snapshot stored in Arduino EEPROM.
struct SavedGrasp {
  uint16_t marker;
  int16_t angles[NUM_SERVOS];
  uint16_t checksum;
};
const uint16_t GRASP_MARKER = 0xB74A;

bool validServo(int index) {
  return index >= 0 && index < NUM_SERVOS && HOME[index] != -1;
}
// Servos that take part in homeall / closed / opened / close3 / open3 / grasp.
bool inAllMoves(int index) {
  return validServo(index) && (index != D4_INDEX || D4_CALIBRATED);
}
int lowerLimit(int index) { return max(0, CLOSED[index]); }
int upperLimit(int index) { return min(180, OPENED[index]); }

uint16_t graspChecksum(const SavedGrasp& snapshot) {
  uint16_t result = 0x5A17;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    result = (uint16_t)(result + (uint16_t)(snapshot.angles[i] + 2) * (i + 1));
  }
  return result;
}

void printGrasp(const SavedGrasp& snapshot) {
  Serial.println(F("Copy these angles for later reproduction:"));
  Serial.println(F("const int GRASP[NUM_SERVOS] = {"));
  for (int i = 0; i < NUM_SERVOS; ++i) {
    Serial.print(F("  "));
    Serial.print(snapshot.angles[i]);
    if (i < NUM_SERVOS - 1) Serial.print(',');
    Serial.print(F("  // D"));
    Serial.println(SERVO_PINS[i]);
  }
  Serial.println(F("};"));
}

void saveGrasp() {
  if (moveMode != IDLE || !homeReady) {
    Serial.println(F("Finish movement and run homeall before saving."));
    return;
  }
  SavedGrasp snapshot;
  snapshot.marker = GRASP_MARKER;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    snapshot.angles[i] = (validServo(i) && initialized[i]) ? currentAngle[i] : -1;
  }
  snapshot.checksum = graspChecksum(snapshot);
  EEPROM.put(0, snapshot);  // One explicit save; no writes on movement.
  Serial.println(F("Grasp saved to EEPROM."));
  printGrasp(snapshot);
}

void showSavedGrasp() {
  SavedGrasp snapshot;
  EEPROM.get(0, snapshot);
  if (snapshot.marker != GRASP_MARKER ||
      snapshot.checksum != graspChecksum(snapshot)) {
    Serial.println(F("No valid saved grasp in EEPROM."));
    return;
  }
  Serial.println(F("Saved grasp (not commanded):"));
  printGrasp(snapshot);
}

void printStatus() {
  Serial.println(F("Pin | Home | Last command | Target"));
  for (int i = 0; i < NUM_SERVOS; ++i) {
    Serial.print('D'); Serial.print(SERVO_PINS[i]);
    if (!validServo(i)) {
      Serial.println(F(" | DISABLED"));
      continue;
    }
    Serial.print(F(" | ")); Serial.print(HOME[i]);
    Serial.print(F(" | "));
    if (initialized[i]) Serial.print(currentAngle[i]);
    else Serial.print(F("unknown"));
    Serial.print(F(" | ")); Serial.print(targetAngle[i]);
    if (i == D4_INDEX && !D4_CALIBRATED) Serial.print(F("  (uncalibrated, use d4/y/h)"));
    Serial.println();
  }
}

void printD4() {
  Serial.print(F("D4 last command: "));
  if (initialized[D4_INDEX]) Serial.println(currentAngle[D4_INDEX]);
  else Serial.println(F("unknown (use d4 <angle> first)"));
}

void finishMovement() {
  bool wasHome = sequenceIsHome;
  bool wasD4 = (moveMode == SINGLE_JOINT && selectedJoint == D4_INDEX);
  if (sequenceIsHome) homeReady = true;
  moveMode = IDLE;
  activeCount = 0;
  sequenceIsHome = false;
  Serial.println(F("Movement complete."));
  if (wasHome) {
    Serial.println(F("Home readings (commanded angles):"));
    printStatus();
  }
  if (wasD4) {
    printD4();
    Serial.print(F("If this is D4's base: set HOME[2] = "));
    Serial.println(currentAngle[D4_INDEX]);
  }
}

void stopMovement() {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (validServo(i)) {
      motors[i].detach();
      initialized[i] = false;
      active[i] = false;
    }
  }
  moveMode = IDLE;
  activeCount = 0;
  homeReady = false;
  sequenceIsHome = false;
  Serial.println(F("Stopped; commanded positions no longer trusted. Run homeall."));
}

void beginAll(int kind, bool together) {
  if (kind != 0 && !homeReady) {
    Serial.println(F("Run homeall first."));
    return;
  }
  if (together && !ALLOW_ALL_TOGETHER) {
    Serial.println(F("All-servo mode disabled until power wiring is verified."));
    return;
  }
  sequenceIsHome = (kind == 0);
  if (sequenceIsHome) homeReady = false;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (!validServo(i)) { targetAngle[i] = -1; continue; }
    if (!inAllMoves(i)) { targetAngle[i] = currentAngle[i]; continue; }
    switch (kind) {
      case 0: targetAngle[i] = HOME[i]; break;
      case 1: targetAngle[i] = lowerLimit(i); break;
      case 2: targetAngle[i] = upperLimit(i); break;
      case 3: targetAngle[i] = max(lowerLimit(i), currentAngle[i] - 3); break;
      case 4: targetAngle[i] = min(upperLimit(i), currentAngle[i] + 3); break;
      case 5:
        targetAngle[i] = (GRASP[i] == -1)
            ? currentAngle[i]
            : constrain(GRASP[i], lowerLimit(i), upperLimit(i));
        break;
    }
  }
  sequenceIndex = 0;
  moveMode = together ? ALL_TOGETHER : SEQUENTIAL;
  Serial.println(F("Starting all-finger movement."));
  if (!D4_CALIBRATED) Serial.println(F("Note: D4 skipped until D4_CALIBRATED = true."));
}

void beginFinger(int finger, bool closeFinger) {
  if (!homeReady) {
    Serial.println(F("Run homeall first."));
    return;
  }
  selectedFinger = finger;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    targetAngle[i] = validServo(i) ? currentAngle[i] : -1;
  }
  for (int j = 0; j < 2; ++j) {
    int i = FINGER_MOTORS[finger][j];
    int direction = closeFinger ? CLOSE_DIR[i] : -CLOSE_DIR[i];
    targetAngle[i] = constrain(currentAngle[i] + direction * FINGER_INCREMENT,
                               lowerLimit(i), upperLimit(i));
  }
  moveMode = FINGER_PAIR;
  sequenceIsHome = false;
  Serial.print(FINGER_NAMES[finger]);
  Serial.println(closeFinger ? F(" closing by up to 3 deg.") : F(" opening by up to 3 deg."));
}

// Move one servo using the existing nonblocking movement procedure.
void beginJoint(int index, int angle) {
  if (!validServo(index)) {
    Serial.println(F("Invalid servo pin (use 2-12)."));
    return;
  }
  if (index != D4_INDEX && !homeReady) {
    Serial.println(F("Run homeall first."));
    return;
  }
  int low = index == D4_INDEX ? D4_CAL_MIN : lowerLimit(index);
  int high = index == D4_INDEX ? D4_CAL_MAX : upperLimit(index);
  if (angle < low || angle > high) {
    Serial.print(F("Angle outside allowed range: "));
    Serial.print(low); Serial.print('-'); Serial.println(high);
    return;
  }
  selectedJoint = index;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    targetAngle[i] = validServo(i) ? currentAngle[i] : -1;
  }
  targetAngle[index] = angle;
  moveMode = SINGLE_JOINT;
  sequenceIsHome = false;
  Serial.print('D'); Serial.print(SERVO_PINS[index]);
  Serial.print(F(" moving to ")); Serial.println(angle);
}

void beginD4(int angle) {
  beginJoint(D4_INDEX, constrain(angle, D4_CAL_MIN, D4_CAL_MAX));
}

bool parseAngle(const char* text, int& out) {
  while (*text == ' ') ++text;
  if (!*text) return false;
  for (const char* p = text; *p; ++p) if (!isdigit(*p)) return false;
  out = atoi(text);
  return true;
}

void processCommand(const char* command) {
  if (strcmp(command, "stop") == 0 || strcmp(command, "x") == 0) {
    stopMovement(); return;
  }
  if (strcmp(command, "status") == 0) { printStatus(); return; }
  if (strcmp(command, "show") == 0) { showSavedGrasp(); return; }
  if (strcmp(command, "d4") == 0) { printD4(); return; }
  if (moveMode != IDLE) {
    Serial.println(F("Movement running. Wait or type stop."));
    return;
  }
  if (strcmp(command, "save") == 0) { saveGrasp(); return; }
  if (strcmp(command, "homeall") == 0) { beginAll(0, false); return; }
  if (strcmp(command, "closed") == 0) { beginAll(1, false); return; }
  if (strcmp(command, "opened") == 0) { beginAll(2, false); return; }
  if (strcmp(command, "close3") == 0) { beginAll(3, false); return; }
  if (strcmp(command, "open3") == 0) { beginAll(4, false); return; }
  if (strcmp(command, "grasp") == 0) { beginAll(5, true); return; }
  if (strcmp(command, "closedTogether") == 0) { beginAll(1, true); return; }
  if (strcmp(command, "openedTogether") == 0) { beginAll(2, true); return; }
  if (strcmp(command, "close3Together") == 0) { beginAll(3, true); return; }
  if (strcmp(command, "open3Together") == 0) { beginAll(4, true); return; }

  // Individual joint command: "joint <pin> <angle>".
  if (strncmp(command, "joint ", 6) == 0) {
    unsigned int pin, angle;
    char trailing;
    if (sscanf(command + 6, "%u %u %c", &pin, &angle, &trailing) == 2 &&
        pin >= 2 && pin <= 12 && angle <= 180) {
      beginJoint(pin - 2, angle);
    } else {
      Serial.println(F("Use: joint <pin 2-12> <angle 0-180>"));
    }
    return;
  }

  // D4 calibration: "d4 <angle>"
  if (strncmp(command, "d4 ", 3) == 0) {
    int angle;
    if (parseAngle(command + 3, angle)) beginD4(angle);
    else Serial.println(F("Use: d4 <angle 0-180>"));
    return;
  }

  if (strlen(command) == 1) {
    // D4 jog: y = -1 deg, h = +1 deg
    if (command[0] == 'y' || command[0] == 'h') {
      if (!initialized[D4_INDEX]) {
        Serial.println(F("D4 position unknown. Use d4 <angle> first."));
        return;
      }
      beginD4(currentAngle[D4_INDEX] + (command[0] == 'h' ? 1 : -1));
      return;
    }
    const char* closeKeys = "qwert";
    const char* openKeys = "asdfg";
    const char* c = strchr(closeKeys, command[0]);
    if (c) { beginFinger((int)(c - closeKeys), true); return; }
    const char* o = strchr(openKeys, command[0]);
    if (o) { beginFinger((int)(o - openKeys), false); return; }
  }
  Serial.println(F("Unknown command."));
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputLength) {
        inputBuffer[inputLength] = '\0';
        processCommand(inputBuffer);
        inputLength = 0;
      }
    } else if (inputLength < sizeof(inputBuffer) - 1) {
      inputBuffer[inputLength++] = c;
    } else {
      inputLength = 0;
      Serial.println(F("Input too long."));
    }
  }
}

void activateBatch() {
  for (int i = 0; i < NUM_SERVOS; ++i) active[i] = false;
  activeCount = 0;

  if (moveMode == SEQUENTIAL) {
    while (sequenceIndex < NUM_SERVOS &&
           (!inAllMoves(sequenceIndex) ||
           (initialized[sequenceIndex] &&
            currentAngle[sequenceIndex] == targetAngle[sequenceIndex]))) {
      ++sequenceIndex;
    }
    if (sequenceIndex < NUM_SERVOS) active[sequenceIndex++] = true;
  } else if (moveMode == FINGER_PAIR) {
    for (int j = 0; j < 2; ++j) {
      int i = FINGER_MOTORS[selectedFinger][j];
      if (currentAngle[i] != targetAngle[i]) active[i] = true;
    }
  } else if (moveMode == ALL_TOGETHER) {
    for (int i = 0; i < NUM_SERVOS; ++i) {
      if (inAllMoves(i) && currentAngle[i] != targetAngle[i]) active[i] = true;
    }
  } else if (moveMode == SINGLE_JOINT) {
    if (!initialized[selectedJoint] ||
        currentAngle[selectedJoint] != targetAngle[selectedJoint]) active[selectedJoint] = true;
  }

  bool firstCommand = false;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (!active[i]) continue;
    ++activeCount;
    if (!initialized[i]) {
      // Unknown actual angle: first command goes directly to HOME
      // (or straight to the requested angle during D4 calibration).
      currentAngle[i] = (moveMode == SINGLE_JOINT && i == D4_INDEX) ? targetAngle[i] : HOME[i];
      initialized[i] = true;
      firstCommand = true;
    }
    motors[i].write(currentAngle[i]);
    motors[i].attach(SERVO_PINS[i]);
    Serial.print('D'); Serial.print(SERVO_PINS[i]);
    Serial.print(F(": ")); Serial.print(currentAngle[i]);
    Serial.print(F(" -> ")); Serial.println(targetAngle[i]);
  }

  if (!activeCount) {
    finishMovement(); return;
  }
  phase = firstCommand ? SETTLING : MOVING;
  nextUpdate = millis() + (firstCommand ? FIRST_HOME_MS : STEP_DELAY_MS);
}

void updateMovement() {
  if (moveMode == IDLE) return;
  if (!activeCount) { activateBatch(); return; }
  unsigned long now = millis();
  if ((long)(now - nextUpdate) < 0) return;

  if (phase == MOVING) {
    bool stillMoving = false;
    for (int i = 0; i < NUM_SERVOS; ++i) {
      if (!active[i]) continue;
      if (currentAngle[i] < targetAngle[i]) {
        currentAngle[i] = min(currentAngle[i] + STEP_SIZE, targetAngle[i]);
      } else if (currentAngle[i] > targetAngle[i]) {
        currentAngle[i] = max(currentAngle[i] - STEP_SIZE, targetAngle[i]);
      }
      motors[i].write(currentAngle[i]);
      if (currentAngle[i] != targetAngle[i]) stillMoving = true;
    }
    if (!stillMoving) {
      phase = SETTLING;
      nextUpdate = now + SETTLE_MS;
    } else {
      nextUpdate = now + STEP_DELAY_MS;
    }
    return;
  }

  // Settling complete: either detach or actively hold after movement.
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (active[i]) {
      if (!HOLD_AFTER_MOVE) motors[i].detach();
      active[i] = false;
    }
  }
  activeCount = 0;
  if (moveMode != SEQUENTIAL) finishMovement();
}

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < NUM_SERVOS; ++i) {
    currentAngle[i] = HOME[i];  // assumed command only
    targetAngle[i] = HOME[i];
  }
  Serial.println(F("ROBOCOMBO - finger-by-finger grip calibration"));
  Serial.println(F("q w e r t : CLOSE pinky ring middle index thumb"));
  Serial.println(F("a s d f g : OPEN  pinky ring middle index thumb"));
  Serial.println(F("Each key: both motors, up to 3 degrees, 1 degree/30 ms"));
  Serial.println(F("homeall | closed | opened | close3 | open3"));
  Serial.println(F("closedTogether | openedTogether | close3Together | open3Together"));
  Serial.println(F("save | show | status | stop"));
  Serial.println(F("grasp : Move to predefined GRASP angles"));
  Serial.println(F("joint <pin 2-12> <angle> : individual servo"));
  Serial.println(F("D4 calibration: d4 <angle> | y (-1 deg) | h (+1 deg) | d4 (print)"));
  if (!D4_CALIBRATED) {
    Serial.println(F("D4 NOT calibrated: skipped by all-servo commands."));
  }
  Serial.println(F("First use homeall."));
}

void loop() {
  readSerial();
  updateMovement();
}
