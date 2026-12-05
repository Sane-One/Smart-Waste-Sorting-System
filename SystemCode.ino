#include <Servo.h>
#include <CheapStepper.h>
#include <EEPROM.h>

const int IR_PIN = 4;
const int SERVO_PIN = 7;
const int METAL_PIN = 12;
const int MIC_PIN = A0;

const int STEPPER_PINS[] = {8, 9, 10, 11};

CheapStepper stepper(8, 9, 10, 11);
Servo gate;

const float ANGLE_METAL = 120;
const float ANGLE_PLASTIC = 0;
const float ANGLE_PAPER = 240;

const int CLOSED_ANGLE = 0;
const int OPEN_ANGLE = 120;
const unsigned long HOLD_TIME = 2000;

const long STEPS_PER_REV = 4096;
const int STEPPER_RPM = 12;

const int IR_ACTIVE = LOW;
const int PLASTIC_THRESHOLD = 10;

const unsigned long SCAN_TIME = 1000;
const unsigned long METAL_CONFIRM_TIME = 10;
const unsigned long METAL_CLEAR_TIME = 20;
const unsigned long IR_CONFIRM_TIME = 20;
const unsigned long RESET_TIME = 1000;

const int BUFFER_SIZE = 512;

int micBuffer[BUFFER_SIZE];
int bufferIndex = 0;

bool objectDetected = false;
bool irTiming = false;
bool clearTiming = false;

unsigned long irStart = 0;
unsigned long clearStart = 0;
unsigned long testNumber = 0;

int metalIdleState = LOW;

bool proximityReady = false;
bool metalArmed = false;
bool metalTiming = false;
bool metalClearTiming = false;
bool metalEvent = false;

unsigned long metalStart = 0;
unsigned long metalClearStart = 0;
unsigned long metalEventTime = 0;

const int EE_MAGIC = 0;
const int EE_POS = 1;
const int EE_MOVING = 5;

const byte MAGIC = 0xA5;

long currentSteps = 0;
bool positionUnsure = true;

void savePosition() {
  EEPROM.put(EE_POS, currentSteps);
  EEPROM.update(EE_MOVING, 0);
  EEPROM.update(EE_MAGIC, MAGIC);
}

void loadPosition() {
  if (EEPROM.read(EE_MAGIC) == MAGIC &&
      EEPROM.read(EE_MOVING) == 0) {

    EEPROM.get(EE_POS, currentSteps);

    if (currentSteps >= 0 &&
        currentSteps < STEPS_PER_REV) {
      positionUnsure = false;
    }
  }

  if (positionUnsure) {
    Serial.println(F("Align plastic bin and send Z"));
  } else {
    Serial.print(F("Saved position: "));
    Serial.println(currentSteps);
  }
}

void coilsOff() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(STEPPER_PINS[i], LOW);
  }
}

void refreshBuffer() {
  for (int i = 0; i < BUFFER_SIZE; i++) {
    micBuffer[i] = analogRead(MIC_PIN);
  }

  bufferIndex = 0;
}

bool calibrateProximity() {
  int initialState = digitalRead(METAL_PIN);
  unsigned long start = millis();

  while (millis() - start < 1000) {

    if (digitalRead(IR_PIN) == IR_ACTIVE) {
      return false;
    }

    if (digitalRead(METAL_PIN) != initialState) {
      return false;
    }

    delay(2);
  }

  metalIdleState = initialState;

  metalArmed = true;
  metalEvent = false;
  metalTiming = false;
  metalClearTiming = false;

  Serial.print(F("Proximity idle state: "));
  Serial.println(metalIdleState);

  Serial.print(F("Proximity active state: "));
  Serial.println(!metalIdleState);

  return true;
}

bool isMetalActive() {
  return digitalRead(METAL_PIN) != metalIdleState;
}

void resetMetalDetection() {
  metalEvent = false;
  metalTiming = false;
  metalClearTiming = false;
  metalArmed = false;
}

void updateMetalSensor() {
  unsigned long now = millis();

  if (!isMetalActive()) {

    metalTiming = false;

    if (!metalClearTiming) {
      metalClearTiming = true;
      metalClearStart = now;
    }

    if (now - metalClearStart >= METAL_CLEAR_TIME) {
      metalArmed = true;
    }

  } else {

    metalClearTiming = false;

    if (metalArmed) {

      if (!metalTiming) {
        metalTiming = true;
        metalStart = now;
      }

      if (now - metalStart >= METAL_CONFIRM_TIME) {
        metalEvent = true;
        metalEventTime = now;
        metalArmed = false;
        metalTiming = false;
      }
    }
  }

  if (metalEvent && now - metalEventTime > 1000) {
    metalEvent = false;
  }
}

void rotateToAngle(float angle) {
  long target =
    (long)round(angle * STEPS_PER_REV / 360.0)
    % STEPS_PER_REV;

  long delta =
    (target - currentSteps + STEPS_PER_REV)
    % STEPS_PER_REV;

  gate.write(CLOSED_ANGLE);
  delay(500);

  Serial.print(F("Target angle: "));
  Serial.println(angle);

  Serial.print(F("Rotation steps: "));
  Serial.println(delta);

  if (delta > 0) {

    EEPROM.update(EE_MOVING, 1);

    stepper.setRpm(STEPPER_RPM);

    for (long i = 0; i < delta; i++) {
      stepper.step(true);
    }

    currentSteps = target;
    savePosition();
  }

  coilsOff();
  delay(500);

  Serial.println(F("Stepper command completed"));
}

void dropItem() {
  coilsOff();
  delay(500);

  Serial.println(F("Opening servo"));

  gate.write(OPEN_ANGLE);
  delay(HOLD_TIME);

  Serial.println(F("Closing servo"));

  gate.write(CLOSED_ANGLE);
  delay(1500);

  Serial.println(F("Servo cycle completed"));
}

void sortTo(const char* material, float angle) {
  if (positionUnsure) return;

  Serial.print(F("Selected bin: "));
  Serial.println(material);

  rotateToAngle(angle);
  dropItem();

  Serial.println(F("Sorting cycle completed"));

  objectDetected = true;
  irTiming = false;
  clearTiming = false;

  resetMetalDetection();
  refreshBuffer();
}

void processAudio(
  int value,
  int &minimum,
  int &maximum,
  unsigned long &sum,
  unsigned long &samples,
  unsigned long &invalidCount
) {
  if (value == 0 || value == 1023) {
    invalidCount++;
    return;
  }

  minimum = min(minimum, value);
  maximum = max(maximum, value);

  sum += value;
  samples++;
}

void detectMaterial() {
  testNumber++;

  bool metalDetected = false;

  int minimum = 1023;
  int maximum = 0;

  unsigned long sum = 0;
  unsigned long samples = 0;
  unsigned long invalidCount = 0;

  if (metalEvent &&
      millis() - metalEventTime <= 1000) {
    metalDetected = true;
  }

  metalEvent = false;

  for (int i = 0; i < BUFFER_SIZE; i++) {

    processAudio(
      micBuffer[i],
      minimum,
      maximum,
      sum,
      samples,
      invalidCount
    );
  }

  unsigned long start = millis();

  while (millis() - start < SCAN_TIME) {

    updateMetalSensor();

    if (metalEvent) {
      metalDetected = true;
      metalEvent = false;
    }

    int value = analogRead(MIC_PIN);

    processAudio(
      value,
      minimum,
      maximum,
      sum,
      samples,
      invalidCount
    );
  }

  int amplitude = 0;
  float average = 0;

  if (samples > 0) {
    amplitude = maximum - minimum;
    average = (float)sum / samples;
  }

  unsigned long totalSamples =
    samples + invalidCount;

  float invalidPercentage = 0;

  if (totalSamples > 0) {
    invalidPercentage =
      100.0 * invalidCount / totalSamples;
  }

  Serial.println(F("===================="));

  Serial.print(F("Test Number: "));
  Serial.println(testNumber);

  Serial.println(F("IR: WASTE DETECTED"));

  Serial.print(F("Proximity raw state: "));
  Serial.println(digitalRead(METAL_PIN));

  Serial.print(F("Fresh metal detection: "));
  Serial.println(metalDetected ? "YES" : "NO");

  Serial.print(F("Audio Minimum: "));
  Serial.println(samples > 0 ? minimum : 0);

  Serial.print(F("Audio Maximum: "));
  Serial.println(maximum);

  Serial.print(F("Audio Average: "));
  Serial.println(average);

  Serial.print(F("Audio Amplitude: "));
  Serial.println(amplitude);

  Serial.print(F("Invalid readings: "));
  Serial.println(invalidCount);

  Serial.print(F("Invalid percentage: "));
  Serial.println(invalidPercentage);

  Serial.print(F("Plastic threshold: "));
  Serial.println(PLASTIC_THRESHOLD);

  if (metalDetected) {

    Serial.println(F("Material: METAL"));
    sortTo("METAL", ANGLE_METAL);

  } else {

    Serial.println(F("No fresh metal detection"));

    if (isMetalActive()) {
      Serial.println(F("WARNING: Proximity stuck active"));
      Serial.println(F("Metal status uncertain"));
      Serial.println(F("Item not sorted"));
      resetMetalDetection();
      return;
    }

    if (samples < 100 || invalidPercentage > 5.0) {
      Serial.println(F("WARNING: Invalid audio signal"));
      Serial.println(F("Item not sorted"));
      resetMetalDetection();
      return;
    }

    if (amplitude > PLASTIC_THRESHOLD) {

      Serial.println(F("Material: PLASTIC"));
      sortTo("PLASTIC", ANGLE_PLASTIC);

    } else {

      Serial.println(F("Material: PAPER"));
      sortTo("PAPER", ANGLE_PAPER);
    }
  }

  resetMetalDetection();

  Serial.println(F("===================="));
}

void setup() {
  Serial.begin(9600);

  pinMode(IR_PIN, INPUT);
  pinMode(METAL_PIN, INPUT);
  pinMode(MIC_PIN, INPUT);

  analogReference(DEFAULT);

  for (int i = 0; i < 4; i++) {
    pinMode(STEPPER_PINS[i], OUTPUT);
  }

  coilsOff();

  stepper.setRpm(STEPPER_RPM);

  gate.write(CLOSED_ANGLE);
  gate.attach(SERVO_PIN);

  delay(1500);

  loadPosition();
  refreshBuffer();

  Serial.println(F("===================="));
  Serial.println(F("AUTOMATIC WASTE SORTER"));
  Serial.println(F("===================="));

  Serial.println(F("IR + PROXIMITY + MAX4466"));
  Serial.println(F("Plastic: Amplitude > 10"));
  Serial.println(F("Paper: Amplitude <= 10"));
  Serial.println(F("Z = Set zero position"));
  Serial.println(F("Keep sensing area empty"));
}

void loop() {
  if (Serial.available()) {

    char c = toupper(Serial.read());

    if (c == 'Z' && positionUnsure) {

      currentSteps = 0;
      positionUnsure = false;

      savePosition();

      proximityReady = false;

      objectDetected = false;
      clearTiming = false;
      irTiming = false;

      resetMetalDetection();
      refreshBuffer();

      Serial.println(F("Zero position saved"));
    }
  }

  if (positionUnsure) return;

  if (!proximityReady) {

    proximityReady = calibrateProximity();

    if (proximityReady) {

      refreshBuffer();

      Serial.println(F("Automatic detection enabled"));
      Serial.println(F("Waiting for waste..."));
    }

    return;
  }

  bool detected =
    digitalRead(IR_PIN) == IR_ACTIVE;

  if (objectDetected) {

    if (!detected) {

      if (!clearTiming) {
        clearTiming = true;
        clearStart = millis();
      }

      if (millis() - clearStart >= RESET_TIME) {

        objectDetected = false;
        clearTiming = false;
        irTiming = false;

        resetMetalDetection();
        refreshBuffer();

        Serial.println(F("Waiting for next waste..."));
      }

    } else {

      clearTiming = false;
    }

    return;
  }

  updateMetalSensor();

  micBuffer[bufferIndex] = analogRead(MIC_PIN);

  bufferIndex =
    (bufferIndex + 1) % BUFFER_SIZE;

  if (detected) {

    if (!irTiming) {
      irTiming = true;
      irStart = millis();
    }

    if (millis() - irStart >= IR_CONFIRM_TIME) {

      objectDetected = true;
      clearTiming = false;
      irTiming = false;

      detectMaterial();
    }

  } else {

    irTiming = false;
  }
}