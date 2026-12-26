#include <LiquidCrystal.h>
#include <Wire.h>
#include <math.h>

// ==========================================
// LCD
// ==========================================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ==========================================
// MOTOR PINS
// ==========================================
const int ENA = 2;
const int ENB = 3;

const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

// ==========================================
// MPU6050
// ==========================================
const byte MPU_ADDR = 0x68;

// ==========================================
// MOTOR SETTINGS
// ==========================================
const int STRAIGHT_SPEED = 225;
const int SPIN_SPEED = 150;

const bool SWAP_MOTOR_SIDES = false;

// Software PWM for ENA (D2)
const unsigned long PWM_PERIOD = 2000UL;

int leftDuty = 0;
int rightDuty = 0;

// ==========================================
// RAMP SETTINGS
// ==========================================
const float RAMP_ANGLE = 15.0;
const float FLAT_ANGLE = 5.0;

const unsigned long RAMP_CONFIRM_MS = 150;
const unsigned long FLAT_CONFIRM_MS = 150;

// Stop for 1 second at the top
const unsigned long TOP_STOP_MS = 1000;

// Maximum time allowed for spinning
const unsigned long SPIN_TIMEOUT_MS = 15000;

// ==========================================
// MPU6050 VARIABLES
// ==========================================
float gravityX = 0;
float gravityY = 0;
float gravityZ = 0;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

float filteredX = 0;
float filteredY = 0;
float filteredZ = 0;

float rampAngle = 0;
float yawRate = 0;

const float FILTER_ALPHA = 0.25;

unsigned long lastMPUTime = 0;
unsigned long lastSpinSampleUs = 0;

float previousYawRate = 0;
float rotationAngle = 0;

bool firstSpinSample = true;

// ==========================================
// TIME VARIABLES
// ==========================================
unsigned long startTime = 0;
unsigned long stateStartTime = 0;
unsigned long spinStartTime = 0;

unsigned long rampDetectTime = 0;
unsigned long flatDetectTime = 0;
unsigned long lastLCDUpdate = 0;

// ==========================================
// ROBOT STATES
// ==========================================
enum RobotState {
  WAIT_RAMP,
  CLIMBING,
  TOP_SETTLE,
  SPINNING,
  FINISHED,
  MPU_ERROR
};

RobotState state = WAIT_RAMP;

// ==========================================
// MOTOR CONTROL
// ==========================================

void softPwm() {

  unsigned long t = micros() % PWM_PERIOD;

  unsigned long onTime =
    (unsigned long)leftDuty * PWM_PERIOD / 255UL;

  digitalWrite(ENA, t < onTime ? HIGH : LOW);
}


void drive(int left, int right) {

  if (SWAP_MOTOR_SIDES) {
    int temp = left;
    left = right;
    right = temp;
  }

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  leftDuty = abs(left);
  rightDuty = abs(right);

  // Left motor direction
  digitalWrite(IN1, left > 0 ? HIGH : LOW);
  digitalWrite(IN2, left < 0 ? HIGH : LOW);

  // Right motor direction
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);

  analogWrite(ENB, rightDuty);
}


void stopCar() {

  leftDuty = 0;
  rightDuty = 0;

  digitalWrite(ENA, LOW);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}


// ==========================================
// MPU6050 COMMUNICATION
// ==========================================

void writeMPU(byte reg, byte value) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}


bool readMPU(
  int16_t &ax,
  int16_t &ay,
  int16_t &az,
  int16_t &gx,
  int16_t &gy,
  int16_t &gz
) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  byte received = Wire.requestFrom(MPU_ADDR, (byte)14);

  if (received != 14) {

    while (Wire.available()) {
      Wire.read();
    }

    return false;
  }

  ax = ((int16_t)Wire.read() << 8) | Wire.read();
  ay = ((int16_t)Wire.read() << 8) | Wire.read();
  az = ((int16_t)Wire.read() << 8) | Wire.read();

  // Skip temperature
  Wire.read();
  Wire.read();

  gx = ((int16_t)Wire.read() << 8) | Wire.read();
  gy = ((int16_t)Wire.read() << 8) | Wire.read();
  gz = ((int16_t)Wire.read() << 8) | Wire.read();

  return true;
}


// ==========================================
// MPU CALIBRATION
// ==========================================

bool setupMPU() {

  Wire.begin();

  // Reduced I2C speed for reliability
  Wire.setClock(50000);

  delay(100);

  // Wake MPU6050
  writeMPU(0x6B, 0x00);

  delay(100);

  // Digital low-pass filter
  writeMPU(0x1A, 0x03);

  // Gyroscope +/-500 degrees/sec
  writeMPU(0x1B, 0x08);

  // Accelerometer +/-2g
  writeMPU(0x1C, 0x00);

  delay(100);

  long sumAX = 0;
  long sumAY = 0;
  long sumAZ = 0;

  long sumGX = 0;
  long sumGY = 0;
  long sumGZ = 0;

  const int samples = 200;

  lcd.clear();
  lcd.print("MPU CALIBRATING");

  lcd.setCursor(0, 1);
  lcd.print("Keep car still");

  for (int i = 0; i < samples; i++) {

    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    if (!readMPU(ax, ay, az, gx, gy, gz)) {
      return false;
    }

    sumAX += ax;
    sumAY += ay;
    sumAZ += az;

    sumGX += gx;
    sumGY += gy;
    sumGZ += gz;

    delay(5);
  }

  float averageAX = (float)sumAX / samples;
  float averageAY = (float)sumAY / samples;
  float averageAZ = (float)sumAZ / samples;

  gyroBiasX = (float)sumGX / samples;
  gyroBiasY = (float)sumGY / samples;
  gyroBiasZ = (float)sumGZ / samples;

  float magnitude = sqrt(
    averageAX * averageAX +
    averageAY * averageAY +
    averageAZ * averageAZ
  );

  if (magnitude < 1000) {
    return false;
  }

  gravityX = averageAX / magnitude;
  gravityY = averageAY / magnitude;
  gravityZ = averageAZ / magnitude;

  filteredX = gravityX;
  filteredY = gravityY;
  filteredZ = gravityZ;

  lastMPUTime = millis();

  return true;
}


// ==========================================
// UPDATE MPU READINGS
// ==========================================

bool updateMPU() {

  if (millis() - lastMPUTime < 20) {
    return true;
  }

  lastMPUTime = millis();

  int16_t ax, ay, az;
  int16_t gx, gy, gz;

  if (!readMPU(ax, ay, az, gx, gy, gz)) {
    return false;
  }

  float x = ax;
  float y = ay;
  float z = az;

  float magnitude = sqrt(x*x + y*y + z*z);

  if (magnitude > 1000) {

    x /= magnitude;
    y /= magnitude;
    z /= magnitude;

    filteredX += FILTER_ALPHA * (x - filteredX);
    filteredY += FILTER_ALPHA * (y - filteredY);
    filteredZ += FILTER_ALPHA * (z - filteredZ);
  }

  // Calculate ramp angle
  float dot =
    filteredX * gravityX +
    filteredY * gravityY +
    filteredZ * gravityZ;

  dot = constrain(dot, -1.0, 1.0);

  rampAngle = acos(dot) * 180.0 / PI;

  // Correct gyroscope readings
  float correctedGX = gx - gyroBiasX;
  float correctedGY = gy - gyroBiasY;
  float correctedGZ = gz - gyroBiasZ;

  yawRate = (
    correctedGX * gravityX +
    correctedGY * gravityY +
    correctedGZ * gravityZ
  ) / 65.5;

  // Integrate rotation during spinning
  if (state == SPINNING) {

    unsigned long now = micros();

    if (firstSpinSample) {

      previousYawRate = yawRate;
      lastSpinSampleUs = now;

      firstSpinSample = false;

    } else {

      float dt = (now - lastSpinSampleUs) / 1000000.0;

      rotationAngle +=
        (previousYawRate + yawRate) * 0.5 * dt;

      previousYawRate = yawRate;
      lastSpinSampleUs = now;
    }
  }

  return true;
}


// ==========================================
// START SPIN
// ==========================================

void startSpin() {

  stopCar();

  rotationAngle = 0;

  firstSpinSample = true;

  spinStartTime = millis();

  state = SPINNING;

  lcd.clear();

  drive(SPIN_SPEED, -SPIN_SPEED);
}


// ==========================================
// FINISH ROBOT
// ==========================================

void finishRun() {

  stopCar();

  state = FINISHED;

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("RUN COMPLETE");

  lcd.setCursor(0, 1);
  lcd.print("Time:");

  lcd.print((millis() - startTime) / 1000.0, 1);
  lcd.print("s");
}


// ==========================================
// LCD DISPLAY
// ==========================================

void updateLCD() {

  if (millis() - lastLCDUpdate < 200) {
    return;
  }

  lastLCDUpdate = millis();

  float elapsedTime = (millis() - startTime) / 1000.0;

  // First row: angle and status
  lcd.setCursor(0, 0);
  lcd.print("                ");
  lcd.setCursor(0, 0);

  if (state == WAIT_RAMP) {

    lcd.print("RAMP:");
    lcd.print(rampAngle, 1);
    lcd.print((char)223);
  }

  else if (state == CLIMBING) {

    lcd.print("CLIMB:");
    lcd.print(rampAngle, 1);
    lcd.print((char)223);
  }

  else if (state == TOP_SETTLE) {

    lcd.print("AT TOP - STOP");
  }

  else if (state == SPINNING) {

    lcd.print("SPIN:");
    lcd.print(fabs(rotationAngle), 1);
    lcd.print((char)223);
  }

  else if (state == FINISHED) {

    lcd.print("RUN COMPLETE");
  }

  else if (state == MPU_ERROR) {

    lcd.print("MPU ERROR");
  }

  // Second row: elapsed time
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);

  lcd.print("TIME:");
  lcd.print(elapsedTime, 1);
  lcd.print("s");
}


// ==========================================
// SETUP
// ==========================================

void setup() {

  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopCar();

  lcd.begin(16, 2);

  lcd.clear();
  lcd.print("RAMP ROBOT");

  lcd.setCursor(0, 1);
  lcd.print("Starting...");

  delay(1000);

  // Initialise MPU6050
  if (!setupMPU()) {

    stopCar();

    state = MPU_ERROR;

    lcd.clear();
    lcd.print("MPU READ ERROR");

    while (true) {
      softPwm();
    }
  }

  startTime = millis();

  state = WAIT_RAMP;

  // Start driving forward
  drive(STRAIGHT_SPEED, STRAIGHT_SPEED);

  lcd.clear();
}


// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  // Maintain left motor software PWM
  softPwm();

  // Read MPU6050
  if (!updateMPU()) {

    stopCar();

    state = MPU_ERROR;

    lcd.clear();
    lcd.print("MPU READ ERROR");

    while (true) {
      softPwm();
    }
  }

  unsigned long now = millis();

  // ========================================
  // STATE 1: WAIT FOR RAMP
  // ========================================

  if (state == WAIT_RAMP) {

    drive(STRAIGHT_SPEED, STRAIGHT_SPEED);

    if (rampAngle >= RAMP_ANGLE) {

      if (rampDetectTime == 0) {
        rampDetectTime = now;
      }

      if (now - rampDetectTime >= RAMP_CONFIRM_MS) {

        state = CLIMBING;

        rampDetectTime = 0;
      }

    } else {

      rampDetectTime = 0;
    }
  }


  // ========================================
  // STATE 2: CLIMB RAMP
  // ========================================

  else if (state == CLIMBING) {

    drive(STRAIGHT_SPEED, STRAIGHT_SPEED);

    if (rampAngle <= FLAT_ANGLE) {

      if (flatDetectTime == 0) {
        flatDetectTime = now;
      }

      if (now - flatDetectTime >= FLAT_CONFIRM_MS) {

        stopCar();

        state = TOP_SETTLE;

        stateStartTime = now;

        flatDetectTime = 0;
      }

    } else {

      flatDetectTime = 0;
    }
  }


  // ========================================
  // STATE 3: STOP AT TOP FOR 1 SECOND
  // ========================================

  else if (state == TOP_SETTLE) {

    stopCar();

    if (now - stateStartTime >= TOP_STOP_MS) {

      startSpin();
    }
  }


  // ========================================
  // STATE 4: SPIN 360 DEGREES
  // ========================================

  else if (state == SPINNING) {

    drive(SPIN_SPEED, -SPIN_SPEED);

    if (fabs(rotationAngle) >= 360.0) {

      finishRun();
    }

    else if (now - spinStartTime >= SPIN_TIMEOUT_MS) {

      stopCar();

      state = FINISHED;

      lcd.clear();

      lcd.print("SPIN TIMEOUT");

      lcd.setCursor(0, 1);
      lcd.print("Robot stopped");
    }
  }


  // ========================================
  // STATE 5: PERMANENT STOP
  // ========================================

  else if (state == FINISHED) {

    stopCar();

    while (true) {
      softPwm();
    }
  }


  // ========================================
  // ERROR STATE
  // ========================================

  else if (state == MPU_ERROR) {

    stopCar();

    while (true) {
      softPwm();
    }
  }

  updateLCD();
}