#include <LiquidCrystal.h>

// LCD shield pins: RS, EN, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor driver (ENA/ENB jumper caps OFF) ----------
const int ENA = 2;    // left speed
const int ENB = 3;    // right speed
const int IN1 = A1;   // left direction
const int IN2 = A2;
const int IN3 = A3;   // right direction
const int IN4 = A4;

// ---------- Line sensors (digital outputs) ----------
const int SENSOR_L = 11;   // D11
const int SENSOR_R = 12;   // D12

// ---------- Encoders ----------
const int ENC_L = 1;       // D1  (PD1)
const int ENC_R = 13;      // D13 (PB5)

// ---------- SETTINGS ----------
const int SPEED     = 140;   // straight driving, 0-255 (lower = less overshoot)

const bool BLACK_IS_LOW     = true;    // false if sensors read the other way round
const bool SWAP_MOTOR_SIDES = false;   // true if the car steers away from the line
const bool ENABLE_FINISH    = true;    // false while testing turns

// ---------- Turn settings (for 90 degree corners) ----------
const int TURN_SPEED            = 220;   // outside wheel forward speed while turning
const int TURN_BACK             = 220;   // sensor-side wheel REVERSE speed while turning (never stops)
const unsigned long MIN_TURN_MS = 80;    // keep pivoting at least this long
const unsigned long MAX_TURN_MS = 400;   // safety timeout
// Pre-move: short drive between "sensor sees line" and "start pivot".
// Negative speed = back up (use if the car goes past the corner before turning)
// Positive speed = drive forward (use if the car turns before reaching the corner)
const int PRE_MOVE_SPEED           = -150;
const unsigned long PRE_MOVE_MS    = 130;   // 0 = pivot immediately

// Encoder calibration
const float WHEEL_DIAMETER_CM = 6.5;   // measure your wheel
const int   PULSES_PER_REV    = 20;    // slots in the encoder disc
const float CM_PER_PULSE = 3.14159 * WHEEL_DIAMETER_CM / PULSES_PER_REV;

const unsigned long FINISH_HOLD_MS = 200;   // both sensors on black this long = stop
// ------------------------------

// ---------- Encoder interrupts ----------
// Signed counters: the encoders only give pulses (no direction), so each
// pulse is added or subtracted using the direction the wheel is being driven.
volatile long leftPulses  = 0;
volatile long rightPulses = 0;
volatile int8_t leftDir  = 1;    // +1 forward, -1 reverse
volatile int8_t rightDir = 1;
volatile uint8_t lastPinB = 0;
volatile uint8_t lastPinD = 0;

// D13 = PB5 (right encoder)
ISR(PCINT0_vect) {
  uint8_t now = PINB;
  uint8_t rising = now & ~lastPinB;
  lastPinB = now;
  if (rising & (1 << PB5)) rightPulses += rightDir;
}

// D1 = PD1 (left encoder)
ISR(PCINT2_vect) {
  uint8_t now = PIND;
  uint8_t rising = now & ~lastPinD;
  lastPinD = now;
  if (rising & (1 << PD1)) leftPulses += leftDir;
}

float getDistanceCm() {
  noInterrupts();
  long l = leftPulses;
  long r = rightPulses;
  interrupts();
  float cm = (l + r) / 2.0 * CM_PER_PULSE;
  return cm < 0 ? 0 : cm;
}

// ---------- Motors ----------
const unsigned long PWM_PERIOD = 2000UL;    // software PWM period (us)
int leftDuty  = 0;
int rightDuty = 0;

void softPwm() {
  unsigned long t = micros() % PWM_PERIOD;
  digitalWrite(ENA, t < (unsigned long)leftDuty  * PWM_PERIOD / 255UL ? HIGH : LOW);
  digitalWrite(ENB, t < (unsigned long)rightDuty * PWM_PERIOD / 255UL ? HIGH : LOW);
}

// Signed speeds: positive = forward, negative = backward, 0 = stopped
void drive(int left, int right) {
  if (SWAP_MOTOR_SIDES) { int tmp = left; left = right; right = tmp; }
  leftDuty  = abs(left);
  rightDuty = abs(right);
  // Tell the encoder interrupts which way each wheel is turning
  if (left  != 0) leftDir  = (left  > 0) ? 1 : -1;
  if (right != 0) rightDir = (right > 0) ? 1 : -1;
  digitalWrite(IN1, left  > 0 ? HIGH : LOW);
  digitalWrite(IN2, left  < 0 ? HIGH : LOW);
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);
}

void stopCar() {
  leftDuty  = 0;
  rightDuty = 0;
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
}

bool onBlack(int pin) {
  bool v = digitalRead(pin);
  return BLACK_IS_LOW ? !v : v;
}

// ---------- LCD ----------
void showStatus(unsigned long ms, float cm, const char* msg) {
  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(ms / 1000.0, 1);
  lcd.print("s ");
  lcd.print(msg);
  lcd.print("     ");
  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print(cm, 1);
  lcd.print(" cm   ");
}

unsigned long startTime, lastLcd = 0, bothBlackSince = 0;
bool finished = false;

// Turn latch
int turnDir = 0;                 // -1 = turning left, +1 = turning right, 0 = none
unsigned long turnStart = 0;

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_R, INPUT);
  pinMode(ENC_L, INPUT);
  pinMode(ENC_R, INPUT);

  stopCar();
  lcd.begin(16, 2);
  lcd.print("Line Follower");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(2000);   // time to place the car on the track
  lcd.clear();

  // Pin-change interrupts: D13 (port B) and D1 (port D)
  lastPinB = PINB;
  lastPinD = PIND;
  PCMSK0 |= (1 << PCINT5);    // D13
  PCMSK2 |= (1 << PCINT17);   // D1
  PCICR  |= (1 << PCIE0) | (1 << PCIE2);

  startTime = millis();
}

void loop() {
  if (finished) return;

  unsigned long now = millis();
  bool left  = onBlack(SENSOR_L);
  bool right = onBlack(SENSOR_R);
  const char* msg = "";

  if (left && right) {
    turnDir = 0;   // cancel any stale turn
    // Both on black: possible finish line
    if (bothBlackSince == 0) bothBlackSince = now;
    if (ENABLE_FINISH && now - bothBlackSince >= FINISH_HOLD_MS) {
      stopCar();
      finished = true;
      lcd.clear();
      showStatus(now - startTime, getDistanceCm(), "DONE");
      return;
    }
    drive(SPEED, SPEED);
    msg = "ALL";
  } else {
    bothBlackSince = 0;

    // Start a new turn when a sensor sees the line
    if (turnDir == 0) {
      if (left)       { turnDir = -1; turnStart = now; }
      else if (right) { turnDir = +1; turnStart = now; }
    }

    if (turnDir != 0) {
      bool stillOnLine = (turnDir < 0) ? left : right;
      unsigned long t = now - turnStart;

      if (t < PRE_MOVE_MS) {
        // Phase 1: back up (or creep forward) to put the wheels over the corner
        drive(PRE_MOVE_SPEED, PRE_MOVE_SPEED);
        msg = "PRE";
      } else {
        // Phase 2: pivot
        unsigned long p = t - PRE_MOVE_MS;

        // Finish turn: held long enough AND sensor is off the line (or timeout)
        if ((p >= MIN_TURN_MS && !stillOnLine) || p >= MAX_TURN_MS) {
          turnDir = 0;
          drive(SPEED, SPEED);
          msg = "FWD";
        } else if (turnDir < 0) {
          drive(-TURN_BACK, TURN_SPEED);    // left sensor: left wheel reverses
          msg = "L";
        } else {
          drive(TURN_SPEED, -TURN_BACK);    // right sensor: right wheel reverses
          msg = "R";
        }
      }
    } else {
      drive(SPEED, SPEED);
      msg = "FWD";
    }
  }

  softPwm();   // keep the enable pins pulsing

  // Refresh the LCD 5 times a second (skip while turning)
  if (turnDir == 0 && now - lastLcd >= 200) {
    lastLcd = now;
    showStatus(now - startTime, getDistanceCm(), msg);
  }
}