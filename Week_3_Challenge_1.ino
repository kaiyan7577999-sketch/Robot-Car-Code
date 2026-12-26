#include <LiquidCrystal.h>
#include <string.h>

// ---------- LCD ----------
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor driver ----------
const int ENA = 2;    // Left motor speed - software PWM
const int ENB = 3;    // Right motor speed - hardware PWM

const int IN1 = A1;   // Left motor direction
const int IN2 = A2;
const int IN3 = A3;   // Right motor direction
const int IN4 = A4;

// ---------- Line sensors ----------
const int SENSOR_L = 11;
const int SENSOR_R = 12;

const int SENSOR_L_BLACK = LOW;
const int SENSOR_R_BLACK = LOW;

// ---------- Encoders ----------
const int ENC_L = 1;
const int ENC_R = 13;

// ---------- Motor settings ----------
const int STRAIGHT_SPEED = 185;

const int TURN_OUTER_SPEED = 230;
const int TURN_INNER_SPEED = 90;

const int RECOVERY_SPEED = 210;

const bool SWAP_MOTOR_SIDES = false;
const bool ENABLE_FINISH = true;

// ---------- Lost line recovery ----------
const unsigned long CHECK_MS = 150;
const unsigned long SEARCH_FIRST_MS = 1000;
const unsigned long SEARCH_SECOND_MS = 2800;
const unsigned long SWEEP_PERIOD_MS = 3600;

// ---------- Finish and checkpoint ----------
const unsigned long FINISH_HOLD_MS = 10;
const unsigned long FINISH_ARM_MS = 16000;

const float CHECKPOINT_CM = 330.0;
const unsigned long CHECKPOINT_STOP_MS = 2000;

// ---------- Encoder calibration ----------
const float WHEEL_DIAMETER_CM = 6.5;
const int PULSES_PER_REV = 20;

const float CM_PER_PULSE =
  3.14159 * WHEEL_DIAMETER_CM / PULSES_PER_REV;


// ---------- Encoder interrupts ----------
volatile unsigned long leftPulses = 0;
volatile unsigned long rightPulses = 0;

volatile uint8_t lastPinB = 0;
volatile uint8_t lastPinD = 0;

// D13 = PB5
ISR(PCINT0_vect) {
  uint8_t now = PINB;
  uint8_t rising = now & ~lastPinB;

  lastPinB = now;

  if (rising & (1 << PB5)) {
    rightPulses++;
  }
}

// D1 = PD1
ISR(PCINT2_vect) {
  uint8_t now = PIND;
  uint8_t rising = now & ~lastPinD;

  lastPinD = now;

  if (rising & (1 << PD1)) {
    leftPulses++;
  }
}


// ---------- Distance calculation ----------
float getDistanceCm() {

  noInterrupts();

  unsigned long l = leftPulses;
  unsigned long r = rightPulses;

  interrupts();

  return (l + r) / 2.0 * CM_PER_PULSE;
}


// ---------- Motor PWM ----------
const unsigned long PWM_PERIOD = 2000UL;

int leftDuty = 0;
int rightDuty = 0;


// D2 software PWM
// D3 hardware PWM
void softPwm() {

  unsigned long t = micros() % PWM_PERIOD;

  digitalWrite(
    ENA,
    t < (unsigned long)leftDuty * PWM_PERIOD / 255UL
    ? HIGH : LOW
  );

}


// ---------- Motor movement ----------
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

  // Right motor hardware PWM
  analogWrite(ENB, rightDuty);
}


// Stop both motors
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


// ---------- Movement functions ----------
void forward() {

  drive(STRAIGHT_SPEED, STRAIGHT_SPEED);

}


// Both wheels move at different speeds
void turnLeft() {

  drive(TURN_INNER_SPEED, TURN_OUTER_SPEED);

}


void turnRight() {

  drive(TURN_OUTER_SPEED, TURN_INNER_SPEED);

}


// Reverse turning for line recovery
void searchLeft() {

  drive(-RECOVERY_SPEED, RECOVERY_SPEED);

}


void searchRight() {

  drive(RECOVERY_SPEED, -RECOVERY_SPEED);

}


// ---------- LCD ----------
unsigned long startTime = 0;
unsigned long lastLcd = 0;


void printTimeDistance(unsigned long elapsedMs) {

  lcd.setCursor(0, 1);

  lcd.print("D:");
  lcd.print(getDistanceCm() / 100.0, 2);

  lcd.print("m T:");
  lcd.print(elapsedMs / 1000.0, 1);

  lcd.print("s  ");

}


void displayStatus(
  bool leftBlack,
  bool rightBlack,
  const char* action,
  unsigned long elapsedMs
) {

  if (millis() - lastLcd < 300) return;

  lastLcd = millis();

  lcd.setCursor(0, 0);

  lcd.print("L:");
  lcd.print(leftBlack ? "B" : "W");

  lcd.print(" R:");
  lcd.print(rightBlack ? "B" : "W");

  lcd.print(" ");
  lcd.print(action);

  for (int i = strlen(action); i < 8; i++) {
    lcd.print(" ");
  }

  printTimeDistance(elapsedMs);

}


// ---------- Finish ----------
void finishRun(const char* message) {

  stopCar();

  unsigned long finalTime = millis() - startTime;

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(message);

  printTimeDistance(finalTime);

  while (true) {
    delay(1000);
  }

}


// ---------- State variables ----------
unsigned long bothBlackSince = 0;
unsigned long lostSince = 0;

int lastSeenSide = 1;

bool checkpointDone = false;


// ---------- Setup ----------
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

  lcd.print("LINE FOLLOWER");

  lcd.setCursor(0, 1);
  lcd.print("Starting...");

  delay(2000);

  lcd.clear();


  // Encoder interrupts

  lastPinB = PINB;
  lastPinD = PIND;

  PCMSK0 |= (1 << PCINT5);
  PCMSK2 |= (1 << PCINT17);

  PCICR |= (1 << PCIE0) | (1 << PCIE2);


  noInterrupts();

  leftPulses = 0;
  rightPulses = 0;

  interrupts();


  startTime = millis();

}


// ---------- Main loop ----------
void loop() {

  unsigned long now = millis();

  unsigned long elapsed = now - startTime;


  // Continuously update software PWM
  softPwm();


  // ---------- Checkpoint ----------
  if (!checkpointDone &&
      getDistanceCm() >= CHECKPOINT_CM) {

    checkpointDone = true;

    stopCar();

    lcd.clear();

    lcd.setCursor(0, 0);
    lcd.print("CHECKPOINT");

    printTimeDistance(elapsed);

    delay(CHECKPOINT_STOP_MS);

    startTime += CHECKPOINT_STOP_MS;

    lostSince = 0;
    bothBlackSince = 0;

    lcd.clear();

    return;
  }


  // ---------- Read sensors ----------
  bool leftBlack =
    (digitalRead(SENSOR_L) == SENSOR_L_BLACK);

  bool rightBlack =
    (digitalRead(SENSOR_R) == SENSOR_R_BLACK);

  const char* action = "";


  // ---------- BOTH BLACK ----------
  if (leftBlack && rightBlack) {

    lostSince = 0;

    if (bothBlackSince == 0) {
      bothBlackSince = now;
    }

    if (ENABLE_FINISH &&
        elapsed >= FINISH_ARM_MS &&
        now - bothBlackSince >= FINISH_HOLD_MS) {

      finishRun("TRACK FINISHED!");

    }

    forward();

    action = "FORWARD";

  }


  // ---------- LEFT BLACK, RIGHT WHITE ----------
  else if (leftBlack && !rightBlack) {

    bothBlackSince = 0;

    lostSince = 0;

    lastSeenSide = -1;

    turnLeft();

    action = "LEFT";

  }


  // ---------- LEFT WHITE, RIGHT BLACK ----------
  else if (!leftBlack && rightBlack) {

    bothBlackSince = 0;

    lostSince = 0;

    lastSeenSide = 1;

    turnRight();

    action = "RIGHT";

  }


  // ---------- BOTH WHITE ----------
  else {

    bothBlackSince = 0;

    if (lostSince == 0) {
      lostSince = now;
    }

    unsigned long lostTime = now - lostSince;


    if (lostTime < CHECK_MS) {

      forward();

      action = "CHECK";

    }

    else {

      int searchDirection;

      if (lostTime < SEARCH_FIRST_MS) {

        searchDirection = lastSeenSide;

      }

      else if (lostTime < SEARCH_SECOND_MS) {

        searchDirection = -lastSeenSide;

      }

      else {

        unsigned long phase =
          (lostTime - SEARCH_SECOND_MS) % SWEEP_PERIOD_MS;

        searchDirection =
          (phase < SWEEP_PERIOD_MS / 2)
          ? lastSeenSide
          : -lastSeenSide;

      }


      if (searchDirection < 0) {

        searchLeft();

        action = "SEARCH L";

      }

      else {

        searchRight();

        action = "SEARCH R";

      }

    }

  }


  // ---------- Update PWM ----------
  softPwm();


  // ---------- Update LCD ----------
  displayStatus(
    leftBlack,
    rightBlack,
    action,
    elapsed
  );

}