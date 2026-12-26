#include <LiquidCrystal.h>
#include <SoftwareSerial.h>

// ---------- LCD ----------
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Bluetooth ----------
// HC-05 TXD -> Arduino D12
// HC-05 RXD is not connected (receive-only control)
// D11 is the unused SoftwareSerial transmit pin.
SoftwareSerial BT(12, 11); // Arduino RX, TX

// ---------- Motor driver ----------
const int ENA = 2;    // Left motor speed - software PWM
const int ENB = 3;    // Right motor speed - hardware PWM

const int IN1 = A1;   // Left motor direction
const int IN2 = A2;
const int IN3 = A3;   // Right motor direction
const int IN4 = A4;

// ---------- Motor settings ----------
const int STRAIGHT_SPEED = 185;
const int TURN_OUTER_SPEED = 230;
const int TURN_INNER_SPEED = 90;
const bool SWAP_MOTOR_SIDES = false;

// If the phone stops sending movement commands, stop the car.
// The phone app should repeatedly send F, B, L, or R while a button is held.
const unsigned long COMMAND_TIMEOUT_MS = 300;

// ---------- Motor PWM ----------
const unsigned long PWM_PERIOD = 2000UL;
int leftDuty = 0;
int rightDuty = 0;

// D2 software PWM
void softPwm() {
  unsigned long t = micros() % PWM_PERIOD;
  digitalWrite(ENA,
    t < (unsigned long)leftDuty * PWM_PERIOD / 255UL ? HIGH : LOW);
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

void moveForward() {
  drive(STRAIGHT_SPEED, STRAIGHT_SPEED);
}

void moveBackward() {
  drive(-STRAIGHT_SPEED, -STRAIGHT_SPEED);
}

void turnLeft() {
  drive(TURN_INNER_SPEED, TURN_OUTER_SPEED);
}

void turnRight() {
  drive(TURN_OUTER_SPEED, TURN_INNER_SPEED);
}

// ---------- LCD status ----------
char currentCommand = '-';
unsigned long lastCommandTime = 0;
unsigned long lastLcdUpdate = 0;

void showStatus(const char *status) {
  if (millis() - lastLcdUpdate < 200) return;
  lastLcdUpdate = millis();

  lcd.setCursor(0, 0);
  lcd.print("Bluetooth Control");
  lcd.setCursor(0, 1);
  lcd.print(status);
  lcd.print("        ");
}

// ---------- Setup ----------
void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopCar();

  lcd.begin(16, 2);
  lcd.print("BT Car Control");
  lcd.setCursor(0, 1);
  lcd.print("Waiting...");

  BT.begin(9600);
}

// ---------- Main loop ----------
void loop() {
  // Keep the software PWM for the left motor running.
  softPwm();

  // Read incoming Bluetooth commands.
  while (BT.available() > 0) {
    char command = BT.read();

    // Accept uppercase and lowercase commands.
    if (command >= 'a' && command <= 'z') {
      command = command - 'a' + 'A';
    }

    if (command == 'F' || command == 'B' ||
        command == 'L' || command == 'R') {
      currentCommand = command;
      lastCommandTime = millis();

      if (command == 'F') {
        moveForward();
        showStatus("FORWARD");
      } else if (command == 'B') {
        moveBackward();
        showStatus("BACKWARD");
      } else if (command == 'L') {
        turnLeft();
        showStatus("LEFT");
      } else if (command == 'R') {
        turnRight();
        showStatus("RIGHT");
      }
    }
  }

  // Stop automatically when the phone stops sending commands.
  if (currentCommand != '-' &&
      millis() - lastCommandTime > COMMAND_TIMEOUT_MS) {
    stopCar();
    currentCommand = '-';
    showStatus("STOPPED");
  }

  // Continue software PWM while the loop is running.
  softPwm();
}