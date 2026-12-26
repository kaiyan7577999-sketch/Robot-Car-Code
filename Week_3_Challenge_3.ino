#include <LiquidCrystal.h>

// LCD Keypad Shield
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Ultrasonic sensor pins
#define TRIG 13
#define ECHO 1

// Motor driver pins
#define ENA 2
#define ENB 3

#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

// IR sensor pins
#define SENSOR_L 11
#define SENSOR_R 12

// Obstacle detection distances
#define STOP_DISTANCE 20
#define RESUME_DISTANCE 25

// Variables
long duration;
float distance;

bool obstacleDetected = false;

// ==================================
// SETUP
// ==================================

void setup()
{
    // Ultrasonic sensor
    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);

    // Motor driver
    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);

    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    // IR sensors
    pinMode(SENSOR_L, INPUT);
    pinMode(SENSOR_R, INPUT);

    // LCD
    lcd.begin(16, 2);
    lcd.print("Obstacle System");

    stopRobot();

    delay(1500);
}

// ==================================
// MAIN PROGRAM
// ==================================

void loop()
{
    // Measure obstacle distance
    distance = getDistance();

    // Display distance on LCD
    lcd.setCursor(0, 0);
    lcd.print("Distance:       ");
    lcd.setCursor(10, 0);
    lcd.print(distance);
    lcd.print("cm");

    // Check obstacle
    if (distance <= STOP_DISTANCE)
    {
        obstacleDetected = true;
    }
    else if (distance >= RESUME_DISTANCE)
    {
        obstacleDetected = false;
    }

    // Obstacle detected
    if (obstacleDetected == true)
    {
        stopRobot();

        lcd.setCursor(0, 1);
        lcd.print("Obstacle Stop   ");
    }
    else
    {
        lcd.setCursor(0, 1);
        lcd.print("Moving Forward  ");

        // Continue line following
        lineFollowing();
    }

    delay(50);
}

// ==================================
// ULTRASONIC DISTANCE MEASUREMENT
// ==================================

float getDistance()
{
    digitalWrite(TRIG, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);

    duration = pulseIn(ECHO, HIGH, 25000);

    // No echo received
    if (duration == 0)
    {
        return 999;
    }

    // Calculate distance in cm
    distance = duration * 0.0343 / 2;

    return distance;
}

// ==================================
// LINE FOLLOWING
// ==================================

void lineFollowing()
{
    int leftSensor = digitalRead(SENSOR_L);
    int rightSensor = digitalRead(SENSOR_R);

    // Both sensors detect black
    if (leftSensor == LOW && rightSensor == LOW)
    {
        moveForward();
    }

    // Left sensor detects black
    else if (leftSensor == LOW && rightSensor == HIGH)
    {
        turnLeft();
    }

    // Right sensor detects black
    else if (leftSensor == HIGH && rightSensor == LOW)
    {
        turnRight();
    }

    // Both sensors detect white
    else
    {
        stopRobot();
    }
}

// ==================================
// MOTOR CONTROL
// ==================================

void moveForward()
{
    digitalWrite(ENA, HIGH);
    digitalWrite(ENB, HIGH);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void turnLeft()
{
    digitalWrite(ENA, HIGH);
    digitalWrite(ENB, LOW);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}

void turnRight()
{
    digitalWrite(ENA, LOW);
    digitalWrite(ENB, HIGH);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void stopRobot()
{
    digitalWrite(ENA, LOW);
    digitalWrite(ENB, LOW);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}