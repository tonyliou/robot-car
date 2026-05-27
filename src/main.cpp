#include <Arduino.h>

// --- Motor pins ---
#define L_MOTOR_FWD  3
#define L_MOTOR_BWD  5
#define R_MOTOR_FWD  6
#define R_MOTOR_BWD  9

// --- Ultrasonic sensor pins ---
#define FRONT_TRIG   4
#define FRONT_ECHO   2
#define LEFT_TRIG   10
#define LEFT_ECHO   11
#define RIGHT_TRIG   8
#define RIGHT_ECHO   7

// --- Distance readings (cm) ---
float distFront = 0;
float distLeft  = 0;
float distRight = 0;

// Returns distance in cm
float getDistance(int trig, int echo) {
    pinMode(trig, OUTPUT);
    digitalWrite(trig, LOW);
    delayMicroseconds(2);
    digitalWrite(trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig, LOW);

    pinMode(echo, INPUT);
    return pulseIn(echo, HIGH, 30000) / 58.0;
}

void readAllSensors() {
    distFront = getDistance(FRONT_TRIG, FRONT_ECHO);
    distLeft  = getDistance(LEFT_TRIG,  LEFT_ECHO);
    distRight = getDistance(RIGHT_TRIG, RIGHT_ECHO);
}

void printSensors() {
    Serial.print("Front: "); Serial.print(distFront, 1);
    Serial.print(" cm  |  Left: "); Serial.print(distLeft, 1);
    Serial.print(" cm  |  Right: "); Serial.print(distRight, 1);
    Serial.println(" cm");
}

// Speed range: -100 (full reverse) to +100 (full forward), 0 = stop
void setMotorLeft(float speed) {
    speed = constrain(speed, -100, 100);
    if (speed == 0) {
        analogWrite(L_MOTOR_FWD, 0);
        analogWrite(L_MOTOR_BWD, 0);
    } else if (speed > 0) {
        analogWrite(L_MOTOR_FWD, (2.565656566 * (speed - 1)) + 1);
        analogWrite(L_MOTOR_BWD, 0);
    } else {
        analogWrite(L_MOTOR_FWD, 0);
        analogWrite(L_MOTOR_BWD, (2.565656566 * (-speed - 1)) + 1);
    }
}

void setMotorRight(float speed) {
    speed = constrain(speed, -100, 100);
    if (speed == 0) {
        analogWrite(R_MOTOR_FWD, 0);
        analogWrite(R_MOTOR_BWD, 0);
    } else if (speed > 0) {
        analogWrite(R_MOTOR_FWD, (2.565656566 * (speed - 1)) + 1);
        analogWrite(R_MOTOR_BWD, 0);
    } else {
        analogWrite(R_MOTOR_FWD, 0);
        analogWrite(R_MOTOR_BWD, (2.565656566 * (-speed - 1)) + 1);
    }
}

void setMotors(float leftSpeed, float rightSpeed) {
    setMotorLeft(leftSpeed);
    setMotorRight(rightSpeed);
}

void setup() {
    Serial.begin(9600);
    pinMode(L_MOTOR_FWD, OUTPUT);
    pinMode(L_MOTOR_BWD, OUTPUT);
    pinMode(R_MOTOR_FWD, OUTPUT);
    pinMode(R_MOTOR_BWD, OUTPUT);
}

void loop() {
    readAllSensors();
    printSensors();

    // Add control logic here
    // e.g. setMotors(50, 50);

    delay(100);
}
