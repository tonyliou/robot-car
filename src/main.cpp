#include <Arduino.h>

// --- Motor pins ---
#define L_MOTOR_FWD  5
#define L_MOTOR_BWD  3
#define R_MOTOR_FWD  9
#define R_MOTOR_BWD  6

// --- Ultrasonic sensor pins ---
#define FRONT_TRIG   4
#define FRONT_ECHO   2
#define LEFT_TRIG   10
#define LEFT_ECHO   11
#define RIGHT_TRIG   8
#define RIGHT_ECHO   7

// --- Filter settings ---
#define MEDIAN_SAMPLES 5
#define EMA_ALPHA      0.2f

// --- Distance readings (cm) ---
float distFront = 0;
float distLeft  = 0;
float distRight = 0;

// Returns raw distance in cm (0 = timeout)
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

// Insertion sort then return middle element
float medianFilter(float* arr, int n) {
    for (int i = 1; i < n; i++) {
        float key = arr[i];
        int j = i - 1;
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
    return arr[n / 2];
}

// Median of MEDIAN_SAMPLES readings, then EMA smoothing
float getFilteredDistance(int trig, int echo, float& emaState) {
    float samples[MEDIAN_SAMPLES];
    for (int i = 0; i < MEDIAN_SAMPLES; i++) {
        samples[i] = getDistance(trig, echo);
        delayMicroseconds(500);
    }
    float median = medianFilter(samples, MEDIAN_SAMPLES);
    // Skip timeout readings (0) from EMA update
    if (median > 0) {
        emaState = EMA_ALPHA * median + (1.0f - EMA_ALPHA) * emaState;
    }
    return emaState;
}

void readAllSensors() {
    distFront = getFilteredDistance(FRONT_TRIG, FRONT_ECHO, distFront);
    distLeft  = getFilteredDistance(LEFT_TRIG,  LEFT_ECHO,  distLeft);
    distRight = getFilteredDistance(RIGHT_TRIG, RIGHT_ECHO, distRight);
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
