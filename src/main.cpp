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
#define MEDIAN_SAMPLES 3
#define EMA_ALPHA      0.4f

// --- Output mode: comment out for human-readable, keep for Serial Plotter ---
#define PLOTTER_MODE

// --- Sensor FSM timing ---
#define ECHO_TIMEOUT_US   10000UL  // 10ms max echo ~171cm
#define ECHO_WAIT_TIMEOUT 12000UL  // max wait for echo to go HIGH after trigger
#define INTER_SAMPLE_MS      20UL  // HC-SR04: >=20ms between triggers

// --- Distance readings (cm) ---
float distFront = 0;   // EMA-filtered
float distLeft  = 0;
float distRight = 0;

float rawFront = 0;    // median only (pre-EMA)
float rawLeft  = 0;
float rawRight = 0;

float lastSamples[3][MEDIAN_SAMPLES];  // individual raw samples per sensor

// --- Sensor FSM state ---
enum SensorState { SS_IDLE, SS_WAIT_ECHO_HIGH, SS_WAIT_ECHO_LOW, SS_COOLDOWN };

static const uint8_t TRIG_PIN[3] = { FRONT_TRIG, LEFT_TRIG,  RIGHT_TRIG };
static const uint8_t ECHO_PIN[3] = { FRONT_ECHO, LEFT_ECHO,  RIGHT_ECHO };
static float* const  DIST_OUT[3] = { &distFront,  &distLeft,   &distRight };
static float* const  RAW_OUT[3]  = { &rawFront,   &rawLeft,    &rawRight  };

static SensorState   sState       = SS_IDLE;
static uint8_t       sCurSensor   = 0;
static uint8_t       sSampleCount = 0;
static float         sSamples[MEDIAN_SAMPLES];
static float         sEmaState[3] = { 0.0f, 0.0f, 0.0f };
static unsigned long sStateStart  = 0;  // millis() in IDLE/COOLDOWN, micros() in WAIT states
static unsigned long sEchoStart   = 0;  // micros() when echo went HIGH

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

void updateSensors() {
    unsigned long now_us = micros();
    unsigned long now_ms = millis();

    switch (sState) {
    case SS_IDLE:
        if (now_ms - sStateStart < INTER_SAMPLE_MS) return;
        digitalWrite(TRIG_PIN[sCurSensor], LOW);
        delayMicroseconds(2);
        digitalWrite(TRIG_PIN[sCurSensor], HIGH);
        delayMicroseconds(10);
        digitalWrite(TRIG_PIN[sCurSensor], LOW);
        sStateStart = now_us;
        sState = SS_WAIT_ECHO_HIGH;
        break;

    case SS_WAIT_ECHO_HIGH:
        if (digitalRead(ECHO_PIN[sCurSensor]) == HIGH) {
            sEchoStart = micros();
            sState = SS_WAIT_ECHO_LOW;
        } else if (now_us - sStateStart > ECHO_WAIT_TIMEOUT) {
            sSamples[sSampleCount++] = 0.0f;
            sStateStart = now_ms;
            sState = SS_COOLDOWN;
        }
        break;

    case SS_WAIT_ECHO_LOW:
        if (digitalRead(ECHO_PIN[sCurSensor]) == LOW) {
            unsigned long dur = micros() - sEchoStart;
            sSamples[sSampleCount++] = (dur < ECHO_TIMEOUT_US) ? dur / 58.0f : 0.0f;
            sStateStart = now_ms;
            sState = SS_COOLDOWN;
        } else if (micros() - sEchoStart > ECHO_TIMEOUT_US) {
            sSamples[sSampleCount++] = 0.0f;
            sStateStart = now_ms;
            sState = SS_COOLDOWN;
        }
        break;

    case SS_COOLDOWN:
        if (now_ms - sStateStart < INTER_SAMPLE_MS) return;
        if (sSampleCount < MEDIAN_SAMPLES) {
            sStateStart = now_ms - INTER_SAMPLE_MS;
            sState = SS_IDLE;
        } else {
            memcpy(lastSamples[sCurSensor], sSamples, sizeof(sSamples));
            float median = medianFilter(sSamples, MEDIAN_SAMPLES);
            *RAW_OUT[sCurSensor] = median;
            if (median > 0.0f)
                sEmaState[sCurSensor] = EMA_ALPHA * median + (1.0f - EMA_ALPHA) * sEmaState[sCurSensor];
            *DIST_OUT[sCurSensor] = sEmaState[sCurSensor];
            sSampleCount = 0;
            sCurSensor   = (sCurSensor + 1) % 3;
            sStateStart  = now_ms - INTER_SAMPLE_MS;
            sState = SS_IDLE;
        }
        break;
    }
}

#ifdef PLOTTER_MODE
void printSensors() {
    // Front sensor only: Raw1, Raw2, Raw3, Median, EMA (5 channels)
    Serial.print(F("Front_Raw1:")); Serial.print(lastSamples[0][0], 1); Serial.print(F(","));
    Serial.print(F("Front_Raw2:")); Serial.print(lastSamples[0][1], 1); Serial.print(F(","));
    Serial.print(F("Front_Raw3:")); Serial.print(lastSamples[0][2], 1); Serial.print(F(","));
    Serial.print(F("Front_Median:")); Serial.print(rawFront,  1); Serial.print(F(","));
    Serial.print(F("Front_EMA:"));    Serial.println(distFront, 1);
}
#else
void printSensors() {
    const float* f = lastSamples[0];
    const float* l = lastSamples[1];
    const float* r = lastSamples[2];
    Serial.println(F("          Front    Left   Right"));
    for (int i = 0; i < MEDIAN_SAMPLES; i++) {
        Serial.print(F("S")); Serial.print(i + 1);
        Serial.print(F("(cm):  "));
        Serial.print(f[i], 1); Serial.print(F("   "));
        Serial.print(l[i], 1); Serial.print(F("   "));
        Serial.println(r[i], 1);
    }
    Serial.print(F("Med(cm): "));
    Serial.print(rawFront,  1); Serial.print(F("   "));
    Serial.print(rawLeft,   1); Serial.print(F("   "));
    Serial.println(rawRight, 1);
    Serial.print(F("EMA(cm): "));
    Serial.print(distFront, 1); Serial.print(F("   "));
    Serial.print(distLeft,  1); Serial.print(F("   "));
    Serial.println(distRight, 1);
    Serial.println(F("------------------------------"));
}
#endif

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
    Serial.begin(115200);

    pinMode(L_MOTOR_FWD, OUTPUT);
    pinMode(L_MOTOR_BWD, OUTPUT);
    pinMode(R_MOTOR_FWD, OUTPUT);
    pinMode(R_MOTOR_BWD, OUTPUT);

    pinMode(FRONT_TRIG, OUTPUT); pinMode(FRONT_ECHO, INPUT);
    pinMode(LEFT_TRIG,  OUTPUT); pinMode(LEFT_ECHO,  INPUT);
    pinMode(RIGHT_TRIG, OUTPUT); pinMode(RIGHT_ECHO, INPUT);
    digitalWrite(FRONT_TRIG, LOW);
    digitalWrite(LEFT_TRIG,  LOW);
    digitalWrite(RIGHT_TRIG, LOW);

    sStateStart = millis() - INTER_SAMPLE_MS;  // first trigger fires immediately
}

void loop() {
    updateSensors();

    // Add control logic here — runs at thousands of Hz
    // distFront / distLeft / distRight update asynchronously
    // e.g. setMotors(50, 50);

    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 100) {
        lastPrint = millis();
        printSensors();
    }
}
