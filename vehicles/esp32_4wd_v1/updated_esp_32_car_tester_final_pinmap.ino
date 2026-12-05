// Historical standalone direct-motor tester; not the PlatformIO firmware.
// Current production wiring and selectable IMUs: see README.md, IMU selection.
/*
 * ============================================================
 *  ESP32 CAR — UPDATED HARDWARE TESTER
 *  Board  : ESP32 WROOM-38 (38-pin)
 *
 *  Updated for:
 *   - Final GPIO mapping
 *   - Separate TRIG pins for all HC-SR04 sensors
 *   - Merged PWM pins on each L298N
 *   - USB Serial debugging retained
 *   - Safe ESP32 pin usage
 *
 *  IMPORTANT:
 *   - HC-SR04 ECHO MUST go through level shifter/divider
 *   - LM393 modules recommended on 3.3V
 *   - Remove 5V-EN jumper on L298N if externally powered
 * ============================================================
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ============================================================
//  PIN DEFINITIONS
// ============================================================

// ------------------------------------------------------------
// L298N #1 (LEFT SIDE)
// ------------------------------------------------------------
#define L1_IN1   25
#define L1_IN2   26
#define L1_IN3   27
#define L1_IN4   14
#define L1_PWM   13   // ENA + ENB tied together

// ------------------------------------------------------------
// L298N #2 (RIGHT SIDE)
// ------------------------------------------------------------
#define L2_IN1   19
#define L2_IN2   23
#define L2_IN3   12
#define L2_IN4    0
#define L2_PWM   15   // ENA + ENB tied together

// ============================================================
// HC-SR04 ULTRASONIC SENSORS
// ============================================================

// Front
#define US_FRONT_TRIG   4
#define US_FRONT_ECHO   36   // VP

// Left
#define US_LEFT_TRIG    5
#define US_LEFT_ECHO    39   // VN

// Right
#define US_RIGHT_TRIG   16
#define US_RIGHT_ECHO   34

// Rear Left
#define US_RL_TRIG      17
#define US_RL_ECHO      35

// Rear Right
#define US_RR_TRIG      18
#define US_RR_ECHO       2

// ============================================================
// MPU6050 I2C
// ============================================================
#define MPU_SDA         21
#define MPU_SCL         22

// ============================================================
// LM393 SPEED SENSORS
// ============================================================
#define SPEED_LEFT      32
#define SPEED_RIGHT     33

// ============================================================
// PWM CONFIG
// ============================================================
#define PWM_FREQ        1000
#define PWM_RES         8

#define CH_LEFT         0
#define CH_RIGHT        1

// ============================================================
// GLOBALS
// ============================================================
volatile uint32_t leftPulses  = 0;
volatile uint32_t rightPulses = 0;

Adafruit_MPU6050 mpu;

// ============================================================
// INTERRUPTS
// ============================================================
void IRAM_ATTR leftSpeedISR() {
  leftPulses++;
}

void IRAM_ATTR rightSpeedISR() {
  rightPulses++;
}

// ============================================================
// HELPER FUNCTIONS
// ============================================================

void sep(const char* title = nullptr) {
  Serial.println();
  Serial.println(F("=================================================="));
  if (title) {
    Serial.print(F("  "));
    Serial.println(title);
    Serial.println(F("=================================================="));
  }
}

void pass(const char* msg) {
  Serial.print(F("[PASS] "));
  Serial.println(msg);
}

void fail(const char* msg) {
  Serial.print(F("[FAIL] "));
  Serial.println(msg);
}

void info(const char* msg) {
  Serial.print(F("[INFO] "));
  Serial.println(msg);
}

// ============================================================
// MOTOR CONTROL HELPERS
// ============================================================

void setLeftSpeed(uint8_t speed) {
  ledcWrite(L1_PWM, speed);
}

void setRightSpeed(uint8_t speed) {
  ledcWrite(L2_PWM, speed);
}

void stopAllMotors() {
  setLeftSpeed(0);
  setRightSpeed(0);

  digitalWrite(L1_IN1, LOW);
  digitalWrite(L1_IN2, LOW);
  digitalWrite(L1_IN3, LOW);
  digitalWrite(L1_IN4, LOW);

  digitalWrite(L2_IN1, LOW);
  digitalWrite(L2_IN2, LOW);
  digitalWrite(L2_IN3, LOW);
  digitalWrite(L2_IN4, LOW);
}

void testMotorPair(const char* name,
                   int in1, int in2,
                   int in3, int in4,
                   bool leftSide,
                   uint8_t speed = 150,
                   uint16_t testMs = 700) {

  Serial.print(F("Testing: "));
  Serial.println(name);

  if (leftSide) setLeftSpeed(speed);
  else          setRightSpeed(speed);

  // Forward
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);

  delay(testMs);

  stopAllMotors();
  delay(300);

  // Reverse
  if (leftSide) setLeftSpeed(speed);
  else          setRightSpeed(speed);

  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);

  delay(testMs);

  stopAllMotors();
  delay(300);

  pass(name);
}

// ============================================================
// HC-SR04
// ============================================================
float measureDistance_cm(int trigPin, int echoPin) {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(3);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000UL);

  if (duration == 0) {
    return -1.0f;
  }

  return (duration * 0.0343f) / 2.0f;
}

// ============================================================
// SETUP
// ============================================================
void setup() {

  Serial.begin(115200);
  delay(1200);

  Serial.println();
  Serial.println(F("ESP32 CAR HARDWARE TESTER"));
  Serial.println(F("Updated Final Wiring Version"));

  // ==========================================================
  // MOTOR GPIO SETUP
  // ==========================================================
  int motorPins[] = {
    L1_IN1, L1_IN2, L1_IN3, L1_IN4,
    L2_IN1, L2_IN2, L2_IN3, L2_IN4
  };

  for (int p : motorPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  // PWM
  ledcAttach(L1_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(L2_PWM, PWM_FREQ, PWM_RES);

  setLeftSpeed(0);
  setRightSpeed(0);

  // ==========================================================
  // HC-SR04 SETUP
  // ==========================================================

  int trigPins[] = {
    US_FRONT_TRIG,
    US_LEFT_TRIG,
    US_RIGHT_TRIG,
    US_RL_TRIG,
    US_RR_TRIG
  };

  int echoPins[] = {
    US_FRONT_ECHO,
    US_LEFT_ECHO,
    US_RIGHT_ECHO,
    US_RL_ECHO,
    US_RR_ECHO
  };

  for (int p : trigPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  for (int p : echoPins) {
    pinMode(p, INPUT);
  }

  // ==========================================================
  // SPEED SENSOR SETUP
  // ==========================================================
  pinMode(SPEED_LEFT, INPUT_PULLUP);
  pinMode(SPEED_RIGHT, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(SPEED_LEFT), leftSpeedISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(SPEED_RIGHT), rightSpeedISR, FALLING);

  // ==========================================================
  // MPU6050
  // ==========================================================
  Wire.begin(MPU_SDA, MPU_SCL);
  delay(500);  // Give MPU6050 time to be ready after power-on

  // ==========================================================
  // TESTS
  // ==========================================================

  // ----------------------------------------------------------
  // MOTOR TEST
  // ----------------------------------------------------------
  sep("MOTOR TESTS");

  info("Testing LEFT motor pair");
  testMotorPair(
    "LEFT SIDE",
    L1_IN1, L1_IN2,
    L1_IN3, L1_IN4,
    true
  );

  info("Testing RIGHT motor pair");
  testMotorPair(
    "RIGHT SIDE",
    L2_IN1, L2_IN2,
    L2_IN3, L2_IN4,
    false
  );

  // ----------------------------------------------------------
  // PWM SWEEP
  // ----------------------------------------------------------
  sep("PWM SWEEP TEST");

  digitalWrite(L1_IN1, HIGH);
  digitalWrite(L1_IN2, LOW);
  digitalWrite(L1_IN3, HIGH);
  digitalWrite(L1_IN4, LOW);

  digitalWrite(L2_IN1, HIGH);
  digitalWrite(L2_IN2, LOW);
  digitalWrite(L2_IN3, HIGH);
  digitalWrite(L2_IN4, LOW);

  for (int s = 0; s <= 255; s += 5) {
    setLeftSpeed(s);
    setRightSpeed(s);
    delay(20);
  }

  for (int s = 255; s >= 0; s -= 5) {
    setLeftSpeed(s);
    setRightSpeed(s);
    delay(20);
  }

  stopAllMotors();
  pass("PWM sweep complete");

  // ----------------------------------------------------------
  // ULTRASONIC TEST
  // ----------------------------------------------------------
  sep("HC-SR04 TESTS");

  const char* usNames[] = {
    "Front",
    "Left",
    "Right",
    "Rear Left",
    "Rear Right"
  };

  for (int i = 0; i < 5; i++) {

    float d = measureDistance_cm(trigPins[i], echoPins[i]);

    Serial.print(usNames[i]);
    Serial.print(F(" -> "));

    if (d < 0) {
      Serial.println(F("NO ECHO"));
    }
    else {
      Serial.print(d, 1);
      Serial.println(F(" cm"));
    }

    delay(80);
  }

  // ----------------------------------------------------------
  // MPU6050 TEST
  // ----------------------------------------------------------
  sep("MPU6050 TEST");
  
  if (!mpu.begin(0x68)) {  // Explicit address (we know it's 0x68 now)
    Serial.println("Retrying MPU6050...");
    delay(500);
    if (!mpu.begin(0x68)) {
      fail("MPU6050 initialization failed");
    }
  } else {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    Serial.print(F("Accel X="));
    Serial.print(a.acceleration.x, 2);
    Serial.print(F(" Y="));
    Serial.print(a.acceleration.y, 2);
    Serial.print(F(" Z="));
    Serial.println(a.acceleration.z, 2);

    Serial.print(F("Gyro Z="));
    Serial.println(g.gyro.z, 4);
  }

  // ----------------------------------------------------------
  // SPEED SENSOR TEST
  // ----------------------------------------------------------
  sep("SPEED SENSOR TEST");

  leftPulses = 0;
  rightPulses = 0;

  setLeftSpeed(160);
  setRightSpeed(160);

  digitalWrite(L1_IN1, HIGH);
  digitalWrite(L1_IN2, LOW);
  digitalWrite(L1_IN3, HIGH);
  digitalWrite(L1_IN4, LOW);

  digitalWrite(L2_IN1, HIGH);
  digitalWrite(L2_IN2, LOW);
  digitalWrite(L2_IN3, HIGH);
  digitalWrite(L2_IN4, LOW);

  delay(2000);

  stopAllMotors();

  Serial.print(F("Left pulses  : "));
  Serial.println(leftPulses);

  Serial.print(F("Right pulses : "));
  Serial.println(rightPulses);

  if (leftPulses > 5) pass("Left encoder working");
  else fail("Left encoder issue");

  if (rightPulses > 5) pass("Right encoder working");
  else fail("Right encoder issue");

  sep("ALL TESTS COMPLETE");
}

// ============================================================
// LOOP
// ============================================================
void loop() {

  sep("LIVE SENSOR MONITOR");

  // Ultrasonic
  float d1 = measureDistance_cm(US_FRONT_TRIG, US_FRONT_ECHO);
  float d2 = measureDistance_cm(US_LEFT_TRIG, US_LEFT_ECHO);
  float d3 = measureDistance_cm(US_RIGHT_TRIG, US_RIGHT_ECHO);
  float d4 = measureDistance_cm(US_RL_TRIG, US_RL_ECHO);
  float d5 = measureDistance_cm(US_RR_TRIG, US_RR_ECHO);

  Serial.print(F("Front      : ")); Serial.println(d1);
  Serial.print(F("Left       : ")); Serial.println(d2);
  Serial.print(F("Right      : ")); Serial.println(d3);
  Serial.print(F("Rear Left  : ")); Serial.println(d4);
  Serial.print(F("Rear Right : ")); Serial.println(d5);

  // MPU6050
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  Serial.print(F("Yaw Rate : "));
  Serial.println(g.gyro.z * (180.0f / PI));

  // Encoder pulses
  leftPulses = 0;
  rightPulses = 0;

  delay(500);

  Serial.print(F("Encoder Left  : "));
  Serial.println(leftPulses);

  Serial.print(F("Encoder Right : "));
  Serial.println(rightPulses);

  Serial.println();
  delay(3000);
}


