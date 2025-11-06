/*
  FINAL Self-Balancing Robot Code (with serial data)
  --------------------------------------------------
  Hardware:
   - Arduino UNO/Nano
   - MPU6050 (SDA=A4, SCL=A5)
   - L298N Motor Driver (5V-EN jumper ON)
   - Motors: 12V 100RPM
   - Battery: 4x Li-ion (12V–16.8V)
   - Arduino powered via USB (common ground with L298N)

  Shows:
   ang (tilt angle)
   gyro (gyro rate)
   err (error)
   u (PID output)
   set (setpoint)
   fallen (safety status)
*/

#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050.h"

MPU6050 mpu;

// -------------------- Motor Driver Pins --------------------
#define ENA 3
#define IN1 4
#define IN2 5
#define ENB 6
#define IN3 8
#define IN4 7

// -------------------- Control Constants --------------------
float DT = 0.01;             // Loop time (s)
float ALPHA = 0.98;          // Complementary filter weight
float FALL_ANGLE = 45.0;     // Degrees beyond which robot stops
float gyroOffset = 0;

// PID constants (tune these)
float Kp = 22.0;
float Ki = 0.02;
float Kd = 1.0;

// PID variables
float setpoint = 0.0;
float errSum = 0, lastErr = 0;
float angle = 0;
unsigned long lastMs = 0;
bool fallen = false;

// -------------------- Motor Functions --------------------
void motorDrive(int pwm) {
  int speed = abs(pwm);
  if (speed > 0 && speed < 100) speed = 100; // base torque for 100RPM motors
  if (speed > 255) speed = 255;
  bool fwd = (pwm > 0);

  // Forward direction wiring (change if motors reversed)
  digitalWrite(IN1, fwd ? HIGH : LOW);
  digitalWrite(IN2, fwd ? LOW : HIGH);
  digitalWrite(IN3, fwd ? HIGH : LOW);
  digitalWrite(IN4, fwd ? LOW : HIGH);

  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
}

void motorStop() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// -------------------- Setup --------------------
void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  motorStop();

  // Initialize MPU6050
  mpu.initialize();
  Serial.println("Calibrating gyro... keep robot steady...");
  long sum = 0;
  for (int i = 0; i < 500; i++) {
    sum += mpu.getRotationY();
    delay(3);
  }
  gyroOffset = sum / 500.0;
  Serial.print("Gyro bias (deg/s): ");
  Serial.println(gyroOffset);

  Serial.println("Hold robot upright for 2 seconds...");
  delay(2000);

  // Auto-learn upright angle
  float s = 0;
  for (int i = 0; i < 200; i++) {
    int16_t ax, ay, az;
    mpu.getAcceleration(&ax, &ay, &az);
    s += atan2((float)ax, (float)az) * 180.0 / PI;
    delay(5);
  }
  setpoint = s / 200.0;
  Serial.print("Learned upright angle = ");
  Serial.println(setpoint, 2);

  lastMs = millis();
  Serial.println("=== Balancing Start ===");
}

// -------------------- Main Loop --------------------
void loop() {
  unsigned long now = millis();
  if (now - lastMs < 10) return;  // 100 Hz
  lastMs = now;

  // --- Read MPU6050 data ---
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  float accelAngle = atan2((float)ax, (float)az) * 180.0 / PI;
  float gyroRate   = (gy - gyroOffset) / 131.0; // deg/s

  // --- Complementary filter ---
  angle = ALPHA * (angle + gyroRate * DT) + (1 - ALPHA) * accelAngle;

  // --- PID Control ---
  float err = setpoint - angle;
  errSum += err * DT;
  float dErr = (err - lastErr) / DT;
  lastErr = err;

  float u = Kp * err + Ki * errSum + Kd * dErr;
  if (u > 255) u = 255;
  if (u < -255) u = -255;

  // --- Safety check ---
  if (fabs(angle - setpoint) > FALL_ANGLE) {
    fallen = true;
    motorStop();
  } else {
    if (fallen) { errSum = 0; lastErr = 0; } // reset PID when recovering
    fallen = false;
    motorDrive((int)u);
  }

  // --- Serial Output ---
  static int n = 0;
  if (++n >= 10) { // Print every ~100 ms
    n = 0;
    Serial.print("ang="); Serial.print(angle, 2);
    Serial.print(" | gyro="); Serial.print(gyroRate, 2);
    Serial.print(" | err="); Serial.print(err, 2);
    Serial.print(" | u="); Serial.print(u, 1);
    Serial.print(" | set="); Serial.print(setpoint, 2);
    Serial.print(" | fallen="); Serial.println(fallen);
  }
}