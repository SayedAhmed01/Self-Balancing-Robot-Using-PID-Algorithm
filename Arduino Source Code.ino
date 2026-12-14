#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

Adafruit_MPU6050 mpu;

// L298N motor driver pins
const int ENA = 5;
const int IN1 = 9;
const int IN2 = 10;

const int ENB = 6;
const int IN3 = 11;
const int IN4 = 12;

// Tune these values after testing
float Kp = 18.0;
float Ki = 0.0;
float Kd = 0.8;

// Set after mounting and checking sensor orientation
float targetAngle = 0.0;
float angle = 0.0;
float integral = 0.0;
float previousError = 0.0;

unsigned long previousMicros = 0;
float dt = 0.005;

// Future controller commands:
// forward/backward = desired lean angle
// turning = difference between left and right motors
float desiredLean = 0.0;
int turning = 0;

bool sensorReady = false;

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void setMotor(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Left motor
  digitalWrite(IN1, leftSpeed >= 0 ? HIGH : LOW);
  digitalWrite(IN2, leftSpeed >= 0 ? LOW : HIGH);
  analogWrite(ENA, abs(leftSpeed));

  // Right motor
  digitalWrite(IN3, rightSpeed >= 0 ? HIGH : LOW);
  digitalWrite(IN4, rightSpeed >= 0 ? LOW : HIGH);
  analogWrite(ENB, abs(rightSpeed));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");
    while (true) {
      stopMotors();
      delay(100);
    }
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Initial angle estimate; sensor must be mounted correctly.
  angle = atan2(a.acceleration.x, a.acceleration.z)
          * 180.0 / PI;

  previousMicros = micros();
  sensorReady = true;

  Serial.println("MPU6050 ready. Test carefully.");
}

void loop() {
  if (!sensorReady) {
    stopMotors();
    return;
  }

  unsigned long now = micros();

  // Run control at approximately 200 Hz
  if (now - previousMicros < 5000) {
    return;
  }

  dt = (now - previousMicros) / 1000000.0;
  previousMicros = now;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Accelerometer angle
  float accelAngle = atan2(a.acceleration.x,
                           a.acceleration.z)
                     * 180.0 / PI;

  // Gyroscope rate (degrees/second)
  float gyroRate = g.gyro.y * 180.0 / PI;

  // Complementary filter
  angle = 0.98 * (angle + gyroRate * dt)
          + 0.02 * accelAngle;

  // Safety cutoff: stop if robot leans too far
  if (abs(angle) > 35) {
    stopMotors();
    integral = 0;
    previousError = 0;
    Serial.println("Tilt limit: motors stopped");
    return;
  }

  // PID balance control
  float error = (targetAngle + desiredLean) - angle;

  integral += error * dt;
  integral = constrain(integral, -50.0, 50.0);

  float derivative = (error - previousError) / dt;
  previousError = error;

  float output = Kp * error
                 + Ki * integral
                 + Kd * derivative;

  int balancePower = constrain((int)output, -180, 180);

  // Turn command will be supplied by a controller later.
  int leftCommand = balancePower - turning;
  int rightCommand = balancePower + turning;

  setMotor(leftCommand, rightCommand);

  // Debug readings
  Serial.print("Angle: ");
  Serial.print(angle);
  Serial.print(" | PID: ");
  Serial.println(output);
}