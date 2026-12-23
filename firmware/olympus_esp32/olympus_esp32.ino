#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

#define L_A 25
#define L_B 26
#define R_A 14
#define R_B 27
#define SERVO_PIN 18
#define SDA_PIN 21
#define SCL_PIN 22

const int   MOTOR_FREQ = 10000;
const int   MOTOR_RES  = 8;
const float MAXD       = 0.55;
const unsigned long MOTOR_TIMEOUT_MS = 500;
const unsigned long IMU_PERIOD_MS    = 25;

ESP32PWM pwmLA, pwmLB, pwmRA, pwmRB;
Servo servo;
Adafruit_BNO055 bnoA(55, 0x28, &Wire);
Adafruit_BNO055 bnoB(56, 0x29, &Wire);
Adafruit_BNO055 *bno = nullptr;

unsigned long lastMotorCmd = 0, lastImuSend = 0;
bool motorsRunning = false;
String lineBuf = "";

void driveSide(ESP32PWM &a, ESP32PWM &b, int speed) {
  speed = constrain(speed, -100, 100);
  int duty = (int)(abs(speed) / 100.0 * MAXD * 255);
  a.write(speed > 0 ? duty : 0);
  b.write(speed < 0 ? duty : 0);
}

void moveMotors(int left, int right) {
  driveSide(pwmLA, pwmLB, left);
  driveSide(pwmRA, pwmRB, right);
  motorsRunning = (left != 0 || right != 0);
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (line.charAt(0) == 'M') {
    int l, r;
    if (sscanf(line.c_str(), "M %d %d", &l, &r) == 2) { moveMotors(l, r); lastMotorCmd = millis(); }
  } else if (line.charAt(0) == 'S') {
    int a;
    if (sscanf(line.c_str(), "S %d", &a) == 1) {
      a = constrain(a, 0, 180);
      servo.write(a);
      Serial.printf("SERVO,%d\n", a);
    }
  } else if (line == "P") {
    Serial.println("PONG");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handleLine(lineBuf); lineBuf = ""; }
    else if (c != '\r' && lineBuf.length() < 40) lineBuf += c;
  }
}

void sendImu() {
  if (bno == nullptr) { Serial.println("IMU,NONE"); return; }
  sensors_event_t e;
  bno->getEvent(&e);
  uint8_t sys, gyro, accel, mag;
  bno->getCalibration(&sys, &gyro, &accel, &mag);
  Serial.printf("IMU,%.1f,%.1f,%.1f,%u,%u,%u,%u\n",
                e.orientation.x, e.orientation.y, e.orientation.z, sys, gyro, accel, mag);
}

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  servo.write(90);
  pwmLA.attachPin(L_A, MOTOR_FREQ, MOTOR_RES);
  pwmLB.attachPin(L_B, MOTOR_FREQ, MOTOR_RES);
  pwmRA.attachPin(R_A, MOTOR_FREQ, MOTOR_RES);
  pwmRB.attachPin(R_B, MOTOR_FREQ, MOTOR_RES);
  moveMotors(0, 0);
  Wire.begin(SDA_PIN, SCL_PIN);
  if (bnoA.begin()) bno = &bnoA;
  else if (bnoB.begin()) bno = &bnoB;
  if (bno != nullptr) {
    delay(100);
    bno->setExtCrystalUse(true);
    bno->setMode(OPERATION_MODE_IMUPLUS);
    delay(30);
  }
  Serial.println(bno ? "READY,IMU_OK" : "READY,IMU_NOT_FOUND");
}

void loop() {
  readSerial();
  if (motorsRunning && millis() - lastMotorCmd > MOTOR_TIMEOUT_MS) moveMotors(0, 0);
  if (millis() - lastImuSend >= IMU_PERIOD_MS) { lastImuSend = millis(); sendImu(); }
}
