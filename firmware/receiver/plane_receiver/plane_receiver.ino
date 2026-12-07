// ESP32-S3 SuperMini - development RF safety review; not flight validated.
#include <SPI.h>
#include <RF24.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050.h>
#include "SafetyInterlock.h"
#define NRF_CE_PIN 10
#define NRF_CSN_PIN 9
#define NRF_SCK_PIN 12
#define NRF_MOSI_PIN 11
#define NRF_MISO_PIN 13
#define MPU_SDA_PIN 6
#define MPU_SCL_PIN 7
#define ELEVATOR_PIN 4
#define RUDDER_PIN 5
#define MOTOR_PIN 3
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
const byte address[6] = "PLN01"; // Isolate fixed-wing protocol from quadcopter DRN01.
const uint8_t RF_CHANNEL = 76; // 2476 MHz; change with matching plane TX.
MPU6050 mpu;
bool mpuOK = false;
Servo elevatorServo, rudderServo;
struct __attribute__((packed)) ControlPacket {
  uint16_t throttle;
  int16_t yaw, pitch, roll;
  uint8_t flags, command;
};
static_assert(sizeof(ControlPacket) == 10, "Plane wire packet must be 10 bytes");
ControlPacket packet;
#define FLAG_ARMED 0
#define FLAG_AUTOPILOT 1
#define FLAG_SPORT 2
#define FLAG_LIGHT 3
#define FLAG_PLANE 4

#define FAILSAFE_TIMEOUT_MS 500
const int SERVO_CENTER = 90;
const int SERVO_MAX_MOVE = 70;
const int SERVO_MIN = SERVO_CENTER - SERVO_MAX_MOVE;
const int SERVO_MAX = SERVO_CENTER + SERVO_MAX_MOVE;
#define ELEVATOR_REVERSE 0
#define RUDDER_REVERSE 0
#define MOTOR_IDLE_PWM 35
#define MOTOR_NORMAL_MAX_PWM 204
#define MOTOR_SPORT_MAX_PWM 255
bool armed = false;
SafetyInterlock armInterlock;
bool radioReady = false, motorReady = false, havePacket = false;
unsigned long lastPacketTime = 0;
float pitchGain = 1.2, rollGain = 1.0;
float pitchAngle = 0, rollAngle = 0, pitchFiltered = 0, rollFiltered = 0;
int axisToServo(int axisValue, bool reverseAxis) {
  axisValue = constrain(axisValue, -500, 500);
  if (reverseAxis) axisValue = -axisValue;
  return constrain(map(axisValue, -500, 500, SERVO_MIN, SERVO_MAX), SERVO_MIN, SERVO_MAX);
}
void motorWrite(uint8_t pwm) { ledcWrite(MOTOR_PIN, pwm); }
void safeStop() {
  armInterlock.lock();
  armed = false; motorWrite(0);
  elevatorServo.write(SERVO_CENTER); rudderServo.write(SERVO_CENTER);
}
bool readMPU() {
  if (!mpuOK) return false;
  // Check transaction completion; getMotion6() does not expose I2C failures.
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x68, 14) != 14) return false;
  uint8_t data[14];
  for (uint8_t i = 0; i < 14; ++i) data[i] = Wire.read();
  const int16_t ax = (int16_t)((data[0] << 8) | data[1]);
  const int16_t ay = (int16_t)((data[2] << 8) | data[3]);
  const int16_t az = (int16_t)((data[4] << 8) | data[5]);
  float pitch = atan2((float)ax, (float)az) * 180.0 / PI;
  float roll = atan2((float)ay, (float)az) * 180.0 / PI;
  pitchFiltered = pitchFiltered * 0.90 + pitch * 0.10;
  rollFiltered = rollFiltered * 0.90 + roll * 0.10;
  pitchAngle = pitchFiltered; rollAngle = rollFiltered;
  return isfinite(pitchAngle) && isfinite(rollAngle);
}
bool validPacket(const ControlPacket &p) {
  bool armFlag = p.flags & (1 << FLAG_ARMED);
  return p.throttle <= 1000 && p.pitch >= -500 && p.pitch <= 500 &&
    p.yaw >= -500 && p.yaw <= 500 && p.roll >= -500 && p.roll <= 500 &&
    (p.flags & (1 << FLAG_PLANE)) && !(p.flags & 0xE0) &&
    ((p.command == 1 && armFlag) || (p.command == 2 && !armFlag));
}
void setup() {
  Serial.begin(115200); delay(500);
  elevatorServo.attach(ELEVATOR_PIN); rudderServo.attach(RUDDER_PIN);
  elevatorServo.write(SERVO_CENTER); rudderServo.write(SERVO_CENTER);
  motorReady = ledcAttach(MOTOR_PIN, 20000, 8); motorWrite(0);
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN); Wire.setTimeOut(10); mpu.initialize();
  if (mpu.testConnection()) { mpuOK = true; Serial.println("MPU6050 OK"); }
  else { mpuOK = false; Serial.println("MPU6050 ERROR"); }
  SPI.begin(NRF_SCK_PIN, NRF_MISO_PIN, NRF_MOSI_PIN);
  radioReady = radio.begin();
  if (radioReady) {
    radio.setPALevel(RF24_PA_MAX);
    radio.setDataRate(RF24_250KBPS); radio.setChannel(RF_CHANNEL);
    radio.setPayloadSize(sizeof(ControlPacket));
    radio.setCRCLength(RF24_CRC_16); radio.setAutoAck(true);
    radio.openReadingPipe(0, address); radio.startListening();
    radio.flush_rx();
  }
  packet = {}; lastPacketTime = millis();
  Serial.println("Plane Receiver Ready");
}
void loop() {
  if (!radioReady || !motorReady) { safeStop(); return; }
  // Check the old timestamp BEFORE reading. Otherwise a returning ARM can
  // conceal a long outage. Discard pre-fault queued packets on that transition.
  if (havePacket && millis() - lastPacketTime > FAILSAFE_TIMEOUT_MS) {
    safeStop(); havePacket = false; radio.flush_rx();
  }
  while (radio.available()) {
    ControlPacket next = {};
    radio.read(&next, sizeof(next));
    if (!validPacket(next)) { safeStop(); havePacket = false; continue; }
    packet = next; lastPacketTime = millis(); havePacket = true;
    bool armRequest = packet.command == 1 && (packet.flags & (1 << FLAG_ARMED));
    bool disarmRequest = packet.command == 2 && !(packet.flags & (1 << FLAG_ARMED));
    armInterlock.accept(armRequest, disarmRequest, packet.throttle == 0);
  }
  if (!havePacket) { safeStop(); return; }
  armed = armInterlock.armed;
  bool planeMode = packet.flags & (1 << FLAG_PLANE);
  bool stabilize = packet.flags & (1 << FLAG_AUTOPILOT);
  bool sportMode = packet.flags & (1 << FLAG_SPORT);
  if (!planeMode) { safeStop(); return; }
  bool imuSampleOK = readMPU();
  if (stabilize && !imuSampleOK) { safeStop(); return; }
  if (armed) {
    int motorMax = sportMode ? MOTOR_SPORT_MAX_PWM : MOTOR_NORMAL_MAX_PWM;
    int pwm = packet.throttle == 0 ? MOTOR_IDLE_PWM : map(packet.throttle, 0, 1000, MOTOR_IDLE_PWM, motorMax);
    motorWrite((uint8_t)constrain(pwm, MOTOR_IDLE_PWM, motorMax));
  } else motorWrite(0);
  int elevatorOut = axisToServo(packet.pitch, ELEVATOR_REVERSE);
  int rudderOut = axisToServo(packet.yaw, RUDDER_REVERSE);
  if (stabilize && mpuOK) {
    elevatorOut += (int)(pitchAngle * pitchGain);
    rudderOut += (int)(rollAngle * rollGain);
  }
  elevatorServo.write(constrain(elevatorOut, SERVO_MIN, SERVO_MAX));
  rudderServo.write(constrain(rudderOut, SERVO_MIN, SERVO_MAX));
}
