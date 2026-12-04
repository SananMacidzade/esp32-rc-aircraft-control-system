// ESP32-S3 SuperMini - final conversation version (formatting only)
#include <SPI.h>
#include <RF24.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050.h>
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
const byte address[6] = "DRN01";
MPU6050 mpu;
bool mpuOK = false;
Servo elevatorServo, rudderServo;
struct ControlPacket {
  uint16_t throttle;
  int16_t yaw, pitch, roll;
  uint8_t flags, command;
};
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
  armed = false; motorWrite(0);
  elevatorServo.write(SERVO_CENTER); rudderServo.write(SERVO_CENTER);
}
void readMPU() {
  if (!mpuOK) return;
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  float pitch = atan2((float)ax, (float)az) * 180.0 / PI;
  float roll = atan2((float)ay, (float)az) * 180.0 / PI;
  pitchFiltered = pitchFiltered * 0.90 + pitch * 0.10;
  rollFiltered = rollFiltered * 0.90 + roll * 0.10;
  pitchAngle = pitchFiltered; rollAngle = rollFiltered;
}
void setup() {
  Serial.begin(115200); delay(500);
  elevatorServo.attach(ELEVATOR_PIN); rudderServo.attach(RUDDER_PIN);
  elevatorServo.write(SERVO_CENTER); rudderServo.write(SERVO_CENTER);
  ledcAttach(MOTOR_PIN, 20000, 8); motorWrite(0);
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN); mpu.initialize();
  if (mpu.testConnection()) { mpuOK = true; Serial.println("MPU6050 OK"); }
  else { mpuOK = false; Serial.println("MPU6050 ERROR"); }
  SPI.begin(NRF_SCK_PIN, NRF_MISO_PIN, NRF_MOSI_PIN);
  radio.begin(); radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_250KBPS); radio.setChannel(108);
  radio.openReadingPipe(0, address); radio.startListening();
  packet = {}; lastPacketTime = millis();
  Serial.println("Plane Receiver Ready");
}
void loop() {
  if (radio.available()) {
    radio.read(&packet, sizeof(packet)); lastPacketTime = millis();
    if (packet.command == 1) armed = true;
    if (packet.command == 2) armed = false;
  }
  if (millis() - lastPacketTime > FAILSAFE_TIMEOUT_MS) { safeStop(); return; }
  bool planeMode = packet.flags & (1 << FLAG_PLANE);
  bool stabilize = packet.flags & (1 << FLAG_AUTOPILOT);
  bool sportMode = packet.flags & (1 << FLAG_SPORT);
  if (!planeMode) { safeStop(); return; }
  if (armed) {
    int motorMax = sportMode ? MOTOR_SPORT_MAX_PWM : MOTOR_NORMAL_MAX_PWM;
    int pwm = packet.throttle == 0 ? MOTOR_IDLE_PWM : map(packet.throttle, 0, 1000, MOTOR_IDLE_PWM, motorMax);
    motorWrite((uint8_t)constrain(pwm, MOTOR_IDLE_PWM, motorMax));
  } else motorWrite(0);
  int elevatorOut = axisToServo(packet.pitch, ELEVATOR_REVERSE);
  int rudderOut = axisToServo(packet.yaw, RUDDER_REVERSE);
  readMPU();
  if (stabilize && mpuOK) {
    elevatorOut += (int)(pitchAngle * pitchGain);
    rudderOut += (int)(rollAngle * rollGain);
  }
  elevatorServo.write(constrain(elevatorOut, SERVO_MIN, SERVO_MAX));
  rudderServo.write(constrain(rudderOut, SERVO_MIN, SERVO_MAX));
  delay(10);
}
