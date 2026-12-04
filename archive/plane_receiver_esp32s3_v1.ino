/*
  FOAM GLIDER PLANE RECEIVER - ESP32-S3 SuperMini V1

  Kumanda: kumanda_v6_plane_mode.ino ile uyumludur.

  Mantik:
  - Kumandada PLANE MODE switch OFF ise ucak pasif kalir.
  - PLANE MODE ON + ARMED ise motor ve servolar calisir.
  - STABILIZE switch ON ise MPU6050 yardimli basit stabilizasyon eklenir.
  - RF kaybolursa motor kapanir, servolar merkeze gelir.
  - Ucakta battery monitoring yoktur; ACK telemetry sadece MPU/RF bilgisi gonderir.

  ESP32-S3 SuperMini mapping:
  NRF24L01:
    CE   -> GPIO10
    CSN  -> GPIO9
    SCK  -> GPIO12
    MOSI -> GPIO11
    MISO -> GPIO13

  MPU6050:
    SDA -> GPIO6
    SCL -> GPIO7

  Servolar:
    Elevator -> GPIO4
    Rudder   -> GPIO5

  Motor AO3400 low-side MOSFET:
    Gate PWM -> GPIO3
    Gate pulldown -> 10k GND
    Gate series resistor -> 100R tavsiye edilir
*/

#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <MPU6050.h>
#include <ESP32Servo.h>

// ---------------- PIN MAPPING ----------------
static const uint8_t PIN_NRF_CE   = 10;
static const uint8_t PIN_NRF_CSN  = 9;
static const uint8_t PIN_NRF_SCK  = 12;
static const uint8_t PIN_NRF_MOSI = 11;
static const uint8_t PIN_NRF_MISO = 13;

static const uint8_t PIN_MPU_SDA = 6;
static const uint8_t PIN_MPU_SCL = 7;

static const uint8_t PIN_ELEVATOR = 4;
static const uint8_t PIN_RUDDER   = 5;
static const uint8_t PIN_MOTOR    = 3;

// ---------------- NRF ----------------
RF24 radio(PIN_NRF_CE, PIN_NRF_CSN);
const byte PIPE_ADDR[6] = "DRN01";

// Kumanda paketi ile birebir ayni olmalidir
struct __attribute__((packed)) TxPacket {
  int16_t throttle;   // -500..500
  int16_t yaw;        // -500..500
  int16_t pitch;      // -500..500
  int16_t roll;       // -500..500
  uint8_t flags;      // bit0 armed, bit1 autopilot, bit2 sport, bit3 stabilize, bit4 plane mode
  uint16_t pktCount;
  uint8_t checksum;
};

// ACK telemetry: kumanda kodundaki yapıyla uyumlu
struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;        // 0xA5
  uint8_t  version;      // 5
  uint8_t  statusFlags;  // bit0 armed, bit1 usb, bit2 batWarn, bit3 batCrit, bit4 imuOk, bit5 rfFailsafe, bit6 pidActive
  uint8_t  errorCode;    // 0 OK, 1 RF_LOST, 2 IMU_ERR, 3 LOW_BAT, 4 CRIT_BAT, 5 MPU_FAIL
  int16_t  roll10;
  int16_t  pitch10;
  int16_t  yaw10;
  uint16_t batteryMv;    // Ucakta battery monitor yok: 0 gonderilir
  uint16_t imuErrSat;
  uint16_t pktRxSat;
  uint8_t  checksum;
};

#define ERR_OK        0
#define ERR_RF_LOST   1
#define ERR_IMU_ERR   2
#define ERR_LOW_BAT   3
#define ERR_CRIT_BAT  4
#define ERR_MPU_FAIL  5

// ---------------- MPU / SERVOS ----------------
MPU6050 mpu;
Servo elevatorServo;
Servo rudderServo;

bool radioOk = false;
bool imuOk = false;
bool failsafe = true;

TxPacket rx{};
uint32_t lastPacketMs = 0;
uint16_t pktRxSat = 0;
uint16_t imuErrSat = 0;

// Servo merkezleri ve limitler
int elevatorCenter = 90;
int rudderCenter   = 90;
int servoMin = 60;
int servoMax = 120;

// Manual kontrol hassasiyeti
float elevatorManualGain = 0.060f;  // pitch stick -500..500 -> +/-30 derece
float rudderManualGain   = 0.060f;  // yaw stick   -500..500 -> +/-30 derece
float rollToRudderMix    = 0.025f;  // roll stick destek mix, istenmezse 0 yap

// Stabilizasyon ayarlari
float pitchOffset = 0.0f;
float rollOffset  = 0.0f;
float pitchFilt = 0.0f;
float rollFilt  = 0.0f;
float alpha = 0.90f;

// Basit assist gain. Ilk ucusta dusuk tut.
float pitchAssistGain = 0.60f;
float rollAssistGain  = 0.45f;

// Motor limitleri
uint8_t motorMaxNormal = 210;  // ilk ucus icin guvenli limit
uint8_t motorMaxSport  = 255;

// ---------------- HELPERS ----------------
uint8_t xorChecksumTx(const TxPacket &p) {
  const uint8_t *b = (const uint8_t *)&p;
  uint8_t cs = 0;
  for (uint8_t i = 0; i < sizeof(TxPacket) - 1; i++) cs ^= b[i];
  return cs;
}

uint8_t xorChecksumTelemetry(const TelemetryPacket &t) {
  const uint8_t *b = (const uint8_t *)&t;
  uint8_t cs = 0;
  for (uint8_t i = 0; i < sizeof(TelemetryPacket) - 1; i++) cs ^= b[i];
  return cs;
}

bool flagArmed(const TxPacket &p)     { return p.flags & (1 << 0); }
bool flagAutopilot(const TxPacket &p) { return p.flags & (1 << 1); }
bool flagSport(const TxPacket &p)     { return p.flags & (1 << 2); }
bool flagStabilize(const TxPacket &p) { return p.flags & (1 << 3); }
bool flagPlaneMode(const TxPacket &p) { return p.flags & (1 << 4); }

int clampServo(int v) {
  return constrain(v, servoMin, servoMax);
}

void motorWrite(uint8_t duty) {
  analogWrite(PIN_MOTOR, duty);
}

void safeOutputs() {
  motorWrite(0);
  elevatorServo.write(elevatorCenter);
  rudderServo.write(rudderCenter);
}

void readAngles() {
  if (!imuOk) return;

  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Sadə accel angle. Foam glider assist üçün kifayətdir.
  float pitch = atan2((float)ax, (float)az) * 180.0f / PI - pitchOffset;
  float roll  = atan2((float)ay, (float)az) * 180.0f / PI - rollOffset;

  if (isnan(pitch) || isnan(roll)) {
    imuErrSat++;
    if (imuErrSat > 60000) imuErrSat = 60000;
    return;
  }

  pitchFilt = alpha * pitchFilt + (1.0f - alpha) * pitch;
  rollFilt  = alpha * rollFilt  + (1.0f - alpha) * roll;
}

void calibrateMPU() {
  if (!imuOk) return;

  float ps = 0.0f;
  float rs = 0.0f;

  Serial.println("MPU calibration: ucagi duz tut...");
  delay(800);

  for (int i = 0; i < 250; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    float pitch = atan2((float)ax, (float)az) * 180.0f / PI;
    float roll  = atan2((float)ay, (float)az) * 180.0f / PI;
    ps += pitch;
    rs += roll;
    delay(5);
  }

  pitchOffset = ps / 250.0f;
  rollOffset  = rs / 250.0f;
  pitchFilt = 0.0f;
  rollFilt = 0.0f;

  Serial.print("Pitch offset: "); Serial.println(pitchOffset, 2);
  Serial.print("Roll offset : "); Serial.println(rollOffset, 2);
}

void sendTelemetry(uint8_t err) {
  if (!radioOk) return;

  TelemetryPacket t{};
  t.magic = 0xA5;
  t.version = 5;
  t.statusFlags = 0;

  if (flagArmed(rx)) t.statusFlags |= (1 << 0);
  // bit1 USB bilgisi bilinmiyor, 0 kalir
  // bit2/bit3 battery yok, 0 kalir
  if (imuOk) t.statusFlags |= (1 << 4);
  if (failsafe) t.statusFlags |= (1 << 5);
  if (flagStabilize(rx) || flagAutopilot(rx)) t.statusFlags |= (1 << 6);

  t.errorCode = err;
  t.roll10 = (int16_t)(rollFilt * 10.0f);
  t.pitch10 = (int16_t)(pitchFilt * 10.0f);
  t.yaw10 = 0;
  t.batteryMv = 0; // ucakta battery monitoring yoxdur
  t.imuErrSat = imuErrSat;
  t.pktRxSat = pktRxSat;
  t.checksum = xorChecksumTelemetry(t);

  radio.writeAckPayload(1, &t, sizeof(t));
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // PWM / servo
  analogWriteResolution(8);
  analogWriteFrequency(PIN_MOTOR, 20000);
  pinMode(PIN_MOTOR, OUTPUT);
  motorWrite(0);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  elevatorServo.setPeriodHertz(50);
  rudderServo.setPeriodHertz(50);
  elevatorServo.attach(PIN_ELEVATOR, 500, 2500);
  rudderServo.attach(PIN_RUDDER, 500, 2500);
  safeOutputs();

  // MPU
  Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL);
  Wire.setClock(400000);
  mpu.initialize();
  imuOk = mpu.testConnection();
  if (imuOk) {
    Serial.println("MPU6050 OK");
    calibrateMPU();
  } else {
    Serial.println("MPU6050 FAIL - manual mode only");
    imuErrSat = 1;
  }

  // NRF SPI
  SPI.begin(PIN_NRF_SCK, PIN_NRF_MISO, PIN_NRF_MOSI, PIN_NRF_CSN);
  radioOk = radio.begin();
  if (radioOk) {
    radio.setChannel(108);
    radio.setDataRate(RF24_250KBPS);
    radio.setPALevel(RF24_PA_MAX);
    radio.setAutoAck(true);
    radio.enableAckPayload();
    radio.enableDynamicPayloads();
    radio.setCRCLength(RF24_CRC_16);
    radio.openReadingPipe(1, PIPE_ADDR);
    radio.startListening();
    Serial.println("NRF RX OK");
    sendTelemetry(ERR_RF_LOST);
  } else {
    Serial.println("NRF RX FAIL");
  }

  lastPacketMs = millis();
  Serial.println("PLANE RECEIVER READY");
}

void loop() {
  readAngles();

  bool packetReceived = false;
  uint8_t currentErr = ERR_OK;

  if (radioOk && radio.available()) {
    TxPacket p{};
    radio.read(&p, sizeof(p));

    if (p.checksum == xorChecksumTx(p)) {
      rx = p;
      lastPacketMs = millis();
      failsafe = false;
      packetReceived = true;
      if (pktRxSat < 60000) pktRxSat++;
    }
  }

  if (millis() - lastPacketMs > 350) {
    failsafe = true;
  }

  bool planeMode = flagPlaneMode(rx);
  bool armed = flagArmed(rx);
  bool active = (!failsafe && planeMode && armed);

  if (!active) {
    safeOutputs();
    currentErr = failsafe ? ERR_RF_LOST : ERR_OK;
    if (packetReceived) sendTelemetry(currentErr);
    delay(5);
    return;
  }

  // Throttle: -500..500 -> 0..maxDuty
  int maxDuty = flagSport(rx) ? motorMaxSport : motorMaxNormal;
  int motorDuty = map(constrain(rx.throttle, -500, 500), -500, 500, 0, maxDuty);
  motorDuty = constrain(motorDuty, 0, maxDuty);

  // Manual controls
  int elevatorOut = elevatorCenter + (int)(rx.pitch * elevatorManualGain);
  int rudderOut   = rudderCenter   + (int)(rx.yaw   * rudderManualGain)
                                  + (int)(rx.roll  * rollToRudderMix);

  // Stabilize / autopilot assist
  if ((flagStabilize(rx) || flagAutopilot(rx)) && imuOk) {
    // Duz ucus hedefi 0 derece. Ters tepki verirse isaretleri degistir.
    elevatorOut -= (int)(pitchFilt * pitchAssistGain);
    rudderOut   += (int)(rollFilt  * rollAssistGain);
  }

  elevatorOut = clampServo(elevatorOut);
  rudderOut   = clampServo(rudderOut);

  elevatorServo.write(elevatorOut);
  rudderServo.write(rudderOut);
  motorWrite((uint8_t)motorDuty);

  if (!imuOk) currentErr = ERR_MPU_FAIL;
  else currentErr = ERR_OK;

  if (packetReceived) {
    sendTelemetry(currentErr);

    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 300) {
      lastPrint = millis();
      Serial.print("T:"); Serial.print(rx.throttle);
      Serial.print(" M:"); Serial.print(motorDuty);
      Serial.print(" E:"); Serial.print(elevatorOut);
      Serial.print(" R:"); Serial.print(rudderOut);
      Serial.print(" PL:"); Serial.print(planeMode);
      Serial.print(" ARM:"); Serial.print(armed);
      Serial.print(" ST:"); Serial.print(flagStabilize(rx));
      Serial.print(" PITCH:"); Serial.print(pitchFilt, 1);
      Serial.print(" ROLL:"); Serial.println(rollFilt, 1);
    }
  }

  delay(5);
}
