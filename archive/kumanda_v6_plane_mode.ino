/*
  DRONE KUMANDA - OLED STABLE VERSION
  MCU: Arduino Nano
  Mapping: proje dokumanindaki pinlere gore

  Fix:
  - Passive buzzer icin yazilim kare dalga kullanir.
  - OLED once I2C scan ile bulunur: 0x3C / 0x3D.
  - OLED init, NRF init'ten once yapilir.
  - Nano SRAM icin sabit metinler F() ile flash'ta tutulur.
  - OLED calismazsa kod RF gondermeye devam eder.

  V6 PLANE MODE MOD:
  - Eski AUTOLAND/AL switch artik PLANE MODE switch olarak kullanilir.
  - Switch OFF: DRONE MODE
  - Switch ON : PLANE MODE
  - Paket flags bit4 eski AL yerine PLANE_MODE anlaminda kullanilir.
  - Diger kumanda fonksiyonlari korunur.
*/

#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define OLED_W 128
#define OLED_H 64
Adafruit_SSD1306 display(OLED_W, OLED_H, &Wire, -1);

static const uint8_t PIN_YAW      = A0;
static const uint8_t PIN_THROTTLE = A1;
static const uint8_t PIN_ROLL     = A2;
static const uint8_t PIN_PITCH    = A3;

static const uint8_t PIN_AUTOPILOT = A6;
static const uint8_t PIN_SPORT     = A7;
static const uint8_t PIN_STABILIZE = 7;
static const uint8_t PIN_PLANE_MODE = 3;   // Eski AUTOLAND/AL switch: OFF=DRONE, ON=PLANE

static const uint8_t PIN_BTN1 = 5;
static const uint8_t PIN_BTN2 = 6;
static const uint8_t PIN_BUZZ = 4;

static const uint8_t NRF_CE  = 9;
static const uint8_t NRF_CSN = 10;

RF24 radio(NRF_CE, NRF_CSN);
const byte PIPE_ADDR[6] = "DRN01";

struct __attribute__((packed)) TxPacket {
  int16_t throttle;
  int16_t yaw;
  int16_t pitch;
  int16_t roll;
  uint8_t flags;
  uint16_t pktCount;
  uint8_t checksum;
};

// Drone -> Kumanda ACK payload telemetry, drone v5 ile aynı yapı
struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;        // 0xA5
  uint8_t  version;      // 5
  uint8_t  statusFlags;  // bit0 armed, bit1 usb, bit2 batWarn, bit3 batCrit, bit4 imuOk, bit5 rfFailsafe, bit6 pidActive
  uint8_t  errorCode;    // 0 OK, 1 RF_LOST, 2 IMU_ERR, 3 LOW_BAT, 4 CRIT_BAT, 5 MPU_FAIL
  int16_t  roll10;
  int16_t  pitch10;
  int16_t  yaw10;
  uint16_t batteryMv;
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

TelemetryPacket tel;
bool telValid = false;
uint32_t lastTelMs = 0;
uint32_t telRxCount = 0;
uint32_t telBadCount = 0;

enum Page : uint8_t { PAGE_MAIN = 0, PAGE_TELEM = 1, PAGE_PID = 2 };
Page page = PAGE_MAIN;

bool oledOk = false;
byte oledAddr = 0;
bool radioOk = false;
bool armed = false;
uint16_t pktCounter = 0;
uint32_t lastSendMs = 0;
uint32_t lastOledMs = 0;
uint32_t lastRfStatMs = 0;
uint16_t sentCount = 0;
uint16_t okCount = 0;
int rfPercent = 0;
int rfDbmApprox = -100;

struct PIDSet { float p, i, d; };
PIDSet pid[3] = {{1.20,0.040,0.180},{1.20,0.040,0.180},{2.00,0.020,0.100}};
uint8_t pidAxis = 0;
uint8_t pidParam = 0;

struct ButtonState { bool last; uint32_t downAt; bool longDone; };
ButtonState b1{true,0,false};
ButtonState b2{true,0,false};
uint32_t armHoldStart = 0;
uint32_t disarmHoldStart = 0;

bool prevAutopilot = false;
bool prevSport = false;
bool prevStabilize = false;
bool prevPlaneMode = false;
bool modeStateInitialized = false;
bool planeModeActive = false;

// OLED alt satır geçici uyarı sistemi
char alertMsg[18] = "";
uint32_t alertUntilMs = 0;

void showAlert(const char *msg, uint16_t durationMs = 2000) {
  strncpy(alertMsg, msg, sizeof(alertMsg) - 1);
  alertMsg[sizeof(alertMsg) - 1] = '\0';
  alertUntilMs = millis() + durationMs;
}

bool alertActive() {
  return (alertUntilMs != 0 && millis() < alertUntilMs);
}

uint8_t xorChecksum(const TxPacket &p) {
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

const __FlashStringHelper* telErrorName(uint8_t e) {
  switch (e) {
    case ERR_OK:       return F("OK");
    case ERR_RF_LOST:  return F("RF LOST");
    case ERR_IMU_ERR:  return F("IMU ERR");
    case ERR_LOW_BAT:  return F("LOW BAT");
    case ERR_CRIT_BAT: return F("CRIT BAT");
    case ERR_MPU_FAIL: return F("MPU FAIL");
    default:           return F("UNKNOWN");
  }
}

bool telemetryFresh() {
  return telValid && (millis() - lastTelMs < 1500);
}

void readAckTelemetry() {
  if (!radioOk) return;

  while (radio.available()) {
    TelemetryPacket t;
    radio.read(&t, sizeof(t));

    if (t.magic == 0xA5 && t.version == 5 && xorChecksumTelemetry(t) == t.checksum) {
      tel = t;
      telValid = true;
      lastTelMs = millis();
      telRxCount++;
    } else {
      telBadCount++;
    }
  }
}

int16_t mapAxis(uint8_t pin, bool invert = false, int deadband = 18) {
  int raw = analogRead(pin);
  long v = map(raw, 0, 1023, -500, 500);
  if (invert) v = -v;
  if (abs(v) < deadband) v = 0;
  return constrain(v, -500, 500);
}

void beep(uint16_t freq, uint16_t ms) {
  unsigned long halfPeriod = 1000000UL / (freq * 2UL);
  unsigned long endTime = millis() + ms;
  while (millis() < endTime) {
    digitalWrite(PIN_BUZZ, HIGH);
    delayMicroseconds(halfPeriod);
    digitalWrite(PIN_BUZZ, LOW);
    delayMicroseconds(halfPeriod);
  }
  digitalWrite(PIN_BUZZ, LOW);
}
void buzzBoot(){ showAlert("BOOT"); beep(2200,70); delay(80); beep(2500,70); delay(100); beep(3000,220); }
void buzzArm(){ showAlert("ARMED"); beep(2300,180); delay(120); beep(2300,180); }
void buzzDisarm(){ showAlert("DISARMED"); beep(2300,70); delay(80); beep(2300,70); delay(80); beep(2300,70); }
void buzzMenu(){ showAlert("MENU"); beep(2400,60); delay(80); beep(2400,180); }
void buzzPid(){ showAlert("PID CHANGE"); beep(2600,35); }
void buzzSwitchOn(){ showAlert("MODE ON"); beep(2600,55); }
void buzzSwitchOff(){ showAlert("MODE OFF"); beep(2400,35); delay(45); beep(2400,35); }

byte scanOledAddress() {
  byte result = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      if (addr == 0x3C || addr == 0x3D) return addr;
      result = addr;
    }
  }
  return result;
}

void oledBootText(const __FlashStringHelper *line1, const __FlashStringHelper *line2) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0); display.println(line1);
  display.setCursor(0,14); display.println(line2);
  display.setCursor(0,28); display.print(F("OLED: 0x")); display.print(oledAddr, HEX);
  display.display();
}

bool handleButton(ButtonState &b, uint8_t pin, bool &shortPress, bool &longPress) {
  shortPress = false; longPress = false;
  bool now = digitalRead(pin);
  uint32_t t = millis();
  if (b.last == HIGH && now == LOW) { b.downAt = t; b.longDone = false; }
  if (now == LOW && !b.longDone && (t - b.downAt > 650)) { longPress = true; b.longDone = true; }
  if (b.last == LOW && now == HIGH) { if (!b.longDone && (t - b.downAt > 25)) shortPress = true; }
  b.last = now;
  return shortPress || longPress;
}

void applyPidChange(int dir) {
  PIDSet &v = pid[pidAxis];
  if (pidParam == 0) v.p += dir * 0.05;
  if (pidParam == 1) v.i += dir * 0.005;
  if (pidParam == 2) v.d += dir * 0.005;
  v.p = constrain(v.p, 0.0, 10.0);
  v.i = constrain(v.i, 0.0, 1.0);
  v.d = constrain(v.d, 0.0, 2.0);
}

void handleArmDisarm(int16_t throttle, int16_t yaw) {
  uint32_t t = millis();
  bool armCombo = (throttle < -400 && yaw < -400);
  bool disarmCombo = (throttle < -400 && yaw > 400);
  if (armCombo && !armed) {
    if (armHoldStart == 0) armHoldStart = t;
    if (t - armHoldStart >= 2000) { armed = true; buzzArm(); armHoldStart = 0; }
  } else armHoldStart = 0;
  if (disarmCombo && armed) {
    if (disarmHoldStart == 0) disarmHoldStart = t;
    if (t - disarmHoldStart >= 2000) { armed = false; buzzDisarm(); disarmHoldStart = 0; }
  } else disarmHoldStart = 0;
}

void drawMain(const TxPacket &p) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1); display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.print(armed ? F("ARMED ") : F("DISARM "));
  display.print(planeModeActive ? F("PLN ") : F("DRN "));
  display.print(F("RF:")); display.print(rfPercent); display.print(F("%"));
  display.setCursor(0,12); display.print(F("NRF:")); display.print(radioOk ? F("OK") : F("FAIL"));
  display.print(F("  dBm:")); display.print(rfDbmApprox);
  display.setCursor(0,24); display.print(F("T:")); display.print(p.throttle);
  display.print(F(" Y:")); display.print(p.yaw);
  display.setCursor(0,36); display.print(F("P:")); display.print(p.pitch);
  display.print(F(" R:")); display.print(p.roll);
  display.setCursor(0,50);
  if (telemetryFresh() && tel.errorCode != ERR_OK) {
    display.print(F("ERR: "));
    display.print(telErrorName(tel.errorCode));
  } else if (alertActive() && alertMsg[0] != '\0') {
    display.print(F("MSG: "));
    display.print(alertMsg);
  } else {
    if (p.flags & (1<<1)) display.print(F("AP "));
    if (p.flags & (1<<2)) display.print(F("SP "));
    if (p.flags & (1<<3)) display.print(F("ST "));
    if (p.flags & (1<<4)) display.print(F("PL "));
    if (telemetryFresh()) {
      if (tel.statusFlags & (1<<1)) display.print(F("USB "));
      if (tel.statusFlags & (1<<6)) display.print(F("PID "));
    }
    if (!armed && armHoldStart) display.print(F("ARM..."));
    if (armed && disarmHoldStart) display.print(F("DIS..."));
  }
  display.display();
}

void drawTelem() {
  if (!oledOk) return;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0,0);
  display.print(planeModeActive ? F("PLANE TEL ") : F("TELEMETRY "));

  if (planeModeActive && !telemetryFresh()) {
    display.setCursor(0,14);
    display.print(F("PLANE: MPU ONLY"));
    display.setCursor(0,30);
    display.print(F("No battery monitor"));
    display.setCursor(0,46);
    display.print(F("RF:"));
    display.print(rfPercent);
    display.print(F("% "));
    display.print(rfDbmApprox);
    display.print(F("dBm"));
    display.display();
    return;
  }

  if (!telemetryFresh()) {
    display.setCursor(0,14);
    display.print(F("NO DRONE TEL"));
    display.setCursor(0,30);
    display.print(F("RF:"));
    display.print(rfPercent);
    display.print(F("% "));
    display.print(rfDbmApprox);
    display.print(F("dBm"));
    display.setCursor(0,46);
    display.print(F("TelRX:"));
    display.print(telRxCount);
    display.print(F(" Bad:"));
    display.print(telBadCount);
    display.display();
    return;
  }

  display.setCursor(0,12);
  display.print(F("ERR: "));
  display.print(telErrorName(tel.errorCode));

  display.setCursor(0,24);
  display.print(F("BAT:"));
  display.print(tel.batteryMv / 1000.0, 2);
  display.print(F("V "));
  if (tel.statusFlags & (1<<1)) display.print(F("USB"));

  display.setCursor(0,36);
  display.print(F("R:"));
  display.print(tel.roll10 / 10.0, 1);
  display.print(F(" P:"));
  display.print(tel.pitch10 / 10.0, 1);

  display.setCursor(0,48);
  display.print(F("Y:"));
  display.print(tel.yaw10 / 10.0, 1);
  display.print(F(" IMUe:"));
  display.print(tel.imuErrSat);

  display.setCursor(0,56);
  display.print(F("RX:"));
  display.print(telRxCount);
  display.print(F(" RF:"));
  display.print(rfPercent);
  display.print(F("%"));

  display.display();
}

void drawPid() {
  if (!oledOk) return;
  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0); display.print(F("PID "));
  if (pidAxis == 0) display.print(F("ROLL")); else if (pidAxis == 1) display.print(F("PITCH")); else display.print(F("YAW"));
  display.setCursor(0,16); display.print(pidParam == 0 ? F(">> P=") : F("   P=")); display.print(pid[pidAxis].p,3);
  display.setCursor(0,30); display.print(pidParam == 1 ? F(">> I=") : F("   I=")); display.print(pid[pidAxis].i,3);
  display.setCursor(0,44); display.print(pidParam == 2 ? F(">> D=") : F("   D=")); display.print(pid[pidAxis].d,3);
  display.setCursor(72,56); display.print(F("B1-/B2+"));
  display.display();
}

void setup() {
  pinMode(PIN_STABILIZE, INPUT_PULLUP);
  pinMode(PIN_PLANE_MODE, INPUT_PULLUP);
  pinMode(PIN_BTN1, INPUT_PULLUP);
  pinMode(PIN_BTN2, INPUT_PULLUP);
  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);

  Serial.begin(115200);
  Wire.begin();
  delay(250);

  oledAddr = scanOledAddress();
  if (oledAddr == 0x3C || oledAddr == 0x3D) {
    oledOk = display.begin(SSD1306_SWITCHCAPVCC, oledAddr);
  }
  if (!oledOk) {
    oledAddr = 0x3C;
    oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  }
  if (!oledOk) {
    oledAddr = 0x3D;
    oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }

  oledBootText(F("Kumanda boot"), F("OLED init OK"));
  delay(300);

  radioOk = radio.begin();
  if (radioOk) {
    radio.setChannel(108);
    radio.setDataRate(RF24_250KBPS);
    radio.setPALevel(RF24_PA_MAX);
    radio.setAutoAck(true);
    radio.enableAckPayload();
    radio.enableDynamicPayloads();
    radio.setCRCLength(RF24_CRC_16);
    radio.openWritingPipe(PIPE_ADDR);
    radio.stopListening();
    oledBootText(F("NRF init OK"), F("Starting..."));
  } else {
    oledBootText(F("NRF init FAIL"), F("OLED still OK"));
  }

  buzzBoot();
}

void loop() {
  int16_t throttle = mapAxis(PIN_THROTTLE, false);
  int16_t yaw      = mapAxis(PIN_YAW, false);
  int16_t roll     = mapAxis(PIN_ROLL, false);
  int16_t pitch    = mapAxis(PIN_PITCH, false);
  handleArmDisarm(throttle, yaw);

  bool autopilot = analogRead(PIN_AUTOPILOT) > 512;
  bool sport     = analogRead(PIN_SPORT) > 512;
  bool stabilize = digitalRead(PIN_STABILIZE) == LOW;
  bool planeMode = digitalRead(PIN_PLANE_MODE) == LOW;
  planeModeActive = planeMode;

  // Mod switchlerinden herhangi biri degisince buzzer uyarisi ver.
  // PIN_PLANE_MODE eski AL switchidir:
  // OFF = Drone mode, ON = Plane mode.
  // ON = tek kisa bip, OFF = iki cok kisa bip.
  if (!modeStateInitialized) {
    prevAutopilot = autopilot;
    prevSport = sport;
    prevStabilize = stabilize;
    prevPlaneMode = planeMode;
    modeStateInitialized = true;
  } else {
    if (autopilot != prevAutopilot) { autopilot ? buzzSwitchOn() : buzzSwitchOff(); prevAutopilot = autopilot; }
    if (sport     != prevSport)     { sport     ? buzzSwitchOn() : buzzSwitchOff(); prevSport = sport; }
    if (stabilize != prevStabilize) { stabilize ? buzzSwitchOn() : buzzSwitchOff(); prevStabilize = stabilize; }
    if (planeMode != prevPlaneMode) { planeMode ? showAlert("PLANE MODE") : showAlert("DRONE MODE"); planeMode ? buzzSwitchOn() : buzzSwitchOff(); prevPlaneMode = planeMode; }
  }

  bool s1,l1,s2,l2;
  handleButton(b1, PIN_BTN1, s1, l1);
  handleButton(b2, PIN_BTN2, s2, l2);
  if (l1) { page = (Page)((page + 1) % 3); buzzMenu(); }
  if (l2) { if (page == PAGE_PID) pidParam = (pidParam + 1) % 3; else pidAxis = (pidAxis + 1) % 3; buzzMenu(); }
  if (page == PAGE_PID && s1) { applyPidChange(-1); buzzPid(); }
  if (page == PAGE_PID && s2) { applyPidChange(+1); buzzPid(); }

  TxPacket p{};
  p.throttle = throttle; p.yaw = yaw; p.pitch = pitch; p.roll = roll;
  p.flags = 0;
  if (armed) p.flags |= (1<<0);
  if (autopilot) p.flags |= (1<<1);
  if (sport) p.flags |= (1<<2);
  if (stabilize) p.flags |= (1<<3);
  if (planeMode) p.flags |= (1<<4);   // bit4: PLANE_MODE
  p.pktCount = pktCounter++;
  p.checksum = xorChecksum(p);

  uint32_t now = millis();
  if (now - lastSendMs >= 10) {
    lastSendMs = now;
    sentCount++;
    if (radioOk && radio.write(&p, sizeof(p))) {
      okCount++;
      readAckTelemetry();
    }
  }
  if (now - lastRfStatMs >= 500) {
    lastRfStatMs = now;
    rfPercent = sentCount ? (int)((100UL * okCount) / sentCount) : 0;
    rfDbmApprox = map(constrain(rfPercent,0,100),0,100,-95,-45);

    // Sadece OLED uyarısı: mevcut fonksiyonları değiştirmez.
    if (!radioOk) {
      showAlert("NRF INIT FAIL", 2000);
    } else if (sentCount > 10 && rfPercent == 0) {
      showAlert("RF LOST", 2000);
    } else if (sentCount > 10 && rfPercent < 50) {
      showAlert("RF WEAK", 2000);
    }

    sentCount = 0; okCount = 0;
  }
  if (now - lastOledMs >= 150) {
    lastOledMs = now;
    if (page == PAGE_MAIN) drawMain(p);
    else if (page == PAGE_TELEM) drawTelem();
    else drawPid();
  }
}
