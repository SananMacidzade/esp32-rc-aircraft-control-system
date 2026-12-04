/*
 * ============================================================
 *  PLANE TRANSMITTER V2
 *  Board: Arduino Nano
 *  NRF24L01 + OLED + Buzzer
 *
 *  Joystick 1 Left : A0 = Yaw/Rudder | A1 = Throttle
 *  Joystick 2 Right: A2 = Pitch/Elevator | A3 = Roll/Reserve
 *  A6 = Stabilize switch
 *  A7 = Sport/Reserve switch
 *  Buzzer = D4
 *  NRF24 CE/CSN = D9/D10
 *  OLED SDA/SCL = A4/A5
 *
 *  Receiver packet must match ESP32-S3 plane receiver code.
 * ============================================================
 */

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ================= OLED =================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ================= NRF24 =================
#define CE_PIN  9
#define CSN_PIN 10
RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "DRN01";

// ================= PINS =================
#define YAW_PIN       A0
#define THROTTLE_PIN  A1
#define PITCH_PIN     A2
#define ROLL_PIN      A3

#define STAB_SWITCH_PIN   A6
#define SPORT_SWITCH_PIN  A7

#define BUZZER_PIN 4

// ================= FLAGS =================
#define FLAG_ARMED      0
#define FLAG_AUTOPILOT  1
#define FLAG_SPORT      2
#define FLAG_LIGHT      3
#define FLAG_PLANE      4

// ================= CONTROL PACKET =================
struct ControlPacket {
  uint16_t throttle;   // 0..1000
  int16_t yaw;         // -500..500
  int16_t pitch;       // -500..500
  int16_t roll;        // -500..500
  uint8_t flags;
};

ControlPacket packet;

// ================= SETTINGS =================
#define DEADZONE 35

// Direction settings. Change 0/1 if servo direction is wrong.
#define YAW_REVERSE       0
#define PITCH_REVERSE     1
#define ROLL_REVERSE      0
#define THROTTLE_REVERSE  0

// Joystick centers
int yawCenter = 512;
int pitchCenter = 512;
int rollCenter = 512;

// ARM/DISARM
bool armed = false;
bool lastArmed = false;
unsigned long throttleMaxTime = 0;
unsigned long throttleMinTime = 0;
bool wasMax = false;
bool wasMin = false;

// Switch states
bool lastStabilize = false;
bool lastSport = false;

// Timing
unsigned long lastSend = 0;
unsigned long lastDisplay = 0;
unsigned long lastErrorBeep = 0;

// ================= BUZZER =================
void beep(int count = 1, int duration = 80) {
  for (int i = 0; i < count; i++) {
    tone(BUZZER_PIN, 2000, duration);
    delay(duration + 40);
  }
}

void errorBeep() {
  beep(3, 120);
  delay(150);
  beep(3, 120);
}

// ================= INPUT =================
bool readAnalogSwitch(int pin) {
  return analogRead(pin) > 512;
}

void calibrateJoysticks() {
  long yawSum = 0;
  long pitchSum = 0;
  long rollSum = 0;

  for (int i = 0; i < 120; i++) {
    yawSum += analogRead(YAW_PIN);
    pitchSum += analogRead(PITCH_PIN);
    rollSum += analogRead(ROLL_PIN);
    delay(4);
  }

  yawCenter = yawSum / 120;
  pitchCenter = pitchSum / 120;
  rollCenter = rollSum / 120;
}

int readCenteredAxis(int pin, int center, bool reverseAxis) {
  int raw = analogRead(pin);
  long value = raw - center;

  value = map(value, -512, 512, -500, 500);
  value = constrain(value, -500, 500);

  if (abs(value) < DEADZONE) value = 0;
  if (reverseAxis) value = -value;

  return (int)value;
}

uint16_t readThrottle() {
  int raw = analogRead(THROTTLE_PIN);

  if (THROTTLE_REVERSE) {
    raw = 1023 - raw;
  }

  int value = map(raw, 0, 1023, 0, 1000);
  value = constrain(value, 0, 1000);
  return (uint16_t)value;
}

// ================= DISPLAY =================
void showStartup() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(10, 15);
  display.println("PLANE");
  display.setCursor(18, 40);
  display.println("TX V2");
  display.display();
}

void updateDisplay(bool rfOK, bool stabilize, bool sport) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.print("ARM:");
  display.print(armed ? "ON " : "OFF");
  display.print(" STB:");
  display.print(stabilize ? "ON" : "OFF");

  display.setCursor(0, 12);
  display.print("RF:");
  display.print(rfOK ? "OK " : "ERR");
  display.print(" SP:");
  display.print(sport ? "ON" : "OFF");

  display.setCursor(0, 26);
  display.print("THR:");
  display.print(map(packet.throttle, 0, 1000, 0, 100));
  display.print("% Y:");
  display.print(packet.yaw);

  display.setCursor(0, 38);
  display.print("P:");
  display.print(packet.pitch);
  display.print(" R:");
  display.print(packet.roll);

  display.setCursor(0, 52);
  display.print("C Y/P/R:");
  display.print(yawCenter);
  display.print("/");
  display.print(pitchCenter);
  display.print("/");
  display.print(rollCenter);

  display.display();
}

// ================= SETUP =================
void setup() {
  Serial.begin(9600);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    errorBeep();
    while (1);
  }

  showStartup();
  beep(2, 80);
  delay(1000);

  calibrateJoysticks();

  if (!radio.begin()) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(10, 25);
    display.println("NRF24 ERROR!");
    display.display();
    errorBeep();
    while (1);
  }

  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_250KBPS);
  radio.setChannel(108);
  radio.openWritingPipe(address);
  radio.stopListening();

  packet.throttle = 0;
  packet.yaw = 0;
  packet.pitch = 0;
  packet.roll = 0;
  packet.flags = 0;

  beep(1, 120);
  Serial.println("PLANE TRANSMITTER V2 READY");
}

// ================= LOOP =================
void loop() {
  unsigned long now = millis();

  packet.throttle = readThrottle();
  packet.yaw      = readCenteredAxis(YAW_PIN, yawCenter, YAW_REVERSE);
  packet.pitch    = readCenteredAxis(PITCH_PIN, pitchCenter, PITCH_REVERSE);
  packet.roll     = readCenteredAxis(ROLL_PIN, rollCenter, ROLL_REVERSE);

  bool stabilize = readAnalogSwitch(STAB_SWITCH_PIN);
  bool sport = readAnalogSwitch(SPORT_SWITCH_PIN);

  packet.flags = 0;
  packet.flags |= (1 << FLAG_PLANE); // always plane packet

  // ARM: throttle max for 3 seconds
  if (packet.throttle > 950) {
    if (!wasMax) {
      throttleMaxTime = now;
      wasMax = true;
    } else if (!armed && now - throttleMaxTime > 3000) {
      armed = true;
      beep(2, 140);
    }
  } else {
    wasMax = false;
  }

  // DISARM: throttle min for 3 seconds
  if (packet.throttle < 50) {
    if (!wasMin) {
      throttleMinTime = now;
      wasMin = true;
    } else if (armed && now - throttleMinTime > 3000) {
      armed = false;
      beep(3, 90);
    }
  } else {
    wasMin = false;
  }

  if (armed) {
    packet.flags |= (1 << FLAG_ARMED);
  }

  if (stabilize) {
    packet.flags |= (1 << FLAG_AUTOPILOT);
  }

  if (sport) {
    packet.flags |= (1 << FLAG_SPORT);
  }

  if (armed != lastArmed) {
    lastArmed = armed;
  }

  if (stabilize != lastStabilize) {
    beep(1, 50);
    lastStabilize = stabilize;
  }

  if (sport != lastSport) {
    beep(1, 50);
    lastSport = sport;
  }

  bool rfOK = true;

  if (now - lastSend >= 20) {
    lastSend = now;
    rfOK = radio.write(&packet, sizeof(packet));

    if (!rfOK && now - lastErrorBeep > 5000) {
      beep(2, 50);
      lastErrorBeep = now;
    }

    Serial.print("ARM:");
    Serial.print(armed);
    Serial.print(" STB:");
    Serial.print(stabilize);
    Serial.print(" THR:");
    Serial.print(packet.throttle);
    Serial.print(" YAW:");
    Serial.print(packet.yaw);
    Serial.print(" PITCH:");
    Serial.print(packet.pitch);
    Serial.print(" ROLL:");
    Serial.print(packet.roll);
    Serial.print(" RF:");
    Serial.println(rfOK ? "OK" : "ERR");
  }

  if (now - lastDisplay >= 100) {
    lastDisplay = now;
    updateDisplay(rfOK, stabilize, sport);
  }
}
