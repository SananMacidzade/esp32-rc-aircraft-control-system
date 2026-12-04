// Arduino Nano - final conversation version (formatting only)
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
Adafruit_SSD1306 display(128, 64, &Wire, -1);
RF24 radio(9, 10);
const byte address[6] = "DRN01";
#define BUZZER_PIN 4
#define THROTTLE_PIN A1
#define PITCH_PIN A2
#define YAW_PIN A3
#define ARM_SWITCH_PIN 3
#define SPORT_SWITCH_PIN 7
#define STAB_SWITCH A6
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

#define DEADZONE 35
int yawCenter = 512, pitchCenter = 512;
bool armed = false, lastArmSwitch = false;
void beep(int count = 1, int duration = 100) {
  for (int i = 0; i < count; i++) {
    tone(BUZZER_PIN, 2000, duration);
    delay(duration * 1.5);
  }
}
void calibrateJoysticks() {
  long yawSum = 0, pitchSum = 0;
  for (int i = 0; i < 100; i++) {
    yawSum += analogRead(YAW_PIN);
    pitchSum += analogRead(PITCH_PIN);
    delay(5);
  }
  yawCenter = yawSum / 100;
  pitchCenter = pitchSum / 100;
}
int readAxis(int pin, int center) {
  int value = map(analogRead(pin) - center, -512, 512, -500, 500);
  if (abs(value) < DEADZONE) value = 0;
  return constrain(value, -500, 500);
}
uint16_t readThrottle() {
  int diff = analogRead(THROTTLE_PIN) - 512;
  if (abs(diff) < 60 || diff < 0) return 0;
  return constrain(map(diff, 60, 511, 0, 1000), 0, 1000);
}
void setup() {
  Serial.begin(9600);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ARM_SWITCH_PIN, INPUT_PULLUP);
  pinMode(SPORT_SWITCH_PIN, INPUT_PULLUP);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 18); display.println("PLANE");
  display.setCursor(18, 45); display.println("TX");
  display.display();
  beep(2, 100);
  calibrateJoysticks();
  radio.begin();
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_250KBPS);
  radio.setChannel(108);
  radio.openWritingPipe(address);
  radio.stopListening();
  delay(1000);
}
void loop() {
  packet.throttle = readThrottle();
  packet.pitch = readAxis(PITCH_PIN, pitchCenter);
  packet.yaw = readAxis(YAW_PIN, yawCenter);
  packet.roll = 0;
  packet.command = 0;
  bool armSwitch = !digitalRead(ARM_SWITCH_PIN);
  bool sportMode = !digitalRead(SPORT_SWITCH_PIN);
  bool stabilize = analogRead(STAB_SWITCH) > 512;
  packet.flags = 1 << FLAG_PLANE;
  if (stabilize) packet.flags |= 1 << FLAG_AUTOPILOT;
  if (sportMode) packet.flags |= 1 << FLAG_SPORT;
  if (armSwitch && !lastArmSwitch) {
    armed = true; packet.command = 1; beep(2, 120);
  }
  if (!armSwitch && lastArmSwitch) {
    armed = false; packet.command = 2; beep(3, 80);
  }
  lastArmSwitch = armSwitch;
  if (armed) packet.flags |= 1 << FLAG_ARMED;
  bool ok = radio.write(&packet, sizeof(packet));
  display.clearDisplay(); display.setTextSize(1);
  display.setCursor(0, 0); display.print("ARM:"); display.print(armed ? "ON" : "OFF");
  display.print(" STB:"); display.print(stabilize ? "ON" : "OFF");
  display.setCursor(0, 14); display.print("SP:"); display.print(sportMode ? "ON" : "OFF");
  display.print(" RF:"); display.print(ok ? "OK" : "ERR");
  display.setCursor(0, 28); display.print("THR:"); display.print(packet.throttle);
  display.setCursor(0, 42); display.print("ELV:"); display.print(packet.pitch);
  display.setCursor(0, 56); display.print("RUD:"); display.print(packet.yaw);
  display.display(); delay(20);
}
