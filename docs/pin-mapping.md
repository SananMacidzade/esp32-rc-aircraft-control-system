# Pin mapping

## Arduino Nano transmitter

| Function | Pin |
|---|---|
| Throttle | A1 |
| Elevator | A2 |
| Rudder | A3 |
| Stabilization switch | A6 (analog, HIGH active) |
| ARM switch | D3 (active LOW, internal pull-up) |
| Sport switch | D7 (active LOW, internal pull-up) |
| Buzzer | D4 |
| OLED SDA/SCL | A4/A5 |
| NRF CE/CSN | D9/D10 |
| NRF MOSI/MISO/SCK | D11/D12/D13 |

## ESP32-S3 receiver

| Function | GPIO |
|---|---|
| NRF CE/CSN | 10 / 9 |
| NRF MOSI/MISO/SCK | 11 / 13 / 12 |
| MPU SDA/SCL | 6 / 7 |
| Elevator / rudder | 4 / 5 |
| Motor PWM | 3 |

The aircraft uses a 1S battery. The 5 V boost converter supplies the ESP32-S3 and both servos. The motor is connected to the battery through the AO3400 low-side driver, with an SS310 flyback diode. The HT7333 supplies the receiver radio, and the MPU6050 receives power from the ESP32-S3. All signal circuits require a common ground.

See [power distribution](power-distribution.md) for confirmed and unconfirmed connections and the [Revision B schematic](../images/electrical-schematic.svg). Verify physical wiring before applying power.
