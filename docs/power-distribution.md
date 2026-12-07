# Power distribution and electrical schematic

## Reported hardware connections

| Circuit | Supply / connection |
|---|---|
| Battery | 1S battery |
| 8520 brushed motor | Direct battery positive; low-side PWM switching by AO3400 |
| Flyback diode | SS310 across the motor; cathode to battery positive in the schematic |
| 5 V boost converter | Battery input; output to ESP32-S3 and both servos |
| nRF24L01 receiver | HT7333 3.3 V regulator |
| MPU6050 | ESP32-S3 supply |
| Ground | Common ground for signal reference |

The motor bypasses the boost converter to avoid loading it with motor current. The common battery can still experience voltage sag under load. Supply stability has not been measured during flight.

## Items to verify on the physical aircraft

- HT7333 input source (battery or 5 V rail).
- Exact ESP32-S3 power pin used for the MPU6050; the schematic assumes 3.3 V.
- AO3400 gate series resistor and pull-down resistor: the archived V1 receiver comments specify a recommended 100 ohm series resistor and a 10 kOhm pull-down. The fitted values are not confirmed.
- Capacitor values and positions: not confirmed for this aircraft, so no values are drawn.
- Actual diode orientation, ground wiring, converter capacity, battery voltage under load and motor current.

## Schematic files

- [PNG](../images/electrical-schematic.png): image for the main README.
- [SVG](../images/electrical-schematic.svg): scalable source image.

Revision B documents the known architecture and marks assumptions. It is not a manufacturing-ready or fully verified schematic. Signal pin assignments match the current receiver firmware. No new electrical measurements were performed when preparing this documentation.

## Battery ADC audit

The current fixed-wing firmware has no battery ADC input or calibration. The Nano ADC inputs serve joysticks/switches. No battery-divider pin or resistor values are assumed. The [development review](rf-safety-review.md#battery-adc-review) lists the physical measurements required before adding voltage sensing and a tested undervoltage response.
