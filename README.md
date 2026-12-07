# ESP32 RC Aircraft Control System

Custom embedded control system for a lightweight foam fixed-wing aircraft.

**Development branch status:** RF/arming safety changes are under software review and have not been tested on hardware. Historical main-branch ground-test results below are retained as history; powered flight remains unvalidated. See [development safety review and bench acceptance plan](docs/rf-safety-review.md).

## Project objective

The goal was to build a lightweight aircraft with a custom radio controller instead of a commercial flight controller. The project focuses on embedded programming, wireless communication, motor control, sensor integration and practical testing. An earlier ESP32 DevKit V1 and TB6612FNG design was redesigned using a smaller ESP32-S3 SuperMini and a single MOSFET to reduce hardware complexity and target lower mass.

## System architecture

```mermaid
flowchart LR
  J[Joysticks and switches] --> N[Arduino Nano]
  N --> O[OLED and buzzer]
  N --> T[nRF24L01 TX]
  T -->|2.4 GHz| R[nRF24L01 RX]
  R --> E[ESP32-S3]
  I[MPU6050] -->|I2C| E
  E -->|PWM| M[AO3400 and brushed motor]
  E --> S[Elevator and rudder servos]
```

The transmitter reads joystick positions and mode switches, then sends control packets to the aircraft. The receiver maps the commands to servo positions and motor PWM. The IMU provides experimental attitude correction. The motor is supplied directly by the 1S battery. A 5 V boost converter supplies the ESP32-S3 and both servos. A separate HT7333 regulator supplies the receiver radio.

## Technical specifications

| Parameter | Specification |
|---|---|
| Aircraft | Foam fixed-wing glider conversion |
| Receiver MCU | ESP32-S3 SuperMini |
| Transmitter MCU | Arduino Nano |
| Radio | nRF24L01, 2.4 GHz band, 250 kbps |
| Radio configuration | Address `PLN01` (isolated from quadcopter `DRN01`), channel 76 (2476 MHz); fixed 10-byte packet; update both TX/RX together |
| IMU | MPU6050, 6-axis |
| Motor | 8520 geared brushed DC motor |
| Propeller | 140 mm |
| Motor driver | AO3400 N-channel MOSFET |
| Motor PWM | 20 kHz, 8-bit |
| Control surfaces | Elevator and rudder, two micro servos |
| Servo command range | 20–160°, neutral 90° |
| Battery | 1S battery from an E88 drone; capacity used in the final test not recorded |
| Controller and servo supply | 5 V DC-DC boost converter |
| Receiver radio supply | HT7333 3.3 V regulator; input source not confirmed |
| IMU supply | From ESP32-S3; exact power pin not confirmed |
| Motor supply and protection | Direct battery supply, AO3400 low-side driver, SS310 flyback diode |
| Aircraft mass | 125–130 g measured during the earlier build; final mass not recorded |
| User interface | 128 × 64 OLED and buzzer |

## Electrical schematic and power distribution

![Aircraft electrical schematic, Revision B](images/electrical-schematic.png)

[Vector schematic (SVG)](images/electrical-schematic.svg) · [Power distribution and verification notes](docs/power-distribution.md)

The direct motor supply keeps motor current out of the 5 V boost converter. It does not prevent voltage drops at the shared battery. The HT7333 provides a separate 3.3 V supply for the nRF24L01 receiver. All signal circuits use a common ground.

Revision B is a provisional reconstruction based on reported wiring and firmware pin assignments. The HT7333 input source, exact MPU6050 supply pin, fitted resistor values and capacitor values still require physical inspection. It is not a fully verified as-built schematic.

## Control and operating modes

| Mode | Implemented behavior |
|---|---|
| DISARM | Motor off; manual servo control remains available |
| ARM | Motor idle at zero throttle command (PWM 35/255) |
| Normal | Maximum PWM 204/255 (80% duty cycle) |
| Sport | Maximum PWM 255/255 (100% duty cycle); servo range unchanged |
| Stabilization | Filtered accelerometer-based pitch and roll correction added to manual commands |
| RF failsafe | After more than 500 ms without a valid packet, motor off, servos neutral; fresh low-throttle DISARM then ARM required |

The self-centering throttle joystick produces zero throttle command at its center or rear position. Forward movement increases the command proportionally. When armed, zero command means idle rather than motor stop. Motor PWM changes directly without a software ramp. The second joystick controls elevator and rudder. PWM duty cycle is not a measurement of thrust or mechanical power.

## Software and algorithms

- Joystick center calibration for elevator and rudder, with a dead zone.
- Fixed-center throttle mapping from 0 to 1000; directional commands from -500 to +500.
- Shared RF packet containing throttle, yaw, pitch, reserved roll, flags and ARM/DISARM command.
- Repeated ARM/DISARM commands, zero-throttle startup/recovery interlock and valid-packet watchdog. A held ARM cannot restart the motor after a fault. TX also disarms after more than 500 ms without an ACK, requiring a fresh OFF/zero then ON/zero cycle with a recent ACK.
- Non-blocking timer-driven buzzer envelope; scheduled 20 ms TX and 100 ms OLED updates (intervals not physically measured).
- Linear servo mapping and output limits.
- Experimental pitch/roll estimation using accelerometer data, a first-order low-pass filter and proportional correction. Gyroscope bytes are not used for attitude fusion. Read failures during stabilization stop and lock motor arming.
- OLED display of local arm request, mode, commands and RF acknowledgement result. It does not confirm receiver arm state.

This is a stabilization experiment, not a full autopilot. There is no GPS navigation, altitude hold, airspeed measurement or onboard battery monitoring in the final sketch.

## Engineering challenges and solutions

| Challenge | Response |
|---|---|
| NRF communication failures and zero-valued packets | Used simple TX/RX tests, checked SPI mapping and RF settings, and adopted dedicated RF power regulation. The communication problem was resolved after wiring repairs and RF power-supply improvements; communication is operational. |
| MPU6050 detected at I2C address 0x68 but initialization failed | Investigated library/API differences and used `initialize()` and `testConnection()` in the later firmware. Stabilization response was later observed but remained weak. |
| ESP32 Arduino Core 3.x PWM compilation errors | Replaced obsolete LEDC setup calls with `ledcAttach()` and pin-based `ledcWrite()`. |
| Heavy initial hardware and many motor-driver pins | Replaced DevKit V1 and TB6612FNG with ESP32-S3 SuperMini and AO3400. Final weight reduction was not measured. |
| Incorrect joystick-to-servo mapping | Corrected A2 to elevator and A3 to rudder; user reported correct controls after the change. |
| Self-centering throttle returned to 50% | Changed mapping so center and rear positions request zero throttle. Added armed idle and direct PWM response. |

## Historical test results (before this development branch)

| Test | Observed result |
|---|---|
| Motor and servo bench tests | Motor and both servos reported working. |
| Wireless control | Communication is operational after wiring repairs and RF power-supply improvements; no measured range or packet-loss rate for this aircraft. |
| Manual control mapping | Correct operation reported after mapping correction. |
| Stabilization | Servo response observed, but correction was considered too weak. No flight validation. |
| Unpowered glide | Earlier project notes mention glide testing; no separate detailed motor-off test record is included in this repository. |
| First powered outdoor attempt | Hand launch with full throttle and Sport mode. Aircraft initially glided, then pitched down and hit the ground after about 3 m. CG was set slightly rearward and elevator trim had not been adjusted. Downward motor angle was suspected, not confirmed. |

Sustained powered flight has not been demonstrated. See [test notes](docs/test-notes.md) and [known limitations](docs/limitations.md) before operating the prototype.

## Project images

### Complete aircraft prototype with exposed onboard electronics

![Complete aircraft prototype with exposed onboard electronics.](images/aircraft-overview.jpg)

### Aircraft and custom handheld transmitter

![Aircraft and custom handheld transmitter.](images/aircraft-and-transmitter.jpg)

### Servo and control-surface linkage detail

![Servo and control-surface linkage detail.](images/control-surface-linkages.jpg)

### Open fuselage and wiring during assembly

![Open fuselage and wiring during assembly.](images/onboard-electronics-assembly.jpg)

### Aircraft with the canopy installed

![Aircraft with the canopy installed.](images/aircraft-canopy-installed.jpg)

### Top view of the foam aircraft and exposed electronics

![Top view of the foam aircraft and exposed electronics.](images/aircraft-top-view.jpg)

### Outdoor hand-launch preparation

![Aircraft held by hand before an outdoor launch.](images/outdoor-test.webp)

These photographs document the prototype, its assembly and outdoor launch preparation. The outdoor photograph does not demonstrate sustained flight.

## Repository structure

```text
firmware/
  transmitter/plane_transmitter/plane_transmitter.ino
  receiver/plane_receiver/plane_receiver.ino
archive/                  Earlier uploaded firmware
docs/                    Pin mapping, power distribution, test notes and limitations
images/                  Electrical schematic (PNG and SVG), project photographs
README.md
```

## Build and setup

Use Arduino IDE. Select Arduino Nano (ATmega328P) for the transmitter and the appropriate ESP32-S3 board for the receiver. The receiver targets ESP32 Arduino Core 3.x (3.3.8 was reported during development). Install RF24, Adafruit GFX, Adafruit SSD1306, ESP32Servo and an MPU6050 library compatible with the I2Cdev-style `initialize()` and `testConnection()` API. Exact library versions were not recorded. Open each sketch from its own folder. See [pin mapping](docs/pin-mapping.md).

This development branch changes firmware safety behavior. The main branch and archive retain the historical firmware. Flash both members of the fixed-wing pair together on channel 76. Compilation and host-test records are separate from physical acceptance; see [safety review](docs/rf-safety-review.md). No new hardware or flight test is claimed.

## Future improvements

- Measure final mass, center of gravity, static thrust and current draw.
- Adjust elevator trim and measure motor thrust angle before repeating glide and powered tests.
- Physically verify the new startup/recovery interlock, repeated DISARM and RF watchdog before use.
- Validate RF channel compliance and measure link range and packet loss.
- Add gyroscope-based attitude fusion and tune stabilization with verified correction directions.
- Add battery voltage monitoring and low-voltage warning.
- Record repeatable flight tests and evaluate a possible 8523 motor upgrade only after thrust measurements.

## Related transmitter project

The handheld controller was designed with the goal of supporting fixed-wing and multirotor aircraft using selectable profiles. This repository keeps the matching fixed-wing transmitter firmware so the aircraft system can be studied independently. The final transmitter sketch is fixed-wing only; one-click platform switching is not validated in this version. See the related [Arduino Nano Custom Radio Controller](https://github.com/SananMacidzade/arduino-nano-custom-radio-controller) for the handheld controller project. That repository documents the quadcopter-oriented V5 baseline; firmware compatibility with this fixed-wing system has not been verified. Use the matching fixed-wing transmitter firmware included in this repository.

## Project context

Personal engineering portfolio project demonstrating iterative embedded-system development, hardware integration and experimental testing.
