# Development RF safety review

This branch is a software safety review, not a flight release. The original
`main` firmware and historical archive remain unchanged. No new physical test
results are claimed.

## Coordinated radio migration

Both `firmware/transmitter/plane_transmitter` and
`firmware/receiver/plane_receiver` now use channel **76**, centre frequency
**2476 MHz** (`2400 + RF_CH`), 250 kbps, address `PLN01`, 16-bit radio CRC,
automatic acknowledgement and a fixed **10-byte** packed control packet.
Legacy channel 108 was 2508 MHz. Flash both members of this fixed-wing pair
while the propeller is removed; a development endpoint cannot communicate
with a legacy endpoint on channel 108/address `DRN01`. Do not mix this packet format with
the separate quadcopter V5 12-byte control / 17-byte telemetry protocol,
despite the shared channel. The aircraft pair now uses `PLN01`, separate from
quadcopter `DRN01`, to prevent cross-protocol interpretation. This is a coordinated
address change on both fixed-wing endpoints as well as a channel migration.

2476 MHz lies inside 2400–2483.5 MHz; this choice is not a certification of
local operating permission, module power or antenna compliance. Select any
subsequent channel change on both endpoints together, after checking local
requirements and interference. Transmit power was not changed without RF
measurements. Reference: Nordic nRF24L01+ product specification, RF_CH register.

## Arming and recovery

The receiver starts locked. It checks the previous reception timestamp before
reading the radio. After a gap greater than 500 ms it stops the motor,
centres servos, locks arming and flushes packets queued before that fault.
An ARM stream returning after the gap cannot restore motor power.

To unlock: send a valid DISARM at exactly zero throttle, then send a separate
ARM edge at zero throttle. A high-throttle ARM edge is rejected and requires
another DISARM cycle. DISARM always stops the motor. Invalid packet ranges,
incorrect plane mode, inconsistent command/flag combinations and IMU read
failure during stabilization also lock arming. Only valid packets refresh the
RF watchdog. Radio and motor PWM initialization must succeed.

The transmitter requires its ARM switch to be observed OFF at zero throttle
before accepting a fresh ON edge at zero throttle with an RF ACK received
within the previous 500 ms. More than 500 ms without ACK disarms locally and
clears the switch-release interlock; observe OFF/zero after link recovery, then
ON/zero again. The receiver interlock remains authoritative. ARM/DISARM commands are
repeated in every packet rather than sent only once. After a receiver-side
fault the operator must switch OFF then ON again; RF acknowledgement and the
local OLED do not report receiver arm state.

The protocol still has radio CRC, not authentication, sequence numbers or a
receiver arm-state return channel. Do not treat it as protection from a
malicious or unintended transmitter using the same address and packet format.

## Runtime timing

The Nano buzzer uses Arduino's timer-driven `tone()` plus a `millis()` envelope;
there are no buzzer delays in the command loop. Radio transmission is scheduled
every 20 ms, the OLED every 100 ms. RF24 writes, I2C display transfers and other
library calls still take finite time; this is not a measured real-time guarantee.
Startup joystick calibration retains its delays with the motor disarmed.

## Battery ADC review

Neither current fixed-wing sketch has a battery ADC pin, divider ratio,
voltage conversion, calibration or low-voltage cutoff. There is no verified
battery sensing connection to configure. No pin, resistor ratio, measured
voltage or calibration factor has been invented. The Nano ADC inputs currently
measure joysticks/switches only. Do not infer aircraft battery health from them.
Adding monitoring requires a physically verified spare ADC pin, a divider that
keeps the ADC input within board limits, measured resistor ratio, calibrated
ADC millivolts, multimeter comparisons at several voltages and under load,
and a tested missing-sensor/undervoltage response.

## IMU and control review

This fixed-wing sketch has proportional accelerometer correction, not a PID
controller or multirotor motor mixer. The existing MPU6050 axes, angle formulae,
filter coefficient, gains, servo reversals, endpoints and motor PWM constants
are retained. I2C reads now check transaction completion and use a bounded
Wire timeout. Failed readings inhibit stabilization and lock motor arming;
manual control remains available with stabilization switched off after a new
DISARM/ARM cycle. Sensor initialization failure requires repair/restart before
stabilization can operate.

Pitch correction to elevator and roll correction to rudder depend on the
installed IMU orientation, linkage direction and aircraft coupling. Those
relationships cannot be established by static source inspection. Gyro fusion,
new gains and automatic mixer reversal are not introduced without evidence.

## Required bench verification (not performed)

Remove the propeller and initially disconnect motor power.

1. Program both development endpoints. Confirm RF channel/payload settings,
   successful initialization, link operation and wrong-channel/wrong-address failure.
   Confirm quadcopter `DRN01` traffic cannot control this `PLN01` pair.
2. Start RX while TX is already in ARM, at zero and high throttle. Motor must
   stay off. Demonstrate OFF/zero then ON/zero to arm. Confirm high-throttle
   ARM rejection, including lowering throttle while keeping ARM held.
3. Interrupt RF for over 500 ms, including while RX software is deliberately
   delayed so packets queue. Restore an ARM stream: motor must remain off;
   verify a fresh low-throttle DISARM/ARM cycle is necessary.
4. Block ACKs for over 500 ms and confirm local TX disarm and fresh OFF/zero
   then ON/zero after link recovery; a recent ACK alone must not arm.
   Drop individual DISARM packets, send malformed/out-of-range packets and
   verify persistent DISARM and watchdog behavior. Log actual motor output.
5. Disconnect/restore the IMU with stabilization selected. Verify motor lock
   and fresh rearm, then check manual mode separately. Tilt each aircraft axis
   to verify sensor sign, elevator/rudder corrective direction and linkage
   limits with motor disabled. No sign/gain is accepted from this review alone.
6. Log radio packet intervals while buzzer patterns and all OLED states run.
   Check Nano SRAM headroom and long-duration `millis()` rollover behavior.
7. Measure battery, regulator rails, static motor current and voltage sag.
   There is no firmware battery cutoff in this branch.

Repeat mechanical CG, thrust-angle and damage inspections before considering
further glide/flight tests. Passing a compile or host test does not pass these
physical acceptance checks.

## Software checks

`tests/safety_interlock_test.cpp` executes the actual receiver latch through
boot-in-ARM, fault recovery, held-ARM, high-throttle rejection and DISARM cases:

```sh
g++ -std=c++11 tests/safety_interlock_test.cpp -o safety_test
./safety_test
```

Build the Nano sketch with `arduino:avr:nano:cpu=atmega328` and the receiver
with `esp32:esp32:esp32s3`. Required libraries: RF24, Adafruit GFX/SSD1306
(TX), ESP32Servo and I2Cdev-style MPU6050 (RX). Actual build/test results are
recorded separately; no flashing or physical testing is implied.

## Build verification (2026-12-08)

Local Arduino CLI 1.6.0 builds were attempted with AVR core 1.8.8 and ESP32 core 3.3.12. The installed target compilers could not start on Windows (`Illegal System DLL Relocation`), before source compilation. This is an environment failure, not a successful compile. The branch includes `.github/workflows/firmware-safety.yml` to run the actual C++ safety tests and pinned Arduino target builds on Linux; its run status must be checked before flashing. No upload or physical test was performed.

Native C++ regression execution was also attempted using Zig 0.13.0. Its Windows runtime-library/cache subprocesses failed in this execution environment (`Unexpected`), so these tests are **not recorded as passed**. The committed test sources are ready for the Linux workflow. `git diff --check` passed. Physical tests remain pending.

Technical references: [Nordic nRF24L01+ product specification](https://devzone.nordicsemi.com/cfs-file/__key/communityserver-discussions-components-files/4/nRF24L01P_5F00_PS_5F00_v1.0.pdf) (channel center formula), [Espressif Arduino ADC API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html) (calibrated millivolt API), and [Arduino CLI action](https://github.com/arduino/setup-arduino-cli).

## Confirmed Linux software validation

The [GitHub Actions run](https://github.com/SananMacidzade/esp32-rc-aircraft-control-system/actions/runs/47917113209) passed on source commit `489a7997b412345cf9ba33331953c6413914502c`:

- Actual C++ receiver interlock tests passed with `g++ -std=c++11 -Wall -Wextra -Werror -pedantic`.
- Nano TX (`arduino:avr:nano:cpu=atmega328`, AVR core 1.8.8): compilation passed, 18596 / 30720 flash bytes and 695 / 2048 static SRAM bytes.
- ESP32-S3 RX (`esp32:esp32:esp32s3`, ESP32 core 3.3.12): compilation passed, 350525 / 1310720 flash bytes and 24384 / 327680 static RAM bytes.
- Arduino CLI 1.6.0; library versions are pinned in the workflow. Upstream core/ESP32Servo warnings remain, including the legacy MCPWM deprecation warning.

The Nano OLED allocates a further 1024-byte heap framebuffer at runtime; static memory usage does not include that allocation or stack high-water use. Measure minimum free SRAM under concurrent OLED/audio/RF activity. Successful Linux compilation supersedes the local Windows loader failure for software verification only. No physical RF, sensor, motor, battery or flight test was performed.
