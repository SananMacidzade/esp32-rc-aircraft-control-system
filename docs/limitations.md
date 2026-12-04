# Known limitations and safety review

The current firmware is an experimental historical snapshot, not flight-ready software.

- ARM and DISARM are single-packet commands. A lost DISARM packet can leave the receiver armed while other packets continue. Add repeated disarm requests, receiver state feedback and a startup/reconnect interlock. The local OLED arm indicator is not receiver confirmation.
- The transmitter can request ARM at startup if the switch is already on, and there is no low-throttle arming interlock. Buzzer delays block packet transmission.
- Failsafe is implemented but a dedicated successful failsafe test was not documented. Verify it before flight.
- Channel 108 corresponds to 2508 MHz, outside the usual 2400–2483.5 MHz ISM band. It is preserved for historical accuracy, not recommended for operation. Select a locally permitted channel on both devices before transmitting.
- Radio/PWM initialization return values are not checked. Packet range validation and explicit wire-format checks are absent.
- Servo commands of 20–160 degrees may exceed safe mechanical linkage travel. Verify endpoints with the motor disabled.
- Idle PWM 35 is a command, not a guaranteed motor RPM. Actual thrust, current and battery behavior remain unmeasured.
- Stabilization uses accelerometer angles only, with no gyro fusion. Rudder-based roll correction depends on aircraft geometry; correction signs and gains are not flight validated.
- Final hardware mass, battery capacity used in the flight attempt, and motor thrust angle are not confirmed.

- The Revision B schematic is provisional. The HT7333 input rail, exact IMU supply pin and fitted passive component values are not confirmed. Motor current bypasses the boost converter but can still cause battery voltage sag. No current or voltage measurements under load are recorded.

Remove the propeller for bench checks. Do not repeat powered flight until the arming and RF safety issues are resolved and mechanical checks are complete.
