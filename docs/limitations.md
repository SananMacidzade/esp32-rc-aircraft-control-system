# Known limitations and safety review

This development branch contains unvalidated safety changes, not flight-ready software. See [the development RF safety review](rf-safety-review.md) for implementation details and required bench checks. Historical main/archive firmware remains unchanged.

- ARM/DISARM now repeat every packet and RX has a low-throttle startup/recovery latch. Receiver state feedback is still absent; the local OLED arm indicator and RF ACK are not receiver confirmation. Physical fault-injection acceptance remains required.
- TX requires OFF at zero throttle followed by ON at zero throttle with a recent RF ACK; an ACK outage over 500 ms clears local arming; buzzer playback is now non-blocking. RF writes and OLED calls still consume time and command intervals must be measured.
- Failsafe is implemented but a dedicated successful failsafe test was not documented. Verify it before flight.
- Both development endpoints use channel 76 (2476 MHz) and isolated address `PLN01`; main/archive channel 108 remains historical. Update TX and RX together. Local RF power/antenna compliance and interference still require verification.
- Radio and motor PWM initialization are checked; packet size/ranges/plane-mode/command consistency are validated. Radio CRC is not authentication; no sequence/replay protection or explicit RX arm-state feedback is implemented.
- Servo commands of 20–160 degrees may exceed safe mechanical linkage travel. Verify endpoints with the motor disabled.
- Idle PWM 35 is a command, not a guaranteed motor RPM. Actual thrust, current and battery behavior remain unmeasured.
- Stabilization uses accelerometer angles only, with no gyro fusion. Rudder-based roll correction depends on aircraft geometry; correction signs and gains are not flight validated.
- Final hardware mass, battery capacity used in the flight attempt, and motor thrust angle are not confirmed.

- The Revision B schematic is provisional. The HT7333 input rail, exact IMU supply pin and fitted passive component values are not confirmed. Motor current bypasses the boost converter but can still cause battery voltage sag. No current or voltage measurements under load are recorded.

Remove the propeller for bench checks. Do not repeat powered flight until the arming and RF safety issues are resolved and mechanical checks are complete.

- There is no battery ADC wiring, calibration or low-voltage cutoff in the fixed-wing firmware. Monitor battery externally until a verified sensing circuit and fault response are implemented.
