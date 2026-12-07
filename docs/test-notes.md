# Experimental test notes

The results are qualitative observations reported during development, not instrumented flight data.

## Development sequence

1. Initial DevKit V1 / TB6612FNG prototype and simple RF tests.
2. Early controller development and reported glide checks; a separate detailed motor-off test record is not included.
3. Redesign with ESP32-S3 SuperMini, AO3400 and dedicated RF supply.
4. Motor, servo and radio bench operation reported successful; joystick mapping corrected.
5. Firmware revisions for idle, self-centering throttle, mode switches and wider servo travel.
6. First reported powered outdoor launch: Sport mode, full throttle, slightly rearward CG, elevator not trimmed. Initial glide followed by a nose-down impact after about 3 m.

The initial glide during the powered launch is not evidence of a successful motor-off glide test. The motor thrust angle was suspected as a possible cause of the impact, but it was not measured.

## Next test plan (not completed)

Inspect damage and linkages, measure CG and thrust angle, check servo direction and mechanical travel, verify failsafe and arming with propeller removed, measure static thrust/current, then repeat controlled glide tests before another powered attempt. Keep stabilization disabled until correction direction and response are validated.

## Development branch acceptance

The historical results above predate `development/rf-safety-review`. No new physical test was performed. Follow the detailed [RF/arming, buzzer, IMU and battery bench plan](rf-safety-review.md#required-bench-verification-not-performed); software compile or host-test success must not be treated as flight validation.
