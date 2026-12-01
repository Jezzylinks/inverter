# Fan tachometer integration and calibration

## What is implemented

- The fan PWM controller is initialized on GPIO33 at 25 kHz / 10-bit resolution.
- The fan uses LEDC timer 3, channel 4. This avoids the audited LED (timer 0), LCD backlight (timer 1), and buzzer (timer 2) allocations.
- The tachometer captures falling edges on GPIO23 using the GPTimer timebase.
- The tachometer remains active after the POST fan test, so later fan-control code can use live RPM rather than a one-time startup snapshot.
- RPM becomes zero when pulses time out; the driver no longer reports an old cached RPM as if the fan were still turning.
- A calibrated pulses-per-revolution (PPR) value is stored in the system NVS namespace under `fan_tach_ppr`. The default remains 2 PPR when no valid calibration exists.
- Predictive monitoring consumes live tachometer data only while the fan controller is commanded ON and running at >=95% PWM. Its expected RPM is the measured full-duty POST RPM; it does not invent a speed curve for lower PWM values.

## Wiring

| Signal | ESP32 GPIO |
|---|---:|
| Fan PWM | GPIO33 |
| Fan tachometer output | GPIO23 |
| Battery voltage ADC | GPIO35 |

Move the tach wire to GPIO23. GPIO35 is reserved for battery-voltage ADC. The tach output must be electrically compatible with the ESP32 3.3 V input. Use an appropriate external pull-up to 3.3 V if the fan's tach output is open-collector/open-drain; do not pull the ESP32 input up to 5 V.

## Calibrating PPR

PPR calibration requires an independent optical/contact RPM meter. The firmware cannot infer the true pulses-per-revolution from pulse timing alone without an independent RPM reference.

1. Ensure the fan is connected and its tach output is wired to GPIO23.
2. From a task-context calibration/test routine, command full speed with `fan_controller_set_speed(100)` and `fan_controller_on()`.
3. Allow the fan to stabilize, then read its actual RPM using an independent tachometer.
4. Confirm `fan_tach_is_ready()` and `fan_tach_is_alive()` are true.
5. Call `fan_tach_calibrate_ppr(reference_rpm, &calibrated_ppr)`, passing the independent meter's RPM.
6. The function accepts integer PPR values from 1 through 8, rejects a result more than 20% away from the nearest integer, and persists the accepted value to NVS.
7. Stop the fan using `fan_controller_off()`.

Call the calibration API from a normal FreeRTOS task, never from an ISR. The fan must be running steadily while calibration is performed. A successful calibration is restored automatically on the next boot.

## Safety and current limitations

The tachometer and predictive analyzer are observers. They do not change inverter protection thresholds, trip logic, relay state, or inverter output state. The POST fan test remains the existing startup check.

The current firmware has no separate runtime thermal fan-control loop that commands the fan ON after POST. Therefore, live predictive fan-degradation warnings will appear only when an existing/future fan-control caller has commanded the fan ON at full duty. This change deliberately does not invent a temperature-control policy or turn the fan on continuously. The calibrated full-duty POST RPM is not extrapolated to lower PWM settings.
