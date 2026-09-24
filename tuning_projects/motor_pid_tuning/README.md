# Motor PID tuning: STM32F411CE

A standalone copy of your robot's motor/encoder controller, with a hardcoded forward
run and no maze navigation. The original firmware is untouched. This folder can be
copied elsewhere and built by itself; it has no dependency on the original project.

## Build and upload

Open **this folder** in PlatformIO, connect your usual ST-Link, and select Upload.
The board, Arduino framework, motor pins, encoder pins and 20 kHz PWM match the
original firmware.

From a terminal in this folder:

```powershell
pio run
pio run -t upload
```

If `pio` is unavailable in PowerShell, use the PlatformIO terminal or:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -t upload
```

Uploading replaces the program on the MCU; it does not change the original source.
Upload the original `firmware/` project again when you want to return to maze solving.

## Motion and switches

1. Place the mouse on a clear, straight surface. This project does **not read ToF
   sensors**, so it has no front-obstacle detection.
2. Keep DIP2 OFF and leave DIP1 OFF for at least 100 ms after boot.
3. Switch DIP1 ON. The OLED shows a three-second countdown, then the mouse drives
   forward **571 mm** and brakes. This uses the same three-cell distance as the
   original continuous motion: `3 * CELL_SIZE_MM - CELL_COMPLETION_TOLERANCE_MM`.
4. It stays stopped after finishing. Reposition it manually, then cycle DIP1 OFF/ON
   for another run. Booting or resetting with DIP1 already ON does not start a run.

DIP1 OFF, DIP2 ON, or serial `!` stops motion. Stopping during the countdown cancels
it. DIP2 must be OFF before starting. The run also stops on a 15-second timeout,
600 ms without forward ticks on either wheel, more than 5 mm of reverse encoder
distance, or more than 90 mm difference between wheel distances. These limits live
in `include/tuning_config.h`. Stops require a new DIP1 OFF/ON cycle.

The OLED updates while stationary and displays the result after stopping. Its
running screen stays fixed to avoid blocking the motor control loop. Live data is
available through serial; a missing OLED does not prevent operation.

## Change the hardcoded straight run and gains

Edit [include/tuning_config.h](include/tuning_config.h), then build/upload. Every run
uses one forward segment. There are no turns, route decisions or automatic repeats.

```cpp
float straightRunDistanceMM = 187.0f; // One 192 mm cell, with the original 5 mm tolerance.
// Default is 571.0f for a longer constant-speed section.
```

The following names and starting values are copied from your original `main.cpp`:

| Variable | Initial value | Purpose |
| --- | --- | --- |
| `Kp`, `Ki`, `Kd` | `0.05`, `0`, `0` | Same speed PID gains for `leftPID` and `rightPID` |
| `targetSpeedMMps` | `280` | Cruise speed target in mm/s |
| `minimumProfileSpeedMMps` | `80` | Low-speed end of the acceleration/braking profile |
| `straightEncoderKp` | `0.003` | Extra correction from left/right wheel-speed difference |
| `speedFilterAlpha` | `0.10` | Encoder speed smoothing |
| `minMovingPwmLeft`, `minMovingPwmRight` | `60`, `60` | Minimum requested moving PWM |
| `baseForwardPwm`, `targetForwardPwm` | `80`, `180` | Feed-forward at minimum/cruise speed |
| `maxSpeedPidTrimPwm` | `18` | Maximum positive or negative PID trim |
| `maxForwardPwmStep` | `5` | Maximum PWM change per control update |

`WHEEL_CIRC_MM = 103.673`, encoder resolutions `202` / `205`, acceleration distance
`30 mm`, braking distance `60 mm`, and the nominal `CONTROL_INTERVAL_MS = 1` also
match the original. Pin mapping and encoder resolution are in `include/config.h`.

The speed PID produces a direct PWM trim on top of feed-forward. Integral is the
sum of per-update errors and derivative is the difference between consecutive
errors, without time normalization, exactly as in the original `PID_Calculate`.
Keep the control interval consistent when carrying gains back to the main firmware.
Output is clamped, but the original PID has no integral anti-windup.

## Serial wiring and tuning commands

Use a **3.3 V USB-UART adapter**, 115200 baud, 8-N-1:

| Robot | Adapter |
| --- | --- |
| PA9 (UART1 TX) | RX |
| PA10 (UART1 RX) | TX |
| GND | GND |

The robot keeps its normal power supply. ST-Link is used for programming, and its
presence alone does not provide this serial connection. USB CDC is not enabled.
UART1 is selected explicitly because the generic board's default UART2 PA2/PA3
pins are assigned to the ToF shutdown lines in your pin map.

```powershell
pio device monitor --port COM7 --baud 115200
```

Replace COM7 with your adapter's port. Send commands ending in Enter/newline:

```text
show
set Kp 0.06
set Ki 0
set Kd 0
set straightRunDistanceMM 187
help
stop
```

`show` lists every supported variable. Names are case-sensitive. `set`, `show` and
`help` work only while stopped; they are ignored during countdown/motion. `stop`
always works, and `!` stops without waiting for a newline. Invalid, nonfinite or
out-of-range values are rejected. `targetSpeedMMps` must exceed
`minimumProfileSpeedMMps`; `targetForwardPwm` must be at least `baseForwardPwm`.
New gains take effect on the next run, with both PID histories reset.

Serial changes are **RAM only** and disappear on reset. Copy chosen values into
this project's `tuning_config.h` to keep them after uploading/restarting.

## Suggested tuning sequence

1. Start with a short run and confirm both encoder tick counts increase when the
   wheels move forward. Measure physical distance before tuning: wrong wheel size
   or tick resolution cannot be corrected with PID gains.
2. Keep `Ki = 0` and `Kd = 0`. You may temporarily set `straightEncoderKp = 0` to
   observe the wheel-speed loops alone; its default remains the original `0.003`.
3. Compare `left_mmps` and `right_mmps` with `desired_mmps`, not always with 280:
   the profile accelerates and brakes. Adjust feed-forward if the speed PID trim
   sits at its limit for most of the cruise section. At the original settings the
   PID can only correct feed-forward by +/-18 PWM.
4. Adjust `Kp` in small steps between identical runs. Aim for repeatable tracking
   without sustained oscillation. Change one variable at a time. Add `Kd` only
   if useful; encoder quantization can make derivative feedback noisy. Introduce
   `Ki` cautiously because its sum is not limited in the original controller.
5. Restore/tune `straightEncoderKp`, and check straightness on the floor. Leave
   filtering and control timing consistent across comparisons.
6. Copy the motor values into the separate combined project's `tuning_config.h`,
   then tune its wall controller. Nothing is copied into the original automatically.

## CSV telemetry

At startup the program emits `#` help/settings lines and a CSV header. Subsequent
rows arrive about every 50 ms while running and every 500 ms while stopped. Output
is sent in small chunks only when UART buffer space is available. Remove `#` lines
before importing into a spreadsheet. If the monitor connects after boot, the
column order is:

```text
elapsed_ms,state,reason,distance_mm,desired_mmps,left_mmps,right_mmps,pwm_l,pwm_r,feedforward_pwm,pid_trim_l,pid_trim_r,encoder_correction,wall_error,wall_correction,ticks_l,ticks_r,front_mm,left_mm,right_mm,valid_flags,wall_flags,front_age_ms,control_dt_ms,max_control_delay_ms,tof_us
```

Plot `desired_mmps`, `left_mmps`, and `right_mmps` against `elapsed_ms`. Compare
`pwm_l` / `pwm_r` and `pid_trim_l` / `pid_trim_r` when tracking saturates. `distance_mm`
is signed average encoder distance. `elapsed_ms` resets for each run; separate runs
before plotting. Stopped rows preserve the final sampled wheel speeds and distance;
the desired speed and PWM become zero.

`control_dt_ms` reports the actual interval used to calculate speed;
`max_control_delay_ms` is the largest delay beyond the nominal 1 ms in this run.
ToF fields in this project contain `8190` distances, zero flags/corrections, and
`4294967295` front age to indicate that ToF is disabled.

## Validation scope

The project has been built for the STM32F411CE. Host simulation exercises the actual
runner's start interlock, countdown, distance completion, stop latching, encoder
faults, timeout, command validation, measured control timing and serial buffering.
The initial gains are copied starting points, not gains measured on your robot.
