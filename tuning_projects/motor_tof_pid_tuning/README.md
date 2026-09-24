# Motor + ToF PID tuning: STM32F411CE

A standalone copy of your robot's motor/encoder controller plus ToF wall following,
with a hardcoded forward run and no maze navigation. The original firmware is untouched. This folder can be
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

1. Place the mouse in a straight corridor. All three ToF sensors must initialize;
   the front sensor must produce a recent valid reading above 60 mm before moving.
   A corridor long enough to keep the front reading above 180 mm during cruise
   lets you tune side-wall following without front-wall slowdown dominating.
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
The combined project also stops at a calibrated front distance <=60 mm or when no
valid front sample has arrived for more than 200 ms. A sensor initialization failure
requires fixing the sensor connection and resetting the board.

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

## Motor tuning and transfer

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
6. Keep the motor settings that worked in the motor-only project while tuning
   the side-wall controller below. Nothing is copied into the original automatically.

## Tune the ToF wall controller

First copy your working motor settings from the motor-only project's header into
this project's [include/tuning_config.h](include/tuning_config.h). Then tune:

```cpp
float wall_Kp = 1.0f;
float wall_Kd = 0.05f;
```

These are the original names and defaults. The wall controller is **PD**, with no
`wall_Ki`. Runtime commands `set wall_Kp 0.5` and `set wall_Kd 0` also work while
stopped. Start with the derivative at zero if you want to isolate the proportional
response, compare repeated straight runs, and then adjust derivative damping. Keep
the wheel PID gains fixed during these comparisons.

The combined controller preserves the existing error definitions and steering sign:

| Side walls detected | `wall_error` in mm |
| --- | --- |
| Both | `(leftMM - rightMM) / 2` |
| Left only | `leftMM - SIDE_WALL_TARGET_DISTANCE_MM` |
| Right only | `SIDE_WALL_TARGET_DISTANCE_MM - rightMM` |
| Neither | Zero correction; reset wall derivative history |

`SIDE_WALL_TARGET_DISTANCE_MM = 55.5`, `SIDE_WALL_DETECT_THRESHOLD_MM = 120`, and
`MIN_VALID_SIDE_TOF_MM = 5` match the original. The side readings are used directly,
without new trigonometric conversion. Positive wall correction reduces left PWM
and increases right PWM. The original `MAX_WALL_CORRECTION = 20` remains in
`src/wall_pid.cpp`.

With the mouse stopped, use the OLED or CSV to confirm that approaching each sensor
changes the intended field. `left_mm` and `right_mm` follow the existing `tofData`
assignments; this project does not swap sensor wiring or signs. Tune in a corridor
with reliable side readings. If neither side is detected, the robot continues on
encoder/motor control; this is visible as `wall_flags = 0`. Invalid side readings
are excluded rather than reused for wall correction.

The original calibration offsets are retained: front = raw minus 15 mm clamped at
zero; left = raw minus 5 mm clamped at zero; right = raw. Front slowdown begins at
**180 mm** and reduces both desired speed and PWM limits toward crawl as the
reading approaches the **60 mm** stop. These distances are calibrated sensor
readings, not guaranteed bumper clearances.

The ToF bus remains PB3 SDA / PB10 SCL, with the original shutdown pins and addresses
from `include/config.h`. Sensor timing budget and continuous period remain 20 ms.
The wall PD is evaluated at the motor-control cadence using cached sensor readings,
just as in the original; its derivative is not divided by time. Keep that cadence
when transferring gains.

The ranging function preserves the original sequential blocking reads. They can
stretch the nominal 1 ms motor interval (up to three 30 ms sensor waits, plus I2C
work); watch `tof_us` and `max_control_delay_ms` when comparing gains. Switch and
front-stop checks run again immediately after the read function returns. The only
initialization changes are setting a timeout before sensor init, checking init and
timing-budget results, and refusing movement if initialization fails. This does
not make the driver nonblocking.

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
`front_mm`, `left_mm`, and `right_mm` are calibrated cached readings. A cached number
can remain after a failed read, so check `valid_flags`: front = bit 0 (1), left =
bit 1 (2), right = bit 2 (4). `wall_flags` reports walls actually used at the last
control update: left = bit 0 (1), right = bit 1 (2). `front_age_ms` is time since the
last valid front measurement (`4294967295` means none yet). `tof_us` is the duration
of the latest three-sensor read. Flags and control columns can reflect different
scheduler instants; the log is a periodic snapshot, not every 1 ms update.

Plot `wall_error` and `wall_correction` alongside wheel speeds and PWM. If the wall
correction stays at +/-20, it is saturated. Separate side-wall tuning from front
approach tests, where a changing `desired_mmps` is expected.

## Validation scope

The project has been built for the STM32F411CE. Host simulation exercises the actual
runner's start interlock, countdown, distance completion, stop latching, encoder
faults, timeout, command validation, measured control timing and serial buffering,
plus ToF initialization failure, stale/front stops, both/single/no-wall selection
and the original steering correction sign.
The initial gains are copied starting points, not gains measured on your robot.
