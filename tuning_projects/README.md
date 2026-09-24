# Micromouse straight-line tuning projects

These two independent PlatformIO projects sit beside `firmware/`. They do not modify,
include, or build files from the original firmware. Each folder can be opened or
copied on its own. Both target the same STM32F411CE, Arduino framework and ST-Link.

| Project | Control during the straight run |
| --- | --- |
| [motor_pid_tuning](motor_pid_tuning/README.md) | Left/right speed PID, feed-forward and encoder straightness correction; no ToF dependency |
| [motor_tof_pid_tuning](motor_tof_pid_tuning/README.md) | The same motor controller plus the existing side-wall PD and front-wall slowdown/stop |

Both use the original pin map, encoder resolution, wheel circumference, gain names,
starting values, speed profile, PWM limits, filtering and PID equations. No flood-fill,
maze mapping, turns, return route or fast-run code is included.

## Run either project

1. Open that project's folder in VS Code / PlatformIO and upload with ST-Link.
2. Keep DIP2 OFF. Leave DIP1 OFF for at least 100 ms after boot, then switch DIP1 ON.
3. After a three-second countdown the robot drives straight for **571 mm**
   (three 192 mm cells minus the existing 5 mm finish tolerance), then brakes.
4. DIP1 OFF, DIP2 ON, or serial `!` stops the run. Reposition the robot manually and
   cycle DIP1 OFF/ON for another run. Booting with DIP1 ON does not start movement.

The motor-only project needs a clear path: it does not read obstacles. The combined
project requires initialized ToF sensors and a recent front reading before starting.
Both stop on missing/reversed encoder feedback, excessive wheel-distance mismatch,
or a 15-second run timeout. A stop never automatically restarts a run.

## Where to tune

Edit `include/tuning_config.h` **inside the selected project**. `straightRunDistanceMM`
controls the hardcoded run length; use `187.0f` for one cell with the same tolerance.
Tune the motor-only project first, then copy its motor settings to the combined
project and tune `wall_Kp` / `wall_Kd`. Those wall settings form a PD controller;
the original code has no wall integral gain.

Serial commands also change gains between runs without reflashing. These changes
last only until reset; save the chosen values in the project's header afterward.
Full commands, telemetry fields, tuning steps and upload instructions are in each
project's README.

Serial uses **UART1: PA9 TX, PA10 RX, 115200 baud**, with a 3.3 V USB-UART adapter
and common ground. ST-Link is the programmer. The generic board's default UART2
pins PA2/PA3 are already ToF shutdown pins, so both new configurations explicitly
select UART1. No USB CDC serial configuration is assumed.

## Validation

Both projects are buildable independently. The verification folder contains host
tests that execute the real tuning runner with simulated GPIO, encoders, serial and
sensor input, plus a SHA-256 snapshot of the pre-existing firmware source files.
Hardware response and final gains must be checked on the robot; compiling and host
simulation do not measure its motor dynamics or ToF geometry.

Uploading either project replaces the program on the MCU. The original firmware
source remains intact and can be uploaded again when tuning is complete. No gains
are written back to it automatically.
