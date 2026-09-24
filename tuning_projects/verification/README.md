# Verification

Run from the repository root:

```powershell
python tuning_projects/verification/run_tests.py
python tuning_projects/verification/verify_original.py
pio run -d tuning_projects/motor_pid_tuning
pio run -d tuning_projects/motor_tof_pid_tuning
```

The host tests need a C++14-capable `g++`. Pass `--compiler PATH` if it is not on
PATH. On this Windows machine the script also detects PlatformIO's installed
`toolchain-gccmingw32`; it can be installed with:

```powershell
pio pkg install --global --tool platformio/toolchain-gccmingw32
```

The tests include each project's real `src/main.cpp` and compile its real PID code,
using simulated clock, encoders, GPIO, display, serial and ToF inputs. They check:

- Boot with DIP1 ON remains stopped; debounced OFF/ON starts a countdown.
- Switch and serial stops latch, including canceling a countdown.
- Signed distance completion brakes both motors and never repeats automatically.
- Stalled/reversed encoders, wheel-distance mismatch and timeout stop the run.
- Malformed/nonfinite/out-of-range commands do not change gains; active gains are locked.
- Delayed samples use measured elapsed time, without catch-up PID updates.
- UART output respects available buffer space and `!` survives command overflow.
- Combined-project sensor initialization failure, missing/stale front readings,
  front-wall stopping, slowdown, wall selection and correction sign.

Both host test executables pass. Both STM32 builds pass with the installed
`ststm32 19.5.0` / STM32 Arduino `2.12.0` toolchain:

| Project | RAM | Flash |
| --- | --- | --- |
| motor_pid_tuning | 3,212 bytes | 63,684 bytes |
| motor_tof_pid_tuning | 3,604 bytes | 68,848 bytes |

The combined build reports upstream Pololu VL53L0X warnings about Arduino's
deprecated `boolean` alias. There are no build errors.

The SHA-256 snapshot was taken before creating the tuning sources. The integrity
check compares the original source tree, including untracked files present then;
it excludes build outputs and editor state (`.pio`, `.git`, `.vscode`). It is an
integrity record, not a backup. Later intentional edits to the original firmware
will correctly make this check fail.

Host tests do not emulate the physical robot, I2C bus, motor inertia or sensor
geometry. The real hardware drivers compile in the STM32 builds. Neither project
has been flashed or run on the robot as part of this work.
