# FR5 + AL.Robot FTR-300 hand-guiding: C++ version

A C++17 port of the Python scripts (`alrobot_ft.py`, `fr5_ft_drag.py`, `fr5_check.py`, `fr5_latency.py`).
Options, file formats (`ft_axes.json`, `ft_gravity.json`, `ft_tune.json`, `latency_raw.json`) and output are the same as the Python versions,
so you can switch back and forth between the two.

## Build

```bash
sudo apt install build-essential cmake libeigen3-dev     # once
cd ~/Fairino/cpp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

## Run

Run from the **folder that holds the json files** (`~/Fairino`), just like the Python version:

```bash
cd ~/Fairino
cpp/build/alrobot_ft --raw                 # one sensor reply
cpp/build/fr5_ft_drag --dry                # sensor only, no robot motion
cpp/build/fr5_ft_drag --calib-axes         # sensor axis calibration
cpp/build/fr5_ft_drag --ident              # tool mass/COM identification
cpp/build/fr5_ft_drag                      # full 6-DoF hand-guiding
cpp/build/fr5_latency                      # delay measurement
cpp/build/fr5_latency --analyse latency_raw.json   # re-analyse saved data only (no robot needed)
```

`-h` on any program lists its options. Live-tuning keys (`h`, `1`–`0`, `+`/`-`, `s`, `q`, ...) are the same.

| Python | C++ |
|---|---|
| `python3 alrobot_ft.py ...` | `cpp/build/alrobot_ft ...` |
| `python3 fr5_ft_drag.py ...` | `cpp/build/fr5_ft_drag ...` |
| `python3 fr5_check.py ...` | `cpp/build/fr5_check ...` |
| `python3 fr5_latency.py ...` | `cpp/build/fr5_latency ...` |

## Layout

```
src/ft_sensor.*      FTR-300 serial protocol (termios 1 Mbps, FTDI 1 ms latency)
src/kinematics.*     FR5 DH, FK, Jacobian, DLS IK, singularity sliding (Eigen)
src/robot_io.*       the only file that touches the Fairino SDK (ServoJ, state, soft limits)
src/robot_helpers.*  stable_q, ramp_to, JointMonitor
src/procedures.*     gravity model, --calib-axes, --ident
src/tuner.*          live keyboard tuning (including Hangul-mode keys)
src/realtime.*       SCHED_FIFO, CPU pin, mlockall
src/util.*           clock, Ctrl+C, options, JSON
apps/                the 4 programs
third_party/libfairino   official Fairino C++ SDK 2.4.2 (x86-64, Apache-2.0)
tests/               offline checks against the Python version
```

## Checks (no hardware needed)

```bash
cpp/build/selftest                                  # frames/CRC, JSON, IK/Jacobian consistency
.venv/bin/python cpp/tests/compare_python.py        # kinematics vs Python (match to ~1e-13)
.venv/bin/python cpp/tests/sim_compare.py           # control loop vs Python, fake robot/sensor (~30 s)
cpp/build/fr5_latency --analyse latency_raw.json    # same table as Python on the real data
```

`sim_compare.py` runs `fr5_ft_drag` and `fr5_check` in both Python and C++ on the same scripted force input and a fake robot
that follows 25 cycles late, then compares all 702 ServoJ targets. Max difference is about 3e-6 deg (only at the IK early-exit threshold), and the limit triggers (J6 soft limit) and stop reason match.

## Caveats

- **Not yet tested on the real robot.** First check sensor and directions with `--dry` and `--no-rot`, E-stop in hand.
- The C++ SDK 2.4.2 receives robot state on the **CNDE port 20005** (the Python SDK 2.2.1 in this folder uses 20004).
  If the controller firmware is too old, the connection fails (`cannot connect ... SDK error`).
  In that case drop an older C++ SDK that matches the firmware into `third_party/libfairino` (`include/`, `lib/`);
  only `src/robot_io.cpp` might need changes.
- SDK difference: `ServoMoveStart()` in the C++ SDK sends `filtertime=0, gain=-1 x6` as defaults
  (the Python SDK 2.2.1 sends no arguments). `ServoJ` is called with the same values as Python (acc/vel 0, filterT 0, gain 0).
- Linux only (termios, SCHED_FIFO). Windows support from the Python version is not ported.
