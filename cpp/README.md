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

`-h` on any program lists its options.

## Web UI

```bash
cpp/web/fetch_model.sh        # once: FR5 3D model from Fairino's GitHub (else simple shapes)
cpp/build/fr5_web             # then open http://127.0.0.1:8000 in a browser on this PC
cpp/build/fr5_web --sim       # try it without hardware: fake robot + scripted sensor
```

- Pick a mode (hand-guiding, sensor only, axis calibration, mass identification, ...), set options, Run / Stop.
  Stop = Ctrl+C for the program (it stops the robot and ends servo mode). Esc also stops.
- The 3D view shows the robot pose live: from the state port 20004 while nothing runs, and from the
  running program while it drives the robot (the server lets go of 20004 first).
- While hand-guiding runs: live F/T, speeds, active limits, and every tuning value can be changed
  with the slider (applied while dragging) or by typing a value (applied on Enter / leaving the field);
  Save writes `ft_tune.json`. Options marked "실행 중 바로 적용" (`--no-trans`, `--no-rot`, `--rot-axes`,
  `--gain`, `--rot-gain`, `--z-gain`, `--no-antiwobble`, `--radius`) also change while it runs; the
  others take effect at the next Run. Program output and key input are in the bottom panel.
- Teleop mode = `fr5_ft_drag --follower 192.168.58.3`: the follower FR5 gets every joint command the
  leader gets (same 125 Hz loop). At start it moves to the leader pose by itself only if every joint
  is within `--follow-align` (100 deg) at `--follow-speed` (10 deg/s); otherwise the run refuses: jog
  it closer first. Both arms use the tighter of their soft limits; a follower ServoJ error, lost
  state stream or 8 deg tracking error stops both. The 3D view shows the follower see-through blue.
- Listens on 127.0.0.1 only and rejects pages from other sites; no remote access.
- Server: `apps/fr5_web.cpp` (HTTP + WebSocket, runs programs in a pseudo-terminal).
  Programs talk to it through `src/ui_link.*` only when started by it; from a terminal nothing changes.
  Page: `web/` (three.js r160, MIT, vendored in `web/vendor/three`). Live-tuning keys (`h`, `1`–`0`, `+`/`-`, `s`, `q`, ...) are the same.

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
src/robot_io.cpp     robot link, built in: XML-RPC 20003 + state stream 20004 (same as Python SDK 2.2.1)
src/robot_io_sdk.cpp same interface over the official C++ SDK (cmake -DFR_USE_SDK=ON)
src/robot_helpers.*  stable_q, ramp_to, JointMonitor
src/procedures.*     gravity model, --calib-axes, --ident
src/tuner.*          live keyboard tuning (including Hangul-mode keys)
src/realtime.*       SCHED_FIFO, CPU pin, mlockall
src/util.*           clock, Ctrl+C, options (+ --describe as JSON), JSON
src/fr_state.*       controller state stream 20004 (robot_io.cpp and the web server)
src/ui_link.*        live values / commands to the web UI (only when started by fr5_web)
apps/                the 4 programs + fr5_web (web UI server)
web/                 web UI page (index.html, app.js, viewer.js, style.css, three.js)
third_party/libfairino   official Fairino C++ SDK 2.4.2 (only used with -DFR_USE_SDK=ON)
tests/               offline checks against the Python version
```

## Checks (no hardware needed)

```bash
cpp/build/selftest                                  # frames/CRC, JSON, IK/Jacobian consistency
cpp/build/robot_probe                               # robot connected? reads joints/limits, sends no motion
.venv/bin/python cpp/tests/compare_python.py        # kinematics vs Python (match to ~1e-13)
.venv/bin/python cpp/tests/sim_compare.py           # control loop vs Python, fake robot/sensor (~30 s)
cpp/build/fr5_latency --analyse latency_raw.json    # same table as Python on the real data
```

`sim_compare.py` runs `fr5_ft_drag` and `fr5_check` in both Python and C++ on the same scripted force input and a fake robot
that follows 25 cycles late, then compares all 702 ServoJ targets. Max difference is about 3e-6 deg (only at the IK early-exit threshold), and the limit triggers (J6 soft limit) and stop reason match.

## Caveats

- **Not yet tested on the real robot.** First check sensor and directions with `--dry` and `--no-rot`, E-stop in hand.
- Robot connection: by default the programs talk to the controller **directly**, exactly like the
  Python SDK 2.2.1 (XML-RPC commands on 20003, binary state on 20004), so no vendor library is needed.
  The lab controller (checked 2026-12-07) has 20003/20004 open but **not** the CNDE port 20005 that the
  official C++ SDK 2.4.2 needs, so `-DFR_USE_SDK=ON` only works after a firmware update.
- The F/T zeroing step stops with an error after 3 s without sensor replies (the Python version waits forever).
- Linux only (termios, SCHED_FIFO). Windows support from the Python version is not ported.
