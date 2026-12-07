# FR5 hand-guiding with a wrist F/T sensor

Hand-guiding (admittance control) for a FAIRINO FR5 cobot with an AL.Robot FTR-300
6-axis force/torque sensor at the wrist: forces move the grip point, torques rotate the
tool about it. **Untested on hardware: keep the E-stop in hand.**

| | Python | C++ (`cpp/`, see [cpp/README.md](cpp/README.md)) |
|---|---|---|
| F/T sensor reader | `alrobot_ft.py` | `cpp/build/alrobot_ft` |
| 6-DoF hand-guiding + live tuning | `fr5_ft_drag.py` | `cpp/build/fr5_ft_drag` |
| simpler earlier loop | `fr5_check.py` | `cpp/build/fr5_check` |
| ServoJ latency measurement | `fr5_latency.py` | `cpp/build/fr5_latency` |

Calibration data (written by `--calib-axes` / `--ident`): `ft_axes.json`, `ft_gravity.json`.

Setup on Ubuntu: `sudo bash setup_ubuntu.sh` (serial permission, FTDI 1 ms latency,
real-time limits, Python venv).

Third-party: `fairino/` (FAIRINO Python SDK) and `cpp/third_party/libfairino/`
(FAIRINO C++ SDK), both Apache-2.0, see the LICENSE files there.
