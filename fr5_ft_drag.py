#!/usr/bin/env python3
"""
FR5 hand-guiding with a wrist F/T sensor (AL.Robot FTR-300), v3: full 6-DoF.
Forces move the grip point, torques rotate the tool about the grip point.

  FTR-300 -> bias -> gravity-change correction -> wrench moved to the grip point
  -> deadband -> admittance (translation + rotation) -> target pose -> own IK -> ServoJ

Rotation centre = grip point (GRIP_MM). Pushing at the grip then gives pure translation and
twisting it gives pure rotation, so the two do not leak into each other.

Kinematics: FR5 standard DH (manual), checked against this robot (pos < 0.5 mm, ori 0.003 deg).
Tool frame = flange (tool 0): origin at flange centre, z out of the flange (= J6 axis).

Steps (E-stop in hand):
    py -3.12 fr5_ft_drag.py --calib-axes          # robot shows tool +X/+Y, you push the same way
    py -3.12 fr5_ft_drag.py --no-rot              # translation only: check the directions
    py -3.12 fr5_ft_drag.py --dry                 # no motion: check F/T signs and grip offset
    py -3.12 fr5_ft_drag.py --ident               # J5 +-20, J6 +-60 deg: learn tool-side mass/COM
    py -3.12 fr5_ft_drag.py --rot-axes z          # rotation about tool z only (= J6)
    py -3.12 fr5_ft_drag.py --no-trans            # rotation only (all three axes)
    py -3.12 fr5_ft_drag.py                       # full 6-DoF

Ubuntu: same commands with `python3` (or .venv/bin/python) instead of `py -3.12`.
One-time setup: sudo bash setup_ubuntu.sh. On Linux the loop runs with real-time priority
(SCHED_FIFO 80, --rt 0 = off) when allowed; best on the PREEMPT_RT kernel (Ubuntu Pro).

Live tuning while it runs (keyboard, English input mode): h = help. Saved values go to
ft_tune.json and are loaded automatically next time.
UNTESTED on hardware.
"""
import argparse
import json
import os
import sys
import time
from collections import deque

import numpy as np

from alrobot_ft import FTSensor

# ---- geometry: MEASURE THESE (tool frame = flange frame, mm) ------------
SENSOR_ORIGIN_MM = (0.0, 0.0, 40.0)   # F/T measuring origin (check FTR drawing + adapter thickness)
GRIP_MM = (0.0, 0.0, 120.0)           # centre of where your hand holds the handle
SENSOR_RZ_DEG = 0.0                   # sensor x rotated about tool z by this angle (from CAD)
AXIS_SIGN = (1, 1, 1)                 # force axis flips found with --dry
TORQUE_SIGN = (1, 1, 1)               # torque axis flips found with --dry

# ---- tuning (start conservative) ----------------------------------------
RATE_HZ = 125.0          # loop rate; ServoJ cmdT = 1/RATE_HZ
# translation of the grip point
MASS = 5.3               # [kg]      (1.5x lighter than the first 8)
DAMP = 85.0              # [N·s/m]   (was 100; first version 150)
DEADBAND_N = 1.5          # (was 2.0)
# progressive: beyond KNEE (N, after the deadband) every extra newton counts BOOST times,
# so slow, careful moves feel as before and a firm push moves faster.
# Kept mild on purpose: the robot follows ~0.17 s late, and the steeper this slope, the more
# the hand + robot loop shakes (x3 shook at medium speed; x1.8 stays calm in simulation).
J1_DIR_GAIN = 1.5        # sideways around the base (the way J1 turns): this much lighter
TRANS_KNEE_N = 4.0       # = about 5.5 N of push (≈ 40 mm/s)
TRANS_BOOST = 1.8
TRANS_LP_S = 0.5         # translation anti-wobble damps only v minus its 0.5 s average
TRANS_WOB_MIN = 0.01     # [m/s] ripple smaller than this is ignored
TRANS_WOB_MAX = 20.0     # max damping multiplier on the ripple
TRANS_WOB_STEP = 3.0     # multiplier per detected ripple half-cycle
V_MAX = 0.25             # [m/s]     (was 0.12)
A_MAX = 3.0              # [m/s^2]   (was 1.5)
# rotation about the grip point
#                 tool x  tool y  tool z (= J6)
ROT_INERTIA = np.array([0.08, 0.08, 0.009])   # [kg·m^2]
ROT_DAMP = np.array([2.0, 2.0, 0.157])        # [N·m·s/rad]  z = old "--z-gain 0.3": 0.2 N·m ≈ 50 deg/s
TAU_DEADBAND = np.array([0.15, 0.15, 0.06])   # [N·m]  Tz noise is ~0.002
W_MAX_DEG = np.array([45.0, 45.0, 90.0])      # [deg/s]
# anti-wobble: the robot follows ServoJ ~0.17 s late. With a firm grip and light damping the
# hand + robot loop oscillates (~1-2 Hz). When an axis' commanded angular velocity reverses
# twice within OSC_HALF_MAX_S, its damping is multiplied by OSC_STEP (up to OSC_BOOST_MAX)
# and then relaxes back with time constant OSC_RELAX_S. Smooth turning is not affected.
OSC_W_MIN_DEG = 3.0      # [deg/s] smaller velocities are ignored
OSC_HALF_MAX_S = 0.6     # reversals closer than this count as wobble
OSC_STEP = 3.0
OSC_BOOST_MAX = 10.0     # z: 0.157 x 10 ≈ 1.6 N·m·s/rad at most
OSC_RELAX_S = 2.5
# command-line multipliers on top of these (G = G times faster for the same push/twist):
#   --gain G      translation (divides MASS and DAMP)
#   --rot-gain G  rotation, all three axes (divides ROT_INERTIA and ROT_DAMP)
#   --z-gain G    tool z (J6) only, on top of --rot-gain
# safety
F_STOP = 60.0            # [N]
TAU_STOP = 6.0           # [N·m]
QD_MAX_DEG = 120.0       # [deg/s] joint speed cap: faster steps are scaled down, not refused
TRACK_SLOW_DEG = 2.0     # robot off the commanded path by more than this -> slow down
DELAY_SLOW_S = 0.28      # robot following later than this (normal ~0.17-0.2 s) -> slow down
TRACK_STOP_DEG = 8.0     # actual vs closest recent command -> stop (3 cycles in a row)
LAG_WINDOW_S = 1.0       # how far back commands are compared (robot follows ServoJ with a delay)
RADIUS_MM = 0.0          # default for --radius: grip point stays within this distance of its start, 0 = off (was 500)
TILT_LIMIT_DEG = 0.0     # tool z axis may tilt this far from its start direction, 0 = off (was 120)
JOINT_MARGIN_DEG = 5.0   # every joint stops this far inside the controller soft limits
JUMP_DEG = 5.0           # one IK step moving a joint more than this = IK jump -> refused
SING_DEG = 10.0          # keep |q5| and |q3| (mod 180) at least this far from 0
MISS_LIMIT = 3
GRAV_FILE = "ft_gravity.json"
AXES_FILE = "ft_axes.json"   # written by --calib-axes; overrides the 3 constants above
TUNE_FILE = "ft_tune.json"   # written by the live tuner ('s'); overrides the tuning above

G_BASE = np.array([0.0, 0.0, -9.81])

# ---- FR5 kinematics (standard DH, mm / rad) ------------------------------
DH = [(0.0, np.pi / 2, 152.0), (-425.0, 0.0, 0.0), (-395.0, 0.0, 0.0),
      (0.0, np.pi / 2, 102.0), (0.0, -np.pi / 2, 102.0), (0.0, 0.0, 100.0)]


def _dh(a, al, d, th):
    ca, sa, ct, st = np.cos(al), np.sin(al), np.cos(th), np.sin(th)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk_frames(q_deg):
    T = np.eye(4)
    frames = [T]
    for (a, al, d), th in zip(DH, np.radians(q_deg)):
        T = T @ _dh(a, al, d, th)
        frames.append(T)
    return frames


def fk(q_deg):
    return fk_frames(q_deg)[-1]


def jacobian(q_deg):
    """Geometric Jacobian, linear rows in m/rad, angular rows in rad/rad."""
    fr = fk_frames(q_deg)
    pe = fr[-1][:3, 3] / 1000.0
    J = np.zeros((6, 6))
    for i in range(6):
        z, o = fr[i][:3, 2], fr[i][:3, 3] / 1000.0
        J[:3, i] = np.cross(z, pe - o)
        J[3:, i] = z
    return J


def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def exp_so3(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    K = skew(w / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def rot_err(R_target, R):
    """Rotation vector of R_target @ R.T (base frame), rad."""
    Re = R_target @ R.T
    c = np.clip((np.trace(Re) - 1) / 2, -1.0, 1.0)
    ang = np.arccos(c)
    if ang < 1e-9:
        return np.zeros(3)
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    return v * (ang / (2 * np.sin(ang)))


def orthonormalize(R):
    U, _, Vt = np.linalg.svd(R)
    return U @ Vt


def ik_step(q_deg, p_t_mm, R_t, iters=3, lam=0.01):
    """Damped least squares from q_deg toward (p_t, R_t). Small steps only."""
    q = np.array(q_deg, dtype=float)
    for _ in range(iters):
        T = fk(q)
        e = np.concatenate([(p_t_mm - T[:3, 3]) / 1000.0, rot_err(R_t, T[:3, :3])])
        if np.linalg.norm(e) < 1e-7:
            break
        J = jacobian(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        q = q + np.degrees(dq)
    return q


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def deadband(x, th):
    n = np.linalg.norm(x)
    return np.zeros_like(x) if n <= th else x * (n - th) / n


def j1_frame(p_mm, prev=None):
    """Rows: J1 direction (sideways around the base), radial (horizontal, away from the base),
       vertical. Falls back to the previous frame close to the J1 axis."""
    rn = np.hypot(p_mm[0], p_mm[1])
    if rn < 50.0:
        return np.eye(3) if prev is None else prev
    r = np.array([p_mm[0] / rn, p_mm[1] / rn, 0.0])
    return np.array([[-r[1], r[0], 0.0], r, [0.0, 0.0, 1.0]])


def sing_margin(q):
    q = np.radians(q)
    return min(abs(np.sin(q[4])), abs(np.sin(q[2])))


def sing_slide(q_deg, dq_deg):
    """Near a singularity: drop only the part of a joint step that moves closer to it, keep
       the rest of the Cartesian motion (slide along the boundary instead of locking)."""
    qr = np.radians(q_deg)
    i = 4 if abs(np.sin(qr[4])) < abs(np.sin(qr[2])) else 2
    g = np.zeros(6)
    g[i] = np.sign(np.sin(qr[i])) * np.cos(qr[i])          # d|sin q_i| / dq_i
    J = jacobian(q_deg)
    Jp = J.T @ np.linalg.inv(J @ J.T + 0.01 ** 2 * np.eye(6))
    xi = J @ np.radians(dq_deg)                            # Cartesian step of the flange
    h = Jp.T @ g                                           # margin change ≈ h · xi
    hx = h @ xi
    if hx >= 0.0:
        return dq_deg
    return np.degrees(Jp @ (xi - hx / (h @ h) * h))


def sing_name(q):
    q = np.radians(q)
    return "J5 near 0/180 (wrist)" if abs(np.sin(q[4])) < abs(np.sin(q[2])) else \
        "J3 near 0 (arm stretched)"


# ---- real-time (Linux) --------------------------------------------------------
def setup_realtime(prio=80, cpu=None):
    """Linux: SCHED_FIFO priority for this process (threads started later, like the SDK's
       state thread, inherit it), optional CPU pin, memory lock. Call before connecting."""
    sys.setswitchinterval(0.001)               # threads swap the GIL every 1 ms (default 5)
    if not sys.platform.startswith("linux") or prio <= 0:
        return
    try:
        rt_kernel = open("/sys/kernel/realtime").read().strip() == "1"
    except OSError:
        rt_kernel = "PREEMPT_RT" in os.uname().version
    if cpu is not None:
        try:
            os.sched_setaffinity(0, {cpu})
        except OSError as e:
            print(f"CPU pin to {cpu} failed: {e}")
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(prio))
        rt = f"SCHED_FIFO {prio}"
    except PermissionError:
        rt = None
    if rt:
        import resource
        if resource.getrlimit(resource.RLIMIT_MEMLOCK)[0] == resource.RLIM_INFINITY:
            try:
                import ctypes
                import ctypes.util
                libc = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)
                if libc.mlockall(3) == 0:              # MCL_CURRENT | MCL_FUTURE: no page faults
                    rt += ", memory locked"
            except Exception:
                pass
    print(f"real-time: {rt or 'NOT allowed -> normal priority'}"
          + (f", CPU {cpu}" if cpu is not None else "")
          + f" | kernel {os.uname().release}" + (" (PREEMPT_RT)" if rt_kernel else " (not RT)"))
    if not rt:
        print("  fix: sudo bash setup_ubuntu.sh, then log out and in (check: ulimit -r -> 95)")


# ---- live tuning ------------------------------------------------------------
# key, name, unit, meaning, step (('mul', f): x f / / f   ('add', d): +- d)
TUNE_ITEMS = [
    ("1", "trans_damp", "N·s/m", "move: lower = lighter (speed per push)", ("mul", 1.2)),
    ("2", "trans_deadband", "N", "move: push needed before it starts", ("mul", 1.2)),
    ("3", "trans_mass", "kg", "move: lower = snappier, higher = smoother/coasts", ("mul", 1.2)),
    ("4", "j6_damp", "N·m·s/rad", "J6 twist: lower = lighter", ("mul", 1.2)),
    ("5", "j6_deadband", "N·m", "J6 twist needed before it starts", ("mul", 1.2)),
    ("6", "j6_inertia", "kg·m²", "J6: lower = snappier, higher = smoother/coasts", ("mul", 1.2)),
    ("7", "tilt_damp", "N·m·s/rad", "tilt (tool x/y rotation): lower = lighter", ("mul", 1.2)),
    ("8", "tilt_deadband", "N·m", "tilt torque needed before it starts", ("mul", 1.2)),
    ("9", "tilt_inertia", "kg·m²", "tilt: lower = snappier", ("mul", 1.2)),
    ("0", "v_max", "mm/s", "move speed cap", ("mul", 1.2)),
    ("", "trans_j1_gain", "x", "move: sideways around the base (J1 direction) lighter by this",
     ("mul", 1.2)),
    ("", "trans_knee", "N", "move: above this push (after deadband) it speeds up faster",
     ("mul", 1.2)),
    ("", "trans_boost", "x", "move: how much faster above the knee (1 = linear)", ("mul", 1.2)),
    ("", "w_max_j6", "deg/s", "J6 speed cap", ("mul", 1.2)),
    ("", "w_max_tilt", "deg/s", "tilt speed cap", ("mul", 1.2)),
    ("", "a_max", "m/s²", "move acceleration cap", ("mul", 1.2)),
    ("", "joint_speed_max", "deg/s", "every joint's speed cap (FR5 max 180)", ("mul", 1.2)),
    ("", "radius", "mm", "workspace sphere around the start, 0 = off", ("add", 50.0)),
]
TUNE_LIMITS = {"joint_speed_max": (5.0, 170.0), "w_max_j6": (5.0, 170.0),
               "w_max_tilt": (5.0, 120.0), "v_max": (5.0, 400.0), "a_max": (0.1, 6.0),
               "trans_boost": (1.0, 10.0), "trans_j1_gain": (0.3, 5.0),
               "radius": (0.0, 1500.0)}
# Korean keyboard (Hangul mode) gives jamo for letter keys: map them back
HANGUL_KEYS = {"ㅂ": "q", "ㄴ": "s", "ㅔ": "p", "ㄱ": "r", "ㅈ": "w", "ㅠ": "b", "ㅍ": "v",
               "ㅗ": "h"}
TUNE_HELP = """
---- live tuning (English input mode) ------------------------------------
 1..9, 0     select:  1 move damp   2 move deadband   3 move mass
                      4 J6 damp     5 J6 deadband     6 J6 inertia
                      7 tilt damp   8 tilt deadband   9 tilt inertia   0 move speed cap
 , .  (or <- ->)  previous / next item (also: J6/tilt/accel/joint speed caps, radius)
 +  -  (or up/down arrows)  change the selected value (x1.2 or /1.2; radius +-50 mm)
 p  print all values     s  save to ft_tune.json (loaded next time)     r  revert to start
 w  anti-wobble on/off   b  re-zero sensor (hands off!)   v  status lines on/off
 h  this help            q / Esc  stop
---------------------------------------------------------------------------"""


class KeyReader:
    """Single key presses without Enter: Windows console (msvcrt) or a Linux terminal
       (cbreak mode, restored on exit). Not a terminal (pipe): typed lines from stdin."""

    ARROWS = {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}

    def __init__(self):
        self.buf, self.msvcrt, self.fd, self.old = deque(), None, None, None
        try:
            import msvcrt
            self.msvcrt = msvcrt
            return
        except ImportError:
            pass
        if sys.stdin.isatty():
            import atexit
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)          # keys arrive at once, no echo, Ctrl+C still works
            atexit.register(self.restore)
        else:
            import threading

            def reader():
                for line in sys.stdin:
                    self.buf.extend(line.strip())
            threading.Thread(target=reader, daemon=True).start()

    def restore(self):
        if self.old is not None:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None

    def keys(self):
        out = []
        if self.msvcrt is not None:
            while self.msvcrt.kbhit():
                c = self.msvcrt.getwch()
                if c in ("\x00", "\xe0"):
                    c = {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}.get(
                        self.msvcrt.getwch(), "")
                out.append(c)
        elif self.fd is not None:
            import select
            data = ""
            while select.select([self.fd], [], [], 0)[0]:
                chunk = os.read(self.fd, 64)
                if not chunk:
                    break
                data += chunk.decode("utf-8", "ignore")
            i = 0
            while i < len(data):                 # arrow keys: ESC [ A..D  (or ESC O A..D)
                if data[i] == "\x1b" and i + 2 < len(data) and data[i + 1] in "[O":
                    out.append(self.ARROWS.get(data[i + 2], ""))
                    i += 3
                    continue
                out.append(data[i])
                i += 1
        else:
            while self.buf:
                out.append(self.buf.popleft())
        return [HANGUL_KEYS.get(c, c.lower() if len(c) == 1 else c) for c in out if c]


class Tuner:
    def __init__(self, P):
        self.P, self.start, self.sel = P, dict(P), 0
        self.kb, self.status = KeyReader(), True
        self.names = [it[1] for it in TUNE_ITEMS]

    def line(self, name):
        it = TUNE_ITEMS[self.names.index(name)]
        key = f"[{it[0]}]" if it[0] else "[,.]"
        return f"{key} {name} = {self.P[name]:.4g} {it[2]}   ({it[3]})"

    def print_all(self):
        print("---- current values " + "-" * 40)
        for name in self.names:
            mark = ">" if name == self.names[self.sel] else " "
            print(f" {mark} {self.line(name)}")

    def save(self):
        json.dump({k: round(float(v), 6) for k, v in self.P.items()}, open(TUNE_FILE, "w"),
                  indent=1)
        print(f"==== saved {TUNE_FILE} (loaded automatically next start)")

    def poll(self):
        """Handle pressed keys. Returns a set of actions for the loop: quit, bias, wobble."""
        acts = set()
        for c in self.kb.keys():
            name = self.names[self.sel]
            if c in ("q", "\x1b", "\x03"):
                acts.add("quit")
            elif c == "h":
                print(TUNE_HELP)
            elif c == "p":
                self.print_all()
            elif c == "s":
                self.save()
            elif c == "r":
                self.P.update(self.start)
                print("==== reverted to the start values")
            elif c == "w":
                acts.add("wobble")
            elif c == "b":
                acts.add("bias")
            elif c == "v":
                self.status = not self.status
                print(f"==== status lines {'on' if self.status else 'off'}")
            elif c in ("1", "2", "3", "4", "5", "6", "7", "8", "9", "0"):
                self.sel = [it[0] for it in TUNE_ITEMS].index(c)
                print("==== " + self.line(self.names[self.sel]))
            elif c in (",", ".", "<", ">", "LEFT", "RIGHT"):
                step = 1 if c in (".", ">", "RIGHT") else -1
                self.sel = (self.sel + step) % len(TUNE_ITEMS)
                print("==== " + self.line(self.names[self.sel]))
            elif c in ("+", "=", "-", "_", "UP", "DOWN"):
                up = c in ("+", "=", "UP")
                mode, k = TUNE_ITEMS[self.sel][4]
                x = self.P[name]
                if mode == "mul":
                    x = x * k if up else x / k
                else:
                    x = max(x + (k if up else -k), 0.0)
                lo, hi = TUNE_LIMITS.get(name, (1e-4, 1e4))
                self.P[name] = float(np.clip(x, lo, hi)) if not (name == "radius" and x == 0) else 0.0
                print("==== " + self.line(name))
        return acts


# ---- anti-wobble -----------------------------------------------------------
class AntiWobble:
    """Per-axis damping multiplier that rises when the velocity keeps reversing."""

    def __init__(self, n=3, w_min=None, b_max=None, step=None):
        self.w_min = np.radians(OSC_W_MIN_DEG) if w_min is None else w_min
        self.b_max = OSC_BOOST_MAX if b_max is None else b_max
        self.step = OSC_STEP if step is None else step
        self.sign, self.peak = np.zeros(n), np.zeros(n)
        self.t_last, self.boost, self.t = np.full(n, -9.0), np.ones(n), 0.0

    def update(self, w, dt):
        self.t += dt
        self.boost = 1.0 + (self.boost - 1.0) * np.exp(-dt / OSC_RELAX_S)
        aw, w_min = np.abs(w), self.w_min
        self.peak = np.maximum(self.peak, aw)
        s = np.where(aw > w_min, np.sign(w), 0.0)
        flip = (s != 0) & (s != self.sign)
        wobble = (flip & (self.sign != 0) & (self.t - self.t_last < OSC_HALF_MAX_S)
                  & (self.peak > 2 * w_min))
        self.boost = np.where(wobble, np.minimum(self.boost * self.step, self.b_max), self.boost)
        self.sign = np.where(flip, s, self.sign)
        self.t_last = np.where(flip, self.t, self.t_last)
        self.peak = np.where(flip, aw, self.peak)
        return self.boost


# ---- gravity change correction ------------------------------------------
class Gravity:
    """Correct F/T for the change of the tool-side weight since the start-up bias.
       m: tool-side mass seen by the sensor [kg], c: its COM in sensor frame [m]."""

    def __init__(self, m=0.0, c=(0.0, 0.0, 0.0)):
        self.m, self.c, self.g0 = float(m), np.array(c, float), None

    def set_ref(self, R_bs):
        self.g0 = R_bs.T @ G_BASE

    def correct(self, ft, R_bs):
        out = np.array(ft, float)
        if self.g0 is None or self.m == 0.0:
            return out
        dF = self.m * (R_bs.T @ G_BASE - self.g0)
        out[:3] -= dF
        out[3:] -= np.cross(self.c, dF)
        return out

    @staticmethod
    def load(path):
        if not os.path.exists(path):
            return Gravity()
        d = json.load(open(path))
        return Gravity(d["m"], d["c"])


# ---- robot helpers --------------------------------------------------------
def servo_j(robot, q, dt):
    return robot.ServoJ(list(map(float, q)), [0.0, 0.0, 0.0, 0.0], cmdT=dt)


def actual_q(robot):
    return np.array(robot.robot_state_pkg.jt_cur_pos[:6], dtype=float)


def _valid(q):
    # SDK 2.2.1 writes J1..J3 = 0 when a state packet fails its checksum
    return np.all(np.isfinite(q)) and not np.all(q[:3] == 0.0)


def joint_limits(robot):
    """Soft limits of all joints from the controller, minus JOINT_MARGIN_DEG.
       (ServoJ past a soft limit = controller error 29 and the run stops.)"""
    try:
        err, lim = robot.GetJointSoftLimitDeg()     # [j1min, j1max, ..., j6min, j6max]
        if err == 0 and lim:
            lim = np.array(lim, float).reshape(6, 2)
            lo, hi = lim.min(axis=1) + JOINT_MARGIN_DEG, lim.max(axis=1) - JOINT_MARGIN_DEG
            if np.all(hi - lo > 10.0):
                return lo, hi
        print("GetJointSoftLimitDeg returned", err, lim)
    except Exception as e:
        print("GetJointSoftLimitDeg failed:", e)
    print("joint soft limits unknown -> only J6 limited to +-170 deg")
    lo, hi = np.full(6, -np.inf), np.full(6, np.inf)
    lo[5], hi[5] = -170.0, 170.0
    return lo, hi


def stable_q(robot, tries=40):
    """Start pose: 5 consecutive valid readings that agree within 0.05 deg."""
    good = []
    for _ in range(tries):
        q = actual_q(robot)
        if _valid(q) and (not good or np.max(np.abs(q - good[-1])) < 0.05):
            good.append(q)
            if len(good) == 5:
                return np.median(good, axis=0)
        else:
            good = []
        time.sleep(0.01)
    raise SystemExit("could not get a stable joint reading from the robot")


class JointMonitor:
    """Filters glitches in the 20004 state stream before the tracking check."""

    def __init__(self, q0, jump_deg=10.0):
        self.last, self.jump, self.bad = np.array(q0, float), jump_deg, 0

    def read(self, robot):
        q = actual_q(robot)
        if not _valid(q) or np.max(np.abs(q - self.last)) > self.jump:
            self.bad += 1
            return None
        self.bad, self.last = 0, q
        return q


def ramp_to(robot, q_from, q_to, dt, speed_dps=20.0):
    """Linear joint ramp with ServoJ. Returns q_to."""
    q_from, q_to = np.array(q_from, float), np.array(q_to, float)
    steps = max(1, int(np.max(np.abs(q_to - q_from)) / speed_dps / dt))
    for k in range(steps):
        err = servo_j(robot, q_from + (q_to - q_from) * (k + 1) / steps, dt)
        if err:
            raise RuntimeError(f"ServoJ error {err}")
        time.sleep(dt)
    return q_to


def mean_ft(ft, sec=0.5):
    acc, n, t0 = np.zeros(6), 0, time.perf_counter()
    while time.perf_counter() - t0 < sec:
        d = ft.read_ft()
        if d:
            acc += d["ft"]
            n += 1
    return acc / max(n, 1)


def solve_axes(fx_s, fy_s):
    """Sensor-frame force vectors measured while pushing along tool +X and tool +Y
       -> (SENSOR_RZ_DEG, AXIS_SIGN, disagreement between the two pushes in deg)."""
    ax = np.degrees(np.arctan2(fx_s[1], fx_s[0]))
    ay = np.degrees(np.arctan2(fy_s[1], fy_s[0]))
    mirrored = (fx_s[0] * fy_s[1] - fx_s[1] * fy_s[0]) < 0      # left-handed in x-y
    th1 = -ax                                                  # Rz(th) maps fx onto +x
    th2 = (-90.0 - ay) if mirrored else (90.0 - ay)            # ... and fy onto +y (or -y)
    d = (th2 - th1 + 180.0) % 360.0 - 180.0
    th = (th1 + d / 2 + 180.0) % 360.0 - 180.0
    return th, (1, -1, 1) if mirrored else (1, 1, 1), abs(d)


def calib_axes(robot, ft, dt, dist_mm=30.0):
    """Robot shows tool +X and +Y by moving 30 mm and back; you push the HANDLE the same way.
       Forces give the sensor x/y orientation; the torques of the same pushes (handle is
       below the sensor) give the x/y torque signs. Z stays as it is (already correct)."""
    q0 = stable_q(robot)
    T0 = fk(q0)
    print("bias: hands off ...")
    ft.set_bias(300)

    def move(q, d_mm, speed=20.0):
        steps = max(1, int(np.linalg.norm(d_mm) / speed / dt))
        p_start = fk(q)[:3, 3]
        for k in range(1, steps + 1):
            q = ik_step(q, p_start + d_mm * k / steps, T0[:3, :3])
            if servo_j(robot, q, dt):
                raise RuntimeError("ServoJ error")
            time.sleep(dt)
        return q

    def hold_and_read(q, cond, sec_needed, timeout=30.0):
        """Keep the robot still; return the mean wrench once cond(F) held for sec_needed."""
        t0, t_ok, acc, n = time.perf_counter(), None, np.zeros(6), 0
        while time.perf_counter() - t0 < timeout:
            servo_j(robot, q, dt)
            d = ft.read_ft()
            if d:
                w = np.array(d["ft"], float)
                if cond(w[:3]):
                    t_ok = t_ok or time.perf_counter()
                    if time.perf_counter() - t_ok > 0.3:
                        acc, n = acc + w, n + 1
                    if time.perf_counter() - t_ok > sec_needed:
                        return acc / max(n, 1)
                else:
                    t_ok, acc, n = None, np.zeros(6), 0
            time.sleep(dt)
        raise SystemExit("timed out waiting (30 s) -> run --calib-axes again")

    meas = {}
    q = q0.copy()
    for name, col, arrow in (("X", 0, "RED"), ("Y", 1, "GREEN")):
        d = T0[:3, col] * dist_mm
        print(f"\nwatch: robot moves {dist_mm:.0f} mm along tool +{name} "
              f"({arrow} arrow in the web app) and back")
        q = move(q, d)
        time.sleep(0.4)
        q = move(q, -d)
        print("now push the HANDLE ~10 N in that SAME direction and hold ~1 s ...")
        meas[name] = hold_and_read(q, lambda f: np.linalg.norm(f[:2]) > 5.0, 1.0)
        print(f"  measured (sensor frame) F = {np.round(meas[name][:3], 2)} N, "
              f"T = {np.round(meas[name][3:], 3)} N·m  -> release")
        hold_and_read(q, lambda f: np.linalg.norm(f) < 2.0, 0.5)

    th, sign, disagree = solve_axes(meas["X"][:3], meas["Y"][:3])
    R_ts = np.diag(sign) @ rot_z(np.radians(th))
    det_ts = np.linalg.det(R_ts)
    # handle below the sensor (tool +z): push +X -> torque +Ty, push +Y -> torque -Tx
    tx = det_ts * (R_ts @ meas["X"][3:])
    ty = det_ts * (R_ts @ meas["Y"][3:])
    t_sign = list(TORQUE_SIGN)
    for i, val, want, label in ((1, tx[1], +1, "Ty on X push"), (0, ty[0], -1, "Tx on Y push")):
        if abs(val) < 0.2:
            print(f"  {label}: {val:+.2f} N·m too small to judge (push lower on the handle)"
                  f" -> torque sign {'xyz'[i]} unchanged")
        else:
            t_sign[i] = int(np.sign(val) * want)
    t_sign[2] = int(round(TORQUE_SIGN[2] * det_ts))   # keep tool-z (J6) torque as it was
    print(f"\nresult: SENSOR_RZ_DEG = {th:.1f}, AXIS_SIGN = {sign}, TORQUE_SIGN = {tuple(t_sign)}")
    print(f"X/Y pushes disagree by {disagree:.0f} deg (under ~20 is fine)")
    if disagree > 30:
        print("pushes were not clean -> run --calib-axes again, push straight and steady")
    return {"sensor_rz_deg": round(float(th), 1), "axis_sign": list(sign), "torque_sign": t_sign}


def identify(robot, ft, R_ts, dt):
    """Tilt/turn the wrist (J5 +-20, J6 +-60 deg), fit tool-side mass m and COM c (sensor frame)."""
    q0 = stable_q(robot)
    poses = [(0, 0), (0, -60), (0, 60), (20, 0), (-20, 0), (20, -60), (-20, 60), (0, 0)]
    samples, q = [], q0.copy()
    for d5, d6 in poses:
        q_goal = q0.copy()
        q_goal[4] += d5
        q_goal[5] += d6
        q = ramp_to(robot, q, q_goal, dt)
        time.sleep(0.6)
        R_bs = fk(q)[:3, :3] @ R_ts
        samples.append((R_bs.T @ G_BASE, mean_ft(ft)))
        print(f"  dJ5 {d5:+3d} dJ6 {d6:+4d}: F {np.round(samples[-1][1][:3], 2)}"
              f"  T {np.round(samples[-1][1][3:], 3)}")
    g_ref, w_ref = samples[0]
    dg = np.array([g - g_ref for g, _ in samples[1:]])
    dF = np.array([w[:3] - w_ref[:3] for _, w in samples[1:]])
    dT = np.array([w[3:] - w_ref[3:] for _, w in samples[1:]])
    m = float(np.sum(dg * dF) / np.sum(dg ** 2))
    A = np.vstack([-skew(f) for f in m * dg])
    c, *_ = np.linalg.lstsq(A, dT.reshape(-1), rcond=None)
    resF = np.linalg.norm(dF - m * dg, axis=1).max()
    resT = np.linalg.norm(dT - np.array([np.cross(c, f) for f in m * dg]), axis=1).max()
    drift = np.linalg.norm(samples[-1][1][:3] - w_ref[:3])
    print(f"tool-side mass m = {m:.3f} kg, COM c = {np.round(c * 1000, 1)} mm (sensor frame)")
    print(f"fit residual: force {resF:.2f} N, torque {resT:.3f} N·m; "
          f"return-to-start drift {drift:.2f} N (large = cable pulling or slipping)")
    return Gravity(m, c)


# ---- main -----------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.58.2")
    ap.add_argument("--port", default=None, help="COM9 / /dev/ttyUSB0; auto if omitted")
    ap.add_argument("--dry", action="store_true", help="sensor only, no robot")
    ap.add_argument("--ident", action="store_true", help="learn tool-side mass/COM, then exit")
    ap.add_argument("--calib-axes", action="store_true",
                    help="find the sensor X/Y orientation by pushing along shown directions")
    ap.add_argument("--no-trans", action="store_true", help="rotation only")
    ap.add_argument("--no-rot", action="store_true", help="translation only")
    ap.add_argument("--rot-axes", default="xyz", help="tool axes allowed to rotate, e.g. z or xy")
    ap.add_argument("--radius", type=float, default=None,
                    help=f"workspace sphere around the start grip point [mm], 0 = off "
                         f"(default {RADIUS_MM:.0f})")
    ap.add_argument("--gain", type=float, default=1.0,
                    help="translation sensitivity multiplier, e.g. 0.7 or 1.5")
    ap.add_argument("--rot-gain", type=float, default=1.0,
                    help="rotation sensitivity multiplier (x, y, z), e.g. 0.7 or 1.5")
    ap.add_argument("--no-antiwobble", action="store_true", help="fixed damping (old behaviour)")
    ap.add_argument("--rt", type=int, default=80, help="Linux real-time priority 1-95, 0 = off")
    ap.add_argument("--cpu", type=int, default=None, help="Linux: pin to this CPU core")
    ap.add_argument("--log", default=None, help="write a CSV per cycle, e.g. --log j6.csv")
    ap.add_argument("--z-gain", type=float, default=1.0,
                    help="J6 (tool z) rotation sensitivity multiplier, e.g. 1.5 or 2")
    a = ap.parse_args()

    dt = 1.0 / RATE_HZ
    rz_deg, axis_sign, torque_sign, src = SENSOR_RZ_DEG, AXIS_SIGN, TORQUE_SIGN, "file constants"
    if os.path.exists(AXES_FILE) and not a.calib_axes:
        d_ax = json.load(open(AXES_FILE))
        rz_deg, axis_sign = d_ax["sensor_rz_deg"], tuple(d_ax["axis_sign"])
        torque_sign, src = tuple(d_ax.get("torque_sign", TORQUE_SIGN)), AXES_FILE
    print(f"sensor -> tool: SENSOR_RZ_DEG = {rz_deg:.1f}, AXIS_SIGN = {axis_sign}, "
          f"TORQUE_SIGN = {torque_sign}  ({src})")
    R_ts = np.diag(axis_sign) @ rot_z(np.radians(rz_deg))   # sensor -> tool
    det_ts = np.linalg.det(R_ts)
    S = np.array(SENSOR_ORIGIN_MM) / 1000.0
    G = np.array(GRIP_MM) / 1000.0
    rot_mask = np.array([ax in a.rot_axes for ax in "xyz"], float) * (0.0 if a.no_rot else 1.0)
    # tunable values: file constants -> ft_tune.json (if saved) -> command-line multipliers
    P = dict(trans_damp=DAMP, trans_deadband=DEADBAND_N, trans_mass=MASS,
             j6_damp=ROT_DAMP[2], j6_deadband=TAU_DEADBAND[2], j6_inertia=ROT_INERTIA[2],
             tilt_damp=ROT_DAMP[0], tilt_deadband=TAU_DEADBAND[0], tilt_inertia=ROT_INERTIA[0],
             trans_knee=TRANS_KNEE_N, trans_boost=TRANS_BOOST, trans_j1_gain=J1_DIR_GAIN,
             v_max=V_MAX * 1000.0, w_max_j6=W_MAX_DEG[2], w_max_tilt=W_MAX_DEG[0],
             a_max=A_MAX, joint_speed_max=QD_MAX_DEG, radius=RADIUS_MM)
    P = {k: float(v) for k, v in P.items()}
    src = "file constants"
    if os.path.exists(TUNE_FILE):
        saved = json.load(open(TUNE_FILE))
        P.update({k: float(v) for k, v in saved.items() if k in P})
        src = TUNE_FILE
    if a.radius is not None:
        P["radius"] = a.radius
    tg, rg, zg = max(a.gain, 0.1), max(a.rot_gain, 0.1), max(a.z_gain, 0.1)
    P["trans_damp"] /= tg
    P["trans_mass"] /= tg
    P["tilt_damp"] /= rg
    P["tilt_inertia"] /= rg
    P["j6_damp"] /= rg * zg
    P["j6_inertia"] /= rg * zg
    print(f"tuning from {src}" + (f", x{tg:g} move / x{rg:g} rot / x{zg:g} J6 from options"
                                  if (tg, rg, zg) != (1.0, 1.0, 1.0) else ""))
    setup_realtime(a.rt, a.cpu)
    ft = FTSensor(a.port)

    robot = None
    if not a.dry:
        from fairino import Robot
        robot = Robot.RPC(a.ip)
        time.sleep(0.5)
        print("RobotEnable/Mode(0):", robot.RobotEnable(1), robot.Mode(0))
        time.sleep(0.5)
        err = robot.ServoMoveStart()
        if err:
            raise SystemExit(f"ServoMoveStart error {err}")

    log = None
    try:
        if a.calib_axes:
            if robot is None:
                raise SystemExit("--calib-axes needs the robot")
            json.dump(calib_axes(robot, ft, dt), open(AXES_FILE, "w"), indent=1)
            print("saved", AXES_FILE, "(used automatically from now on; run --ident again)")
            return
        if a.ident:
            if robot is None:
                raise SystemExit("--ident needs the robot")
            g = identify(robot, ft, R_ts, dt)
            json.dump({"m": g.m, "c": list(g.c)}, open(GRAV_FILE, "w"), indent=1)
            print("saved", GRAV_FILE)
            return

        grav = Gravity.load(GRAV_FILE)
        print(f"gravity model: m = {grav.m:.3f} kg, c = {np.round(grav.c * 1000, 1)} mm"
              + ("" if grav.m else "  (none: run --ident first)"))
        print(f"rotation axes: {''.join(ax for ax, k in zip('xyz', rot_mask) if k) or 'none'}"
              f", translation: {'off' if a.no_trans else 'on'}")
        print("bias: hands off ...")
        ft.set_bias(300)

        R_t = np.eye(3)
        if robot is not None:
            q_cmd = stable_q(robot)
            mon = JointMonitor(q_cmd)
            over, delay_ms, raw_lag = 0, 0.0, 0.0
            limits = set()                               # which limits acted (status line)
            spd = 1.0                                    # joint speed cap scale (robot behind -> <1)
            hist = deque(maxlen=int(LAG_WINDOW_S * RATE_HZ))   # recent joint commands
            T0 = fk(q_cmd)
            R_t, R0 = T0[:3, :3].copy(), T0[:3, :3].copy()
            pG = T0[:3, 3] + R_t @ (G * 1000.0)          # grip point, base frame [mm]
            pG0 = pG.copy()
            grav.set_ref(R_t @ R_ts)
            print("start q:", np.round(q_cmd, 2))
            q_lo, q_hi = joint_limits(robot)
            print("joint range used (soft limits - %.0f deg): " % JOINT_MARGIN_DEG
                  + "  ".join(f"J{i + 1} {a:.0f}..{b:.0f}" for i, (a, b) in enumerate(zip(q_lo, q_hi))))

            def lim_excess(q):
                return np.maximum(q_lo - q, 0.0) + np.maximum(q - q_hi, 0.0)
            for i in np.flatnonzero(lim_excess(q_cmd) > 0):
                print(f"WARNING: J{i + 1} = {q_cmd[i]:.1f} deg is at its soft limit: it can only move"
                      " back toward the middle (better: move it away first, then restart)")

        v, w = np.zeros(3), np.zeros(3)                  # v: base [m/s], w: tool [rad/s]
        tuner = Tuner(P)
        tuner.print_all()
        print(TUNE_HELP)
        wobble_on = not a.no_antiwobble
        wob, wob_v = AntiWobble(), AntiWobble(w_min=TRANS_WOB_MIN, b_max=TRANS_WOB_MAX, step=TRANS_WOB_STEP)
        boost, boost_v = np.ones(3), np.ones(3)
        v_lp = np.zeros(3)                               # slow average of v (base frame)
        M_j1 = np.eye(3)                                 # base -> (J1 dir, radial, vertical)
        log = open(a.log, "w") if a.log else None
        q_act = None
        if log:
            log.write("t,Tx,Ty,Tz,wx,wy,wz,boost_z,q6_cmd,q6_act\n")
        t_start = time.perf_counter()
        miss, n, t_next, worst, lag = 0, 0, time.perf_counter(), 0.0, 0.0
        while True:
            t0 = time.perf_counter()
            acts = tuner.poll()
            if "quit" in acts:
                break
            if "wobble" in acts:
                wobble_on = not wobble_on
                boost, boost_v = np.ones(3), np.ones(3)
                wob, wob_v = AntiWobble(), AntiWobble(w_min=TRANS_WOB_MIN, b_max=TRANS_WOB_MAX, step=TRANS_WOB_STEP)
                print(f"==== anti-wobble {'on' if wobble_on else 'off'}")
            if "bias" in acts:
                print("==== re-zero: hands off ...")
                v, w, v_lp = np.zeros(3), np.zeros(3), np.zeros(3)
                ft.set_bias(300)
                grav.set_ref(R_t @ R_ts)
                print("==== re-zero done")
                t_next = time.perf_counter()
                continue
            rot_damp = np.array([P["tilt_damp"], P["tilt_damp"], P["j6_damp"]])
            rot_inertia = np.array([P["tilt_inertia"], P["tilt_inertia"], P["j6_inertia"]])
            tau_dbv = np.array([P["tilt_deadband"], P["tilt_deadband"], P["j6_deadband"]])
            w_max = np.radians([P["w_max_tilt"], P["w_max_tilt"], P["w_max_j6"]])
            d = ft.read_ft()
            if d is None:
                miss += 1
                if miss >= MISS_LIMIT:
                    print("sensor timeout -> stop")
                    break
                wr = np.zeros(6)
            else:
                miss = 0
                if d["fail"]:
                    print("sensor status FAIL -> stop")
                    break
                wr = grav.correct(d["ft"], R_t @ R_ts)
            f_tool = R_ts @ wr[:3]
            tau_s = np.array(torque_sign) * (det_ts * (R_ts @ wr[3:]))   # about sensor origin
            tau_g = tau_s + np.cross(S - G, f_tool)                      # about grip point
            if np.linalg.norm(f_tool) > F_STOP or np.linalg.norm(tau_g) > TAU_STOP:
                print(f"|F|={np.linalg.norm(f_tool):.1f} N, |T|={np.linalg.norm(tau_g):.2f} N·m"
                      " over limit -> stop")
                break

            if not a.no_trans:                           # implicit: stable for any mass/damp
                m_, d_ = P["trans_mass"], P["trans_damp"]
                f_db = deadband(f_tool, P["trans_deadband"])
                fn = np.linalg.norm(f_db)
                if fn > P["trans_knee"]:                 # progressive: firm push -> faster
                    f_db *= (P["trans_knee"] + P["trans_boost"] * (fn - P["trans_knee"])) / fn
                # anti-wobble on the speed ripple only (v - its slow average): shaking, even
                # while moving fast in one direction, gets damped; steady speed is untouched
                v_lp += (v - v_lp) * (dt / TRANS_LP_S)
                # work in (J1 direction, radial, vertical): the J1 direction gets its own gain
                if robot is not None:
                    M_j1 = j1_frame(pG, M_j1)
                g_dir = np.array([P["trans_j1_gain"], 1.0, 1.0])
                m_l, d_l = m_ / g_dir, d_ / g_dir
                f_l, v_l, vlp_l = M_j1 @ (R_t @ f_db), M_j1 @ v, M_j1 @ v_lp
                if wobble_on:
                    boost_v = wob_v.update(v_l - vlp_l, dt)
                v_l = ((v_l + dt * (f_l + (boost_v - 1.0) * d_l * vlp_l) / m_l)
                       / (1.0 + dt * d_l * boost_v / m_l))
                v_new = M_j1.T @ v_l
                acc = (v_new - v) / dt
                an = np.linalg.norm(acc)
                if an > P["a_max"]:
                    acc *= P["a_max"] / an
                v = v + acc * dt
                vn, v_cap = np.linalg.norm(v), P["v_max"] / 1000.0
                if vn > v_cap:
                    v *= v_cap / vn
            tau_db = np.sign(tau_g) * np.maximum(np.abs(tau_g) - tau_dbv, 0.0)  # per axis
            if wobble_on:
                boost = wob.update(w, dt)
            d_eff = rot_damp * boost
            w = (w + dt * rot_mask * tau_db / rot_inertia) / (1.0 + dt * d_eff / rot_inertia)
            w = np.clip(w * rot_mask, -w_max, w_max)

            if robot is not None:
                pG_new = pG + v * dt * 1000.0
                rad = P["radius"]
                r_new = np.linalg.norm(pG_new - pG0)
                if rad > 0 and r_new > rad:                  # at the sphere: slide along it
                    r_old = np.linalg.norm(pG - pG0)
                    nr = (pG - pG0) / max(r_old, 1e-9)
                    v -= max(v @ nr, 0.0) * nr                   # drop only the outward part
                    pG_new = pG + v * dt * 1000.0
                    r_cap = max(r_old, rad)                      # never jumps, never grows
                    off = pG_new - pG0
                    if np.linalg.norm(off) > r_cap:
                        pG_new = pG0 + off * (r_cap / np.linalg.norm(off))
                    limits.add("radius")
                R_new = R_t @ exp_so3(w * dt)                   # rotate about tool axes
                if TILT_LIMIT_DEG > 0 and np.degrees(np.arccos(np.clip(R_new[:, 2] @ R0[:, 2], -1, 1))) > TILT_LIMIT_DEG:
                    R_new, w = R_t, np.zeros(3)
                    limits.add("tilt")
                p_fl = pG_new - R_new @ (G * 1000.0)             # flange target keeps grip fixed
                q_new = ik_step(q_cmd, p_fl, R_new)
                dq = q_new - q_cmd
                jump = np.any(np.abs(dq) > JUMP_DEG)
                ratio = np.max(np.abs(dq)) / (P["joint_speed_max"] * spd * dt)
                if ratio > 1.0 and not jump:                     # too fast for the robot
                    q_new = q_cmd + dq / ratio
                    T_new = fk(q_new)
                    R_new = T_new[:3, :3]
                    pG_new = T_new[:3, 3] + R_new @ (G * 1000.0)
                    v, w = v / ratio, w / ratio
                    limits.add("joint speed")
                m_new, m_old = sing_margin(q_new), sing_margin(q_cmd)
                too_close = m_new < np.sin(np.radians(SING_DEG)) and m_new < m_old
                if too_close and not jump:                       # try sliding along it
                    q_try = q_cmd + sing_slide(q_cmd, q_new - q_cmd)
                    if sing_margin(q_try) >= m_old - 1e-5 and np.max(np.abs(q_try - q_cmd)) > 1e-4:
                        q_new, too_close = q_try, False
                        T_new = fk(q_new)
                        R_new = T_new[:3, :3]
                        pG_new = T_new[:3, 3] + R_new @ (G * 1000.0)
                        limits.add("singular " + sing_name(q_cmd) + ", sliding")
                past = np.flatnonzero(lim_excess(q_new) > lim_excess(q_cmd) + 1e-9)   # toward a limit
                if jump or too_close or past.size:
                    v[:], w[:] = 0.0, 0.0                        # refuse this step, hold
                    q_new = q_cmd
                    if too_close:
                        limits.add("singular " + sing_name(q_cmd))
                    if past.size:
                        limits.add("soft limit " + ",".join(f"J{i + 1}" for i in past))
                    if jump:
                        limits.add("IK jump")
                else:
                    pG, R_t = pG_new, R_new
                hist.append(q_new.copy())
                q_act = mon.read(robot)
                if q_act is None:                        # glitched state frame: skip check
                    if mon.bad > 25:                     # 0.2 s without a valid reading
                        print("robot state stream lost -> stop")
                        break
                else:
                    # the robot follows ServoJ with some delay: compare with the closest
                    # recent command, so only a real stall/block trips the check
                    errs = np.abs(np.asarray(hist) - q_act).max(axis=1)
                    lag = float(errs.min())
                    k = int(np.flatnonzero(errs <= lag + 0.05)[-1])   # most recent match
                    delay_ms = (len(hist) - 1 - k) * dt * 1000.0
                    raw_lag = float(errs[-1])
                    if lag > TRACK_SLOW_DEG or delay_ms > DELAY_SLOW_S * 1000.0:
                        spd = max(spd * 0.9, 0.1)            # robot can't keep up: lower the cap
                        limits.add("robot behind")
                    else:
                        spd = min(spd + 0.004, 1.0)          # back to full in ~2 s
                    over = over + 1 if lag > TRACK_STOP_DEG else 0
                    if over >= 3:
                        print(f"joint tracking error {lag:.1f} deg (vs latest cmd {raw_lag:.1f})"
                              " -> stop")
                        print("  cmd:", np.round(q_new, 2))
                        print("  act:", np.round(q_act, 2))
                        break
                err = servo_j(robot, q_new, dt)
                if err:
                    print(f"ServoJ error {err} -> stop"
                          + ("  (29 = a joint target is past its soft limit)" if err == 29 else ""))
                    print("  q:", np.round(q_new, 2))
                    break
                q_cmd = q_new
                if n % 50 == 0:
                    R_t = orthonormalize(R_t)

            busy = time.perf_counter() - t0
            if log:
                q6c = q_cmd[5] if robot is not None else float("nan")
                q6a = q_act[5] if q_act is not None else float("nan")
                log.write(f"{t0 - t_start:.4f},{tau_g[0]:.4f},{tau_g[1]:.4f},{tau_g[2]:.4f},"
                          f"{np.degrees(w[0]):.2f},{np.degrees(w[1]):.2f},{np.degrees(w[2]):.2f},"
                          f"{boost[2]:.2f},{q6c:.3f},{q6a:.3f}\n")
            worst = max(worst, busy)
            n += 1
            if n % int(RATE_HZ / 5) == 0 and not tuner.status:
                limits = set()
            elif n % int(RATE_HZ / 5) == 0:
                extra = ""
                if robot is not None:
                    extra = (f" | moved {np.linalg.norm(pG - pG0):5.1f} mm"
                             f" rot {np.degrees(np.linalg.norm(rot_err(R_t, R0))):5.1f} deg"
                             f" lag {lag:4.2f} deg (raw {raw_lag:4.2f}, delay {delay_ms:3.0f} ms)")
                    if spd < 0.99:
                        extra += f" speed x{spd:.2f}"
                    if limits:
                        extra += " | LIMIT: " + ", ".join(sorted(limits))
                    limits = set()
                print(f"F[N] {f_tool[0]:6.1f} {f_tool[1]:6.1f} {f_tool[2]:6.1f}"
                      f"  T_grip[N·m] {tau_g[0]:+5.2f} {tau_g[1]:+5.2f} {tau_g[2]:+5.2f} | "
                      f"v {np.linalg.norm(v)*1e3:5.1f} mm/s w {np.degrees(np.linalg.norm(w)):5.1f} deg/s"
                      f" damp x{max(boost.max(), boost_v.max()):4.1f}"
                      f"{extra} | {busy*1e3:4.1f} ms (worst {worst*1e3:4.1f})")
                worst = 0.0

            t_next += dt
            sl = t_next - time.perf_counter()
            if sl > 0:
                time.sleep(sl)
            else:
                t_next = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        if robot is not None:
            robot.ServoMoveEnd()
            robot.CloseRPC()
        ft.close()
        if log:
            log.close()
            print("log saved:", a.log)
        print("stopped")


if __name__ == "__main__":
    main()
