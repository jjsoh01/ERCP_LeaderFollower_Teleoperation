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
UNTESTED on hardware.
"""
import argparse
import json
import os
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
MASS = 8.0               # [kg]
DAMP = 150.0             # [N·s/m]   10 N beyond deadband ≈ 0.067 m/s
DEADBAND_N = 2.0
V_MAX = 0.10             # [m/s]
A_MAX = 1.0              # [m/s^2]
# rotation about the grip point
#                 tool x  tool y  tool z (= J6)
ROT_INERTIA = np.array([0.08, 0.08, 0.04])    # [kg·m^2]
ROT_DAMP = np.array([2.0, 2.0, 0.7])          # [N·m·s/rad]  z: 0.2 N·m beyond deadband ≈ 16 deg/s
TAU_DEADBAND = np.array([0.15, 0.15, 0.06])   # [N·m]  Tz noise is ~0.002
W_MAX_DEG = np.array([45.0, 45.0, 90.0])      # [deg/s]
# --z-gain G divides z damping and inertia by G: G times faster for the same twist
# safety
F_STOP = 60.0            # [N]
TAU_STOP = 6.0           # [N·m]
TRACK_STOP_DEG = 5.0     # actual vs closest recent command -> stop (3 cycles in a row)
LAG_WINDOW_S = 0.4       # how far back commands are compared (robot follows ServoJ with a delay)
RADIUS_MM = 300.0        # grip point stays within this distance of its start
ROT_LIMIT_DEG = 120.0    # total orientation change from start
JSTEP_MAX_DEG = 1.0      # max joint change per cycle
SING_DEG = 10.0          # keep |q5| and |q3| (mod 180) at least this far from 0
MISS_LIMIT = 3
GRAV_FILE = "ft_gravity.json"
AXES_FILE = "ft_axes.json"   # written by --calib-axes; overrides the 3 constants above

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


def sing_margin(q):
    q = np.radians(q)
    return min(abs(np.sin(q[4])), abs(np.sin(q[2])))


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
    zg = np.array([1.0, 1.0, max(a.z_gain, 0.1)])
    rot_damp, rot_inertia = ROT_DAMP / zg, ROT_INERTIA / zg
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
            hist = deque(maxlen=int(LAG_WINDOW_S * RATE_HZ))   # recent joint commands
            T0 = fk(q_cmd)
            R_t, R0 = T0[:3, :3].copy(), T0[:3, :3].copy()
            pG = T0[:3, 3] + R_t @ (G * 1000.0)          # grip point, base frame [mm]
            pG0 = pG.copy()
            grav.set_ref(R_t @ R_ts)
            print("start q:", np.round(q_cmd, 2))

        v, w = np.zeros(3), np.zeros(3)                  # v: base [m/s], w: tool [rad/s]
        miss, n, t_next, worst, lag = 0, 0, time.perf_counter(), 0.0, 0.0
        while True:
            t0 = time.perf_counter()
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

            if not a.no_trans:
                acc = (R_t @ deadband(f_tool, DEADBAND_N) - DAMP * v) / MASS
                an = np.linalg.norm(acc)
                if an > A_MAX:
                    acc *= A_MAX / an
                v = v + acc * dt
                vn = np.linalg.norm(v)
                if vn > V_MAX:
                    v *= V_MAX / vn
            tau_db = np.sign(tau_g) * np.maximum(np.abs(tau_g) - TAU_DEADBAND, 0.0)  # per axis
            w = w + dt * (rot_mask * tau_db - rot_damp * w) / rot_inertia
            w = np.clip(w * rot_mask, -np.radians(W_MAX_DEG), np.radians(W_MAX_DEG))

            if robot is not None:
                pG_new = pG + v * dt * 1000.0
                off = pG_new - pG0
                if np.linalg.norm(off) > RADIUS_MM:
                    pG_new = pG0 + off * (RADIUS_MM / np.linalg.norm(off))
                    v[:] = 0.0
                R_new = R_t @ exp_so3(w * dt)                   # rotate about tool axes
                if np.degrees(np.linalg.norm(rot_err(R_new, R0))) > ROT_LIMIT_DEG:
                    R_new, w = R_t, np.zeros(3)
                p_fl = pG_new - R_new @ (G * 1000.0)             # flange target keeps grip fixed
                q_new = ik_step(q_cmd, p_fl, R_new)
                m_new, m_old = sing_margin(q_new), sing_margin(q_cmd)
                too_close = m_new < np.sin(np.radians(SING_DEG)) and m_new < m_old
                if np.max(np.abs(q_new - q_cmd)) > JSTEP_MAX_DEG or too_close:
                    v[:], w[:] = 0.0, 0.0                        # refuse this step, hold
                    q_new = q_cmd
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
                    errs = [np.max(np.abs(qc - q_act)) for qc in hist]
                    k = int(np.argmin(errs))
                    lag, delay_ms = errs[k], (len(hist) - 1 - k) * dt * 1000.0
                    raw_lag = errs[-1]
                    over = over + 1 if lag > TRACK_STOP_DEG else 0
                    if over >= 3:
                        print(f"joint tracking error {lag:.1f} deg (vs latest cmd {raw_lag:.1f})"
                              " -> stop")
                        print("  cmd:", np.round(q_new, 2))
                        print("  act:", np.round(q_act, 2))
                        break
                err = servo_j(robot, q_new, dt)
                if err:
                    print(f"ServoJ error {err} -> stop")
                    break
                q_cmd = q_new
                if n % 50 == 0:
                    R_t = orthonormalize(R_t)

            busy = time.perf_counter() - t0
            worst = max(worst, busy)
            n += 1
            if n % int(RATE_HZ / 5) == 0:
                extra = ""
                if robot is not None:
                    extra = (f" | moved {np.linalg.norm(pG - pG0):5.1f} mm"
                             f" rot {np.degrees(np.linalg.norm(rot_err(R_t, R0))):5.1f} deg"
                             f" lag {lag:4.2f} deg (raw {raw_lag:4.2f}, delay {delay_ms:3.0f} ms)")
                print(f"F[N] {f_tool[0]:6.1f} {f_tool[1]:6.1f} {f_tool[2]:6.1f}"
                      f"  T_grip[N·m] {tau_g[0]:+5.2f} {tau_g[1]:+5.2f} {tau_g[2]:+5.2f} | "
                      f"v {np.linalg.norm(v)*1e3:5.1f} mm/s w {np.degrees(np.linalg.norm(w)):5.1f} deg/s"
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
        print("stopped")


if __name__ == "__main__":
    main()