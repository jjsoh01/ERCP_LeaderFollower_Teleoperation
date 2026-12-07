#!/usr/bin/env python3
"""
How late does the FR5 really move after a ServoJ command, and can a setting shorten it?

    py -3.12 fr5_latency.py                      # default: 4 settings, ~30 s, J1 +-3 deg wiggles
    py -3.12 fr5_latency.py --configs 0.008:-1,0.008:20   # try other cmdT:gain pairs
    python3 fr5_latency.py                       # Ubuntu (real-time priority if allowed)

Per setting the robot turns J1 by +3 deg and back (0.2 s each way, 3 times). J1 turns about
the vertical axis, so gravity in the sensor does not change: the only thing the F/T sensor
feels is the tool (520 g) being accelerated. Two delays are measured:

  physical delay = command sent -> tool actually accelerates (seen by the F/T sensor)
                   = the delay in the hand-guiding loop (this one causes the shaking)
  state delay    = command sent -> joint value reported back by the robot (what the drag
                   script showed as "delay ~170 ms"; may include reporting lag)

Settings tried: cmdT (command period: 8 ms now, 4 ms) x gain (ServoJ 'gain' argument: the SDK
sends 0.0; the manual says -1 = the controller's built-in position gain).
Also check in the web app: Initial Settings > Basic > Motion Configuration > Motion Filtering >
Filtering Time. Anything above 0 ms delays every servo command by about that much.

Needs: fairino SDK folder, alrobot_ft.py and fr5_ft_drag.py next to this file.
Clear ~3 cm around the tool, E-stop in reach. UNTESTED on hardware.
"""
import argparse
import json
import sys
import threading
import time

import numpy as np

from alrobot_ft import FTSensor
from fr5_ft_drag import fk, setup_realtime, stable_q


class FTThread(threading.Thread):
    """Reads the sensor as fast as it answers and timestamps every sample."""

    def __init__(self, ft):
        super().__init__(daemon=True)
        self.ft, self.on, self.data = ft, True, []

    def run(self):
        while self.on:
            d = self.ft.read_ft()
            if d is not None:
                self.data.append((time.perf_counter(), *d["ft"][:3]))


def profile(amp, tm, reps, hold0=0.6, hold=0.7):
    """Offset (deg) and acceleration (deg/s^2) of the commanded joint as functions of t."""
    moves, t = [], hold0
    for _ in range(reps):
        moves.append((t, 0.0, amp)); t += tm + hold
        moves.append((t, amp, 0.0)); t += tm + hold

    def at(x):
        pos, acc = 0.0, 0.0
        for ts, a, b in moves:
            if x >= ts + tm:
                pos = b
            elif x >= ts:
                s = (x - ts) / tm
                pos = a + (b - a) * (1 - np.cos(np.pi * s)) / 2
                acc = (b - a) * (np.pi / tm) ** 2 / 2 * np.cos(np.pi * s)
        return pos, acc
    return at, t + 0.3


def run_config(robot, ftt, joint, cmdT, gain, amp, tm, reps):
    at, dur = profile(amp, tm, reps)
    q0 = np.array(stable_q(robot), float)
    cmd, rep = [], []
    i0 = len(ftt.data)
    t_start = time.perf_counter()
    k = 0
    while True:
        t_k = t_start + k * cmdT
        while True:                                   # pace: sleep, then spin the last ms
            r = t_k - time.perf_counter()
            if r <= 0:
                break
            time.sleep(r - 0.001) if r > 0.0015 else None
        x = t_k - t_start
        if x > dur:
            break
        q = q0.copy()
        q[joint] += at(x)[0]
        t_send = time.perf_counter()
        err = robot.ServoJ(list(q), [0.0, 0.0, 0.0, 0.0], cmdT=cmdT, filterT=0.0, gain=gain)
        if err:
            return {"error": int(err)}
        cmd.append((t_send - t_start, q[joint]))
        qs = list(robot.robot_state_pkg.jt_cur_pos[:6])
        if not (qs[0] == 0.0 and qs[1] == 0.0 and qs[2] == 0.0):   # SDK glitch frames
            rep.append((time.perf_counter() - t_start, qs[joint]))
        k += 1
    sens = [(t - t_start, fx, fy, fz) for t, fx, fy, fz in ftt.data[i0:]]
    return {"cmd": cmd, "rep": rep, "sens": sens, "q0": float(q0[joint]),
            "amp": amp, "tm": tm, "reps": reps}


def analyse(r):
    at, _ = profile(r["amp"], r["tm"], r["reps"])
    cmd, rep, sens = np.array(r["cmd"]), np.array(r["rep"]), np.array(r["sens"])
    shifts = np.arange(0.0, 0.501, 0.002)
    # state delay: shift of the command that best matches the reported joint
    tr, qr = rep[:, 0], rep[:, 1]
    moving = np.array([abs(at(t)[0]) > 0.05 * r["amp"] for t in tr])
    rms = [np.sqrt(np.mean((np.interp(tr - s, cmd[:, 0], cmd[:, 1]) - qr)[moving] ** 2))
           for s in shifts]
    k = int(np.argmin(rms))
    state = (shifts[k] * 1000, float(rms[k]))
    # physical delay: shift of the commanded acceleration that best explains the force
    ts, F = sens[:, 0], sens[:, 1:4]
    F = F - np.median(F[ts < 0.5], axis=0)
    act = np.array([abs(at(t)[1]) > 0 for t in ts]) | (ts > 0.6)
    w, V = np.linalg.eigh(np.cov(F[act].T))
    f1 = F @ V[:, -1]                                  # main direction of the force change
    acc_grid = np.array([at(t)[1] for t in ts])
    corr = []
    for s in shifts:
        a_s = np.interp(ts - s, ts, acc_grid, left=0.0)
        c = np.corrcoef(f1[ts > 0.3], a_s[ts > 0.3])[0, 1]
        corr.append(abs(c) if np.isfinite(c) else 0.0)
    k = int(np.argmax(corr))
    phys = (shifts[k] * 1000, float(corr[k]), float(np.sqrt(w[-1]) * 2))
    rate = len(ts) / (ts[-1] - ts[0]) if len(ts) > 2 else 0.0
    return state, phys, rate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.58.2")
    ap.add_argument("--port", default=None, help="sensor COM port (auto if one)")
    ap.add_argument("--configs", default="0.008:0,0.008:-1,0.004:0,0.004:-1",
                    help="cmdT:gain pairs, comma separated")
    ap.add_argument("--joint", type=int, default=1, help="joint to wiggle (1 = J1)")
    ap.add_argument("--amp", type=float, default=3.0, help="deg")
    ap.add_argument("--tm", type=float, default=0.2, help="seconds per move")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--out", default="latency_raw.json")
    ap.add_argument("--rt", type=int, default=80, help="Linux real-time priority, 0 = off")
    a = ap.parse_args()
    setup_realtime(a.rt)
    sys.setswitchinterval(0.0005)                    # let the sensor thread in more often
    configs = [tuple(float(x) for x in c.split(":")) for c in a.configs.split(",")]
    joint = a.joint - 1

    from fairino import Robot
    ft = FTSensor(a.port)
    robot = Robot.RPC(a.ip)
    time.sleep(0.5)
    q = stable_q(robot)
    T = fk(np.array(q))
    r_xy = float(np.hypot(*T[:2, 3]))
    print("start q:", np.round(q, 2))
    print(f"flange is {r_xy:.0f} mm from the J1 axis -> tool moves about "
          f"{r_xy * np.radians(a.amp):.0f} mm sideways per wiggle")
    if a.joint == 1 and r_xy < 250:
        print("  (close to the J1 axis: weak signal. Reach further out if results look noisy)")
    print("RobotEnable/Mode(0):", robot.RobotEnable(1), robot.Mode(0))
    time.sleep(0.5)
    ftt = FTThread(ft)
    ftt.start()
    results = {}
    try:
        err = robot.ServoMoveStart()
        if err:
            raise SystemExit(f"ServoMoveStart error {err}")
        for cmdT, gain in configs:
            name = f"cmdT {cmdT * 1000:.0f} ms, gain {gain:g}"
            print(f"\n{name}: hands off, robot wiggles J{a.joint} ...")
            res = run_config(robot, ftt, joint, cmdT, gain, a.amp, a.tm, a.reps)
            results[name] = res
            if "error" in res:
                print(f"  ServoJ refused this setting (error {res['error']}) -> skipped")
                continue
            time.sleep(0.3)
    finally:
        print("ServoMoveEnd ->", robot.ServoMoveEnd())
        ftt.on = False
        time.sleep(0.05)
        robot.CloseRPC()
        ft.close()

    json.dump(results, open(a.out, "w"))
    print(f"\nraw data saved: {a.out}\n")
    print(f"{'setting':<24} {'physical delay':>15} {'(fit)':>6} {'force':>7}   {'state delay':>11} "
          f"{'(rms)':>7}   sensor")
    for name, res in results.items():
        if "error" in res:
            print(f"{name:<24} {'refused (error ' + str(res['error']) + ')':>15}")
            continue
        (sd, srms), (pd, c, famp), rate = analyse(res)
        ok = "" if c > 0.5 else "  <- weak fit, trust less"
        print(f"{name:<24} {pd:12.0f} ms {c:6.2f} {famp:5.1f} N   {sd:8.0f} ms {srms:6.2f}°   "
              f"{rate:4.0f} Hz{ok}")
    print("\nphysical delay is what makes hand-guiding shake: shorter = can be made lighter.")


if __name__ == "__main__":
    main()
