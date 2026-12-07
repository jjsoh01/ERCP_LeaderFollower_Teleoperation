#!/usr/bin/env python3
"""Offline loop test: run the Python original and the C++ port of fr5_ft_drag / fr5_check
   against the same fake robot + scripted F/T sensor, compare every ServoJ target.
   Run from the Fairino folder:  .venv/bin/python cpp/tests/sim_compare.py
   (~25 s: each run is real-time at 125 Hz)."""
import math
import os
import shutil
import subprocess
import sys
import tempfile
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
BUILD = os.path.join(HERE, "..", "build")

Q0 = [10.5, -75.2, 100.3, -110.0, -80.0, 30.0]
LIM = [-175, 175, -265, 85, -160, 160, -265, 85, -175, 175, -175, 40]   # j1min, j1max, ...
LAG = 25
OFFSET = (1.0, 2.0, 3.0, 0.1, 0.1, 0.1)
TOL = 1e-4                                       # [deg]


def script(i):                                   # same as tests/sim_io.cpp
    w = [0.0] * 6
    t = i / 125.0
    if i >= 700:
        return None
    if 30 <= i < 200:
        w[0], w[1] = 8.0, 3.0
    elif 200 <= i < 350:
        w[5] = 0.3
    elif 350 <= i < 500:
        w[0], w[4] = 6.0 * math.sin(2 * math.pi * 1.5 * t), 0.25
    elif 500 <= i < 650:
        w[2], w[3] = 25.0, -0.2
    return w


def run_python(module, workdir, out):
    """Child process body: patch the sensor and the SDK, run main()."""
    os.chdir(workdir)
    sys.path.insert(0, ROOT)
    cmds = []

    class FakeFT:
        def __init__(self, *a, **k):
            self.n, self.bias, self.err = 0, OFFSET, 0

        def read_ft(self):
            w = script(self.n)
            self.n += 1
            if w is None:
                self.err += 1
                return None
            return {"fail": False, "index": 0, "temp": 25, "ft": tuple(w)}

        def set_bias(self, n=200):
            self.n = 0
            return self.bias

        def close(self):
            pass

    class State:
        @property
        def jt_cur_pos(self):
            return list(cmds[-LAG]) if len(cmds) >= LAG else list(Q0)

    class FakeRobot:
        def __init__(self, ip):
            self.robot_state_pkg = State()

        def RobotEnable(self, s): return 0
        def Mode(self, m): return 0
        def ServoMoveStart(self): return 0
        def ServoMoveEnd(self): return 0
        def GetJointSoftLimitDeg(self, flag=1): return 0, list(LIM)

        def ServoJ(self, q, axis, cmdT=0.008, **k):
            cmds.append([float(x) for x in q])
            return 0

        def CloseRPC(self):
            np.savetxt(out, np.array(cmds), fmt="%.12f")

    fake = types.ModuleType("fairino")
    fake.Robot = types.SimpleNamespace(RPC=FakeRobot)
    sys.modules["fairino"] = fake
    mod = __import__(module)
    mod.FTSensor = FakeFT
    sys.argv = [module] + (["--rt", "0"] if module == "fr5_ft_drag" else [])
    mod.main()


def main():
    if len(sys.argv) == 4 and sys.argv[1] == "--child":
        return run_python(sys.argv[2], os.getcwd(), sys.argv[3])
    ok = True
    for module in ("fr5_ft_drag", "fr5_check"):
        wd = tempfile.mkdtemp(prefix="simcmp")
        for f in ("ft_axes.json", "ft_gravity.json"):          # the real calibration files
            shutil.copy(os.path.join(ROOT, f), wd)
        py_out, cpp_out = os.path.join(wd, "py.txt"), os.path.join(wd, "cpp.txt")
        kw = dict(cwd=wd, stdin=subprocess.DEVNULL, capture_output=True, text=True)
        rp = subprocess.run([sys.executable, os.path.abspath(__file__), "--child", module, py_out], **kw)
        args = ["--rt", "0"] if module == "fr5_ft_drag" else []
        rc = subprocess.run([os.path.join(BUILD, module + "_sim")] + args,
                            env=dict(os.environ, SIM_OUT=cpp_out), **kw)
        a, b = np.loadtxt(py_out, ndmin=2), np.loadtxt(cpp_out, ndmin=2)
        last = lambda s: [l for l in s.splitlines() if "LIMIT" in l or "stop" in l][-3:]
        print(f"== {module}: python {len(a)} commands, C++ {len(b)} commands")
        print("   python end:", last(rp.stdout))
        print("   C++    end:", last(rc.stdout))
        if a.shape != b.shape:
            print("   LENGTH MISMATCH")
            ok = False
            continue
        d = np.abs(a - b).max()
        moved = np.abs(a - a[0]).max()
        # tiny isolated differences come from the IK early exit (|e| < 1e-7) falling on
        # different sides in numpy and Eigen; they vanish again on the next cycle
        print(f"   joints moved up to {moved:.2f} deg; max |python - C++| = {d:.2e} deg"
              f" -> {'MATCH' if d < TOL else 'MISMATCH'}")
        def lims(out):
            return sorted({x for l in out.splitlines() if 'LIMIT:' in l
                           for x in l.split('LIMIT: ')[1].split(' | ')[0].split(', ')})
        limits_py, limits_c = lims(rp.stdout), lims(rc.stdout)
        if limits_py or limits_c:
            print("   limits seen  python:", limits_py)
            print("                C++   :", limits_c)
        ok = ok and d < TOL and limits_py == limits_c
    print("ALL MATCH" if ok else "DIFFERENCES FOUND")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
