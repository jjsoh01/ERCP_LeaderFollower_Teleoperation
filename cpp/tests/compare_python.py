#!/usr/bin/env python3
"""Compare the C++ kinematics with the Python originals (no hardware needed).
   run from the Fairino folder:  .venv/bin/python cpp/tests/compare_python.py"""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
import fr5_ft_drag as py  # noqa: E402

QS = [[0, -90, 90, -90, -90, 0], [10.5, -75.2, 100.3, -110.0, -80.0, 30.0],
      [-45, -100, 60, -50, 95, -120], [120, -60, 120, -150, -30, 170]]

out = subprocess.run([os.path.join(HERE, "..", "build", "selftest"), "--dump"],
                     capture_output=True, text=True, check=True).stdout
cpp, k = {}, -1
for line in out.splitlines():
    if line.startswith("# q"):
        k = int(line[3:])
        continue
    name, *vals = line.split()
    cpp[(k, name)] = np.array([float(v) for v in vals])


def col(m):                       # Eigen dumps column-major
    return np.asarray(m, float).reshape(np.shape(m)[0], -1).T.reshape(-1) if np.ndim(m) == 2 \
        else np.asarray(m, float).reshape(-1)


worst = 0.0
for k, q in enumerate(QS):
    q = np.array(q, float)
    T = py.fk(q)
    p = T[:3, 3] + np.array([5.0, -3.0, 4.0])
    R = T[:3, :3] @ py.exp_so3(np.array([0.02, -0.01, 0.03]))
    dq = np.array([0.3, -0.2, 0.1, 0.4, -0.5, 0.2])
    ref = {"fk": T, "jac": py.jacobian(q), "ik": py.ik_step(q, p, R),
           "rot_err": py.rot_err(R, T[:3, :3]), "sing_slide": py.sing_slide(q, dq),
           "sing_margin": [py.sing_margin(q)], "j1_frame": py.j1_frame(T[:3, 3]),
           "orthonormalize": py.orthonormalize(R + 0.001)}
    for name, r in ref.items():
        d = np.max(np.abs(col(r) - cpp[(k, name)]))
        worst = max(worst, d)
        print(f"q{k} {name:15s} max diff {d:.2e} {'OK' if d < 1e-9 else 'MISMATCH'}")
print(f"worst {worst:.2e} ->", "ALL MATCH" if worst < 1e-9 else "MISMATCH")
sys.exit(0 if worst < 1e-9 else 1)
