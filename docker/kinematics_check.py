#!/usr/bin/env python3
"""PSM kinematics self-test: FK -> IK -> FK round trip on random joint configurations.

Uses the challenge's PSMKinematicSolver (dVRK-style tool definition, SI units). Prints the
maximum joint and Cartesian errors and exits non-zero if they exceed the tolerances.
"""
import sys

import numpy as np

from surgical_robotics_challenge.kinematics.psmKinematics import PSMKinematicSolver, TOOL_TYPE_DEFAULT
from surgical_robotics_challenge.utils.utilities import convert_mat_to_frame

N = int(sys.argv[1]) if len(sys.argv) > 1 else 200
rng = np.random.default_rng(0)
# Joint ranges in SI units (rad, m); joint 2 is the prismatic insertion.
lims = np.array([[-1.2, 1.2], [-0.8, 0.8], [0.06, 0.22], [-2.5, 2.5], [-1.2, 1.2], [-1.2, 1.2]])

solver = PSMKinematicSolver(psm_type=TOOL_TYPE_DEFAULT, tool_id=TOOL_TYPE_DEFAULT)
max_q_err = 0.0
max_p_err = 0.0
for _ in range(N):
    q = list(rng.uniform(lims[:, 0], lims[:, 1])) + [0.0]
    T = solver.compute_FK(q, 7)
    q_ik = solver.compute_IK(convert_mat_to_frame(T))
    T_ik = solver.compute_FK(list(q_ik[:6]) + [0.0], 7)
    max_q_err = max(max_q_err, float(np.max(np.abs(np.array(q[:6]) - np.array(q_ik[:6])))))
    max_p_err = max(max_p_err, float(np.linalg.norm(np.asarray(T)[0:3, 3] - np.asarray(T_ik)[0:3, 3])))

print(f"[kin] {N} random configurations: max joint error {max_q_err:.2e}, max tip position error {max_p_err:.2e} m")
ok = max_q_err < 1e-3 and max_p_err < 1e-5
print(f"[kin] {'PASS' if ok else 'FAIL'}")
sys.exit(0 if ok else 1)
