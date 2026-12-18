#!/usr/bin/env python3
"""Drive PSM1 / PSM2 / ECM in the running AMBF scene through the CRTK method API and check the
measured joint positions and the tip pose (FK of the measured joints vs the commanded servo_cp)."""
import sys
import time

import numpy as np
from PyKDL import Frame, Rotation, Vector

from surgical_robotics_challenge.ecm_arm import ECM
from surgical_robotics_challenge.kinematics.ecmFK import compute_FK
from surgical_robotics_challenge.psm_arm import PSM
from surgical_robotics_challenge.simulation_manager import SimulationManager
from surgical_robotics_challenge.utils.utilities import convert_mat_to_frame

sim = SimulationManager('osrr_arm_check')
time.sleep(0.5)
psm1 = PSM(sim, 'psm1')
psm2 = PSM(sim, 'psm2')
ecm = ECM(sim, 'CameraFrame')
time.sleep(1.0)

needle = sim.get_obj_handle('Needle')
print('[arm] tool ids: psm1', psm1.get_tool_id(), 'psm2', psm2.get_tool_id(),
      '| needle found:', needle is not None)

ok = needle is not None
targets = {
    psm1: [0.0, 0.0, 0.135, 0.2, 0.3, 0.2],
    psm2: [0.0, 0.0, 0.135, -0.2, -0.3, -0.2],
}
for arm, jp in targets.items():
    arm.servo_jp(jp)
time.sleep(4.0)
for arm, jp in targets.items():
    meas = np.array(arm.measured_jp())
    err = float(np.max(np.abs(meas - np.array(jp))))
    print(f'[arm] {arm.name} servo_jp {jp} -> measured {np.round(meas, 4).tolist()} max err {err:.4f}')
    ok = ok and err < 0.01

# Cartesian command: tip 13 cm below the RCM, compare with FK of the measured joints
T_cmd = Frame(Rotation.RPY(np.pi, 0, np.pi / 2.), Vector(0.0, 0.0, -0.13))
psm1.servo_cp(T_cmd)
time.sleep(4.0)
T_meas = psm1.measured_cp()
p_err = float(np.linalg.norm(np.asarray(T_meas)[0:3, 3] - np.array([T_cmd.p[0], T_cmd.p[1], T_cmd.p[2]])))
print(f'[arm] psm1 servo_cp tip (0,0,-0.13) -> FK(measured_jp) tip {np.round(np.asarray(T_meas)[0:3, 3], 4).tolist()} err {p_err * 1000:.2f} mm')
ok = ok and p_err < 0.002

# ECM: ECM.measured_jp() only returns a cached zero vector upstream, so check the camera pose instead:
# servo_jp(q) must move CameraFrame to T_c_w_init * FK_ecm(q).
ecm_jp = [0.0, 0.2, -0.03, 0.2]
T_expected = ecm._T_c_w_init * convert_mat_to_frame(compute_FK(ecm_jp + [0.0], 5))
for _ in range(150):  # stream the command for 3 s (AMBF's command watchdog resets stale commands)
    ecm.servo_jp(ecm_jp)
    time.sleep(0.02)
time.sleep(0.5)
T_cam = ecm.get_T_c_w()
c_err = (T_cam.p - T_expected.p).Norm()
print(f'[arm] ECM servo_jp {ecm_jp} -> camera moved {(T_cam.p - ecm._T_c_w_init.p).Norm() * 1000:.1f} mm, '
      f'pose error vs FK {c_err * 1000:.2f} mm')
ok = ok and c_err < 0.002
ecm.servo_jp([0.0, 0.0, 0.0, 0.0])
psm1.servo_jp([0.0, 0.0, 0.1, 0.0, 0.0, 0.0])
psm2.servo_jp([0.0, 0.0, 0.1, 0.0, 0.0, 0.0])
time.sleep(2.0)
print('[arm]', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
