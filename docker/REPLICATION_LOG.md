---
venue: RAL
year: 2022
repo: surgical-robotics-ai__surgical_robotics_challenge
url: https://github.com/surgical-robotics-ai/surgical_robotics_challenge
commit: 26bb2f6
paper: Open Simulation Environment for Learning and Practice of Robot-Assisted Surgical Suturing
languages: Python, YAML (AMBF ADF scenes); AMBF simulator in C++
ros: ROS 2 Jazzy
upstream_docker: none (separate docker_surgical_robotics_challenge repo not used)
replication_files: Dockerfile, docker/run_demo.sh, docker/arm_check.py, docker/kinematics_check.py
base_image: ros:jazzy-ros-base
gpu_required: "no"
data: bundled (ADF scenes and meshes in the repo)
demo: "PSM FK/IK round trip; headless AMBF 3.0 (Xvfb, llvmpipe) with the simple suturing phantom, two LND 420006 PSMs and ECM; CRTK method-API control of PSM1/PSM2/ECM; challenge evaluation of Tasks 1-3 against the upstream verification script"
run_command: docker build -t osrr/surgical-robotics-ai__surgical_robotics_challenge:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=90 osrr/surgical-robotics-ai__surgical_robotics_challenge:demo
result: partial
result_detail: "IK round trip 200 configs max joint err 6.5e-5; AMBF scene up (70 ROS 2 topics); PSM servo_jp err 0.0000, servo_cp tip err 0.00 mm, ECM camera pose vs FK 0.00 mm; evaluation Task 1 error 0.0, Task 2 success (lateral entry/exit 3.6/1.3 mm), Task 3 success 4/4 holes; RESULT: PASS (CPU only)"
fixes: AMBF ambf-3.0 pinned to 0d88fee (2026-06-19) and built with colcon on Jazzy; python3-matplotlib missing (imported by utils/interpolation.py); evaluation.py run from a patched copy (needle/camera topics /ambf/env/X -> /ambf/env/phantom/X, Task 3 NeedleKinematics() missing ral argument); scene loaded without phantom ghosts (ghostEntryN makes client lookup of EntryN ambiguous); ECM.measured_jp always returns zeros so ECM checked via camera pose; success judged from printed lines because rclpy clients abort at shutdown
image_size: 4.0 GB
build_minutes: 8
work_minutes: 65
date: "2026-12-18"
---

## Summary

The repository is the AMBF-based Surgical Robotics Challenge (SRC) environment: ADF scene files for da Vinci PSMs,
ECM with stereo cameras, suturing phantoms and needle, plus a Python package with a CRTK-like API, PSM/ECM
kinematics, teleoperation bridges and the challenge's Task 1-3 evaluation. HEAD (2026) targets AMBF 3.0 on ROS 2.
One Docker image (ROS 2 Jazzy, AMBF 3.0 built from source, CPU only) runs a headless demo: kinematics self-test, the
simulator with the paper's simple suturing phantom, arm control through the method API, and the official evaluation
of all three tasks fed by the upstream verification script. Everything passes. Three upstream bugs had to be
worked around in the evaluation path (wrong topic namespace for needle/camera, missing argument in Task 3, name
ambiguity with ghost bodies); tracked files were not changed.

## Repository

- `ADF/` scenes (Phantoms: Simple, 3D_MED, 3D_MED_STRAIGHT, Pegboards; PSMs LND 400006/420006; world with stereo
  cameras), `launch.yaml`, `run_env_*.sh` launchers.
- `scripts/surgical_robotics_challenge/`: `simulation_manager.py` (wraps `ambf_client`), `psm_arm.py`, `ecm_arm.py`,
  `scene.py`, `kinematics/`, `evaluation/` (`evaluation.py`, `evaluation_verification.py`), teleoperation, examples.
- No Dockerfile, no tests, no CI. The upstream docker repo (`docker_surgical_robotics_challenge`) was not used.

## Steps

1. Read README, scripts README, CHANGELOG. HEAD needs AMBF 3.0 + ROS 2 (uses `ros_abstraction_layer` from
   `ambf_client`). Pinned WPI-AIM/ambf `ambf-3.0` to 0d88fee, the last commit on 2026-06-19 (repo HEAD date).
2. Dockerfile on `ros:jazzy-ros-base`: AMBF apt deps (non-ROS part of `core/install/apt-requirements.txt`) plus
   ros-jazzy tf2/cv_bridge/image_transport/python-orocos-kdl, numpy/scipy/opencv, Xvfb + Mesa. AMBF fetched as a
   codeload tarball and built with `MAKEFLAGS=-j3 colcon build --parallel-workers 1` (6 packages, 2 min 34 s).
   Package installed with `pip install -e scripts`. Containers run with `--cpus=3`; non-root `USER demo` works.
3. First run: `set -u` broke `/opt/ros/jazzy/setup.bash` (`AMENT_TRACE_SETUP_FILES: unbound variable`) -> sourced with `set +u`.
4. Second run: `ModuleNotFoundError: No module named 'matplotlib'` (`utils/interpolation.py`) -> added python3-matplotlib.
   Simulator came up headless. Then:
   - `evaluation_verification.py` for Tasks 2/3: `AttributeError: 'NoneType' object has no attribute 'get_pose'`.
     `ambf_client.get_obj_handle("Entry1")` does a substring match and finds both `phantom/Entry1` and
     `phantom/ghostEntry1` (from `ghosts.yaml`, loaded by every `run_env_*.sh`), so it returns None. Workaround:
     load the scene as `-l 10,2,3,4,5` (simple phantom without ghosts, PSMs LND 420006 with actuator ghosts).
   - Task 1 reported errors of 0.11 m for the true pose: `evaluation.py` subscribes to `/ambf/env/Needle/State` and
     `/ambf/env/CameraFrame/State`, but all phantom ADFs set `namespace: /ambf/env/phantom/` (confirmed with
     `ros2 topic list`). Without these the needle pose is never received, so Tasks 2/3 also cannot succeed.
   - Task 3: `TypeError: NeedleKinematics.__init__() missing 1 required positional argument: 'ral'` (line 645).
   - `ECM.measured_jp()` returns a cached zero vector (never updated), so my check compares the camera pose with
     `T_c_w_init * FK_ecm(q)` instead.
   - All rclpy clients (and the simulator) abort at exit with `terminate called without an active exception`;
     the demo judges each step by its printed result lines.
5. Fixes: `docker/run_demo.sh` writes a sed-patched copy of `evaluation.py` to the output directory (two topic
   names, one constructor argument; diff printed in the log). Third run: all checks pass.
6. Remaining cosmetic issue: AMBF's global fragment shader fails to compile on llvmpipe
   (`0:54(18): error: no function with name 'texture'`, shader has no `#version`); `MESA_GL(SL)_VERSION_OVERRIDE`
   did not help. Rendering still runs; camera images were not checked.

## Result

```
[kin] 200 random configurations: max joint error 6.52e-05, max tip position error 2.53e-06 m
[demo] ROS 2 topics published by AMBF: 70
[arm] tool ids: psm1 420006 psm2 420006 | needle found: True
[arm] psm1 servo_jp [0.0, 0.0, 0.135, 0.2, 0.3, 0.2] -> measured [0.0, -0.0, 0.135, 0.2, 0.3, 0.2] max err 0.0000
[arm] psm2 servo_jp [0.0, 0.0, 0.135, -0.2, -0.3, -0.2] -> measured [0.0, -0.0, 0.135, -0.2, -0.3, -0.2] max err 0.0000
[arm] psm1 servo_cp tip (0,0,-0.13) -> FK(measured_jp) tip [0.0, 0.0, -0.13] err 0.00 mm
[arm] ECM servo_jp [0.0, 0.2, -0.03, 0.2] -> camera moved 30.0 mm, pose error vs FK 0.00 mm
[arm] PASS
Team:  None  Task 1 Completion Report:
	 Task Successful:
	 Base Error:  0.0   Mid Error:  0.0   Tip Error:  0.0
Team:  osrr  Task 2 Completion Report:
	 Task Successful:
	 Targeted Entry/Exit Hole Pair (1 to 4):  1
	 Needle Tip Axial Distance From Exit Hole (Recommended 0.005) 0.004147943749669425
	 Needle Tip Lateral Distance From Entry Hole During Insertion (Lower is Better):  0.0036230892313612825
	 Needle Tip Lateral Distance From Exit Hole During Insertion (Lower is Better):  0.0012675808819414096
Team:  osrr  Task 3 Completion Report:
	 Task Successful:
	 Completion Time:  55.29153347015381
	 Needle Tip Axial Distance From Exit Hole (4/4) (Recommended 0.005) 0.0039876493774836375
	 Hole Number:  1..4 / 4, entry lateral 2.1-3.6 mm, exit lateral 0.9-1.5 mm
[demo] Task 1: evaluation reports Task Successful, overall error < 1 mm
[demo] Task 2: evaluation reports Task Successful
[demo] Task 3: evaluation reports Task Successful
[demo] RESULT: PASS
```

The demo takes about 4 minutes on 3 CPUs.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/surgical-robotics-ai__surgical_robotics_challenge.git
cd surgical-robotics-ai__surgical_robotics_challenge
docker build --progress=plain -t osrr/surgical-robotics-ai__surgical_robotics_challenge:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=90 osrr/surgical-robotics-ai__surgical_robotics_challenge:demo
```

(Add `-e NVIDIA_VISIBLE_DEVICES=void` if the host's default Docker runtime is `nvidia`.) Environment variables:
`OUT_DIR`, `SIM_WARMUP` (default 40 s), `SRC_SCENE` (default `10,2,3,4,5`), `EVAL_NS` (default `/ambf/env/phantom/`).
Interactive GUI: see the Dockerfile header (`-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix ... ./run_env_SIMPLE_LND_420006.sh`).

## Limitations / notes

- The code at HEAD is SRC 2.x (2024-2026: SI units, AMBF 3.0, ROS 2), not the 2022 v1.0.0 described in the paper
  (AMBF 2.0, ROS 1, scaled assets). The paper's simple phantom scene is still available and was used.
- The paper presents an environment; it has no numeric benchmark to compare with. The demo shows that the scene,
  the robot API and the official task evaluation work. The verification "team" drags the needle kinematically
  through the holes; no suturing with the PSMs was performed, and no teleoperation devices were used.
- Upstream bugs worked around without touching tracked files: wrong needle/camera topic namespace in
  `evaluation.py`, missing `ral` argument for Task 3, `EntryN`/`ghostEntryN` lookup ambiguity when ghosts are
  loaded, `ECM.measured_jp()` never updated, clients abort at shutdown.
- Fragment shader fails on Mesa llvmpipe; stereo camera images were not inspected. GPU not used;
  a CPU-only path works for everything in the demo.

## Reviewer note (2026-12-18)

Downgraded from success to partial.

Reasons:
- The paper describes an environment and reports no numbers, so nothing was compared.
- The checks (IK round trip, servo errors, camera vs FK) are the agent's own.
- The evaluation tasks pass with the needle moved directly by the verification script, not by suturing with the PSMs.
- Three fixes to evaluation.py were needed (applied to a copy in the image), and the scene was loaded without the phantom ghosts.
- Stereo images were not checked: the AMBF shader fails on llvmpipe.

Confirmed in the source:
- `evaluation.py:83` subscribes to `/ambf/env/Needle/State`, and `:171` to `/ambf/env/CameraFrame/State`. But Needle and CameraFrame are bodies in `ADF/Phantoms/{Simple,3D_MED,3D_MED_STRAIGHT}/phantom.yaml`, whose `namespace:` is `/ambf/env/phantom/` (Simple line 112).
- `evaluation.py:645` calls `NeedleKinematics()`, but `NeedleKinematics.__init__(self, ral)` (line 78) requires `ral`. Lines 170 and 460 pass it.
- run3.log ends in `[demo] RESULT: PASS`.
- Only untracked files were added to the repo.

These would be small, concrete upstream fixes (not part of this change, which only adds files).
