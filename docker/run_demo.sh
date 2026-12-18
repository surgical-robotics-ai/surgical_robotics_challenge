#!/bin/bash
# Headless demo of the Surgical Robotics Challenge on AMBF 3.0 / ROS 2 (CPU, Xvfb + Mesa llvmpipe).
#   1. PSM kinematics FK/IK round trip (no simulator)
#   2. ambf_simulator with the simple suturing phantom + PSM1/PSM2 (LND 420006) + ECM + stereo cameras
#   3. CRTK method-API control check of PSM1, PSM2 and ECM
#   4. challenge evaluation (evaluation.py) of Tasks 1-3 against the upstream verification script
# Environment: OUT_DIR (default: a new tempfile directory), SIM_WARMUP (s, default 40),
#              SRC_SCENE (launch.yaml multibody indices, default 10,2,3,4,5 = run_env_SIMPLE_LND_420006.sh
#              without the phantom ghosts 11, whose ghostEntryN/ghostExitN names make the client's
#              lookup of EntryN/ExitN ambiguous), EVAL_NS (namespace of needle/camera, default /ambf/env/phantom/)
# evaluation.py is run from a patched copy in OUT_DIR (tracked file untouched):
#   * it subscribes to /ambf/env/Needle/State and /ambf/env/CameraFrame/State, but every phantom ADF puts
#     these bodies under /ambf/env/phantom/ -> topics rewritten to $EVAL_NS
#   * Task_3_Evaluation calls NeedleKinematics() without the required ral argument -> argument added
set -u
SRC_DIR=/ws/surgical_robotics_challenge
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
SIM_WARMUP=${SIM_WARMUP:-40}
SRC_SCENE=${SRC_SCENE:-10,2,3,4,5}
EVAL_NS=${EVAL_NS:-/ambf/env/phantom/}
mkdir -p "$OUT_DIR"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
export LIBGL_ALWAYS_SOFTWARE=1
# llvmpipe defaults to GLSL 1.10 for shaders without #version; AMBF's global shader uses texture()
export MESA_GL_VERSION_OVERRIDE=${MESA_GL_VERSION_OVERRIDE:-3.3COMPAT}
export MESA_GLSL_VERSION_OVERRIDE=${MESA_GLSL_VERSION_OVERRIDE:-330}
set +u  # the ROS setup scripts read unset variables
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /opt/ambf_ws/install/setup.bash
set -u
EVAL_DIR=$SRC_DIR/scripts/surgical_robotics_challenge/evaluation
fails=0
echo "[demo] outputs in $OUT_DIR, ROS_DOMAIN_ID=$ROS_DOMAIN_ID, scene -l $SRC_SCENE"

echo "[demo] === 1. PSM kinematics (FK -> IK -> FK) ==="
python3 "$SRC_DIR/docker/kinematics_check.py" 200 || fails=$((fails + 1))

echo "[demo] === 2. ambf_simulator (headless, Xvfb) ==="
Xvfb :99 -screen 0 1280x1024x24 >"$OUT_DIR/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
sleep 2
cd "$SRC_DIR" || exit 1
ambf_simulator --launch_file launch.yaml -l "$SRC_SCENE" -p 200 -t1 \
    --override_max_comm_freq 100 --override_min_comm_freq 100 >"$OUT_DIR/ambf.log" 2>&1 &
SIM_PID=$!
cleanup() {
    kill "$SIM_PID" 2>/dev/null; sleep 2; kill -9 "$SIM_PID" 2>/dev/null
    kill "$XVFB_PID" 2>/dev/null
}
trap cleanup EXIT
sleep "$SIM_WARMUP"
if ! kill -0 "$SIM_PID" 2>/dev/null; then
    echo "[demo] simulator exited early:"; tail -30 "$OUT_DIR/ambf.log"
    echo "[demo] RESULT: FAIL"; exit 1
fi
grep -iE "renderer|loaded|error" "$OUT_DIR/ambf.log" | head -20
echo "[demo] ROS 2 topics published by AMBF: $(ros2 topic list 2>/dev/null | grep -c '^/ambf/')"

echo "[demo] === 3. CRTK method API: PSM1 / PSM2 / ECM ==="
# the python clients abort with "terminate called without an active exception" at rclpy shutdown,
# so success is judged from the printed result lines, not from exit codes
timeout 120 python3 "$SRC_DIR/docker/arm_check.py" 2>&1 | grep -v "Watch Dog Expired" | tee "$OUT_DIR/arm_check.log"
grep -q "^\[arm\] PASS" "$OUT_DIR/arm_check.log" || fails=$((fails + 1))

EVAL_PY=$OUT_DIR/evaluation.py
sed -e "s#'/ambf/env/Needle/State'#'${EVAL_NS}Needle/State'#" \
    -e "s#'/ambf/env/CameraFrame/State'#'${EVAL_NS}CameraFrame/State'#" \
    -e "s#NeedleKinematics()#NeedleKinematics(self.client.get_ral())#" \
    "$EVAL_DIR/evaluation.py" >"$EVAL_PY"
echo "[demo] evaluation.py patch:"; diff "$EVAL_DIR/evaluation.py" "$EVAL_PY" | grep '^>'
echo "[demo] === 4. Challenge evaluation, Tasks 1-3 (upstream evaluation_verification.py as the 'team') ==="
for task in 1 2 3; do
    log="$OUT_DIR/eval_task$task.log"
    timeout 150 python3 "$EVAL_PY" -t osrr -e "$task" >"$log" 2>&1 &
    EVAL_PID=$!
    sleep 6
    timeout 120 python3 "$EVAL_DIR/evaluation_verification.py" -t osrr -e "$task" >"$OUT_DIR/verif_task$task.log" 2>&1
    if ! grep -q "GOOD BYE" "$OUT_DIR/verif_task$task.log"; then
        echo "[demo] verification script for Task $task failed:"; tail -5 "$OUT_DIR/verif_task$task.log"
        kill "$EVAL_PID" 2>/dev/null
    fi
    wait "$EVAL_PID"
    sed -n '/Completion Report Submitted\|Completion Report:/,$p' "$log" | grep -v "^$\|terminate called" | head -40
    if [ "$task" = 1 ]; then
        # Task 1 (needle pose): the reference team reports the true pose, so the errors must be ~0
        if grep -q "Task Successful" "$log" && awk '/Overall Score/ {exit !($NF < 0.001)}' "$log"; then
            echo "[demo] Task 1: evaluation reports Task Successful, overall error < 1 mm"
        else
            echo "[demo] Task 1: evaluation failed or error >= 1 mm"; fails=$((fails + 1))
        fi
        continue
    fi
    if grep -q "Task Successful" "$log"; then
        echo "[demo] Task $task: evaluation reports Task Successful"
    else
        echo "[demo] Task $task: evaluation did NOT report success"; tail -15 "$log"
        fails=$((fails + 1))
    fi
done

if [ "$fails" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL ($fails checks failed)"; fi
[ "$fails" -eq 0 ]
