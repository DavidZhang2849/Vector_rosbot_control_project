#!/usr/bin/env bash
# Start the navigation chain (AMCL + Nav2 + one velocity limiter) for the
# regression, after putting the robot back on the AMCL initial pose.
#
# Run as a managed long-lived process. The chassis-stage limiter must already be
# stopped, otherwise /cmd_vel would have two command sources.
set -eo pipefail
set +u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

# Optional pre-flight teleport to the AMCL initial pose (map frame).
if [ "${1:-}" = "--teleport-initial" ]; then
  shift
  python3 - "$TUNING_MODEL_NAME" <<'PY'
import math, os, shutil, subprocess, sys
model = sys.argv[1]
# AMCL initial pose from nav2_params.yaml: map (-3.0, 1.5, 0.0)
x, y, yaw = -3.0 + (-1.0), 1.5 + (-2.0), 0.0
req = (f'name: "{model}", position: {{x: {x}, y: {y}, z: 0.10}}, '
       f'orientation: {{x: 0.0, y: 0.0, z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
exe = shutil.which("ign") or shutil.which("gz")
subprocess.run([exe, "service", "-s", "/world/robocup_home/set_pose",
                "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                "--timeout", "3000", "--req", req], check=False)
print(f"[nav_up] teleported {model} to world ({x}, {y}, {yaw})")
PY
fi

LOG="${TUNING_RUN_DIR}/logs/navigation.log"
: >"${LOG}"
echo "[nav_up] starting navigation.launch.py -> ${LOG}"
exec ros2 launch vector_rosbot_navigation navigation.launch.py \
  use_sim_time:=true rviz:=false \
  start_velocity_limiter:=true start_named_client:=false \
  odom_topic:=/odometry/wheels >>"${LOG}" 2>&1
