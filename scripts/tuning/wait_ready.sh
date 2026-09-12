#!/usr/bin/env bash
# Wait until the simulation is really ready, with hard deadlines.
#
# Every ROS query is wrapped in `timeout`, so a missing topic can never block
# the session.  Prints one line per check and exits non-zero when a mandatory
# check fails.
set +u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

DEADLINE="${TUNING_READY_TIMEOUT:-120}"
start=$(date +%s)
fail=0

log() { printf '[wait_ready] %s\n' "$*"; }

# --- 1. simulation clock -----------------------------------------------------
wait_topic() {
  local topic="$1" need="${2:-1}"
  while true; do
    if timeout 8 ros2 topic info "${topic}" 2>/dev/null | grep -q "Publisher count: [1-9]"; then
      return 0
    fi
    if [ $(( $(date +%s) - start )) -gt "${DEADLINE}" ]; then
      return 1
    fi
    sleep 2
  done
}

for topic in /clock /joint_states /odometry/wheels /gazebo/dynamic_pose /cmd_vel; do
  if wait_topic "${topic}"; then
    log "OK   publisher present on ${topic}"
  else
    log "FAIL no publisher on ${topic} within ${DEADLINE}s"
    fail=1
  fi
done

# --- 2. controllers ----------------------------------------------------------
# strip ANSI colour codes so the greps below match regardless of terminal state
controllers="$(timeout 20 ros2 control list_controllers 2>/dev/null | sed -r 's/\x1b\[[0-9;]*m//g')"
for wanted in mecanum_drive_controller joint_state_broadcaster; do
  if grep -qE "^${wanted}\s+.*active" <<<"${controllers}"; then
    log "OK   ${wanted} active"
  else
    log "FAIL ${wanted} not active"
    fail=1
  fi
done
if grep -qE '^differential_drive_controller\s+.*active' <<<"${controllers}"; then
  log "FAIL differential_drive_controller is also active; /cmd_vel would have two consumers"
  fail=1
fi

# --- 3. hardware interfaces --------------------------------------------------
if timeout 20 ros2 control list_hardware_interfaces 2>/dev/null | grep -q 'fl_wheel_joint/velocity'; then
  log "OK   wheel velocity command interfaces registered"
else
  log "FAIL wheel velocity command interfaces missing"
  fail=1
fi

# --- 4. non-zero rates on the measurement channels ---------------------------
rate_check() {
  local topic="$1" min="$2" field="$3"
  # The last hz line looks like: "average rate: 49.998"
  local out
  out="$(timeout 12 ros2 topic hz --window 40 "${topic}" 2>/dev/null | grep -oE 'average rate: [0-9.]+' | tail -1 | grep -oE '[0-9.]+' || true)"
  if [ -z "${out}" ]; then
    # Fall back to the older single-line format
    out="$(timeout 12 ros2 topic hz --window 40 "${topic}" 2>/dev/null | grep -oE 'average rate: [0-9.]+' | tail -1 | grep -oE '[0-9.]+' || true)"
  fi
  if [ -z "${out}" ]; then
    log "FAIL no rate measured on ${topic}"
    fail=1
    return
  fi
  if awk -v v="${out}" -v m="${min}" 'BEGIN{exit !(v>=m)}'; then
    log "OK   ${topic} ${out} Hz (>= ${min})"
  else
    log "WARN ${topic} ${out} Hz (< ${min})"
  fi
  [ -n "${field}" ] && log "     ${field}"
}

rate_check /odometry/wheels 15 "wheel odometry (controller publish_rate target 20 Hz)"
rate_check /gazebo/dynamic_pose 15 "Gazebo ground-truth pose stream"
# /cmd_vel is deliberately silent until a test publishes; report only.
cmd_pub="$(timeout 10 ros2 topic info /cmd_vel 2>/dev/null | grep 'Publisher count' || true)"
log "INFO /cmd_vel: ${cmd_pub:-unknown} (silent until a test publishes)"

# --- 5. TF ownership ---------------------------------------------------------
tf_topics="$(timeout 15 ros2 topic info /tf 2>/dev/null | grep 'Publisher count' || true)"
log "INFO /tf publishers: ${tf_topics:-unknown} (expect one odom->base_link source)"

# --- 6. scan sanity ----------------------------------------------------------
scan_out="$(timeout 15 ros2 topic echo --once /scan --field ranges 2>/dev/null | head -c 400 || true)"
if [ -z "${scan_out}" ]; then
  log "WARN /scan has no sample yet (map_lidar may still be waiting for truth)"
else
  log "OK   /scan sample received"
fi

if [ "${fail}" -ne 0 ]; then
  log "readiness FAILED"
  exit 1
fi
log "readiness OK in $(( $(date +%s) - start ))s"
