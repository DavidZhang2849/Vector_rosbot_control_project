#!/usr/bin/env bash
# Start the chassis-tuning simulation (Gazebo server + GUI) for one run.
#
# Run this as a *managed long-lived process* (e.g. a background job), because it
# `exec`s the launch and stays in the foreground for the whole session:
#
#   source .../session_env.sh
#   bash .../sim_up.sh [extra ros2 launch args...]
#
# It writes the launch log to $TUNING_RUN_DIR/logs/simulation.log and its own
# process-group id to $TUNING_RUN_DIR/logs/simulation.pgid, so sim_down.sh can
# stop exactly this run's processes and never a global pkill.
set -eo pipefail
set +u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

mkdir -p "${TUNING_RUN_DIR}/logs" "${TUNING_RUN_DIR}/world"

python3 "${HERE}/prepare_world.py" \
  "${TUNING_WORLD}" "${TUNING_WORLD_CHASSIS}" \
  --manifest "${TUNING_RUN_DIR}/config_snapshot/world_manifest.json" \
  >"${TUNING_RUN_DIR}/logs/prepare_world.log" 2>&1

extra=("$@")
if [ "${#extra[@]}" -eq 0 ]; then
  extra=(gz_headless_mode:=false rviz:=false)
fi

LOG="${TUNING_RUN_DIR}/logs/simulation.log"
: >"${LOG}"

# Inside this harness the shell runs in its own PID namespace, where the
# process-group id can read back as 0.  Never record a non-positive group id:
# "kill -- -0" would signal the caller's own group.  Fall back to the pid.
pgid=$(ps -o pgid= -p $$ 2>/dev/null | tr -d ' ')
case "${pgid}" in
  ''|0|1|*[!0-9]*) pgid="" ;;
esac
echo "$$" >"${TUNING_RUN_DIR}/logs/simulation.pid"
if [ -n "${pgid}" ]; then echo "${pgid}" >"${TUNING_RUN_DIR}/logs/simulation.pgid"
else rm -f "${TUNING_RUN_DIR}/logs/simulation.pgid"; fi

{
  echo "pid=$$"
  echo "pgid=${pgid}"
  echo "partition=${TUNING_GZ_PARTITION}"
  echo "domain=${ROS_DOMAIN_ID}"
  echo "world=${TUNING_WORLD_CHASSIS}"
  echo "log=${LOG}"
  echo "args=${extra[*]}"
} >"${TUNING_RUN_DIR}/logs/simulation.manifest"

echo "[sim_up] pid=$$ pgid=${pgid:-none} log=${LOG}"
echo "[sim_up] partition=${TUNING_GZ_PARTITION} domain=${ROS_DOMAIN_ID}"
echo "[sim_up] world=${TUNING_WORLD_CHASSIS}"

exec ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py \
  gz_partition:="${TUNING_GZ_PARTITION}" \
  gz_world:="${TUNING_WORLD_CHASSIS}" \
  "${extra[@]}" >>"${LOG}" 2>&1
