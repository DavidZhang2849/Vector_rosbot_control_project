#!/usr/bin/env bash
# Stop the simulation started by sim_up.sh.
#
# Order: SIGINT to this run's process group -> wait -> SIGTERM -> wait.
# Only processes belonging to the recorded PGID are signalled; nothing global
# is killed, so an unrelated Gazebo/ROS session is never touched.
set +u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

pgid_file="${TUNING_RUN_DIR}/logs/simulation.pgid"
pid_file="${TUNING_RUN_DIR}/logs/simulation.pid"

if [ ! -f "${pgid_file}" ] && [ ! -f "${pid_file}" ]; then
  echo "[sim_down] no recorded simulation pid; nothing to do"
  exit 0
fi

pgid="$(cat "${pgid_file}" 2>/dev/null || true)"
pid="$(cat "${pid_file}" 2>/dev/null || true)"

# Only a positive group id may be signalled; "kill -- -0" would hit our own
# process group.  A missing group id falls back to the pid and its children.
case "${pgid}" in ''|0|1|*[!0-9]*) pgid="" ;; esac

alive() {
  if [ -n "${pgid}" ] && kill -0 -- "-${pgid}" 2>/dev/null; then return 0; fi
  if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then return 0; fi
  if [ -n "${pid}" ] && pgrep -P "${pid}" >/dev/null 2>&1; then return 0; fi
  return 1
}

signal_tree() {
  local sig="$1"
  if [ -n "${pgid}" ]; then
    kill "-${sig}" -- "-${pgid}" 2>/dev/null
  fi
  if [ -n "${pid}" ]; then
    # children first (launch spawns the Gazebo server), then the parent
    pkill "-${sig}" -P "${pid}" 2>/dev/null
    kill "-${sig}" "${pid}" 2>/dev/null
  fi
}

if ! alive; then
  echo "[sim_down] already stopped"
  exit 0
fi

echo "[sim_down] SIGINT pgid=${pgid:-none} pid=${pid}"
signal_tree INT
for _ in $(seq 1 30); do alive || break; sleep 1; done

if alive; then
  echo "[sim_down] escalating to SIGTERM"
  signal_tree TERM
  for _ in $(seq 1 20); do alive || break; sleep 1; done
fi

if alive; then
  echo "[sim_down] WARNING: still alive after SIGTERM; leaving it for inspection"
  exit 1
fi

echo "[sim_down] stopped cleanly"
