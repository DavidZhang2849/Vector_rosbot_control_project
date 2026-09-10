#!/usr/bin/env bash
# Restore the files this tuning task modified, using the baseline snapshot that
# was taken *before* the first edit.
#
#   bash rollback.sh <snapshot-label> [--files a,b] [--dry-run]
#
# The snapshot directory keeps a byte copy of every reviewed file plus a
# HASHES.txt mapping "sha256  relative/path".  Restoring is a per-file copy, so
# unrelated local modifications elsewhere in the same repository are preserved
# (unlike `git checkout -- .`, which would also discard the user's own work).
#
# Defaults to the files this task changed:
#   src/rosbot_ros/rosbot_controller/config/rosbot_xl/controllers.yaml
#   src/rosbot_ros/rosbot_description/urdf/rosbot_xl/wheel.urdf.xacro
# Pass --files to restore something else, or --all to restore every snapshotted
# file.
set -eo pipefail
set +u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

label="${1:?usage: rollback.sh <snapshot-label> [--files a,b] [--all] [--dry-run]}"
shift || true
mode="default"
files_csv=""
dry_run=0
while [ $# -gt 0 ]; do
  case "$1" in
    --all) mode="all" ;;
    --files) files_csv="$2"; shift ;;
    --dry-run) dry_run=1 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done

snap="${TUNING_RUN_DIR}/config_snapshot/${label}"
hashes="${snap}/HASHES.txt"
[ -f "${hashes}" ] || { echo "no snapshot at ${snap}" >&2; exit 2; }

default_files=(
  "src/rosbot_ros/rosbot_controller/config/rosbot_xl/controllers.yaml"
  "src/rosbot_ros/rosbot_description/urdf/rosbot_xl/wheel.urdf.xacro"
)

should_restore() {
  local relative="$1"
  if [ "${mode}" = "all" ]; then return 0; fi
  if [ -n "${files_csv}" ]; then
    case ",${files_csv}," in *",${relative},"*) return 0 ;; *) return 1 ;; esac
  fi
  for item in "${default_files[@]}"; do
    [ "${item}" = "${relative}" ] && return 0
  done
  return 1
}

restored=0
while read -r hash relative; do
  [ -n "${relative}" ] || continue
  case "${relative}" in EXTERNAL*|"#"*) continue ;; esac
  should_restore "${relative}" || continue
  copy="${snap}/$(echo "${relative}" | tr '/' '_')"
  target="${TUNING_WS}/${relative}"
  if [ ! -f "${copy}" ]; then
    echo "SKIP  ${relative} (no snapshot copy)"
    continue
  fi
  current="$(sha256sum "${target}" 2>/dev/null | cut -d' ' -f1 || echo missing)"
  if [ "${current}" = "${hash}" ]; then
    echo "OK    ${relative} already matches the snapshot"
    continue
  fi
  if [ "${dry_run}" -eq 1 ]; then
    echo "WOULD restore ${relative} (now ${current:0:12} -> ${hash:0:12})"
  else
    cp -L "${copy}" "${target}"
    echo "RESTORED ${relative} -> ${hash:0:12}"
  fi
  restored=$((restored + 1))
done < <(grep -E '^[0-9a-f]{64}  ' "${hashes}" | awk '{print $1, $2}')

echo "[rollback] ${restored} file(s) handled (dry_run=${dry_run})"

cat <<'NOTE'

Not reverted automatically, because it is a genuine defect fix rather than a
tuning value - revert it explicitly if you disagree:

  src/husarion_controllers/mecanum_drive_controller/src/mecanum_drive_controller.cpp
    on_configure() used the swapped x/y separation multipliers for the odometry
    geometry.  Revert with:
      git -C src/husarion_controllers checkout -- \
        mecanum_drive_controller/src/mecanum_drive_controller.cpp
      colcon build --symlink-install --packages-select mecanum_drive_controller

  src/vector_rosbot_control_project/vector_rosbot_simulation/launch/rosbot_simulation.launch.py
    added the nvidia_prime launch argument; set nvidia_prime:=true to force the
    old unconditional NVIDIA/PRIME environment.

Also note: any process using the restored files must be restarted, because the
controller/URDF parameters are read at spawn time.
NOTE
