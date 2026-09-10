#!/usr/bin/env bash
# Snapshot every configuration that this run depends on, with hashes and the
# exact git state, so "what did we actually change" is answerable later.
#
# Usage: bash snapshot_configs.sh <label>
# Writes into $TUNING_RUN_DIR/config_snapshot/<label>/
set -eo pipefail
set +u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

label="${1:-snapshot}"
dest="${TUNING_RUN_DIR}/config_snapshot/${label}"
mkdir -p "${dest}"

WS="${TUNING_WS}"
files=(
  "src/rosbot_ros/rosbot_controller/config/rosbot_xl/controllers.yaml"
  "src/rosbot_ros/rosbot_controller/launch/controller.launch.py"
  "src/rosbot_ros/rosbot_description/urdf/rosbot_xl/body.urdf.xacro"
  "src/rosbot_ros/rosbot_description/urdf/rosbot_xl/wheel.urdf.xacro"
  "src/rosbot_ros/rosbot_description/urdf/rosbot_xl/rosbot_xl_macro.urdf.xacro"
  "src/rosbot_ros/rosbot_description/urdf/common/ros2_control.urdf.xacro"
  "src/rosbot_ros/rosbot_description/urdf/common/gazebo.urdf.xacro"
  "src/rosbot_ros/rosbot_description/config/rosbot_xl/manipulation.yaml"
  "src/vector_rosbot_control_project/vector_rosbot_base_control/config/base_control.yaml"
  "src/vector_rosbot_control_project/vector_rosbot_mapping/vector_rosbot_mapping/wheel_odometry_tf.py"
  "src/vector_rosbot_control_project/vector_rosbot_mapping/vector_rosbot_mapping/map_lidar.py"
  "src/vector_rosbot_control_project/vector_rosbot_navigation/config/nav2_params.yaml"
  "src/vector_rosbot_control_project/vector_rosbot_simulation/launch/rosbot_simulation.launch.py"
  "src/husarion_controllers/mecanum_drive_controller/src/mecanum_drive_controller.cpp"
  "src/husarion_controllers/mecanum_drive_controller/src/odometry.cpp"
  "src/husarion_controllers/mecanum_drive_controller/src/mecanum_drive_controller_parameter.yaml"
)

{
  echo "# config snapshot '${label}' $(date -Is)"
  echo "# run=${TUNING_RUN_ID} world=${TUNING_WORLD} map=${TUNING_MAP}"
} >"${dest}/HASHES.txt"

for relative in "${files[@]}"; do
  source_path="${WS}/${relative}"
  if [ ! -f "${source_path}" ]; then
    echo "MISSING ${relative}" >>"${dest}/HASHES.txt"
    continue
  fi
  target="${dest}/$(echo "${relative}" | tr '/' '_')"
  cp -L "${source_path}" "${target}"
  printf '%s  %s\n' "$(sha256sum "${source_path}" | cut -d' ' -f1)" "${relative}" >>"${dest}/HASHES.txt"
done

# External world and map used by this run.
cp -L "${TUNING_WORLD}" "${dest}/external_example.world"
printf '%s  %s\n' "$(sha256sum "${TUNING_WORLD}" | cut -d' ' -f1)" "EXTERNAL ${TUNING_WORLD}" >>"${dest}/HASHES.txt"
cp -L "${TUNING_MAP}" "${dest}/map_example_map.yaml"
printf '%s  %s\n' "$(sha256sum "${TUNING_MAP}" | cut -d' ' -f1)" "EXTERNAL ${TUNING_MAP}" >>"${dest}/HASHES.txt"
cp -L "${TUNING_MAP%.yaml}.pgm" "${dest}/map_example_map.pgm"

# Git state of every repository that can be edited by this task.
{
  echo
  echo "## git state"
  for repo in src src/rosbot_ros src/husarion_controllers src/vector_rosbot_control_project src/open_manipulator_x src/husarion_components_description; do
    if git -C "${WS}/${repo}" rev-parse --show-toplevel >/dev/null 2>&1; then
      echo "== ${repo} top=$(git -C "${WS}/${repo}" rev-parse --show-toplevel)"
      echo "   branch=$(git -C "${WS}/${repo}" rev-parse --abbrev-ref HEAD) rev=$(git -C "${WS}/${repo}" rev-parse HEAD)"
      git -C "${WS}/${repo}" status --short | sed 's/^/   /'
    fi
  done
} >"${dest}/GIT_STATE.txt"

echo "[snapshot_configs] wrote ${dest}"
