#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/.." && pwd)"
workspace_dir="$(cd -- "${project_dir}/../.." && pwd)"

source /opt/ros/humble/setup.bash

# WPR assets are installed in a separate local overlay on this machine. Source
# it when present so package discovery and launch-time paths remain portable.
wpr_setup="${HOME}/wpr_ros2_ws/install/setup.bash"
if [[ -f "${wpr_setup}" ]]; then
  source "${wpr_setup}"
fi

set -u

cd "${workspace_dir}"

colcon build \
  --symlink-install \
  --packages-up-to vector_rosbot_bringup \
  --event-handlers console_cohesion+
