#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/.." && pwd)"
workspace_dir="$(cd -- "${project_dir}/../.." && pwd)"

source /opt/ros/humble/setup.bash
cd "${workspace_dir}"

colcon build \
  --symlink-install \
  --packages-up-to vector_rosbot_bringup \
  --event-handlers console_cohesion+

