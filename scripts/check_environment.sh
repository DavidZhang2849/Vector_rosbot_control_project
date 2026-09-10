#!/usr/bin/env bash
set -u

required_commands=(python3 colcon vcs rosdep)
missing=0
wpr_share="${WPR_SIMULATION_SHARE:-${HOME}/wpr_ros2_ws/install/wpr_simulation_ros2/share/wpr_simulation_ros2}"

for command_name in "${required_commands[@]}"; do
  if command -v "${command_name}" >/dev/null 2>&1; then
    echo "[OK] ${command_name}"
  else
    echo "[MISSING] ${command_name}"
    missing=1
  fi
done

if [[ -f /opt/ros/humble/setup.bash ]]; then
  echo "[OK] /opt/ros/humble/setup.bash"
else
  echo "[MISSING] ROS 2 Humble"
  missing=1
fi

if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "[INFO] ROS 2 Humble is not sourced in this shell."
  echo "       Run: source /opt/ros/humble/setup.bash"
fi

if [[ -f "${wpr_share}/worlds/example.world" ]]; then
  echo "[OK] WPR world: ${wpr_share}/worlds/example.world"
else
  echo "[MISSING] WPR example world: ${wpr_share}/worlds/example.world"
  missing=1
fi

if [[ -d "${wpr_share}/models" ]]; then
  echo "[OK] WPR models: ${wpr_share}/models"
else
  echo "[MISSING] WPR models: ${wpr_share}/models"
  missing=1
fi

exit "${missing}"
