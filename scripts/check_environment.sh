#!/usr/bin/env bash
set -u

check_perception=0
if [[ "${1:-}" == "--perception" ]]; then
  check_perception=1
elif [[ $# -gt 0 ]]; then
  echo "Usage: $0 [--perception]"
  exit 2
fi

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

if [[ "${check_perception}" -eq 1 ]]; then
  # Match waypoint_inspection.launch.py: the team weights are the default.
  perception_model="${VECTOR_YOLO_MODEL:-${HOME}/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt}"
  if python3 -c 'import cv2, torch, ultralytics; print("[OK] perception Python: OpenCV", cv2.__version__, "torch", torch.__version__, "ultralytics", ultralytics.__version__)'; then
    :
  else
    echo "[MISSING] perception Python packages (opencv-python, torch, ultralytics)"
    missing=1
  fi

  if [[ -f "${perception_model}" ]]; then
    echo "[OK] YOLO model: ${perception_model}"
  else
    echo "[MISSING] YOLO model: ${perception_model}"
    echo "          Set VECTOR_YOLO_MODEL to the team's absolute .pt path."
    missing=1
  fi

  local_depth_prefix="${HOME}/.local/ros-depth-image-proc/opt/ros/humble"
  if [[ -f /opt/ros/humble/share/depth_image_proc/package.xml ]]; then
    echo "[OK] depth_image_proc: /opt/ros/humble"
  elif [[ -f "${local_depth_prefix}/share/depth_image_proc/package.xml" ]]; then
    echo "[OK] depth_image_proc: ${local_depth_prefix}"
  else
    echo "[MISSING] ROS depth_image_proc"
    missing=1
  fi
fi

exit "${missing}"
