#!/usr/bin/env bash
set -eo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$project_dir"

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}
unset ROS_LOCALHOST_ONLY

port=${1:-8085}
camera_pid=

cleanup() {
  if [[ -n "$camera_pid" ]]; then
    kill -TERM -- "-$camera_pid" 2>/dev/null || kill -TERM "$camera_pid" 2>/dev/null || true
    sleep 1
    kill -KILL -- "-$camera_pid" 2>/dev/null || kill -KILL "$camera_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap "exit 130" INT
trap "exit 143" TERM

if ! pgrep -f "astra_camera_node( |$)" >/dev/null; then
  echo "Đang mở camera Astra Pro (chỉ RGB-D, không mở động cơ)..."
  ASTRA_POINT_CLOUD=false setsid bash camera/detect_astra/scripts/open_registered_astra.sh >/tmp/yolo_test_camera.log 2>&1 &
  camera_pid=$!
  sleep 3
  kill -0 "$camera_pid" 2>/dev/null || { echo "Mở camera lỗi; xem /tmp/yolo_test_camera.log" >&2; exit 1; }
else
  echo "Camera Astra đã mở sẵn; dùng lại luồng /camera/color/image_raw."
fi

source /opt/ros/jazzy/setup.bash
source camera/detect_astra/ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE GOMP_SPINCOUNT=0

camera/detect_astra/.venv/bin/python simulation/test_yolo_loaded_pallet.py --port "$port"
