#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
source /opt/ros/humble/setup.bash

SHOW_WINDOW="true"
if [[ "${1:-}" == "--headless" ]]; then
  SHOW_WINDOW="false"
fi

# Auto-detect primary monitor geometry so right-side panels align on any display (1920x1080, 2560x1440, etc.)
WIN_SCALE="0.62"
CAM_X="1110"
CAM_Y="40"
LIDAR_X="1110"
LIDAR_Y="385"
if command -v xrandr >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  GEOM="$(xrandr --query 2>/dev/null | awk '/ connected primary/{for(i=1;i<=NF;i++) if($i ~ /^[0-9]+x[0-9]+\+[0-9]+\+[0-9]+$/){print $i; exit}}')"
  if [[ -n "${GEOM}" ]]; then
    PW="${GEOM%%x*}"
    REST="${GEOM#*x}"
    PH="${REST%%+*}"
    OFF="${REST#*+}"
    PX="${OFF%%+*}"
    PY="${OFF#*+}"
    if (( PW >= 2400 )); then
      WIN_SCALE="0.72"
      CAM_X=$(( PX + PW - 940 ))
      CAM_Y=$(( PY + 60 ))
      LIDAR_X=$(( PX + PW - 940 ))
      LIDAR_Y=$(( PY + 460 ))
    else
      WIN_SCALE="0.62"
      CAM_X=$(( PX + PW - 810 ))
      CAM_Y=$(( PY + 40 ))
      LIDAR_X=$(( PX + PW - 810 ))
      LIDAR_Y=$(( PY + 385 ))
    fi
  fi
fi

cleanup() {
  for pid in "${LIDAR_PID:-}" "${CTRL_PID:-}" "${VIEWER_PID:-}"; do
    if [[ -n "${pid}" ]]; then
      kill "${pid}" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[SIL] Starting laser_obstacle_state.py..."
python3 "${REPO_DIR}/src/laser_obstacle_state.py" --ros-args \
  -p ScanTopic:=/scan \
  -p ResponseDist:=0.37 \
  -p MinRange:=0.15 \
  -p AngleOffsetDeg:=0.0 \
  -p Debug:=true &
LIDAR_PID=$!

echo "[SIL] Starting follow_line_test.py (Green tape HSV, BoundingBox + HUD, ShowWindow=${SHOW_WINDOW})..."
python3 "${REPO_DIR}/src/follow_line_test.py" --ros-args \
  -p UseImageTopic:=true \
  -p ImageTopic:=/camera/image_raw \
  -p FlipImage:=false \
  -p UseHsvParam:=true \
  -p AutoStartTracking:=true \
  -p ShowWindow:="${SHOW_WINDOW}" \
  -p WindowScale:="${WIN_SCALE}" \
  -p WindowPosX:="${CAM_X}" \
  -p WindowPosY:="${CAM_Y}" \
  -p Hmin:=50 -p Hmax:=88 -p Smin:=80 -p Vmin:=60 \
  -p Smax:=255 -p Vmax:=255 \
  -p SideAvoidLinear:=0.12 \
  -p SideAvoidAngular:=0.85 \
  -p SideAvoidTurnTime:=0.72 \
  -p SideAvoidPassTime:=2.15 \
  -p SideAvoidReturnTime:=0.85 \
  -p SideAvoidRecoverLinear:=0.10 \
  -p SideAvoidRecoverAngular:=0.35 \
  -p SideAvoidRecoverTimeout:=3.5 \
  -p CenterAvoidLinear:=0.12 \
  -p CenterAvoidAngular:=0.90 \
  -p CenterAvoidTurnTime:=0.85 \
  -p CenterAvoidPassTime:=2.25 \
  -p CenterAvoidReturnTime:=0.95 \
  -p CenterAvoidRecoverLinear:=0.10 \
  -p CenterAvoidRecoverAngular:=0.35 \
  -p CenterAvoidRecoverTimeout:=3.5 &
CTRL_PID=$!

if [[ "${SHOW_WINDOW}" == "true" ]]; then
  echo "[SIL] Starting 2D LiDAR Sector Monitor (5-point detection threshold)..."
  python3 "${SCRIPT_DIR}/lidar_sector_viewer.py" --ros-args \
    -p ScanTopic:=/scan \
    -p StateTopic:=/obstacle_state \
    -p ResponseDist:=0.37 \
    -p MinRange:=0.15 \
    -p WarningThreshold:=4 \
    -p ShowWindow:=true \
    -p WindowPosX:="${LIDAR_X}" \
    -p WindowPosY:="${LIDAR_Y}" &
  VIEWER_PID=$!
fi

wait
