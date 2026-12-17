#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash

export IGN_GAZEBO_RESOURCE_PATH="${SCRIPT_DIR}:${SCRIPT_DIR}/models:${IGN_GAZEBO_RESOURCE_PATH:-}"

HEADLESS=""
GUI_ARGS="--gui-config ${SCRIPT_DIR}/gui.config"
if [[ "${1:-}" == "--headless" ]]; then
  HEADLESS="-s"
  GUI_ARGS=""
fi

cleanup() {
  if [[ -n "${BRIDGE_PID:-}" ]]; then
    kill "${BRIDGE_PID}" 2>/dev/null || true
  fi
  if [[ -n "${GZ_PID:-}" ]]; then
    kill "${GZ_PID}" 2>/dev/null || true
  fi
  pkill -P $$ 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[SIL] Starting ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="${SCRIPT_DIR}/bridge.yaml" &
BRIDGE_PID=$!

echo "[SIL] Starting Gazebo Fortress (room_line_avoidance.sdf)..."
ign gazebo -r ${HEADLESS} ${GUI_ARGS} "${SCRIPT_DIR}/worlds/room_line_avoidance.sdf" &
GZ_PID=$!

if [[ -z "${HEADLESS}" && "${FOLLOW_CAR:-1}" == "1" ]]; then
  # Auto-attach close 3rd-person follow camera to yahboomcar once GUI is ready
  (
    sleep 4
    ign service -s /gui/follow --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean --timeout 3000 --req 'data: "yahboomcar"' >/dev/null 2>&1 || true
    ign service -s /gui/follow/offset --reqtype ignition.msgs.Vector3d --reptype ignition.msgs.Boolean --timeout 3000 --req 'x: -0.68, y: -0.20, z: 0.52' >/dev/null 2>&1 || true
  ) &
fi

wait "${GZ_PID}"
