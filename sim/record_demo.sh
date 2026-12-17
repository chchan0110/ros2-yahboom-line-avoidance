#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
MEDIA_DIR="${REPO_DIR}/docs/media"
mkdir -p "${MEDIA_DIR}"

MP4_OUT="${MEDIA_DIR}/demo-avoidance.mp4"
GIF_OUT="${MEDIA_DIR}/demo-avoidance.gif"
PALETTE_TMP="/tmp/yahboom_sil_palette.png"

if ! command -v ffmpeg >/dev/null 2>&1; then
  echo "[ERROR] ffmpeg is not installed. Please install it first:"
  echo "  sudo apt update && sudo apt install -y ffmpeg"
  exit 1
fi

if [[ -z "${DISPLAY:-}" ]]; then
  echo "[ERROR] DISPLAY is not set. Run this script from your desktop terminal."
  exit 1
fi

source /opt/ros/humble/setup.bash

# Auto-detect primary monitor geometry (WxH+X+Y) for clean single-monitor capture
GEOM="$(xrandr --query 2>/dev/null | awk '/ connected primary/{for(i=1;i<=NF;i++) if($i ~ /^[0-9]+x[0-9]+\+[0-9]+\+[0-9]+$/){print $i; exit}}')"
if [[ -z "${GEOM}" ]]; then
  GEOM="$(xrandr --query 2>/dev/null | awk '/ connected/{for(i=1;i<=NF;i++) if($i ~ /^[0-9]+x[0-9]+\+[0-9]+\+[0-9]+$/){print $i; exit}}')"
fi
PW="${GEOM%%x*}"
REST="${GEOM#*x}"
PH="${REST%%+*}"
OFF="${REST#*+}"
PX="${OFF%%+*}"
PY="${OFF#*+}"

echo "============================================================"
echo "  ROS 2 Yahboomcar SIL One-Click Demo Recorder"
echo "  Capture Monitor : ${PW}x${PH} at +${PX},${PY} (DISPLAY=${DISPLAY})"
echo "  Output MP4      : ${MP4_OUT}"
echo "  Output GIF      : ${GIF_OUT}"
echo "============================================================"

SIM_PID=""
NODES_PID=""
FFMPEG_PID=""

stop_recording() {
  if [[ -n "${FFMPEG_PID}" ]] && kill -0 "${FFMPEG_PID}" 2>/dev/null; then
    echo "[REC] Stopping ffmpeg cleanly..."
    kill -INT "${FFMPEG_PID}" 2>/dev/null || true
    wait "${FFMPEG_PID}" 2>/dev/null || true
    FFMPEG_PID=""
  fi
}

cleanup() {
  stop_recording
  for pid in "${NODES_PID}" "${SIM_PID}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill -TERM "${pid}" 2>/dev/null || true
    fi
  done
  rm -f "${PALETTE_TMP}"
}
trap cleanup EXIT INT TERM

# Start Gazebo if not already running
if ! pgrep -f 'ign gazebo' >/dev/null 2>&1; then
  echo "[REC] Launching Gazebo Fortress..."
  "${SCRIPT_DIR}/launch_sim.sh" &
  SIM_PID=$!
  sleep 4
fi

echo ""
echo ">>> [준비 단계]"
echo ">>> 1) Gazebo 창이 왼쪽(~60%)에 열리고 자동으로 야붐카 3인칭 Follow 시점에 맞춰집니다."
echo ">>> 2) 필요하면 마우스 휠(줌) / 가운데 드래그(각도 회전)로 시점만 살짝 다듬어 주세요."
echo ">>> 3) 준비되면 [Enter]를 누르세요! (자동 녹화 + 3분할 창 + 주행 + 완주 시 자동 종료)"
read -r

echo "[REC] Starting ffmpeg screen capture (${PW}x${PH}+${PX},${PY})..."
ffmpeg -y -loglevel error \
  -video_size "${PW}x${PH}" \
  -framerate 30 \
  -f x11grab \
  -i "${DISPLAY}+${PX},${PY}" \
  -vf "scale=1920:-2" \
  -c:v libx264 -preset veryfast -crf 20 -pix_fmt yuv420p \
  "${MP4_OUT}" &
FFMPEG_PID=$!

sleep 1

echo "[REC] Starting control nodes + Camera BoundingBox + 2D LiDAR Sector Monitor..."
"${SCRIPT_DIR}/run_sil_nodes.sh" &
NODES_PID=$!

echo "[REC] Running SIL telemetry monitor (auto-stops when robot reaches Fail-Safe Stop)..."
python3 "${SCRIPT_DIR}/sil_report.py" || true

# Extra 1.5s buffer after Fail-Safe stop so viewer clearly sees the stop state
sleep 1.5
stop_recording

echo "[REC] Converting MP4 -> lightweight high-quality 2.5x speed README GIF..."
# 2.5x speed (setpts=0.4*PTS), 12fps, 960px wide, 2-pass palette for sharp HUD/LiDAR text
ffmpeg -y -loglevel error -i "${MP4_OUT}" \
  -vf "setpts=0.4*PTS,fps=12,scale=960:-1:flags=lanczos,palettegen=stats_mode=diff" \
  "${PALETTE_TMP}"

ffmpeg -y -loglevel error -i "${MP4_OUT}" -i "${PALETTE_TMP}" \
  -lavfi "setpts=0.4*PTS,fps=12,scale=960:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=3" \
  "${GIF_OUT}"

echo "============================================================"
echo "  [DONE] Recording & SIL Verification Complete!"
echo "  - Full Video : ${MP4_OUT}"
echo "  - README GIF : ${GIF_OUT}"
echo "  - SIL Chart  : ${MEDIA_DIR}/sil-verification-report.png"
echo "============================================================"
ls -lh "${MP4_OUT}" "${GIF_OUT}" "${MEDIA_DIR}/sil-verification-report.png"
