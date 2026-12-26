#!/usr/bin/env bash
# start_field_light.sh — A_FIELD_LIGHT 极简 3 进程一键启动脚本（无复杂桥、无锁死、不卡 Jetson）
#
# 进程结构（从 6 进程压到 3 进程，省一半以上内存）：
#   1. sllidar_node    — 思岚 C1 雷达驱动 (cp210x)
#   2. field_brain.py  — 一体化串口 + HSV/圆环视觉 + 雷达持久障碍/A*避障 (+ 可选 --web 8767 地图)
#   3. field_ui.py     — 极简无锁触屏界面（默认启动，传 --no-ui 可关）
#
# 用法:
#   bash start_field_light.sh                # 比赛默认：启动触屏 UI、关闭 8767 网页地图
#   bash start_field_light.sh --clear-map    # 换场/重摆障碍物时清空历史障碍
#   bash start_field_light.sh --web          # 显式开启 8767 网页地图（仅绑本机 127.0.0.1）
#   bash start_field_light.sh --no-web       # 关闭 8767 网页（默认）
#   bash start_field_light.sh --ui           # 启动触屏 field_ui.py（默认开启）
#   bash start_field_light.sh --no-ui        # 不启动触屏 field_ui.py
set -euo pipefail

VDIR="${VDIR:-$HOME/vision/Vision_test_20261029}"
CLEAR_FLAG=""
WEB_FLAG=""
START_UI=1

for arg in "$@"; do
  case "$arg" in
    --clear-map) CLEAR_FLAG="--clear-map" ;;
    --no-web)    WEB_FLAG="" ;;
    --web)       WEB_FLAG="--web" ;;
    --ui)        START_UI=1 ;;
    --no-ui)     START_UI=0 ;;
  esac
done

find_usb_by_driver() {
  local want="$1"
  local dev name drv
  for dev in /dev/ttyUSB*; do
    [[ -e "$dev" ]] || continue
    name="$(basename "$dev")"
    if [[ -L "/sys/class/tty/$name/device/driver" ]]; then
      drv="$(basename "$(readlink -f "/sys/class/tty/$name/device/driver")")"
      if [[ "${drv,,}" == *"${want,,}"* ]]; then
        echo "$dev"
        return 0
      fi
    fi
  done
  return 1
}

if [[ -z "${MCU_UART:-}" ]]; then
  MCU_UART="$(find_usb_by_driver ch341 || true)"
  # 自启防连错口：若 ch341 尚未载入，尝试免密加载本地 ko 并最多等待 15s；
  # 超时仍未见 ch341 则留空让 field_brain 持续等待（绝不回退 /dev/ttyUSB0 误连 cp210x 雷达口！）
  if [[ -z "$MCU_UART" && -f "$HOME/ch341_build/ch341.ko" ]]; then
    echo "[start_field_light] 未见 ch341，尝试自动加载 usbserial + ch341.ko..."
    sudo -n modprobe usbserial 2>/dev/null || true
    sudo -n insmod "$HOME/ch341_build/ch341.ko" 2>/dev/null || true
  fi
  for _w in $(seq 1 15); do
    [[ -n "$MCU_UART" ]] && break
    sleep 1
    MCU_UART="$(find_usb_by_driver ch341 || true)"
  done
  if [[ -z "$MCU_UART" ]]; then
    echo "[start_field_light][WARN] 暂未检测到 ch341，将由 field_brain 持续等待（绝不误连 cp210x）"
  fi
fi
if [[ -z "${LIDAR_PORT:-}" ]]; then
  LIDAR_PORT="$(find_usb_by_driver cp210x || echo /dev/ttyUSB0)"
fi
if [[ -z "${CAMERA_DEV:-}" ]]; then
  _first_vid="$(ls /dev/video* 2>/dev/null | head -n 1 || echo /dev/video0)"
  CAMERA_DEV="${_first_vid##*[!0-9]}"
  [[ "$CAMERA_DEV" =~ ^[0-9]+$ ]] || CAMERA_DEV=0
fi

detect_cam_usb_id() {
  local idx="$1" cur p
  [[ -e "/sys/class/video4linux/video${idx}/device" ]] || return 1
  cur="$(readlink -f "/sys/class/video4linux/video${idx}/device")"
  for _ in 1 2 3 4 5; do
    if [[ -f "$cur/idVendor" && -f "$cur/idProduct" ]]; then
      echo "$(tr '[:upper:]' '[:lower:]' < "$cur/idVendor"):$(tr '[:upper:]' '[:lower:]' < "$cur/idProduct")"
      return 0
    fi
    p="$(dirname "$cur")"
    [[ "$p" == "$cur" ]] && break
    cur="$p"
  done
  return 1
}

CAM_USB_ID="$(detect_cam_usb_id "$CAMERA_DEV" 2>/dev/null || echo unknown)"
echo "[start_field_light] 绑定: MCU_UART=$MCU_UART (ch341) | LIDAR=$LIDAR_PORT (cp210x) | CAM=$CAMERA_DEV (usb=$CAM_USB_ID)"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
fi
if [[ -f "$HOME/c1_ros2_ws_7be92e16/install/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "$HOME/c1_ros2_ws_7be92e16/install/setup.bash"
  set -u
fi

echo "[start_field_light] 清理旧桥与冗余进程..."
_KILL_PAT="vision_main.py|field_lidar_planner.py|field_grid_viewer.py|grid_viewer.py|field_brain.py"
pkill -f "$_KILL_PAT" 2>/dev/null || true
if [[ "$START_UI" -eq 1 ]]; then
  pkill -f "display_ui.py|field_ui.py" 2>/dev/null || true
fi
sleep 1
if pgrep -f "$_KILL_PAT" >/dev/null 2>&1; then
  pkill -9 -f "$_KILL_PAT" 2>/dev/null || true
  sleep 0.5
fi

NEED_LIDAR_START=0
if ! pgrep -f "sllidar_nod[e]" >/dev/null 2>&1; then
  NEED_LIDAR_START=1
elif ! timeout 6 ros2 topic echo --once /scan >/dev/null 2>&1; then
  echo "[start_field_light][WARN] sllidar_node 存活但 /scan 无数据流，强制重启思岚 C1..."
  pkill -9 -f "sllidar_nod[e]" 2>/dev/null || true
  pkill -9 -f "sllidar_c1_launch" 2>/dev/null || true
  sleep 1
  NEED_LIDAR_START=1
fi
if [[ "$NEED_LIDAR_START" -eq 1 ]]; then
  echo "[start_field_light] 启动思岚 C1 雷达 ($LIDAR_PORT)..."
  nohup ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:="$LIDAR_PORT" > /tmp/sllidar_field_light.log 2>&1 &
  sleep 4
  timeout 6 ros2 service call /start_motor std_srvs/srv/Empty '{}' >/dev/null 2>&1 || \
    timeout 6 ros2 topic pub --once /start_motor std_msgs/msg/Empty '{}' >/dev/null 2>&1 || true
fi

HSV_ARGS=()
if [[ -n "${HSV_PROFILE:-}" && -f "$HSV_PROFILE" ]]; then
  HSV_ARGS=(--hsv-profile "$HSV_PROFILE")
elif [[ "$CAM_USB_ID" == 0c45:* && -f "$VDIR/hsv_profile_0c45.json" ]]; then
  HSV_ARGS=(--hsv-profile "$VDIR/hsv_profile_0c45.json")
elif [[ "$CAM_USB_ID" == 0bda:* && -f "$VDIR/hsv_profile_0bda.json" ]]; then
  HSV_ARGS=(--hsv-profile "$VDIR/hsv_profile_0bda.json")
elif [[ -f "$VDIR/hsv_profile.json" ]]; then
  HSV_ARGS=(--hsv-profile "$VDIR/hsv_profile.json")
fi
if [[ ${#HSV_ARGS[@]} -eq 0 ]]; then
  echo "[start_field_light][ERROR] 未找到 HSV 颜色标定文件（hsv_profile*.json）且 HSV_PROFILE 未指定有效文件；必须先运行 color_detection.py 标定颜色后再发车！" >&2
  exit 1
fi

WD_ARGS=()
if [[ -n "${RESTART_LIDAR_SCRIPT:-}" && -f "$RESTART_LIDAR_SCRIPT" ]]; then
  WD_ARGS=(--lidar-watchdog-cmd "bash $RESTART_LIDAR_SCRIPT")
elif [[ -f "$VDIR/restart_sllidar.sh" ]]; then
  WD_ARGS=(--lidar-watchdog-cmd "bash $VDIR/restart_sllidar.sh")
elif [[ -f "$HOME/vision/restart_sllidar.sh" ]]; then
  WD_ARGS=(--lidar-watchdog-cmd "bash $HOME/vision/restart_sllidar.sh")
fi

NICE_CMD=()
if nice -n -5 true >/dev/null 2>&1; then
  NICE_CMD=(nice -n -5)
fi

LIDAR_OFF_X="${LIDAR_OFFSET_X:-0}"
LIDAR_OFF_Y="${LIDAR_OFFSET_Y:-0}"
CAM_W="${CAM_WIDTH:-1280}"
CAM_H="${CAM_HEIGHT:-720}"
CAM_PROF="${CAM_PROFILE:-auto}"

cd "$VDIR"
echo "[start_field_light] 启动一体化 field_brain.py (cam=${CAM_W}x${CAM_H} prof=${CAM_PROF}/${CAM_USB_ID}, web=${WEB_FLAG:-off}, lidar_off=${LIDAR_OFF_X},${LIDAR_OFF_Y}mm)..."
nohup "${NICE_CMD[@]}" python3 field_brain.py \
  --uart "$MCU_UART" \
  --camera "$CAMERA_DEV" \
  --cam-profile "$CAM_PROF" \
  --cam-width "$CAM_W" \
  --cam-height "$CAM_H" \
  --robot-radius-mm 150 \
  --lidar-yaw-offset 90 \
  --lidar-offset-x "$LIDAR_OFF_X" \
  --lidar-offset-y "$LIDAR_OFF_Y" \
  $CLEAR_FLAG \
  $WEB_FLAG \
  "${HSV_ARGS[@]}" \
  "${WD_ARGS[@]}" \
  > /tmp/field_brain.log 2>&1 &

if [[ "$START_UI" -eq 1 ]]; then
  export DISPLAY="${DISPLAY:-:0}"
  echo "[start_field_light] 启动极简触屏 field_ui.py (DISPLAY=$DISPLAY)..."
  nohup python3 field_ui.py > /tmp/field_ui.log 2>&1 &
fi

sleep 2
FAIL=0
if ! pgrep -f "field_brain.py" >/dev/null 2>&1; then
  echo "[start_field_light][ERROR] field_brain.py 未存活！日志末尾："
  tail -n 20 /tmp/field_brain.log 2>/dev/null || true
  FAIL=1
fi
if [[ "$START_UI" -eq 1 ]] && ! pgrep -f "field_ui.py" >/dev/null 2>&1; then
  echo "[start_field_light][ERROR] field_ui.py 未存活！日志末尾："
  tail -n 20 /tmp/field_ui.log 2>/dev/null || true
  FAIL=1
fi

echo "=== 运行进程 ==="
pgrep -af "sllidar_node|field_brain|field_ui" | grep -v "bash -c" || true
echo "=== Jetson 内存与负载 ==="
free -h 2>/dev/null || true
uptime 2>/dev/null || true
if [[ -n "$WEB_FLAG" ]]; then
  echo "=== 8767 实时地图（仅本机）: http://127.0.0.1:8767 ==="
fi
exit "$FAIL"
