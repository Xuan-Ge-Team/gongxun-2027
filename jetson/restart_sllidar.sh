#!/usr/bin/env bash
# restart_sllidar.sh — 思岚 C1 雷达静默死自动恢复脚本（带 flock 防重入 + cp210x 自动找口 + timeout 6 防挂死）
set -u

exec 9>/tmp/restart_sllidar.lock
if ! flock -n 9; then
  echo "[restart_sllidar] 已有重启实例运行中，跳过本次重复触发"
  exit 0
fi

find_cp210x() {
  local dev name drv
  for dev in /dev/ttyUSB*; do
    [[ -e "$dev" ]] || continue
    name="$(basename "$dev")"
    if [[ -L "/sys/class/tty/$name/device/driver" ]]; then
      drv="$(basename "$(readlink -f "/sys/class/tty/$name/device/driver")")"
      if [[ "${drv,,}" == *"cp210"* ]]; then
        echo "$dev"
        return 0
      fi
    fi
  done
  return 1
}

LIDAR_PORT="${LIDAR_PORT:-$(find_cp210x || echo /dev/ttyUSB0)}"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f "$HOME/c1_ros2_ws_7be92e16/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$HOME/c1_ros2_ws_7be92e16/install/setup.bash"
fi

pkill -9 -f 'sllidar_nod[e]' 2>/dev/null || true
pkill -9 -f 'sllidar_c1_launch' 2>/dev/null || true
pkill -9 -f 'ros2 topic pub.*start_motor' 2>/dev/null || true
sleep 2

echo "[restart_sllidar] 重启思岚 C1 ($LIDAR_PORT)..."
nohup ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:="$LIDAR_PORT" > /tmp/sllidar_field_light.log 2>&1 &
sleep 5

# 所有 ROS2 客户端调用必须带 timeout 6，绝不允许无超时挂死堆积进程触发 oomd
timeout 6 ros2 service call /start_motor std_srvs/srv/Empty '{}' >/dev/null 2>&1 || \
  timeout 6 ros2 topic pub --once /start_motor std_msgs/msg/Empty '{}' >/dev/null 2>&1 || true

sleep 1
pgrep -af 'sllidar_nod[e]' | grep -v 'bash -c' | head -n 1 || true
