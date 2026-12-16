#!/usr/bin/env bash
# 一键跑第 3/4 题：起仿真（必要时现编）→ 开相机窗口 → 跑 rune_vision（识别→瞄准→开火）。
#
#   ./scripts/start_task4.sh              默认：无头仿真 + 相机窗口 + 击打程序
#   ./scripts/start_task4.sh --no-camera  不开相机窗口（纯看日志）
#   ./scripts/start_task4.sh --no-sim     复用已经在跑的仿真，不重复起
#   ./scripts/start_task4.sh --help
#
# 退出方式：在终端按 Ctrl+C（或关掉窗口），本次起的仿真/相机窗口会一起收掉。
# 日志：仿真 /tmp/robomini_sim.log，相机 /tmp/camera_viewer.log

set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"

say() { printf '\033[1;36m[task4]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[task4]\033[0m %s\n' "$*" >&2; exit 1; }

WITH_CAMERA=1
WITH_SIM=1
for arg in "$@"; do
  case "$arg" in
    --no-camera) WITH_CAMERA=0 ;;
    --no-sim)    WITH_SIM=0 ;;
    -h|--help)   sed -n '2,11p' "$0"; exit 0 ;;
    *) die "未知参数：$arg" ;;
  esac
done

ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
SIM_SETUP="${SIM_SETUP:-$HOME/robomini_sim/ros2_ws/install/setup.bash}"
if [ ! -f "$SIM_SETUP" ] && [ -f "$ROOT/robomini_sim/ros2_ws/install/setup.bash" ]; then
  SIM_SETUP="$ROOT/robomini_sim/ros2_ws/install/setup.bash"
fi

[ -f "$ROS_SETUP" ] || die "找不到 ROS 2：$ROS_SETUP"
# shellcheck disable=SC1091
source "$ROS_SETUP"

BIN="$ROOT/install/rune_vision/lib/rune_vision/rune_vision"
need_build() {
  [ -f "$ROOT/install/setup.bash" ] || return 0
  [ -f "$BIN" ] || return 0
  [ -n "$(find "$ROOT/src" -newer "$BIN" -print -quit 2>/dev/null)" ]
}

[ -f "$SIM_SETUP" ] || die "找不到仿真工作空间：$SIM_SETUP（先按 README 编译 robomini_sim，它提供 robomini_interfaces）"

if need_build; then
  say "检测到源码比产物新（或还没编过），先 colcon build …"
  ( cd "$ROOT" && source "$SIM_SETUP" && colcon build ) || die "编译失败"
fi
# shellcheck disable=SC1091
source "$SIM_SETUP"
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash" || die "没有 install/setup.bash，先 colcon build"

SIM_PID=""
CAM_PID=""
cleanup() {
  if [ -n "$CAM_PID" ] && kill -0 "$CAM_PID" 2>/dev/null; then
    kill -INT -- "-$CAM_PID" 2>/dev/null || kill -INT "$CAM_PID" 2>/dev/null
  fi
  if [ -n "$SIM_PID" ] && kill -0 "$SIM_PID" 2>/dev/null; then
    say "关闭这次起的仿真（pid $SIM_PID）…"
    kill -INT -- "-$SIM_PID" 2>/dev/null || kill -INT "$SIM_PID" 2>/dev/null
    for _ in $(seq 1 20); do
      kill -0 "$SIM_PID" 2>/dev/null || break
      sleep 0.25
    done
    kill -KILL -- "-$SIM_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM HUP

topic_ready() { ros2 topic list 2>/dev/null | grep -qx "/camera/image_raw"; }

if [ "$WITH_SIM" = 1 ]; then
  if topic_ready; then
    say "/camera/image_raw 已经在发布，复用现成的仿真。"
  else
    say "启动 robomini_sim（无头）…"
    ( source "$SIM_SETUP"; exec setsid ros2 launch robomini_sim sim.launch.py ) \
      < /dev/null > /tmp/robomini_sim.log 2>&1 &
    SIM_PID=$!
    say "等 /camera/image_raw 就绪（最多 40 秒，日志 /tmp/robomini_sim.log）…"
    for _ in $(seq 1 80); do
      topic_ready && break
      kill -0 "$SIM_PID" 2>/dev/null || die "仿真进程退出了，看 /tmp/robomini_sim.log"
      sleep 0.5
    done
    topic_ready || die "40 秒内没等到 /camera/image_raw，看 /tmp/robomini_sim.log"
    say "相机话题已就绪。"
  fi
fi

if [ "$WITH_CAMERA" = 1 ]; then
  if [ -n "${DISPLAY:-}" ]; then
    say "打开相机窗口 camera_viewer（窗口里按 q 关）…"
    ( exec setsid ros2 run camera_viewer camera_viewer ) \
      < /dev/null > /tmp/camera_viewer.log 2>&1 &
    CAM_PID=$!
  else
    say "没有图形会话（DISPLAY 为空），跳过相机窗口。"
  fi
fi

say "运行 rune_vision：识别 → 瞄准 → 自动开火。按 Ctrl+C 结束（仿真会一起关）。"
ros2 run rune_vision rune_vision
