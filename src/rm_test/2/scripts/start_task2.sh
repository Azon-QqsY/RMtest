#!/usr/bin/env bash
# 一键打开相机画面（中期考核算法第 2 题）
#
#   ./scripts/start_task2.sh
#   ./scripts/start_task2.sh --ros-args -p record_path:=/tmp/demo.mp4
#
# 它会：
#   1. 检查 rm_test 有没有编过，没编过就现编；
#   2. 看 /camera/image_raw 是否已经在发布：没有就先起 robomini_sim 并等它出话题；
#   3. 打开显示窗口；按 q 或 Esc 退出时，把这次起的仿真一起收掉。
#
# 环境路径不在这台机器默认位置时，用环境变量覆盖：
#   ROS_SETUP  SIM_SETUP  WS_SETUP  TOPIC
#
# 仓库根目录就是 colcon 工作空间：包在 src/rm_test，构建产物在 install/。

# 不用 set -u：ROS 2 的 setup.bash 会引用未定义变量
set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 本脚本在 src/rm_test/2/scripts/ 下：往上找到仓库根（含 .git 或 src/rm_test 的那一层），
# 仓库根就是 colcon 工作空间。
find_ws_dir() {
  local d="$HERE"
  while [ "$d" != "/" ]; do
    if [ -d "$d/.git" ] || { [ -d "$d/src/rm_test" ] && [ -f "$d/README.md" ]; }; then
      printf '%s\n' "$d"
      return 0
    fi
    d="$(dirname "$d")"
  done
  return 1
}
WS_DIR="$(find_ws_dir)" || { printf '\033[1;31m[task2]\033[0m 找不到仓库根目录，用 WS_SETUP 手动指定\n' >&2; exit 1; }

ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
# 仿真工作空间：优先用外部 clone 好的 ~/robomini_sim；
# 没有的话再找本仓库里那份 vendored 副本（robomini_sim/，需先自行编译一次，见 README）
SIM_SETUP="${SIM_SETUP:-$HOME/robomini_sim/ros2_ws/install/setup.bash}"
if [ ! -f "$SIM_SETUP" ] && [ -f "$WS_DIR/robomini_sim/ros2_ws/install/setup.bash" ]; then
  SIM_SETUP="$WS_DIR/robomini_sim/ros2_ws/install/setup.bash"
fi
WS_SETUP="${WS_SETUP:-$WS_DIR/install/setup.bash}"
TOPIC="${TOPIC:-/camera/image_raw}"

say() { printf '\033[1;36m[task2]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[task2]\033[0m %s\n' "$*" >&2; exit 1; }

[ -f "$ROS_SETUP" ] || die "找不到 ROS 2：$ROS_SETUP"
# shellcheck disable=SC1091
source "$ROS_SETUP"

BIN="$WS_DIR/install/rm_test/lib/rm_test/camera_display_node"

# 什么时候需要重编：没编过、没有可执行文件、或者源码比可执行文件新。
# 最后一条专治「改了代码忘了 colcon build，跑的还是旧二进制」——这道题最常见的坑之一。
need_build() {
  [ -f "$WS_SETUP" ] || return 0
  [ -f "$BIN" ] || return 0
  [ -n "$(find "$WS_DIR/src" "$WS_DIR/CMakeLists.txt" -newer "$BIN" -print -quit 2>/dev/null)" ]
}

if need_build; then
  say "检测到源码比编译产物新（或还没编过），先 colcon build …"
  ( cd "$WS_DIR" && colcon build ) || die "编译失败"
fi
# shellcheck disable=SC1090
source "$WS_SETUP"

SIM_PID=""
cleanup() {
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
trap cleanup EXIT INT TERM

topic_ready() { ros2 topic list 2>/dev/null | grep -qx "$TOPIC"; }

if topic_ready; then
  say "$TOPIC 已经在发布，直接用现成的仿真。"
else
  [ -f "$SIM_SETUP" ] || die "找不到仿真工作空间：$SIM_SETUP（先按 README 编译 robomini_sim）"
  say "启动 robomini_sim（无头）…"
  # setsid 起一个独立进程组，退出时能整组收掉；子进程不抢本终端
  ( source "$SIM_SETUP"; exec setsid ros2 launch robomini_sim sim.launch.py ) \
    < /dev/null > /tmp/robomini_sim.log 2>&1 &
  SIM_PID=$!

  say "等 $TOPIC 出现（最多 40 秒，日志 /tmp/robomini_sim.log）…"
  for _ in $(seq 1 80); do
    topic_ready && break
    kill -0 "$SIM_PID" 2>/dev/null || die "仿真进程退出了，看 /tmp/robomini_sim.log"
    sleep 0.5
  done
  topic_ready || die "40 秒内没等到 $TOPIC，看 /tmp/robomini_sim.log"
  say "相机话题已就绪。"
fi

say "打开显示窗口（q / Esc 退出）…"
ros2 run rm_test camera_display_node "$@"
