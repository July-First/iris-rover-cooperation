#!/usr/bin/env bash
# run_coop.sh —— 一键启动「陆空协同」全套(P3)。
#
#   1) MicroXRCEAgent (uXRCE-DDS)
#   2) PX4 SITL + iris + rover(iris_rover_coop world, HEADLESS, 日志过滤防撑爆磁盘)
#   3) 等 rover 插件 + iris uXRCE 就绪
#   4) ros2 launch offboard_control coop.launch.py "$@"   (rover_drive + follower + viz + rviz)
#
# Ctrl-C 或脚本退出时自动清理所有子进程。
#
# 用法:
#   ./run_coop.sh                      # 全套 + RViz (gazebo 无画面 headless)
#   GUI=1 ./run_coop.sh                # 打开 gazebo 画面窗口(gzclient)
#   ./run_coop.sh rviz:=false          # 无显示器, 关 RViz
#   ./run_coop.sh follow:=false        # 只驱动+可视化, 不让 iris 起飞
#   PX4_DIR=~/PX4-Autopilot WS_DIR=~/multi_agent_ws ./run_coop.sh
#
# 画面:
#   - 默认 HEADLESS(只跑物理, 无窗口)—— 省 CPU、磁盘安全。
#   - GUI=1 打开 gazebo 画面。需要有图形界面($DISPLAY 非空)。GUI 渲染会和 PX4
#     lockstep 抢 CPU, 弱机可能拖慢物理步进。
#
# 注意: 不用 `set -u` —— ROS 的 setup.bash 引用了未定义变量, 会被 -u 误杀。

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WS_DIR="${WS_DIR:-$HOME/multi_agent_ws}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WORLD="${PX4_SITL_WORLD:-iris_rover_coop}"
XRCE_PORT="${XRCE_PORT:-8888}"
SITL_LOG="${SITL_LOG:-/tmp/coop_sitl.log}"
AGENT_LOG="${AGENT_LOG:-/tmp/coop_agent.log}"
READY_TIMEOUT="${READY_TIMEOUT:-180}"   # 等 SITL 就绪的秒数上限
GUI="${GUI:-0}"                         # 1=打开 gazebo 画面(gzclient); 0=headless

PIDS=()
cleanup() {
  echo
  echo "[run_coop] 清理子进程..."
  # 先杀我们记录的 PID, 再兜底按名字杀
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -INT "$p" 2>/dev/null; done
  sleep 1
  pkill -INT -f "ros2 launch offboard_control" 2>/dev/null
  pkill -9 -f gzserver 2>/dev/null
  pkill -9 -f gzclient 2>/dev/null
  pkill -9 -x px4 2>/dev/null
  pkill -9 -x MicroXRCEAgent 2>/dev/null
  echo "[run_coop] 完成。"
}
trap cleanup INT TERM EXIT

# ---------- 0. 环境检查 ----------
[ -f "$ROS_SETUP" ] || { echo "找不到 $ROS_SETUP"; exit 1; }
[ -d "$PX4_DIR" ]  || { echo "找不到 PX4_DIR=$PX4_DIR"; exit 1; }
[ -f "$WS_DIR/install/setup.bash" ] || { echo "ws 未编译: $WS_DIR/install/setup.bash 不存在 (先 colcon build)"; exit 1; }
# shellcheck disable=SC1090
source "$ROS_SETUP"

# ---------- 1. uXRCE-DDS Agent ----------
if pgrep -x MicroXRCEAgent >/dev/null 2>&1; then
  echo "[run_coop] MicroXRCEAgent 已在运行, 复用。"
else
  echo "[run_coop] 启动 MicroXRCEAgent (udp4 -p $XRCE_PORT)..."
  MicroXRCEAgent udp4 -p "$XRCE_PORT" >"$AGENT_LOG" 2>&1 &
  PIDS+=("$!")
fi

# ---------- 2. PX4 SITL (日志过滤) ----------
# GUI 模式: 必须让 HEADLESS 为「空」才会拉起 gzclient。
# 注意 sitl_run.sh 判的是 `[[ -n "$HEADLESS" ]]`(非空即不开 GUI), 所以
# HEADLESS=0 仍会被当成「开启 headless」—— GUI 模式必须彻底 unset HEADLESS。
if [ "$GUI" = "1" ]; then
  if [ -z "$DISPLAY" ]; then
    echo "[run_coop] ⚠ GUI=1 但 \$DISPLAY 为空(无图形界面), 画面可能开不出来。"
    echo "[run_coop]   纯 SSH 请用 'ssh -X', 或改回 headless (不设 GUI=1)。"
  fi
  echo "[run_coop] 启动 PX4 SITL (world=$WORLD, GUI 画面开)..."
else
  echo "[run_coop] 启动 PX4 SITL (world=$WORLD, HEADLESS 无画面)..."
fi
rm -f "$PX4_DIR"/build/px4_sitl_default/rootfs/parameters*.bson 2>/dev/null
rm -rf "$PX4_DIR"/build/px4_sitl_default/rootfs/0 "$PX4_DIR"/build/px4_sitl_default/rootfs/1 2>/dev/null
: >"$SITL_LOG"
(
  cd "$PX4_DIR" || exit 1
  export ROS_VERSION=2 PX4_SITL_WORLD="$WORLD"
  # GUI=1 -> 不设 HEADLESS(空)才出画面; 否则 HEADLESS=1 纯物理。
  if [ "$GUI" = "1" ]; then unset HEADLESS; else export HEADLESS=1; fi
  # 默认 gazebo GUI 会挂 libgazebo_user_camera_plugin.so 把镜头锁在 iris 上,
  # iris 一爬升/跟随镜头就跟丢。设 PX4_NO_FOLLOW_MODE=1 用固定自由视角。
  # 想恢复跟随相机就把这行注释掉(或外部传 FOLLOW_CAM=1)。
  [ "$FOLLOW_CAM" = "1" ] || export PX4_NO_FOLLOW_MODE=1
  # gazebo+ROS 刷屏 50MB+, 必须过滤, 只留关键行
  stdbuf -oL -eL make px4_sitl gazebo-classic </dev/null 2>&1 \
    | stdbuf -oL grep -aE "Publishing odom transforms|Simulator connected|uxrce_dds_client|Ready for takeoff|ERROR|FATAL" \
    >>"$SITL_LOG"
) &
PIDS+=("$!")

# ---------- 3. 等就绪 ----------
echo "[run_coop] 等 rover 插件 + iris uXRCE 就绪 (≤${READY_TIMEOUT}s)..."
t=0
while :; do
  if grep -qaE "Publishing odom transforms" "$SITL_LOG" 2>/dev/null \
     && grep -qaE "uxrce_dds_client" "$SITL_LOG" 2>/dev/null; then
    echo "[run_coop] SITL 就绪。"
    break
  fi
  if ! pgrep -f "make px4_sitl" >/dev/null 2>&1 && ! pgrep -x gzserver >/dev/null 2>&1; then
    echo "[run_coop] SITL 进程提前退出, 看 $SITL_LOG"; exit 1
  fi
  t=$((t+2)); sleep 2
  [ "$t" -ge "$READY_TIMEOUT" ] && { echo "[run_coop] 等待超时, 看 $SITL_LOG"; exit 1; }
done
sleep 2   # 给 uXRCE 话题注册一点时间

# ---------- 4. ros2 launch (前台) ----------
# shellcheck disable=SC1091
source "$WS_DIR/install/setup.bash"
echo "[run_coop] ros2 launch offboard_control coop.launch.py $*"
ros2 launch offboard_control coop.launch.py "$@"
