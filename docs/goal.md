# 陆空协同：rover 切换到 ROS 2 路线 — 续作任务清单

> 目标：让 PX4 + iris（空中，PX4 路线）与 rover（地面，ROS 2 路线）在**同一个 Gazebo 世界**里共存，rover 通过 `/rover/cmd_vel` 接收 Twist 控制。

---

## 0. 关键环境约束（不能动）

- PX4 锁定在 `v1.14.4` + `gazebo-classic 11.10.2`，不可升级。原因见 `~/.claude/projects/-home-ros-PX4-Autopilot/memory/px4-pinned-1-14-gazebo-classic.md`
- ROS 2：Humble
- `libgazebo_ros_ackermann_drive.so` 路径：`/opt/ros/humble/lib/`
- `sitl_run.sh` 第 54–58 行：当 `$ROS_VERSION=2` 时自动启用 `libgazebo_ros_init.so` + `libgazebo_ros_factory.so`（这是 `/spawn_entity` 服务的前提）
- `sitl_run.sh` 第 95–101 行：`PX4_SITL_WORLD` 环境变量可指定 world 文件

---

## 1. 已完成

### Task 1 ✅ — 新 rover 模型（rover_ros2）
- 路径：`Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/rover_ros2/`
- 由 `models/rover/` 拷贝而来，删掉 `.jinja` 和 `.last_generated`
- SDF 文件 `rover_ros2.sdf`（约 896 行）已做以下改动：
  - 删除 5 个 PX4 插件：`barometer_plugin` / `groundtruth_plugin` / `magnetometer_plugin` / `mavlink_interface` / `gazebo_imu_plugin`
  - 删除 `gps` include 块和 `gps_joint`
  - 末尾追加 `gazebo_ros_ackermann_drive` 插件（命名空间 `/rover`）
- `model.config`：name = "Polaris Ranger XP900 (ROS2)"，sdf ref = `rover_ros2.sdf`
- `gz sdf -k rover_ros2.sdf` 校验通过

**独立验证（已通过）**：单独跑 gzserver，`ros2 topic pub /rover/cmd_vel ...`，3 s 后 odom x≈3.75 y≈1.60 ✓

### Task 2 ✅ 完成（2026-05-29 解决）— 共存 world + rover 受 cmd_vel 控制
- 路径：`Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/iris_rover_coop.world`
- 内容：sun + ground_plane + asphalt_plane + `<include>model://rover_ros2 pose=3 0 0.3 name=rover</include>` + physics
- **验证通过**：单终端 `ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop HEADLESS=1 make px4_sitl gazebo-classic`
  起 PX4+iris+rover；`ros2 topic pub /rover/cmd_vel {linear.x:2.0, angular.z:0.3}` → rover 行驶并转弯，
  odom twist 有限跟踪，gz 真值位姿 (3.95, 1.35) 非零非 NaN；零指令干净停车；PX4「Ready for takeoff!」。

#### 之前的两个坑 + 真正的根因（重要）
1. **原始 world-include「pose 不生效/不动」其实是误诊**：当时依赖 `gz model -m rover -p`，
   但该子命令对存在的模型也会返回 `0 0 0`（不可靠！）。要用 `gz model -m rover -i` 或
   `gz topic -e /gazebo/default/pose/info`（权威），或直接看 `/rover/odom`。
2. **goal.md 原推荐的「后置 spawn_entity」方案不可行**：`libgazebo_ros_ackermann_drive` 在
   `Load()` 里**从 link 世界位姿自动计算 wheel separation/radius，且无 SDF 覆盖标签**。
   runtime spawn 时 Load() 在 link 就位前执行 → separation=0 → odom 永久 NaN。
   **必须让 rover 随 world 启动加载**（link 先就位再 Load 插件）。
3. **真正的 NaN 根因**：demo 默认增益（steering P=1500, linear P=1000）是给精细物理
   （1ms step, ~50 iters）用的。PX4 SITL 用 lockstep + 粗糙 4ms step，高 P 在 step 指令
   （如 2 m/s）瞬间产生巨大力矩 → ODE 求解器发散 → 轮子 joint 速度炸成 NaN → 污染插件
   odom（twist 锁死 NaN）→ rover 冻结。小指令（≤0.5）能动，大指令必炸。
   **修复 = 降低 PID 增益**：`models/rover_ros2/rover_ros2.sdf` 里 steering 1500→300、
   linear 1000→150、所有 D 改 0（PID 微分除以 dt）。world 的 `<iters>` 也 10→100（锦上添花）。
   `max_step_size` 保持 0.004 不动（lockstep 时序依赖它）。

---

## 2. 当前阻塞与排查方向

`gz model -m rover -p` 返回 `0 0 0 0 -0 0`（应是 `3 0 0.3`）。
`gz model -m rover -i` 看到 joint 带 `rover::` 前缀。

**怀疑**：world `<include>` 的命名作用域让 ackermann_drive 拿到的 joint 名变成 `rover::front_left_wheel_joint`，而插件配置里写的是 `front_left_wheel_joint`，找不到 joint → 不施加力 → 物理上 rover 静止在原点附近。

---

## 3. ⛔ 已废弃方案：「PX4 启动后再 spawn」（不要用，见 Task 2 完成记录第 2 点）

> 此方案会触发 ackermann 插件几何自动计算的 NaN（runtime spawn → wheel separation=0）。
> 正确做法是把 rover 写进 world 随启动加载。以下内容仅作历史记录保留。

### （历史）改用「PX4 启动后再 spawn」

放弃 world 内 include rover 的方式，让 PX4 自己起一个**只含 iris**的 world，rover 用 `gazebo_ros` 的 `spawn_entity.py` 后置注入。Task 1 验证时就是这种方式跑通的。

### 步骤 A：去掉 world 里的 rover include

把 `worlds/iris_rover_coop.world` 改回**纯净 world**（不包含 rover）。删除第 14–20 行的 include 块即可，保留 sun / ground_plane / asphalt_plane / physics。

```xml
<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://asphalt_plane</uri></include>
    <physics name='default_physics' default='0' type='ode'>
      <!-- 保留原 physics 块 -->
    </physics>
  </world>
</sdf>
```

### 步骤 B：三终端启动顺序

**终端 1 — PX4 + iris + gazebo_ros 插件**
```bash
cd ~/PX4-Autopilot
export ROS_VERSION=2          # 关键：触发 sitl_run.sh 启用 ros_init / ros_factory
export PX4_SITL_WORLD=iris_rover_coop
make px4_sitl gazebo-classic
```
> 启动前先确认 `build/px4_sitl_default/rootfs/parameters*.bson` 没有残留旧机型参数（之前踩过的坑）。如果不放心：
> ```bash
> rm -f build/px4_sitl_default/rootfs/parameters*.bson
> rm -rf build/px4_sitl_default/rootfs/0 build/px4_sitl_default/rootfs/1
> ```

**终端 2 — spawn rover**
```bash
source /opt/ros/humble/setup.bash
ros2 run gazebo_ros spawn_entity.py \
  -entity rover \
  -file /home/ros/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/rover_ros2/rover_ros2.sdf \
  -x 3 -y 0 -z 0.3
```

**终端 3 — 测试 cmd_vel**
```bash
source /opt/ros/humble/setup.bash
# 前进 + 轻微转弯
ros2 topic pub -r 10 /rover/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 2.0}, angular: {z: 0.3}}"

# 另开窗口看 odom
ros2 topic echo /rover/odom --once
gz model -m rover -p   # 看世界坐标
```

### 验证标准
- `gz model -m rover -p` 输出非零 x（rover 在动）
- `/rover/odom` 的 pose.position 与 spawn 起点 `(3, 0, 0.3)` 接近，cmd_vel 后开始变化
- PX4 控制台 `commander takeoff` 能让 iris 起飞，互不干扰

---

## 4. 如果步骤 B 仍不动，回退排查清单

1. **确认 ros_factory 已加载**：终端 1 启动日志里应有 `[gazebo_ros_factory]: Advertise gazebo factory service`
2. **检查 ackermann_drive 节点是否起来**：`ros2 node list | grep ackermann`，正常应有 `/ackermann_drive`
3. **看插件警告**：`ros2 node info /ackermann_drive`，若它的 subscriber 是 `/rover/cmd_vel` 就正确
4. **joint 名核对**：`gz model -m rover -i | grep joint`，确认插件配置中的 joint 名（`front_left_wheel_joint` 等）能在列表里找到（不带前缀）
5. **time source**：`ros2 param get /ackermann_drive use_sim_time` 必须是 `True`
6. **手动施力测试**：`gz joint -m rover -j front_left_wheel_joint --vel 5 --fmax 100`，如果车能动说明物理/joint 名 OK，问题只在插件 ↔ ros 通讯

---

## 5. 协同闭环 ✅ 已完成（2026-05-30，P0+P1）

`~/multi_agent_ws/src/offboard_control/` 两个节点已从旧的「双 PX4」路线改成 ROS 2 路线并验证：
- **`multi_follower.py`**：iris 走 PX4 uXRCE-DDS（OffboardControlMode + TrajectorySetpoint + VehicleCommand）；
  订阅 `/rover/odom`（ENU 世界坐标）→ ENU→NED + 减 iris 出生点偏移 → 发 iris 跟随点。
- **`rover_drive.py`**：发 `geometry_msgs/Twist` 到 `/rover/cmd_vel`，朝向控制巡逻正方形，
  限幅 linear≤1.5 / angular≤0.3（安全范围，见 debug1.md）。

### 验证通过的启动方式（单机 SITL，4 步）
```bash
# 1. uXRCE-DDS agent
MicroXRCEAgent udp4 -p 8888
# 2. SITL（iris 实例0 + rover 随 world 加载）；日志务必过滤，否则 50MB+ 刷屏撑爆磁盘
cd ~/PX4-Autopilot
rm -f build/px4_sitl_default/rootfs/parameters*.bson
ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop HEADLESS=1 make px4_sitl gazebo-classic
# 3. 驱动 rover 巡逻
source ~/multi_agent_ws/install/setup.bash
ros2 run offboard_control rover_drive --ros-args -p square_side:=8.0
# 4. iris 跟随（单机实例0 -> px4_ns 空、sys_id 1；iris 出生点实测 (1.01,0.98)）
ros2 run offboard_control multi_follower --ros-args \
  -p px4_ns:="''" -p uav_sys_id:=1 -p iris_origin_enu:="[1.01, 0.98]" -p follow_altitude:=5.0
```
**验证结果**：iris 解锁→Offboard→爬到 5m，世界 (x,y) 实时追平移动中的 rover（水平差 ~0.1m）。

### 关键坑（写进了 debug1.md / 记忆）
- `/rover/odom` 给的是 **世界 ENU 坐标**（≈gz 真值），不是相对 spawn 的位移 → follower 直接用它减 iris 出生点。
- gazebo odom 是 **RELIABLE+VOLATILE**，订阅不能用 PX4 的 TRANSIENT_LOCAL（durability 不兼容会收不到）。
- 空命名空间参数要写 `px4_ns:="''"`（裸 `''` 会被 shell 吃掉导致 rcl 解析失败）。

### P2 ✅ 已完成（2026-05-30）— ground-truth 里程计，跟随无漂移
- `rover_ros2.sdf` 加了 `libgazebo_ros_p3d` 插件 → 发 `/rover/ground_truth/odom`
  （body=base_link, frame=world, ENU 世界坐标, 无漂移, 与 gz 真值逐位吻合）。
- `multi_follower.py` 默认订阅改成 `/rover/ground_truth/odom`（想看轮速漂移可 `-p rover_odom_topic:=/rover/odom`）。
- 验证：rover 巡逻时 iris 水平跟随误差收敛到 ~4cm（之前轮速 odom 激进驾驶能漂 6m）。
- `/rover/odom`（轮速）保留作「真实传感器」演示。

### P5(部分）✅ 已完成（2026-05-30）— RViz 轨迹可视化
- 新增节点 `viz_trajectories.py`：把 rover(`/rover/ground_truth/odom`，world ENU)与
  iris(`/fmu/out/vehicle_local_position`，NED→ENU+iris出生点偏移)统一到 `world` 系，
  发布 `/viz/rover_path`、`/viz/iris_path`(nav_msgs/Path) 和 `/viz/markers`
  (两个位置球 + "rover"/"iris" 文字 + 黄色「跟随连线」)，并广播 static TF `map->world`。
- 新增 `rviz/coop.rviz`(fixed frame=world) + `launch/coop.launch.py`。
- **一键启动**(前置: 先起 agent + SITL)：
  ```bash
  source ~/multi_agent_ws/install/setup.bash
  ros2 launch offboard_control coop.launch.py            # rover_drive+follower+viz+rviz
  # 无显示器: ros2 launch offboard_control coop.launch.py rviz:=false
  ```
  launch 用 `parameters=[{...}]` 传参，避免了裸 `''` / 数组的 shell 引号坑。
- 验证(headless)：三 Path/Marker 话题正确发布，iris 轨迹 NED→ENU 变换与 gz 真值一致(z≈5)。
  RViz 渲染需在有显示器的机器上跑。

### P3 ✅ 已完成（2026-05-30）— 一键启动整套
- 新增 `scripts/run_coop.sh`：编排 agent → SITL(world=iris_rover_coop, HEADLESS, 日志过滤防撑爆) →
  等就绪(grep `Publishing odom transforms` + `uxrce_dds_client`) → `ros2 launch coop.launch.py "$@"`。
  退出时 `trap` 清理所有子进程(agent/px4/gzserver/launch)。
- **一条命令跑全套**：
  ```bash
  ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh            # 全套 + RViz
  ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh rviz:=false # 无显示器
  # 参数透传给 launch: follow:=false / drive:=false / square_side:=10.0 ...
  ```
  Ctrl-C 干净收尾。验证：iris 自动解锁→Offboard→爬 5m，3 个 `/viz/*` 话题在线，退出全清。
- 坑：脚本**不能用 `set -u`**（ROS 的 setup.bash 引用未定义变量会被误杀）。

### P4 ✅ 已完成（2026-05-30）— 防撞
- **world**：rover 出生点 `3 0` → `6 0`，与 iris 出生点(约 1.0 0.98)相距约 5 m，避免启动相撞。
- **follower 先爬升后跟随**：新增订阅 `/fmu/out/vehicle_local_position` 读 iris 高度与起飞点；
  iris 升到 `safe_takeoff_alt`(默认 3 m)之前只在起飞点正上方**垂直爬升**，不向 rover 平移，
  避免起飞阶段贴地斜冲撞向附近 rover。到位后置 `climbed` 标志开始水平跟随(不回退)。
  另加 `follow_offset_ned`[北,东] 参数，可让 iris 跟在 rover 斜后方而非正上方。
- launch 暴露 `safe_takeoff_alt` 参数。
- 验证：日志 `发送 Offboard+解锁`(t=934) → `已爬升到安全高度 3.0m, 开始水平跟随`(t=941)，
  iris 先纯垂直爬升 ~7s 再平移；之后稳定悬停 rover 正上方。
- 注：rover 在 SITL 启动落地阶段(spawn z=0.3)会自行滚动几米才被 rover_drive 接管，属既有小毛病，
  不影响协同；如要更稳可把 spawn z 降到接近轮子触地高度。

### 下一步（仍可选）
- **P5 其余**：Nav2 自主导航 / 多 rover。
- **P4 共存健壮性**：拉大 iris/rover 初始间距或给 follower 加最小水平安全距离（试驾时 rover 撞过 iris）。
- **P5 进阶**：Nav2 自主导航、RViz 轨迹可视化、多 rover。

---

## 6. 关键文件速查

| 用途 | 路径 |
|---|---|
| 新 rover 模型目录 | `Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/rover_ros2/` |
| 新 rover SDF | `models/rover_ros2/rover_ros2.sdf` |
| 协同 world | `Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/iris_rover_coop.world` |
| PX4 启动脚本（不要改） | `Tools/simulation/gazebo-classic/sitl_run.sh` |
| 离线编译补丁说明 | `~/.claude/projects/-home-ros-PX4-Autopilot/memory/px4-offline-build-patches.md` |
| 多机启动流程参考 | `~/.claude/projects/-home-ros-PX4-Autopilot/memory/multi-vehicle-run-workflow.md` |

---

## 7. 之前学到的关键原理（QGC 为何控制不了 rover）

- QGC 不会持续往 rover 发 setpoint
- rover 只有 Manual / Hold / Mission / Offboard / RTL 模式，**没有** Position / Altitude / Stabilized
- QGC 的 Takeoff 滑杆对 `MAV_TYPE_GROUND_ROVER` 不适用
- 想用 QGC 驱动 rover 只有两条路：上传 Mission，或 Virtual Joystick + Manual
- 之前能跑通的 ROS 节点是绕过 QGC，直接发 `OffboardControlMode` + `TrajectorySetpoint` + `VehicleCommand(arm + offboard)` 才能动

切到 ROS 2 路线（cmd_vel/odom）的好处：不依赖 PX4 的 Offboard 时序，原生 ROS 接口，Nav2 / 多机调度都顺。
