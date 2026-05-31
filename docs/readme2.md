# 陆空协同仿真 —— 开发全记录 (readme2)

> 把无人机 iris(空中, PX4 路线)与无人车 rover(地面, ROS 2 cmd_vel 路线)放进**同一个
> Gazebo 世界**协同：rover 自主巡逻、iris 实时悬停跟随，并可在 RViz 可视化、一键启动。
>
> 本文档按**真实开发顺序**记录每一步、踩过的每个坑、根因与修复，附验证数据。
> 配套：`goal.md`(任务状态)、`debug1.md`(rover NaN 专项调试)、
> 记忆 `multi-vehicle-run-workflow.md` / `rover-ros2-ackermann-lockstep-fix.md`。

---

## 0. 环境与架构（不可动的约束）

| 项 | 值 |
|---|---|
| PX4 | v1.14.4（锁定，不可升级） |
| Gazebo | gazebo-classic 11.10.2（`gz` = `/usr/bin/gz-11.10.2`，**不是**新版 `gz sim`） |
| ROS 2 | Humble |
| rover 驱动插件 | `libgazebo_ros_ackermann_drive.so`（/opt/ros/humble/lib） |
| rover 真值插件 | `libgazebo_ros_p3d.so` |
| uXRCE-DDS | `MicroXRCEAgent udp4 -p 8888` |

**最终架构**：
- iris = PX4 实例 0 → 话题 `/fmu/...`，`MAV_SYS_ID=1`，走 uXRCE-DDS
  (OffboardControlMode + TrajectorySetpoint + VehicleCommand)。
- rover = `iris_rover_coop.world` 里**随启动加载**的 gazebo ackermann 模型，
  走原生 ROS 2：订阅 `/rover/cmd_vel`(Twist)、发布 `/rover/odom`(轮速) 与
  `/rover/ground_truth/odom`(真值)。

**关键文件**：
```
PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/
  ├─ worlds/iris_rover_coop.world                  # 共存世界
  └─ models/rover_ros2/rover_ros2.sdf              # ROS2 版 rover 模型
multi_agent_ws/src/offboard_control/
  ├─ offboard_control/multi_follower.py            # iris 跟随节点
  ├─ offboard_control/rover_drive.py               # rover 巡逻节点(发 cmd_vel)
  ├─ offboard_control/viz_trajectories.py          # RViz 可视化节点
  ├─ launch/coop.launch.py                         # 一键起 ROS 节点
  ├─ rviz/coop.rviz                                # RViz 配置(fixed frame=world)
  └─ scripts/run_coop.sh                           # 一键起全套(agent+SITL+launch)
```

---

## 1. Task 2：让 rover 在共存世界里被 cmd_vel 控制（最难的一段）

起点：`goal.md` 里 rover_ros2 模型(Task 1)已单独验证可动，但放进共存世界后
**「发 cmd_vel 不动、odom 退化」**。`goal.md` 当时推荐改用「PX4 启动后再 spawn_entity」。
实际排查后发现：**原诊断与推荐方案都是错的**。下面是完整侦破过程。

### 1.1 第一个陷阱：`gz model -m <name> -p` 不可靠

最初依据 `gz model -m rover -p` 返回 `0 0 0` 判断「pose 没生效 / rover 在原点」。
但实测：**同一条命令查 iris 返回正确 pose，查 rover 却返回全零**，而
`gz model -m rover -i` 明明显示 rover 存在。

> **结论**：gazebo-classic 的 `gz model -p` 子命令对某些模型会返回 `0 0 0`，不可信。
> 判断位姿要用 `gz model -i`、`gz topic -e /gazebo/default/pose/info`(权威真值)、
> 或直接看 `/rover/odom`。最初的「pose 不生效」是误诊。

顺带：用户当场质疑「你的 gz 是不是新版 Gazebo」。核实 `gz --version`/`dpkg -S` →
`gz-11.10.2`、`gazebo` 包，确认是 Classic 自带工具，读数可信。

### 1.2 抓到真凶信号：odom twist = NaN

```bash
ros2 topic echo /rover/odom --once --field twist.twist
#   linear.x: .nan   linear.y: .nan   angular.z: .nan
```
`/clock` 在推进、odom header.stamp 在推进，但 twist 是 **NaN** → 插件里程计 / 物理出了 NaN，
NaN 力被 gazebo 拒绝 → 车冻结、pose 读数乱。

### 1.3 第二个陷阱：不能用 spawn_entity 后置注入

`goal.md` 推荐的「PX4 起纯净 world、rover 用 `spawn_entity.py` 注入」实测**静止就 NaN**。
排查：
- `strings libgazebo_ros_ackermann_drive.so | grep wheel/separation/diameter` →
  插件**没有**任何 wheel 几何的 SDF 覆盖标签。
- 轮子 collision 是规整 `<cylinder>`(radius 0.3175)，几何本可算。

> **根因**：插件在 `Load()` 里**从 link 世界位姿自动计算轮距/轮径**。runtime spawn 时
> `Load()` 在 link 还没摆到世界坐标前执行 → 轮距=0 → 里程计积分被 0/0 污染成永久 NaN。
> **修复：rover 必须写进 world 随启动加载**（link 先就位、再 Load 插件，几何才算得对）。

把 rover 用 `<include>` 写回 world 后：**静止 twist 变成有限小噪声**(NaN 消失)、
位置 x≈3(pose 也生效)。但——

### 1.4 第三个陷阱（真正的根因）：高 PID 增益 × lockstep 粗糙物理

静止好了，但**一发 cmd_vel 又 NaN 锁死**。逐个排除：
- 怀疑 PID 微分项除 dt → 把 D 增益全置 0 → **仍 NaN**。
- 怀疑求解器太粗 → world `<iters>` 10→100 → **仍 NaN**。

**隔离实验**（决定性）：逐步加码，每次查 twist 是否 NaN：

| cmd_vel | 结果 |
|---|---|
| linear 0.5, angular 0 | ✅ 前进 3m，twist 跟踪 |
| linear 0.5, angular 0.1 | ✅ 前进+转弯(y: -0.01→0.23) |
| linear 2.0, angular 0.3 | ❌ NaN |

→ **小指令完全正常，大速度指令必炸**。结合 Task 1 单独跑(非 lockstep)同 SDF 能动：

> **根因**：gazebo demo 默认增益(steering P=1500, linear P=1000)是给精细物理
> (1ms step, ~50 iters)用的。PX4 SITL 用 **lockstep + 粗糙 4ms step**，高 P 在 step 指令
> (如 2 m/s)瞬间产生巨大力矩 → ODE 求解器发散 → 轮子 joint 速度炸成 NaN → 污染 odom。
>
> **修复**(`rover_ros2.sdf`)：steering 1500→**300**、linear 1000→**150**、D 全置 0。
> `<iters>` 10→100 辅助。`max_step_size` 必须保持 **0.004**(lockstep 时序依赖，不能改)。

降增益后发激进指令(linear 2.0 + angular 0.3)：twist 有限跟踪，rover 沿曲线行驶
(x:3→9.77, y:0→8.2)，**无 NaN**；零指令干净停车。Task 2 通。

### 1.5 Task 2 调试方法论小结

1. `gz model -p` 不可信，用 `-i` / `gz topic -e .../pose/info` / odom。
2. NaN 是强信号：`echo --field twist.twist` 一眼看出；分清「静止就 NaN」(几何/参数)
   还是「发指令才 NaN」(动力学/求解器发散)。
3. PX4 SITL 日志用 `\r` 刷 `pxh>` 提示符，普通 grep 会吃掉同行插件输出 → 先 `tr '\r' '\n'`。
4. 带自动几何计算的 gazebo_ros 驱动插件，让模型**随 world 启动加载**最稳，别 runtime spawn。
5. 别照搬 demo 的 PID 增益到 lockstep；`max_step_size` 受 lockstep 约束，只能改 `<iters>`/降增益。
6. 小步隔离变量（线速度 vs 转向、小 vs 大）比一上来发激进指令更快定位。

---

## 2. P0 + P1：协同闭环（follower 改造 + rover 巡逻）

发现现有 `multi_follower.py` / `rover_drive.py` 还停留在**旧的「双 PX4」架构**
(rover 当 `px4_2` 实例，用 Offboard 航点驱动)。rover 已切 ROS 2，必须改写。

### P0 — `multi_follower.py`：iris 跟随 rover
- 订阅从 `/px4_2/fmu/out/vehicle_odometry` 换成 `/rover/odom`(nav_msgs/Odometry)。
- iris 控制(arm/offboard/setpoint)逻辑不变。
- 命名空间参数化 `px4_ns`：单机实例0 → 空(`/fmu/...`)；多机 → `px4_1`。

**坑 A — 坐标系**：起初以为 `/rover/odom` 是「相对 spawn 的位移」，实测
**odom.pose.position ≈ gz 世界真值**(静止 x≈3 = spawn 世界坐标)，即给的是**世界 ENU 坐标**。
又测得 iris 的 PX4-NED 原点对应 gz 世界 **(1.01, 0.98)**(iris 出生点，精确稳定值)。
所以正确变换：
```
跟随点(NED) = ENU->NED( rover世界ENU - iris出生点ENU )
  sp.x(北) = odom.y - iris_origin_enu[1]
  sp.y(东) = odom.x - iris_origin_enu[0]
  sp.z     = -follow_alt
```
(最初写成「加偏移」且符号反了，纠正为「减 iris 出生点」。)

**坑 B — QoS**：gazebo_ros 发的 odom 是 **RELIABLE + VOLATILE**。若沿用 PX4 的
**TRANSIENT_LOCAL** 订阅，durability 不兼容 → **一条都收不到**。必须为 odom 单独用
RELIABLE+VOLATILE 的 QoS。

### P1 — `rover_drive.py`：发 cmd_vel 巡逻
- 发 `geometry_msgs/Twist` 到 `/rover/cmd_vel`，朝向控制(航向误差→比例转向 + cos 减速)绕正方形。
- 指令限幅 linear ≤ 1.5 / angular ≤ 0.3（1.4 节验证过的安全范围）。
- 把**首帧 odom 当巡逻原点**（因为 odom 是世界坐标），正方形围绕 rover 起点展开。

**验证**(单机 SITL + agent + 两节点)：iris 解锁→Offboard→爬 5m→悬停在移动 rover 正上方，
gz 真值 rover(16.34,7.48) vs iris(16.21,7.47,**5.15**)，**水平差仅 ~0.1m**。闭环跑通。

**坑 C — 空命名空间参数**：`-p px4_ns:=''` 会被 shell 吃掉引号 → rcl 报
`Couldn't parse parameter override`。要写 `-p px4_ns:="''"`(YAML 空串)。

---

## 3. P2：ground-truth 里程计（消除跟随漂移）

问题：`/rover/odom`(ackermann 轮速积分)会漂移——激进驾驶后实测 odom(9.77,8.20) vs
真值(3.95,1.35)，差 ~6m。

**做法**：`rover_ros2.sdf` 加 `libgazebo_ros_p3d` 插件 →
`/rover/ground_truth/odom`(body=base_link, frame=world, ENU 世界坐标, **零漂移**)。
`multi_follower.py` 默认订阅改为 ground_truth（想看漂移可 `-p rover_odom_topic:=/rover/odom`）。
p3d 用同一个 base_link、同一个 world ENU 框架，所以 follower 的变换无需改。

**验证**：ground_truth 与 gz 真值逐位吻合(差 ~0.007m)；follower 用真值后跟随误差收敛到
**~4cm**。`/rover/odom` 保留作「真实传感器」演示。

---

## 4. P3：一键启动（`run_coop.sh`）

把原来的手动 4 步（agent → 清参数+SITL → 等就绪 → ros2 launch）编排成一条命令的
bash 脚本，退出时 `trap` 清理 agent/px4/gzserver/launch。

要点：
- SITL 日志**必须过滤**(`make ... 2>&1 | grep -aE "Publishing odom transforms|uxrce_dds_client|..."`)，
  否则 gazebo+ROS 刷屏 50MB+ 撑爆 `/tmp`(本项目踩过：tmpfs 写满导致工具失败)。
- 轮询日志等 `Publishing odom transforms`(rover 插件)+`uxrce_dds_client`(iris)就绪，带超时。
- **坑 D**：脚本**不能用 `set -u`** —— ROS 的 `setup.bash` 引用未定义变量
  (`AMENT_TRACE_SETUP_FILES`)，会被 `-u` 当错误中断 sourcing。

**验证**：一条命令自动拉起全套，iris 自动解锁→Offboard→爬升，3 个 `/viz/*` 话题在线；
Ctrl-C(进程组收到 INT，ros2 launch 关节点 → 脚本 trap 清 agent/SITL)干净收尾。

> 测试细节：在沙箱里 `kill -TERM <脚本PID>` 不触发 trap，因为脚本阻塞在前台 `ros2 launch`；
> 真实终端按 Ctrl-C 是给**整个进程组**发信号，正常工作。

---

## 5. P4：防撞

两处改进：
1. **拉大初始间距**(`iris_rover_coop.world`)：rover 出生点 `3 0` → `6 0`，与 iris
   出生点(~1.0,0.98)相距约 5m，避免启动相撞。
2. **follower「先爬升后跟随」**：新增订阅 `/fmu/out/vehicle_local_position` 读 iris 高度与起飞点；
   iris 升到 `safe_takeoff_alt`(默认 3m)之前**只在起飞点正上方垂直爬升**、不向 rover 平移，
   避免起飞时贴地斜冲撞向附近 rover；到位后置 `climbed`(不回退)开始水平跟随。
   另加 `follow_offset_ned`[北,东] 可让 iris 跟在斜后方。

**验证**：日志 `发送 Offboard+解锁`(t=934) → `已爬升到安全高度 3.0m, 开始水平跟随`(t=941)，
iris 先纯垂直爬升 ~7s 再平移，之后稳定悬停 rover 正上方。

> **既有小毛病**：rover 在 SITL 启动落地阶段(spawn z=0.3 下落)会自己滚动几米才被 rover_drive
> 接管。不影响协同；要更稳可把 spawn z 降到接近轮子触地高度。

---

## 6. P5：RViz 轨迹可视化

新增 `viz_trajectories.py`：把 rover 与 iris 统一到 `world`(ENU)系：
- rover：`/rover/ground_truth/odom`(已是 world ENU) → 直接用。
- iris：`/fmu/out/vehicle_local_position`(PX4 NED) → **NED→ENU + iris 出生点偏移** → world。

发布 `/viz/rover_path`、`/viz/iris_path`(nav_msgs/Path 绿/蓝轨迹)、`/viz/markers`
(两个位置球 + "rover"/"iris" 文字 + 黄色「跟随连线」)，并广播 static TF `map→world`
让 RViz fixed frame 可解析。配套 `rviz/coop.rviz`(fixed frame=world)。

**验证**(headless)：三话题正确发布，iris 的 NED→ENU 变换与 gz 真值一致(z≈5)。
RViz 渲染需在有显示器的机器上跑。

---

## 7. 如何运行

### 一键（推荐）
```bash
# 需先 colcon build 过 ws
~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh            # 全套 + RViz
~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh rviz:=false # 无显示器
# 参数透传给 launch: follow:=false / drive:=false / square_side:=10.0 / safe_takeoff_alt:=4.0 ...
```

### 手动（理解每一步 / 排查时用）
```bash
# 1) agent
MicroXRCEAgent udp4 -p 8888
# 2) SITL（日志务必过滤！）
cd ~/PX4-Autopilot
rm -f build/px4_sitl_default/rootfs/parameters*.bson
ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop HEADLESS=1 make px4_sitl gazebo-classic \
  2>&1 | grep -aE "Publishing odom transforms|Simulator connected|uxrce_dds_client|Ready for takeoff"
# 3) rover 巡逻
source ~/multi_agent_ws/install/setup.bash
ros2 run offboard_control rover_drive --ros-args -p square_side:=8.0
# 4) iris 跟随（单机实例0：px4_ns 空、sys_id 1；iris 出生点实测 (1.01,0.98)）
ros2 run offboard_control multi_follower --ros-args \
  -p px4_ns:="''" -p uav_sys_id:=1 -p iris_origin_enu:="[1.01, 0.98]" \
  -p follow_altitude:=5.0 -p safe_takeoff_alt:=3.0
```

### 常用核查命令
```bash
ros2 topic echo /rover/odom --once --field twist.twist            # 查 NaN
gz model -m rover -i | head -12                                   # 权威存在性(别用 -p)
gz topic -e /gazebo/default/pose/info | tr '}' '\n' | grep 'name: "rover" '   # 真值位姿
ros2 topic echo /fmu/out/vehicle_local_position --once            # iris NED
```

---

## 7.5 Gazebo 画面（GUI）与手动操控小车（2026-05-31 追加）

之前所有运行都带 `HEADLESS=1`，只跑了物理引擎(gzserver)、没有画面窗口。本节补上
「看画面」「自由视角」「键盘手动开小车」三件事，以及踩的两个坑。

### 7.5.1 给 `run_coop.sh` 加 `GUI` 开关

```bash
# 默认：无画面(headless，省 CPU、防日志撑爆磁盘)
~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh

# 开 gazebo 画面：
GUI=1 ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh

# 开画面 + 关 RViz（只想看 gazebo）：
GUI=1 ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh rviz:=false
```

手动逐条时，只有 **第 2 步 SITL** 控制画面：要画面就**去掉** `HEADLESS=1`
（带画面时别再 grep 过滤，否则看不到日志；窗口照常弹出）：
```bash
cd ~/PX4-Autopilot
rm -f build/px4_sitl_default/rootfs/parameters*.bson
ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop make px4_sitl gazebo-classic
```

### 7.5.2 坑 E —— `HEADLESS=0` 仍然没画面

`sitl_run.sh:135` 判的是**变量是否非空**，不是值：
```bash
if [[ -n "$HEADLESS" ]]; then echo "not running gazebo gui"; ...
```
所以 `HEADLESS=0` 是非空字符串，照样**不开画面**。规则只有两种：
- **要画面** → 完全**不设** `HEADLESS`（脚本里用 `unset HEADLESS` 实现）。
- **不要画面** → `HEADLESS=1`（或任意非空值）。

脚本 GUI 分支即 `unset HEADLESS`；另留后门 `FOLLOW_CAM` 见下。

### 7.5.3 坑 F —— 画面视角锁在无人机上、飞起来就跟丢

开 GUI 后镜头死死跟着 iris，iris 一爬升/平移镜头就被甩开。根因：
`sitl_run.sh:48-49` 默认给 gzclient 挂了相机跟随插件：
```bash
follow_mode="--gui-client-plugin libgazebo_user_camera_plugin.so"
```
它由环境变量 `PX4_NO_FOLLOW_MODE` 控制。`run_coop.sh` 现在**默认设
`PX4_NO_FOLLOW_MODE=1`**（固定自由视角，可鼠标自由拖拽：左键旋转 / 滚轮缩放 /
Shift+左键平移），并留后门恢复跟随相机：
```bash
GUI=1 FOLLOW_CAM=1 ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh
```

> 提醒：GUI 渲染会和 PX4 lockstep 抢 CPU，弱机可能拖慢物理步进、甚至加剧
> 1.4 节那种发散。若开画面后跟随精度变差，关掉画面即可恢复。

### 7.5.4 手动键盘操控小车

rover 本质就是订阅 `/rover/cmd_vel`(geometry_msgs/Twist)，`rover_drive` 只是个
自动巡逻的发布者。手动开关键两点：**别启 rover_drive**（否则它和你抢同一话题），
用 `teleop_twist_keyboard` 往 `/rover/cmd_vel` 发。

```bash
# 1) 起仿真，关掉自动巡逻(iris 跟随保留；连跟随也不要就再加 follow:=false)
GUI=1 ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh drive:=false

# 2) 另开一个终端，键盘遥控 —— 关键是把输出 remap 到 /rover/cmd_vel
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r /cmd_vel:=/rover/cmd_vel
```

teleop 终端必须**保持焦点**才收按键：`i`前进 `,`后退 `j`左转 `l`右转
`u/o/m/.`斜向 `k`急停；`q/z`整体调速、`w/x`线速度、`e/c`角速度。

> ⚠ **速度别开太大**。teleop 默认 speed 0.5，按 `q` 会逐级加大。该 ackermann rover 在
> lockstep 粗糙 4ms 物理下 `linear>1.5` 或 `angular>0.3` 会让插件 odom 发散成 NaN、
> 车子卡死（见 1.4 节）。先按几下 `w`/`x` 把线速度压到 ~1.0、角速度 ~0.3 以内再开。
> 另：teleop 是「按一下发一帧」，停车用 `k`。

---

## 8. 所有踩过的坑速查

| # | 坑 | 根因 | 修复 |
|---|---|---|---|
| 1 | rover「在原点/不动」误诊 | `gz model -p` 对存在模型返回 0 0 0 | 用 `gz model -i` / pose/info / odom |
| 2 | spawn 进去 odom 恒 NaN | 插件 Load() 在 link 就位前自动算轮距=0 | rover 随 world 启动加载，不用 spawn_entity |
| 3 | 发大 cmd_vel 后 NaN 锁死 | 高 PID 增益 × lockstep 粗 4ms 物理 → ODE 发散 | 降增益 steering 300/linear 150，D=0 |
| 4 | follower 收不到 odom | gazebo odom VOLATILE vs PX4 TRANSIENT_LOCAL | odom 用 RELIABLE+VOLATILE QoS |
| 5 | iris 飞错方向 | odom 是世界坐标且 ENU；NED 原点=iris 出生点 | ENU→NED 减 iris 出生点(1.01,0.98) |
| 6 | `px4_ns:=''` rcl 解析失败 | shell 吃掉空串引号 | 写 `px4_ns:="''"` |
| 7 | /tmp 写满工具报错 | gazebo+ROS 日志刷屏 50MB+ | 日志 grep 过滤 / 丢 /dev/null |
| 8 | run_coop.sh source ROS 即崩 | `set -u` × ROS setup.bash 未定义变量 | 去掉 `set -u` |
| 9 | rover 启动自行滚动几米 | spawn z=0.3 落地冲击 | 既有小毛病；可降 spawn z |
| 10 | PX4 日志 grep 不到插件行 | pxh> 用 \r 刷屏占同一行 | 先 `tr '\r' '\n'` 再 grep |
| 11 | `HEADLESS=0` 仍然没画面 | sitl_run.sh 判 `[[ -n "$HEADLESS" ]]`(非空即关 GUI) | 要画面必须 `unset HEADLESS`，别写 0 |
| 12 | GUI 视角锁在无人机、飞起就跟丢 | 默认挂 `libgazebo_user_camera_plugin.so` 跟随相机 | 设 `PX4_NO_FOLLOW_MODE=1` 固定自由视角 |

---

## 9. 现状

P0/P1/P2/P3/P4 + P5(RViz) 全部完成并验证。「陆空协同」从共存世界、rover cmd_vel 控制、
真值跟随、RViz 可视化、一键启动到防撞，已是完整可用闭环。
另支持 **Gazebo 画面(GUI)固定自由视角** 与 **键盘手动操控小车**（见 7.5 节）。

**后续可选进阶**：P5 的 Nav2 自主导航、多 rover 扩展。
