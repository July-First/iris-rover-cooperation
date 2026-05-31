# 车机协同项目 —— 软件架构解析 (Architecture)

> 一句话定位:让一架无人机 **iris**(空中, 走 PX4 飞控)在**同一个 Gazebo 世界**里
> 实时悬停跟随一辆地面无人车 **rover**(走 ROS 2 cmd_vel),并提供巡逻/手动驾驶、
> 真值跟随、RViz 可视化、一键启动、防撞等能力。
>
> 本文档解析整体软件架构。配套:`readme2.md`(开发全记录+踩坑)、`goal.md`(任务状态)、
> `debug1.md`(rover NaN 专项)。

---

## 0. 一图看懂(组件 + 数据流)

```
                          ┌──────────────────────────────────────────────┐
                          │              Gazebo-classic 11                 │
                          │         world: iris_rover_coop.world           │
                          │                                                │
   ┌──────────┐ MAVLink   │  ┌────────────┐         ┌──────────────────┐   │
   │  PX4 SITL │◄─lockstep─┼─►│ iris 模型   │         │  rover 模型       │   │
   │ (飞控固件)│  (4ms)    │  │ (四旋翼)    │         │ (ackermann 四轮)  │   │
   └────┬─────┘           │  └────────────┘         └──────┬───────────┘   │
        │                 │                                │ gazebo_ros 插件 │
        │ uORB            │         ┌──────────────────────┤                │
        ▼                 │         │ ackermann_drive 插件  │ p3d 真值插件    │
   ┌──────────────┐       │         ▼                      ▼                │
   │ uxrce_dds_   │       │   /rover/cmd_vel(订阅)   /rover/ground_truth/   │
   │ client       │       │   /rover/odom(发布)       odom(发布)            │
   └────┬─────────┘       └─────────┼──────────────────────┼───────────────┘
        │ UDP :8888                 │                      │
        ▼                           │                      │
   ┌──────────────┐                 │                      │
   │MicroXRCEAgent│  ←── DDS ──→     │   (都是 ROS 2 DDS 话题)              │
   └────┬─────────┘                 │                      │
        │ ROS 2 DDS (/fmu/...)      │                      │
        ▼                           ▼                      ▼
  ┌───────────────────────────────────────────────────────────────────┐
  │                   ROS 2 应用层 (ament_python 包: offboard_control)   │
  │                                                                     │
  │  ┌───────────────┐   ┌──────────────┐   ┌────────────────────┐      │
  │  │ rover_drive   │   │ multi_follower│   │ viz_trajectories   │      │
  │  │ (车: 巡逻)     │   │ (机: 跟随车)   │   │ (RViz 可视化)       │      │
  │  └───────────────┘   └──────────────┘   └────────────────────┘      │
  └───────────────────────────────────────────────────────────────────┘
                                                      │ /viz/*
                                                      ▼
                                                  ┌───────┐
                                                  │ RViz2 │ (可选)
                                                  └───────┘

  编排: scripts/run_coop.sh  →  launch/coop.launch.py
```

**两条不同的"控制链路"是理解本项目的钥匙**:
- **iris 走飞控链路**:ROS 节点 → DDS → MicroXRCEAgent → (UDP) → PX4 SITL → Gazebo。
- **rover 走 ROS 原生链路**:ROS 节点 → DDS → Gazebo 模型里的 `gazebo_ros` 插件。
  rover **不是** PX4 载具,没有飞控,就是个被 cmd_vel 驱动的 gazebo 模型。

---

## 1. 核心组件

项目分**三层**:① Gazebo 仿真世界与模型;② 飞控/桥接(PX4 侧);③ ROS 2 应用逻辑。

### 1.1 仿真世界与模型(Gazebo 层)

| 组件 | 文件 | 职责 |
|---|---|---|
| **共存世界** | `Tools/.../worlds/iris_rover_coop.world` | 把 iris 与 rover 放进同一物理世界;定义物理参数(ODE solver、`max_step_size=0.004` lockstep 步长、`iters=100`);`<include>` 随启动加载 rover。 |
| **rover 模型** | `Tools/.../models/rover_ros2/rover_ros2.sdf` | 阿克曼四轮车的几何/物理 + **两个 gazebo_ros 插件**(见下),是 rover 的"驱动器+传感器"。 |
| iris 模型 | PX4 自带 `models/iris` | 四旋翼,由 PX4 SITL spawn 到 (1.01, 0.98)。 |

rover 模型内挂的**两个关键插件**(`rover_ros2.sdf` 尾部):

1. **`libgazebo_ros_ackermann_drive.so`**(驱动)
   - 订阅 `/rover/cmd_vel`(Twist),驱动 6 个 joint(4 轮 + 2 前轮转向)。
   - 发布 `/rover/odom`(轮速积分里程计,**会漂移**)。
   - PID 增益已压低(steering 300 / linear 150 / D=0)以适配 lockstep 粗物理(防 NaN)。

2. **`libgazebo_ros_p3d.so`**(真值传感器)
   - 发布 `/rover/ground_truth/odom`(base_link 的**精确世界位姿**,ENU,**零漂移**)。
   - 这是"上帝视角"传感器,供跟随与可视化使用。

> rover 模型上**原有的 PX4 专属插件(mavlink/磁力计/气压计等)已全部移除**——它已从
> "PX4 载具"重构为"纯 ROS 2 模型"。这是项目最重要的架构决策。

### 1.2 飞控与桥接(PX4 层)

| 组件 | 职责 |
|---|---|
| **PX4 SITL** (v1.14.4) | iris 的飞控固件软仿真。执行 EKF 状态估计、姿态/位置控制、解锁/Offboard 模式机、与 Gazebo **lockstep** 同步推进物理。 |
| **uxrce_dds_client** | PX4 内部模块,把 PX4 的 uORB 消息桥接成 DDS,经 UDP 发给 Agent。 |
| **MicroXRCEAgent** | 独立进程(`udp4 -p 8888`),uXRCE-DDS 的服务端,把 PX4 的话题暴露成标准 ROS 2 话题 `/fmu/in/*`(输入)与 `/fmu/out/*`(输出)。 |

### 1.3 ROS 2 应用逻辑(应用层)

ROS 2 包 **`offboard_control`**(`~/multi_agent_ws/src/`,ament_python),三个节点:

| 节点 | 文件 | 职责 | 角色 |
|---|---|---|---|
| **`rover_drive`** | `offboard_control/rover_drive.py` | 让 rover 自主沿正方形巡逻。朝向控制(航向误差→比例转向 + cos 减速),发 `/rover/cmd_vel`。20Hz。 | 车的"大脑"(可选,手动驾驶时不启) |
| **`multi_follower`** | `offboard_control/multi_follower.py` | 让 iris 解锁→进 Offboard→爬升→悬停跟随 rover 正上方。**这是协同的核心**。10Hz。 | 机的"大脑" + 协同逻辑 |
| **`viz_trajectories`** | `offboard_control/viz_trajectories.py` | 把车/机位姿统一到 `world` ENU 系,发布 Path/Marker 供 RViz 显示。10Hz。 | 可视化(只读,不参与控制) |

编排件:
- **`scripts/run_coop.sh`** — 一键启动器(起 Agent → 清参数 → 起 SITL 并过滤日志 → 等就绪 → ros2 launch)。支持 `GUI=1`(画面)、`FOLLOW_CAM=1`(跟随相机)。
- **`launch/coop.launch.py`** — 用 `parameters=[{...}]` 起三个节点 + RViz,各节点可用 `drive:=/follow:=/rviz:=false` 开关。
- **`rviz/coop.rviz`** — RViz 配置(fixed frame = `world`)。

---

## 2. 数据流与通信

### 2.1 通信总览

| 链路 | 协议/中间件 | 说明 |
|---|---|---|
| ROS 节点 ↔ ROS 节点 / RViz | **ROS 2 DDS**(默认 FastDDS) | 标准话题通信 |
| ROS 节点(`/fmu/*`)↔ MicroXRCEAgent | **ROS 2 DDS** | Agent 把 PX4 话题暴露为 DDS |
| MicroXRCEAgent ↔ PX4 | **uXRCE-DDS over UDP** (`:8888`) | PX4↔ROS 的官方桥 |
| PX4 ↔ Gazebo(iris 物理) | **MAVLink + lockstep** | 仿真器接口,4ms 同步步进 |
| ROS 节点 ↔ Gazebo(rover) | **ROS 2 DDS** → gazebo_ros 插件 | rover 不经 PX4,直接 DDS 进插件 |

> **没有独立地面站(QGC)在常规回路里**。控制由 `multi_follower` 节点直接通过 `VehicleCommand`
> 完成解锁与模式切换,扮演了"地面站/伴飞计算机"的角色。如需可随时连 QGroundControl 监控
> (PX4 默认开 MAVLink),但协同逻辑不依赖它。

### 2.2 核心话题清单

**iris(PX4 侧, 经 uXRCE-DDS)**

| 话题 | 类型 | 方向 | 用途 |
|---|---|---|---|
| `/fmu/in/offboard_control_mode` | OffboardControlMode | 节点→PX4 | Offboard 心跳(必须持续发) |
| `/fmu/in/trajectory_setpoint` | TrajectorySetpoint | 节点→PX4 | 目标点(NED) |
| `/fmu/in/vehicle_command` | VehicleCommand | 节点→PX4 | 解锁/切 Offboard |
| `/fmu/out/vehicle_status` | VehicleStatus | PX4→节点 | 判断 armed / offboard |
| `/fmu/out/vehicle_local_position` | VehicleLocalPosition | PX4→节点 | iris 当前 NED 位置/高度 |

**rover(Gazebo 插件侧, 原生 ROS 2)**

| 话题 | 类型 | 方向 | 用途 |
|---|---|---|---|
| `/rover/cmd_vel` | geometry_msgs/Twist | 节点→插件 | 速度指令(linear.x 前进, angular.z 转向) |
| `/rover/odom` | nav_msgs/Odometry | 插件→节点 | 轮速里程计(**会漂**) |
| `/rover/ground_truth/odom` | nav_msgs/Odometry | 插件→节点 | 真值位姿(**零漂**,默认用这个) |

**可视化输出**

| 话题 | 类型 | 用途 |
|---|---|---|
| `/viz/rover_path`, `/viz/iris_path` | nav_msgs/Path | 两条轨迹 |
| `/viz/markers` | visualization_msgs/MarkerArray | 位置球 + 文字 + 跟随连线 |
| TF `map→world` | tf2 static | 让 RViz fixed frame 可解析 |

### 2.3 两个易错的通信细节(已踩坑)

1. **QoS 不能混用**。PX4 话题是 `BEST_EFFORT + TRANSIENT_LOCAL`;而 gazebo_ros 的 odom 是
   `RELIABLE + VOLATILE`。订阅 odom 必须单独用后者,否则 durability 不兼容 → **一条都收不到**。
   两套 QoS 在 `multi_follower.py:35-48` 并存。

2. **坐标系转换**。`/rover/*odom` 是 **world ENU**(东-北-上);PX4 用 **iris 局部 NED**(北-东-下),
   原点在 iris 出生点 (1.01, 0.98)。跟随点变换:
   ```
   sp.x(北) = rover_enu.y - iris_origin_enu[1]
   sp.y(东) = rover_enu.x - iris_origin_enu[0]
   sp.z     = -follow_alt
   ```

---

## 3. 协同逻辑(本项目的核心)

**协同的核心代码在 `multi_follower.py`**,它本质是一个**隐式状态机** + **位置跟随律**。
rover 与 iris 是**松耦合**:它们不直接通信,而是通过"rover 发布真值位姿 → iris 订阅并跟随"
实现协同。rover 完全不知道 iris 的存在。

### 3.1 协同链路

```
rover 移动(巡逻 or 手动)
   │  libgazebo_ros_p3d 插件发布真值
   ▼
/rover/ground_truth/odom  (world ENU)
   │  multi_follower 订阅
   ▼
坐标变换 ENU→NED, 减 iris 出生点偏移
   │
   ▼
/fmu/in/trajectory_setpoint  (iris 飞到 rover 正上方 follow_alt 米)
   │  PX4 位置控制器执行
   ▼
iris 悬停跟随 rover
```

### 3.2 follower 的状态机(`multi_follower.py`)

虽然没有显式 `enum State`,但 `timer_callback`(10Hz)+ 几个布尔标志构成了清晰的状态流转:

| 阶段 | 触发条件 | 行为 | 代码位置 |
|---|---|---|---|
| **① 心跳预热** | 启动后持续 | 一直发 `OffboardControlMode` 心跳(PX4 要求先有心跳才允许进 Offboard) | `publish_heartbeat()` |
| **② 解锁+切模式** | `tick>=10`(发够1秒心跳)且尚未 armed/offboard | 每秒重试发 `VEHICLE_CMD_DO_SET_MODE`(Offboard) + `ARM_DISARM` | `timer_callback:153-159` |
| **③ 先爬升(防撞)** | `not climbed` | setpoint 锁在**起飞点正上方**垂直爬升到 `safe_takeoff_alt`(默认3m),**不向 rover 平移** | `publish_setpoint:170-174` |
| **④ 水平跟随** | `iris_alt >= safe_takeoff_alt` 后置 `climbed=True`(不回退) | setpoint = rover 真值位姿(ENU→NED + 偏移),持续跟随 | `publish_setpoint:175-186` |

关键标志(`multi_follower.py`):
- `uav_armed` / `uav_offboard` — 来自 `/fmu/out/vehicle_status`(`uav_status_callback`)。
- `climbed` — 来自 `/fmu/out/vehicle_local_position` 的高度判断(`uav_local_pos_callback:132-140`),**一旦置位不回退**(防止高度抖动反复触发)。
- `takeoff_ne` — 第一帧有效 xy 记为起飞点,爬升阶段锁在其正上方。

### 3.3 协同的可调"接口参数"

| 参数 | 默认 | 含义 |
|---|---|---|
| `follow_altitude` | 5.0 | 跟随高度(米) |
| `safe_takeoff_alt` | 3.0 | 先爬到此高度才开始水平跟随(防撞) |
| `follow_offset_ned` | [0,0] | 相对 rover 的水平偏移[北,东],可让 iris 跟在斜后方 |
| `iris_origin_enu` | [1.01,0.98] | iris 出生点,坐标变换基准 |
| `rover_odom_topic` | /rover/ground_truth/odom | 跟谁(真值/轮速可切) |

### 3.4 rover 侧的自主逻辑(`rover_drive.py`)

rover 的"协同"是被动的——它只管自己巡逻,iris 自己来跟。巡逻是个航点循环状态机:
- 把**首帧 odom 当巡逻原点**(因 odom 是世界坐标),绕边长 `square_side` 的正方形 4 个航点循环。
- 控制律:航向误差 → 比例转向(`k_ang`)+ 误差大时 cos 减速(先对准再加速)。
- 指令**限幅** linear≤1.5 / angular≤0.3(超限会在 lockstep 粗物理下发散成 NaN)。
- **手动驾驶时**不启 `rover_drive`,改用 `teleop_twist_keyboard` 直接发 `/rover/cmd_vel`。

---

## 4. 技术栈

| 层 | 技术 | 版本/说明 |
|---|---|---|
| **飞控固件** | PX4-Autopilot | **v1.14.4(锁定,不可升级)** |
| **物理仿真** | Gazebo-classic | 11.10.2(`gz-11.10.2`,**不是**新版 `gz sim`) |
| **机器人中间件** | ROS 2 | Humble |
| **PX4↔ROS 桥** | uXRCE-DDS | `Micro-XRCE-DDS-Client`(PX4 内置) + `MicroXRCEAgent`(eProsima) |
| **DDS 实现** | Fast DDS | ROS 2 默认 RMW(`rmw_fastrtps`) |
| **PX4 消息定义** | `px4_msgs` | OffboardControlMode / TrajectorySetpoint / VehicleCommand / VehicleStatus / VehicleLocalPosition |
| **rover 驱动** | `gazebo_ros` 插件 | `libgazebo_ros_ackermann_drive.so`(驱动)、`libgazebo_ros_p3d.so`(真值) |
| **应用语言/框架** | Python + `rclpy` | ament_python 包 `offboard_control` |
| **标准消息** | `nav_msgs` / `geometry_msgs` / `visualization_msgs` | Odometry/Path、Twist/Pose、Marker |
| **坐标变换** | `tf2_ros` | StaticTransformBroadcaster(map→world) |
| **可视化** | RViz2 | 轨迹/标记显示 |
| **手动遥控** | `teleop_twist_keyboard` | 键盘 → Twist |
| **构建** | colcon + ament_cmake/ament_python | `colcon build --symlink-install` |

> **注意本项目"没有用到"的**:OpenCV / 感知算法 / 路径规划库(如 Nav2)——目前是**纯位置跟随**,
> 不含视觉、SLAM、避障规划。这些是 readme2.md 列出的"后续可选进阶"(Nav2 自主导航等)。
> 若将来给 rover 加摄像头/雷达(见 readme2.md 的换车讨论),才会引入这些库。

---

## 5. 启动与依赖关系

```
run_coop.sh
  ├─ 1. MicroXRCEAgent udp4 -p 8888              (PX4↔ROS 桥, 先起)
  ├─ 2. make px4_sitl gazebo-classic            (PX4 SITL + Gazebo + iris + rover)
  │     └─ 日志过滤(防 50MB+ 刷屏撑爆 /tmp)
  │     └─ GUI=1 则出画面(默认 headless)
  ├─ 3. 轮询日志等就绪(Publishing odom + uxrce_dds_client)
  └─ 4. ros2 launch coop.launch.py
        ├─ rover_drive        (drive:=true 时)
        ├─ multi_follower     (follow:=true 时)
        ├─ viz_trajectories
        └─ rviz2              (rviz:=true 时)
```

**关键启动约束**(详见 readme2.md):
- rover **必须随 world 加载**,不能 runtime spawn(否则 ackermann 插件算不出轮距 → odom NaN)。
- `max_step_size=0.004` 受 lockstep 约束**不能改**;调物理稳定性只能改 `<iters>` / 降 PID 增益。
- 脚本**不能用 `set -u`**(ROS setup.bash 引用未定义变量会被误杀)。

---

## 6. 架构小结(给二次开发的人)

- **想换车** → 只改 Gazebo 模型层(SDF + 两个插件 + world 引用),应用层代码零改动。
  接口契约就 4 个:`base_link`、6 个 joint 名、`/rover` 命名空间、cmd_vel/odom 话题。
- **想改协同行为**(跟随高度/偏移/编队) → 改 `multi_follower.py`(或 launch 参数)。
- **想加感知/规划**(摄像头、雷达、Nav2) → 在 ROS 应用层加新节点,订阅传感器话题;
  这是当前架构留白、最具扩展性的方向。
- **想接地面站** → PX4 默认开 MAVLink,直接连 QGC 即可,不影响现有回路。
```
