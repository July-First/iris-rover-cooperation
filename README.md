# 车机协同仿真 (Air–Ground Cooperation)

让一架无人机 **iris**(空中,PX4 飞控)在**同一个 Gazebo 世界**里实时悬停跟随一辆地面
无人车 **rover**(ROS 2 `cmd_vel` 驱动)。支持自主巡逻 / 键盘手动驾驶、真值跟随、
RViz 可视化、一键启动、起飞防撞。

> 基于 **PX4 v1.14.4 + Gazebo-classic 11 + ROS 2 Humble**,通过 uXRCE-DDS 桥接。

---

## 仓库结构

```
air-ground-coop/
├── README.md                    # 本文件
├── docs/                        # 详细文档
│   ├── Architecture.md          # 软件架构解析(组件/数据流/协同逻辑/技术栈)
│   ├── readme2.md               # 开发全记录 + 踩坑全过程(含 GUI/手动驾驶)
│   ├── goal.md                  # 任务分解与状态(P0–P5)
│   └── debug1.md                # rover odom NaN 专项调试
├── ros2_ws/
│   └── src/offboard_control/    # ROS 2 应用包(三个节点 + launch + 脚本)
│       ├── offboard_control/
│       │   ├── multi_follower.py     # iris 跟随 rover(协同核心)
│       │   ├── rover_drive.py        # rover 自主巡逻(发 cmd_vel)
│       │   └── viz_trajectories.py   # RViz 轨迹/标记可视化
│       ├── launch/coop.launch.py     # 一键起 ROS 节点
│       ├── rviz/coop.rviz            # RViz 配置
│       └── scripts/run_coop.sh       # 一键起全套(agent+SITL+launch)
└── px4_overlay/                 # 需覆盖到 PX4-Autopilot 的文件(见下)
    └── Tools/simulation/gazebo-classic/
        ├── sitl_run.sh                          # 改:iris spawn 坐标 1.01 0.98
        └── sitl_gazebo-classic/
            ├── worlds/iris_rover_coop.world     # 新:iris+rover 共存世界
            └── models/rover_ros2/               # 新:ROS2 版阿克曼 rover 模型
```

---

## 安装

本仓库**不含 PX4 本体**(PX4 是上游大仓库)。需先准备好 PX4 与 ROS 2 环境,再把
`px4_overlay/` 覆盖进去、把 `ros2_ws/src/offboard_control` 放进你的 colcon 工作区。

### 1. 前置环境
- [PX4-Autopilot **v1.14.4**](https://github.com/PX4/PX4-Autopilot/tree/v1.14.4)(已能跑 `make px4_sitl gazebo-classic`)
- Gazebo-classic 11、ROS 2 Humble
- `px4_msgs`、`MicroXRCEAgent`(uXRCE-DDS)

### 2. 覆盖 PX4 文件
```bash
# 假设 PX4 在 ~/PX4-Autopilot
cp -r px4_overlay/Tools ~/PX4-Autopilot/
```
> 覆盖了 1 个改动文件(`sitl_run.sh` 的 iris spawn 坐标)+ 2 个新增(共存 world、`rover_ros2` 模型)。

### 3. 编译 ROS 2 包
```bash
# 假设工作区在 ~/multi_agent_ws
cp -r ros2_ws/src/offboard_control ~/multi_agent_ws/src/
cd ~/multi_agent_ws && colcon build --symlink-install --packages-select offboard_control
```

---

## 运行

### 一键(推荐)
```bash
~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh            # 全套 + RViz(无画面)
GUI=1 ~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh      # 打开 Gazebo 画面
~/multi_agent_ws/src/offboard_control/scripts/run_coop.sh drive:=false  # 关自动巡逻(改手动驾驶)
```

### 手动键盘开小车
```bash
GUI=1 ~/.../run_coop.sh drive:=false      # 关掉自动巡逻
# 另一个终端:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/rover/cmd_vel
```

完整运行方式、参数、踩坑见 **[docs/readme2.md](docs/readme2.md)**;架构详解见
**[docs/Architecture.md](docs/Architecture.md)**。

---

## 核心约束(踩过坑,勿动)

- **PX4 锁定 v1.14.4**,Gazebo 用 **classic 11**(不是新版 `gz sim`)。
- rover **必须随 world 加载**,不能 runtime spawn(否则 ackermann 插件算不出轮距 → odom NaN)。
- rover 驱动 PID 增益已压低(steering 300 / linear 150 / D=0),`max_step_size` 须保持 0.004
  (PX4 lockstep 约束)。照搬 demo 高增益会在粗物理下发散成 NaN。
