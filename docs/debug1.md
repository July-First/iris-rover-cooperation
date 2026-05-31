# 调试记录 1：rover_ros2 在 PX4 lockstep gazebo 里发 cmd_vel 不动 / odom NaN

> 场景：陆空协同。PX4 + iris（空中，PX4 路线）与 rover（地面，ROS 2 路线）共存于同一个
> gazebo-classic 世界 `iris_rover_coop.world`。rover 用 `libgazebo_ros_ackermann_drive`
> 插件接 `/rover/cmd_vel`，发布 `/rover/odom`。
> 环境：PX4 v1.14.4 + gazebo-classic 11.10.2 + ROS 2 Humble（均锁定不可升级）。
> 解决日期：2026-05-29。

---

## 0. 最终结论（先看这个）

三个相互独立的问题叠在一起，逐个排掉才跑通：

| # | 现象 | 真正原因 | 修复 |
|---|------|----------|------|
| 1 | 「rover 在原点、pose 没生效」 | **误诊**：`gz model -m rover -p` 对存在的模型也返回 `0 0 0`，工具不可靠 | 改用 `gz model -i` / `gz topic -e .../pose/info` / `/rover/odom` 做权威判据 |
| 2 | spawn 进去的 rover odom 恒 NaN | 插件在 `Load()` 从 link **世界位姿**自动算轮距/轮径，且**无 SDF 覆盖标签**；runtime spawn 时 link 还没就位 → 轮距=0 → NaN | **不要 spawn_entity**，把 rover 写进 world 随启动加载 |
| 3 | 发大速度 cmd_vel 后 odom 锁死 NaN、车冻结 | demo 默认高 PID 增益 × lockstep 粗糙 4ms 物理 → 瞬时巨大力矩 → ODE 发散 → 轮子 joint 速度炸 NaN → 污染插件 odom | 降低 PID 增益（steering 1500→300、linear 1000→150，D 全置 0） |

**改动的文件**
- `Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/iris_rover_coop.world`
  - rover 用 `<include>` 随 world 启动加载（pose `3 0 0.3`）
  - `<solver><iters>` 10 → 100（辅助，改善求解收敛）
  - `<max_step_size>` 保持 **0.004 不动**（lockstep 时序依赖它，不能改）
- `Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/rover_ros2/rover_ros2.sdf`
  - `left/right_steering_pid_gain` 1500 → **300**
  - `linear_velocity_pid_gain` 1000 → **150**
  - 三个 PID 的 D 项 → **0**

---

## 1. 排查时间线（怎么一步步逼近的）

### 步骤 A：先验证静态产物
- `gz sdf -k iris_rover_coop.world` 校验通过。
- 确认 `gz` 是 `/usr/bin/gz-11.10.2`（`gazebo` 包），即 **Gazebo Classic 自带工具**，
  不是新版 Gazebo 的 `gz sim`——所以读数来自正确工具。（用户当场质疑过这点，值得记一笔。）
- 确认 ackermann 插件块的 joint 名（`front_left_wheel_joint` 等）、namespace `/rover`、
  steering joint 都存在。

### 步骤 B：起 SITL，跑通到「能 spawn」
```bash
export ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop HEADLESS=1
make px4_sitl gazebo-classic     # ROS_VERSION=2 触发 sitl_run.sh 启用 ros_init/ros_factory
```
- `ros2 service list | grep spawn` → `/spawn_entity` 在线（factory 插件加载成功）。
- `spawn_entity.py -entity rover -file rover_ros2.sdf -x 3 -y 0 -z 0.3` → Successfully spawned。
- 节点 `/rover/ackermann_drive`、话题 `/rover/{cmd_vel,odom,distance}` 都在，`use_sim_time=True`。

### 步骤 C：第一次发 cmd_vel —— 出问题
- spawn 后 `gz model -m rover -p` 一开始读到 `3.017...`，发完 cmd_vel 后变成 `0 0 0`。
- `/rover/odom` 位置恒 0，车不动。

### 步骤 D：定位「gz -p 不可靠」（坑 #1）
- 同一个 `gz model -p`：查 **iris 返回正确 pose**，查 **rover 返回全零**。
- 但 `gz model -m rover -i` 显示 rover 确实存在（name "rover", id ...）。
- → `gz model -p` 这个子命令对某些模型会返回 0，不能作为判据。

### 步骤 E：抓到 NaN（关键判据）
```bash
ros2 topic echo /rover/odom --once --field twist.twist
# linear.x: .nan   linear.y: .nan   angular.z: .nan
```
- **odom twist 是 NaN**，而 odom header.stamp 在推进、`/clock` 在推进。
- 静止（无 cmd_vel）时 twist 也 NaN → 当时判断是「几何自动计算 NaN」。

### 步骤 F：排除「joint 前缀」假设
- 把日志的 `\r` 转成 `\n` 再 grep（pxh> 刷屏用 `\r` 不换行，会吃掉插件输出！）：
  ```bash
  tr '\r' '\n' < /tmp/px4_sitl.log | grep -i ackermann
  ```
- 只看到 `Steering wheel joint [steering_wheel_joint] not found`（可选装饰件，无害）
  和 `Publishing odom transforms` → joint 都找到了，**前缀不是问题**。

### 步骤 G：确认插件无几何覆盖标签
```bash
strings -n5 libgazebo_ros_ackermann_drive.so | grep -iE "wheel|separation|diameter|radius"
```
- 读取的标签里**没有** wheel_separation / wheel_diameter / wheel_radius
  → 几何全靠从模型自动算，无法在 SDF 里手填。
- 轮子 collision 是规整 `<cylinder>`(radius 0.3175)，不是 mesh → 几何本可算。
- → 推断：**runtime spawn 时 Load() 在 link 就位前执行 → 轮距=0 → NaN**（坑 #2）。

### 步骤 H：还原 world-include（坑 #2 的修复），重启验证
- rover 写回 world，随启动加载。
- 重启后**静止 twist 变成有限小噪声**（NaN 消失！）、位置 x≈3.0（pose 也生效了）。
- → 证实「随 world 启动加载」修好了几何 NaN。

### 步骤 I：但发 cmd_vel 又 NaN —— 还有第二个 NaN
- 静止干净，但发 `{linear 3.0, angular 0.2}` 后 twist 立刻 NaN 锁死。
- 试 D=0（怀疑 PID 微分除 dt）→ 仍 NaN。
- 试 world `<iters>` 10→100（怀疑求解器粗）→ 仍 NaN。

### 步骤 J：隔离触发点（决定性实验）
逐步加码，每次发完查 twist 是否 NaN：

| 指令 | 结果 |
|------|------|
| linear 0.5, angular 0   | ✅ 前进 3m，twist=0.5 跟踪 |
| linear 0.5, angular 0.1 | ✅ 前进+转弯（y: -0.01→0.23） |
| linear 2.0, angular 0.3 | ❌ NaN（之前已开到 x=29,y=7） |

- → **小指令完全正常，大速度指令必炸**。结合 Task 1 单独跑（非 lockstep）同 SDF 能动，
  锁定根因 = **高 PID 增益在粗糙 lockstep 物理下产生瞬时巨大力矩 → ODE 发散**（坑 #3）。
- 对照 `gazebo_ros_ackermann_drive_demo.world`：demo 用 gazebo **默认精细物理**
  （1ms step、~50 iters）才扛得住 1500/1000 的增益。

### 步骤 K：降增益，重启验证（坑 #3 的修复）
- steering 1500→300、linear 1000→150。
- 重启后发 `{linear 2.0, angular 0.3}` 6s：
  - twist linear.x=1.83、angular.z=0.264（有限，跟踪目标）
  - 位置 x: 3.0→9.77, y: -0.0005→8.20（沿曲线行驶）**无 NaN**
- 零指令 → twist 回到 ~0 干净停车；gz 真值位姿 (3.95,1.35,0.02) 非零非 NaN；
  PX4「Ready for takeoff!」，iris 与 ackermann 节点健康。

---

## 2. 复现 & 验证命令

```bash
# 启动（单终端即可，rover 随 world 加载）
cd ~/PX4-Autopilot
rm -f build/px4_sitl_default/rootfs/parameters*.bson          # 清残留机型参数
rm -rf build/px4_sitl_default/rootfs/0 build/px4_sitl_default/rootfs/1
export ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop HEADLESS=1
make px4_sitl gazebo-classic

# 等日志出现（\r 转 \n 再看）：
#   tr '\r' '\n' < log | grep "Publishing odom transforms"   # 插件就绪
#   "Simulator connected on TCP port 4560."                   # PX4↔gazebo 就绪

# 控制 rover
source /opt/ros/humble/setup.bash
ros2 topic pub -r 20 /rover/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 0.3}}"

# 验证（不要信 gz model -p！）
ros2 topic echo /rover/odom --once --field twist.twist          # 应有限，非 .nan
gz model -m rover -i | head -12                                 # 权威存在性
gz topic -e /gazebo/default/pose/info | tr '}' '\n' | grep 'name: "rover" '   # 权威世界位姿
```

---

## 3. 经验教训（通用，不限本项目）

1. **gazebo-classic 的 `gz model -m X -p` 不可靠**，会对存在的模型返回 `0 0 0`。
   判断模型位姿/存活用 `gz model -i`、`gz topic -e /gazebo/default/pose/info`，或插件自己的 odom。
2. **NaN 是强信号**：`ros2 topic echo --field twist.twist` 一眼看出来。看到 NaN 先分清是
   「静止就 NaN」（几何/参数问题）还是「发指令才 NaN」（动力学/求解器发散）。
3. **PX4 SITL 日志用 `\r` 刷 `pxh>` 提示符**，普通 grep 会把同行的插件输出一起吃掉；
   先 `tr '\r' '\n'` 再 grep。
4. **gazebo_ros 的驱动插件（ackermann/diff_drive）从模型几何自动算参数**，
   runtime spawn 容易在 link 就位前 Load → 几何=0 → NaN。让带这类插件的模型**随 world 启动加载**最稳。
5. **别直接照搬 gazebo demo 的 PID 增益到 PX4 lockstep**：demo 假设精细物理（1ms/50iters），
   PX4 lockstep 是粗糙 4ms step，高 P 会让求解器发散。`max_step_size` 受 lockstep 约束不能随便改，
   只能改 `<iters>` 和降增益。
6. **小步隔离**：线速度 vs 转向、小指令 vs 大指令，逐个变量试，比一上来发激进指令更快定位。
