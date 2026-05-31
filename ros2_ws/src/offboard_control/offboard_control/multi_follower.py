#!/usr/bin/env python3
"""
multi_follower —— 让 iris(PX4 路线) 悬停跟随地面 rover(ROS 2 路线)。

架构(2026-05 切换后):
- iris  = px4 实例 1 -> 命名空间 /px4_1 -> MAV_SYS_ID = 2，走 PX4 uXRCE-DDS
          (OffboardControlMode + TrajectorySetpoint + VehicleCommand)。
- rover = gazebo ackermann 模型，走原生 ROS 2: 订阅其 nav_msgs/Odometry 话题
          /rover/odom (不再是 /px4_2/...，rover 已不是 PX4 载具)。

坐标系(关键易错点):
- /rover/odom 在 gazebo 世界系 = ENU(x=东, y=北, z=上)，原点在 rover 出生点。
- PX4 TrajectorySetpoint 在 iris 局部 NED(x=北, y=东, z=下)，原点在 iris 出生点。
- 变换: 先把 rover 的 ENU 位移加上「rover 出生点相对 iris 出生点的 ENU 偏移」得到
        rover 在 iris-ENU 系里的坐标，再 ENU->NED: N=ENU_y, E=ENU_x, D=-ENU_z。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                       DurabilityPolicy)

from px4_msgs.msg import (
    TrajectorySetpoint, OffboardControlMode, VehicleCommand, VehicleStatus,
    VehicleLocalPosition,
)
from nav_msgs.msg import Odometry


class MultiAgentFollower(Node):
    def __init__(self):
        super().__init__('multi_agent_follower')

        # 与 PX4 uXRCE-DDS 通信的标准 QoS(BEST_EFFORT + TRANSIENT_LOCAL)
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # gazebo_ros 发布的 odom 是 RELIABLE + VOLATILE。若用上面的 TRANSIENT_LOCAL
        # 订阅会因 durability 不兼容而一条都收不到 —— 这里必须用 VOLATILE。
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---------------- 可调参数 ----------------
        # iris 的 PX4 话题命名空间。多机 sitl_multiple_run.sh -s "iris:1" -> 'px4_1';
        # 单机 make px4_sitl gazebo-classic(实例0) -> 'fmu' 且 uav_sys_id=1。
        self.px4_ns = str(self.declare_parameter('px4_ns', 'px4_1').value).strip('/')
        # 话题前缀: 多机 '/px4_1'; 单机实例0 命名空间为空 -> '' (话题即 /fmu/...)
        self.px4_prefix = f'/{self.px4_ns}' if self.px4_ns else ''
        # iris 的 MAV_SYS_ID(多机实例1 -> 2; 单机实例0 -> 1)
        self.uav_sys_id = int(self.declare_parameter('uav_sys_id', 2).value)
        # iris 的 PX4-NED 原点在 gazebo 世界系 ENU 里的位置 [东, 北] (米)。
        # /rover/odom 给的是 rover 的世界 ENU 坐标(已验证 odom≈gz 真值)，iris 的 PX4
        # local_position 原点 = iris 出生点。两者都以 gazebo 世界为参考，差值 = iris 出生点。
        # 跟随点 = ENU->NED(rover_world - iris_origin)。iris 若在世界原点则填 [0,0]；
        # 实测本 world 里 iris 出生在约 (1.0, 0.98)，按需 `gz topic -e .../pose/info` 量一下再填。
        off = self.declare_parameter('iris_origin_enu', [0.0, 0.0]).value
        self.iris_origin_enu = [float(off[0]), float(off[1])]
        # rover odom 话题。默认用 ground-truth(无漂移, P2); 想看轮速 odom 漂移
        # 效果可改成 /rover/odom。
        self.odom_topic = str(
            self.declare_parameter('rover_odom_topic', '/rover/ground_truth/odom').value)
        # 跟随高度 (米, 正值)
        self.follow_alt = float(self.declare_parameter('follow_altitude', 5.0).value)
        # ---- P4 防撞 ----
        # 先爬升后跟随: iris 升到该高度(米)之前只在自己起飞点上方垂直爬升,
        # 不向 rover 平移, 避免起飞阶段贴地斜冲撞到附近的 rover。
        self.safe_takeoff_alt = float(
            self.declare_parameter('safe_takeoff_alt', 3.0).value)
        # 跟随时相对 rover 的水平偏移 [北, 东] (米)。默认正上方; 想让 iris 偏在
        # rover 斜后方可设非零, 进一步降低低空贴近风险。
        fo = self.declare_parameter('follow_offset_ned', [0.0, 0.0]).value
        self.follow_offset_ned = [float(fo[0]), float(fo[1])]

        # ---------------- 订阅 ----------------
        # 地面 rover 的里程计 (nav_msgs/Odometry, ENU)
        self.create_subscription(
            Odometry, self.odom_topic, self.rover_odom_cb, odom_qos)
        # iris 状态 —— 判断是否已解锁 / 进入 Offboard
        self.create_subscription(
            VehicleStatus, f'{self.px4_prefix}/fmu/out/vehicle_status',
            self.uav_status_callback, px4_qos)
        # iris 本地位置(NED) —— 取高度判断是否爬升到位, 并记起飞点 xy
        self.create_subscription(
            VehicleLocalPosition, f'{self.px4_prefix}/fmu/out/vehicle_local_position',
            self.uav_local_pos_callback, px4_qos)

        # ---------------- 发布 ----------------
        self.uav_offboard_mode_pub = self.create_publisher(
            OffboardControlMode, f'{self.px4_prefix}/fmu/in/offboard_control_mode', px4_qos)
        self.uav_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, f'{self.px4_prefix}/fmu/in/trajectory_setpoint', px4_qos)
        self.uav_command_pub = self.create_publisher(
            VehicleCommand, f'{self.px4_prefix}/fmu/in/vehicle_command', px4_qos)

        # rover 在自身 odom(ENU) 系里的位置
        self.rover_enu = [0.0, 0.0, 0.0]
        self.got_rover = False
        self.uav_armed = False
        self.uav_offboard = False
        self.tick = 0
        # iris 起飞点 (NED 北,东) 与当前高度; climbed 一旦置位就不再回退
        self.takeoff_ne = None
        self.iris_alt = 0.0
        self.climbed = False

        self.timer = self.create_timer(0.1, self.timer_callback)   # 10 Hz
        self.get_logger().info(
            f'follower 启动: px4_ns={self.px4_ns or "(empty/fmu)"}, '
            f'uav_sys_id={self.uav_sys_id}, '
            f'iris_origin_enu={self.iris_origin_enu}, '
            f'odom_topic={self.odom_topic}, follow_altitude={self.follow_alt}')

    # ---------------- 回调 ----------------
    def rover_odom_cb(self, msg):
        p = msg.pose.pose.position
        self.rover_enu = [float(p.x), float(p.y), float(p.z)]
        if not self.got_rover:
            self.got_rover = True
            self.get_logger().info(f'已收到 rover odom(ENU): {self.rover_enu}')

    def uav_status_callback(self, msg):
        self.uav_armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self.uav_offboard = (msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def uav_local_pos_callback(self, msg):
        if msg.xy_valid and self.takeoff_ne is None:
            self.takeoff_ne = [float(msg.x), float(msg.y)]   # 起飞点 (北, 东)
        if msg.z_valid:
            self.iris_alt = -float(msg.z)                    # NED z 向下 -> 高度
            if not self.climbed and self.iris_alt >= self.safe_takeoff_alt:
                self.climbed = True
                self.get_logger().info(
                    f'已爬升到安全高度 {self.iris_alt:.1f}m, 开始水平跟随 rover')

    # ---------------- 主循环 ----------------
    def timer_callback(self):
        self.tick += 1

        # 1. 持续发送 Offboard 心跳 (必须先于解锁, 且不能中断)
        self.publish_heartbeat()

        # 2. 持续发送目标点: rover 正上方 follow_alt 米
        self.publish_setpoint()

        # 3. 发够 1 秒心跳后, 若还没进入 Offboard 或还没解锁, 每秒重试一次。
        if self.tick >= 10 and not (self.uav_armed and self.uav_offboard):
            if self.tick % 10 == 0:
                self.engage_offboard_mode()
                self.arm_uav()
                self.get_logger().info(
                    f'发送 Offboard+解锁指令 (armed={self.uav_armed}, '
                    f'offboard={self.uav_offboard})')

    # ---------------- 发布辅助 ----------------
    def publish_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = self.now_us()
        self.uav_offboard_mode_pub.publish(msg)

    def publish_setpoint(self):
        sp = TrajectorySetpoint()
        if not self.climbed:
            # P4 先爬升: 在起飞点正上方垂直升到 follow_alt, 不向 rover 平移,
            # 避免低空斜冲撞到附近的 rover。还没拿到起飞点就用 (0,0)。
            n, e = self.takeoff_ne if self.takeoff_ne is not None else (0.0, 0.0)
            sp.position = [n, e, -self.follow_alt]
        else:
            # 爬升到位后水平跟随: rover 相对 iris-NED 原点的位移(ENU->NED) + 水平偏移
            rover_e = self.rover_enu[0] - self.iris_origin_enu[0]   # 东
            rover_n = self.rover_enu[1] - self.iris_origin_enu[1]   # 北
            sp.position = [
                rover_n + self.follow_offset_ned[0],   # North
                rover_e + self.follow_offset_ned[1],   # East
                -self.follow_alt,                      # Down
            ]
        sp.yaw = 0.0
        sp.timestamp = self.now_us()
        self.uav_setpoint_pub.publish(sp)

    def arm_uav(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def engage_offboard_mode(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = p1
        msg.param2 = p2
        msg.target_system = self.uav_sys_id       # 关键: 必须 = iris 的 MAV_SYS_ID
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self.now_us()
        self.uav_command_pub.publish(msg)

    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)


def main(args=None):
    rclpy.init(args=args)
    node = MultiAgentFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
