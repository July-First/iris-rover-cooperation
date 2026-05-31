#!/usr/bin/env python3
"""
rover_drive —— 用原生 ROS 2 cmd_vel 驱动地面 rover 沿正方形路线巡逻。

与 multi_follower 一起运行, 即可看到 "iris 跟随移动的 rover"。

架构(2026-05 切换后): rover 是 gazebo ackermann 模型, 不再是 PX4 载具。
- 订阅 /rover/odom (nav_msgs/Odometry, ENU, 原点在 rover 出生点) 做反馈。
- 发布 /rover/cmd_vel (geometry_msgs/Twist): linear.x 前进速度, angular.z 转向角速度。

控制律: 朝当前航点算航向误差 -> 比例转向 + 误差大时减速。
指令限幅在已验证安全的范围内(linear<=1.5, angular<=0.3); 超过会在 PX4 lockstep
的粗糙 4ms 物理下让 ackermann 插件 odom 发散成 NaN(见 debug1.md)。
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                       DurabilityPolicy)

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def yaw_from_quat(q):
    """从四元数取 yaw(绕 Z)。"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a):
    """把角度归一化到 (-pi, pi]。"""
    return math.atan2(math.sin(a), math.cos(a))


class RoverDrive(Node):
    def __init__(self):
        super().__init__('rover_drive')

        # gazebo_ros odom 是 RELIABLE + VOLATILE
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---------------- 可调参数 ----------------
        side = float(self.declare_parameter('square_side', 10.0).value)
        self.accept_radius = float(self.declare_parameter('accept_radius', 1.5).value)
        # 安全限幅(见 debug1.md, 别调高)
        self.max_lin = float(self.declare_parameter('max_linear', 1.5).value)
        self.max_ang = float(self.declare_parameter('max_angular', 0.3).value)
        # 转向比例增益
        self.k_ang = float(self.declare_parameter('k_angular', 1.2).value)
        self.odom_topic = str(self.declare_parameter('rover_odom_topic', '/rover/odom').value)
        self.cmd_topic = str(self.declare_parameter('rover_cmd_topic', '/rover/cmd_vel').value)

        # 正方形 4 个角相对「巡逻原点」的偏移(米)。/rover/odom 给的是世界坐标,
        # 所以把收到的首帧 odom 当原点, 正方形就围绕 rover 出生点展开。
        self.side = side
        self.wp_offsets = [
            [side, 0.0],
            [side, side],
            [0.0, side],
            [0.0, 0.0],
        ]
        self.origin = None        # 首帧 odom 填入
        self.waypoints = None
        self.wp_idx = 0

        # ---------------- 订阅 / 发布 ----------------
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, odom_qos)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)

        self.pos = [0.0, 0.0]
        self.yaw = 0.0
        self.got_odom = False

        self.timer = self.create_timer(0.05, self.loop)   # 20 Hz
        self.get_logger().info(
            f'rover_drive 启动: 正方形边长={side}m, '
            f'max_lin={self.max_lin}, max_ang={self.max_ang}, '
            f'cmd_topic={self.cmd_topic}')

    # ---------------- 回调 ----------------
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.pos = [float(p.x), float(p.y)]
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        if not self.got_odom:
            self.got_odom = True
            self.origin = list(self.pos)
            self.waypoints = [[self.origin[0] + dx, self.origin[1] + dy]
                              for dx, dy in self.wp_offsets]
            self.get_logger().info(
                f'已收到 rover odom: 巡逻原点={self.origin}, yaw={self.yaw:.2f}, '
                f'航点={self.waypoints}')

    # ---------------- 主循环 ----------------
    def loop(self):
        cmd = Twist()
        if not self.got_odom:
            self.cmd_pub.publish(cmd)   # 还没里程计, 先发零
            return

        wp = self.waypoints[self.wp_idx]
        dx = wp[0] - self.pos[0]
        dy = wp[1] - self.pos[1]
        dist = math.hypot(dx, dy)

        # 到达 -> 下一个航点(循环)
        if dist < self.accept_radius:
            self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
            self.get_logger().info(
                f'到达航点, 前往下一个: {self.waypoints[self.wp_idx]}')
            wp = self.waypoints[self.wp_idx]
            dx = wp[0] - self.pos[0]
            dy = wp[1] - self.pos[1]

        # 航向误差 -> 转向
        heading_err = wrap_pi(math.atan2(dy, dx) - self.yaw)
        ang = max(-self.max_ang, min(self.max_ang, self.k_ang * heading_err))

        # 航向误差大时减速(cos 衰减), 保证先对准再加速
        speed_scale = max(0.0, math.cos(heading_err))
        lin = self.max_lin * speed_scale

        cmd.linear.x = lin
        cmd.angular.z = ang
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = RoverDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
