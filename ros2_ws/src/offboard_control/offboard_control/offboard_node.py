#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# 导入 PX4 消息
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

class OffboardControl(Node):
    def __init__(self):
        super().__init__('offboard_control')

        # 配置 QoS（与 PX4 通信必须使用特定的 QoS）
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 创建发布者
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # 设置 10Hz 的定时器
        timer_period = 0.1
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.offboard_setpoint_counter = 0
        
        # 定义 5x5 正方形的航点 (NED 坐标系: 北, 东, 下)
        # Z = -5.0 表示高度 5 米
        self.waypoints = [
            [0.0, 0.0, -5.0],   # 起飞点上方
            [5.0, 0.0, -5.0],   # 向北 5 米
            [5.0, 5.0, -5.0],   # 向北 5 米，向东 5 米
            [0.0, 5.0, -5.0]    # 向东 5 米
        ]
        self.current_wp_index = 0
        self.timer_ticks = 0

    def timer_callback(self):
        # 1. 永远先发送心跳和目标点
        self.publish_offboard_control_heartbeat()
        self.publish_trajectory_setpoint()

        # 2. 累积发送 10 个点（1秒）后，再切模式和解锁
        if self.offboard_setpoint_counter == 10:
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0) # 切换到 Offboard 模式
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0) # 解锁
            self.get_logger().info("发送解锁和 Offboard 模式指令！")

        if self.offboard_setpoint_counter < 11:
            self.offboard_setpoint_counter += 1

        # 3. 每 100 个 tick (10秒) 切换下一个航点
        self.timer_ticks += 1
        if self.timer_ticks >= 100:
            self.timer_ticks = 0
            self.current_wp_index = (self.current_wp_index + 1) % len(self.waypoints)
            self.get_logger().info(f"前往下一个航点: {self.waypoints[self.current_wp_index]}")

    def publish_offboard_control_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_trajectory_setpoint(self):
        msg = TrajectorySetpoint()
        # 获取当前目标点
        wp = self.waypoints[self.current_wp_index]
        msg.position = [wp[0], wp[1], wp[2]]
        msg.yaw = 0.0 # 机头朝向正北
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    offboard_control = OffboardControl()
    rclpy.spin(offboard_control)
    offboard_control.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
