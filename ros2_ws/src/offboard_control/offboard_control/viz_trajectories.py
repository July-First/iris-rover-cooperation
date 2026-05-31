#!/usr/bin/env python3
"""
viz_trajectories —— 把 iris(空) 与 rover(地) 的位姿/轨迹发给 RViz 可视化。

统一参考系: gazebo 世界系 ENU, frame_id = 'world'(RViz fixed frame 用 world)。
- rover: 订阅 /rover/ground_truth/odom(已是 world ENU) -> 直接用。
- iris : 订阅 /fmu/out/vehicle_local_position(PX4 NED, 原点=iris 出生点) ->
         NED->ENU 并加 iris 出生点偏移, 转到 world 系。

发布:
- /viz/rover_path, /viz/iris_path  (nav_msgs/Path, 绿/蓝轨迹)
- /viz/markers                     (visualization_msgs/MarkerArray:
                                     两个当前位置球 + 一条「跟随连线」+ 文字)
- static TF map->world(identity)   让 RViz 的 fixed frame 有 TF 可解析
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                       DurabilityPolicy)

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from px4_msgs.msg import VehicleLocalPosition

from tf2_ros import StaticTransformBroadcaster


class VizTrajectories(Node):
    def __init__(self):
        super().__init__('viz_trajectories')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=10)

        # ---------------- 参数 ----------------
        self.frame = str(self.declare_parameter('frame_id', 'world').value)
        off = self.declare_parameter('iris_origin_enu', [1.01, 0.98]).value
        self.iris_origin_enu = [float(off[0]), float(off[1])]
        self.max_pts = int(self.declare_parameter('max_path_points', 3000).value)
        rover_odom = str(self.declare_parameter(
            'rover_odom_topic', '/rover/ground_truth/odom').value)

        # ---------------- 订阅 ----------------
        self.create_subscription(Odometry, rover_odom, self.rover_cb, odom_qos)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.iris_cb, px4_qos)

        # ---------------- 发布 ----------------
        self.rover_path_pub = self.create_publisher(Path, '/viz/rover_path', 10)
        self.iris_path_pub = self.create_publisher(Path, '/viz/iris_path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/viz/markers', 10)

        self.rover_path = Path()
        self.rover_path.header.frame_id = self.frame
        self.iris_path = Path()
        self.iris_path.header.frame_id = self.frame
        self.rover_xyz = None
        self.iris_xyz = None

        # static TF map->world(identity), 让 RViz 能解析 fixed frame
        self.static_tf = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = self.frame
        tf.transform.rotation.w = 1.0
        self.static_tf.sendTransform(tf)

        self.timer = self.create_timer(0.1, self.publish_all)   # 10 Hz
        self.get_logger().info(
            f'viz 启动: frame={self.frame}, iris_origin_enu={self.iris_origin_enu}, '
            f'rover_odom={rover_odom}')

    # ---------------- 回调 ----------------
    def rover_cb(self, msg):
        p = msg.pose.pose.position
        self.rover_xyz = (float(p.x), float(p.y), float(p.z))
        self._append(self.rover_path, self.rover_xyz)

    def iris_cb(self, msg):
        # PX4 NED(x=北,y=东,z=下) -> world ENU(东,北,上) + iris 出生点偏移
        if not (msg.xy_valid and msg.z_valid):
            return
        e = self.iris_origin_enu[0] + float(msg.y)
        n = self.iris_origin_enu[1] + float(msg.x)
        u = -float(msg.z)
        self.iris_xyz = (e, n, u)
        self._append(self.iris_path, self.iris_xyz)

    def _append(self, path, xyz):
        ps = PoseStamped()
        ps.header.frame_id = self.frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = xyz
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)
        if len(path.poses) > self.max_pts:
            path.poses.pop(0)

    # ---------------- 周期发布 ----------------
    def publish_all(self):
        now = self.get_clock().now().to_msg()
        self.rover_path.header.stamp = now
        self.iris_path.header.stamp = now
        self.rover_path_pub.publish(self.rover_path)
        self.iris_path_pub.publish(self.iris_path)

        ma = MarkerArray()
        if self.rover_xyz is not None:
            ma.markers.append(self._sphere(0, self.rover_xyz, (0.1, 0.9, 0.1), now))
            ma.markers.append(self._text(10, self.rover_xyz, 'rover', (0.1, 0.9, 0.1), now))
        if self.iris_xyz is not None:
            ma.markers.append(self._sphere(1, self.iris_xyz, (0.1, 0.4, 1.0), now))
            ma.markers.append(self._text(11, self.iris_xyz, 'iris', (0.1, 0.4, 1.0), now))
        if self.rover_xyz is not None and self.iris_xyz is not None:
            ma.markers.append(self._link(20, self.rover_xyz, self.iris_xyz, now))
        if ma.markers:
            self.marker_pub.publish(ma)

    def _base(self, mid, now, mtype):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = now
        m.ns = 'coop'
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def _sphere(self, mid, xyz, rgb, now):
        m = self._base(mid, now, Marker.SPHERE)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
        m.scale.x = m.scale.y = m.scale.z = 0.8
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 0.9
        return m

    def _text(self, mid, xyz, text, rgb, now):
        m = self._base(mid, now, Marker.TEXT_VIEW_FACING)
        m.pose.position.x, m.pose.position.y = xyz[0], xyz[1]
        m.pose.position.z = xyz[2] + 0.9
        m.scale.z = 0.6
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        m.text = text
        return m

    def _link(self, mid, a, b, now):
        m = self._base(mid, now, Marker.LINE_LIST)
        m.scale.x = 0.08
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.85, 0.1, 0.8
        m.points = [Point(x=a[0], y=a[1], z=a[2]), Point(x=b[0], y=b[1], z=b[2])]
        return m


def main(args=None):
    rclpy.init(args=args)
    node = VizTrajectories()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
