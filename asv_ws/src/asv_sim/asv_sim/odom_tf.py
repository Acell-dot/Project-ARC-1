#!/usr/bin/env python3
"""Ground-truth odometry dari Gazebo -> TF map->base_link dan /robot_pose (frame map).

Plugin OdometryPublisher bisa mengeluarkan pose absolut (world) atau relatif terhadap pose awal.
Dideteksi otomatis pada pesan pertama: bila dekat (0,0) dianggap relatif dan digeser ke pose spawn.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class OdomTf(Node):
    def __init__(self):
        super().__init__('odom_tf')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.sx = self.get_parameter('spawn_x').value
        self.sy = self.get_parameter('spawn_y').value
        self.sth = self.get_parameter('spawn_yaw').value
        self.relative = None
        self.br = TransformBroadcaster(self)
        self.pub = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom_map', 10)
        self.pub_path = self.create_publisher(Path, '/robot_path', 2)
        self.pub_mk = self.create_publisher(MarkerArray, '/robot_marker', 2)
        self.trail = Path()
        self.trail.header.frame_id = 'map'
        self.last_trail = None
        self.create_timer(0.5, self.pub_marker)
        self.create_subscription(Odometry, '/odom_gt', self.cb, 10)

    def cb(self, msg):
        p = msg.pose.pose
        x, y, th = p.position.x, p.position.y, yaw_of(p.orientation)
        if self.relative is None:
            d_abs = math.hypot(x - self.sx, y - self.sy)
            d_rel = math.hypot(x, y)
            self.relative = d_rel < d_abs
            self.get_logger().info('odom_gt terdeteksi %s (pesan pertama: %.2f, %.2f)' %
                                   ('RELATIF terhadap spawn' if self.relative else 'ABSOLUT (world)', x, y))
        if self.relative:
            c, s = math.cos(self.sth), math.sin(self.sth)
            x, y, th = self.sx + c * x - s * y, self.sy + s * x + c * y, th + self.sth
        qz, qw = math.sin(th / 2), math.cos(th / 2)
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.br.sendTransform(t)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = msg.header.stamp, 'map'
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        self.pub.publish(ps)

        od = Odometry()
        od.header = ps.header
        od.child_frame_id = 'base_link'
        od.pose.pose = ps.pose
        od.twist = msg.twist
        self.pub_odom.publish(od)

        # jejak lintasan (titik baru tiap >= 0.15 m)
        if self.last_trail is None or math.hypot(x - self.last_trail[0], y - self.last_trail[1]) >= 0.15:
            self.last_trail = (x, y)
            self.trail.header.stamp = msg.header.stamp
            self.trail.poses.append(ps)
            if len(self.trail.poses) > 4000:
                self.trail.poses = self.trail.poses[-4000:]
            self.pub_path.publish(self.trail)

    def pub_marker(self):
        """Penanda robot yang diperbesar (frame base_link, ikut robot): panah arah hadap + footprint + label."""
        arr = MarkerArray()

        def mk(i, typ, sx, sy, sz, rgba, x=0.0, z=0.0):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.ns, m.id, m.type, m.action = 'asv', i, typ, Marker.ADD
            m.pose.position.x, m.pose.position.z = x, z
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            m.frame_locked = True
            return m
        arr.markers.append(mk(0, Marker.ARROW, 1.2, 0.30, 0.30, (0.0, 1.0, 1.0, 0.95), z=0.15))   # arah hadap
        arr.markers.append(mk(1, Marker.CUBE, 0.50, 0.30, 0.04, (1.0, 0.5, 0.0, 0.9), z=0.02))    # footprint
        t = mk(2, Marker.TEXT_VIEW_FACING, 0.0, 0.0, 0.5, (1.0, 1.0, 1.0, 1.0), z=0.9)
        t.text = 'ASV'
        arr.markers.append(t)
        self.pub_mk.publish(arr)


def main():
    rclpy.init()
    node = OdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
