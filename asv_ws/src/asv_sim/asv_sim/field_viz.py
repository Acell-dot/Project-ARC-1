#!/usr/bin/env python3
"""Publikasi marker lapangan (bola, box, dock, dinding) + jalur centerline ke RViz."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from geometry_msgs.msg import Point
from .field import get_lane, catmull_rom, BALL_R, MARK_R, BOX_H, ARENA_W, ARENA_H, ROAD_W

COL = {'red': (0.95, 0.1, 0.1), 'green': (0.1, 0.8, 0.15), 'blue': (0.1, 0.25, 1.0)}


def mk(i, ns, typ, x, y, z, sx, sy, sz, rgb, a=1.0):
    m = Marker()
    m.header.frame_id = 'map'
    m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
    m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], a
    return m


class FieldViz(Node):
    def __init__(self):
        super().__init__('field_viz')
        self.declare_parameter('lane', 'a')
        self.lane_name = str(self.get_parameter('lane').value)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, '/field/markers', qos)
        self.pub_path = self.create_publisher(Path, '/field/path', qos)
        self.get_logger().info('field_viz aktif (lane %s)' % self.lane_name)
        self.create_timer(1.0, self.tick)

    def tick(self):
        arr = MarkerArray()
        i = 0
        # lantai arena (supaya peta jelas terlihat) + jalan aspal tiap lintasan
        arr.markers.append(mk(i, 'floor', Marker.CUBE, ARENA_W / 2, ARENA_H / 2, -0.06, ARENA_W, ARENA_H, 0.02, (0.12, 0.30, 0.32), 1.0)); i += 1
        for name in ('a', 'b'):
            lane = get_lane(name)
            road = mk(i, 'road', Marker.LINE_STRIP, 0, 0, -0.03, ROAD_W, 0, 0, (0.22, 0.22, 0.24), 1.0); i += 1
            for px, py in catmull_rom(lane['ctrl'], 0.2):
                road.points.append(Point(x=float(px), y=float(py), z=0.0))
            arr.markers.append(road)
            tl = mk(i, 'label', Marker.TEXT_VIEW_FACING, ARENA_W * (0.25 if name == 'a' else 0.75), ARENA_H - 1.5, 0.3, 0, 0, 1.2, (1, 1, 1)); i += 1
            tl.text = 'LANE ' + name.upper()
            arr.markers.append(tl)
            for color, x, y in lane['balls']:
                arr.markers.append(mk(i, 'ball', Marker.SPHERE, x, y, BALL_R, 2 * BALL_R, 2 * BALL_R, 2 * BALL_R, COL[color])); i += 1
            for x, y in lane['marks']:
                arr.markers.append(mk(i, 'mark', Marker.SPHERE, x, y, MARK_R, 2 * MARK_R, 2 * MARK_R, 2 * MARK_R, COL['blue'])); i += 1
            for b in lane['boxes']:
                arr.markers.append(mk(i, 'box', Marker.CUBE, b['x'], b['y'], BOX_H / 2, b['sx'], b['sy'], BOX_H, COL[b['color']])); i += 1
                t = mk(i, 'label', Marker.TEXT_VIEW_FACING, b['x'], b['y'], 0.6, 0, 0, 0.35, (1, 1, 1))
                t.text = 'BOX ' + ('BIRU' if b['color'] == 'blue' else 'HIJAU'); i += 1
                arr.markers.append(t)
            d = lane['dock']
            arr.markers.append(mk(i, 'dock', Marker.CUBE, d['x'], d['y'], 0.01, d['sx'], d['sy'], 0.02, (0.85, 0.85, 0.9))); i += 1
            t = mk(i, 'label', Marker.TEXT_VIEW_FACING, d['x'], d['y'], 0.5, 0, 0, 0.35, (1, 1, 1)); t.text = 'START/FINISH'; i += 1
            arr.markers.append(t)
        # dinding & garis tengah
        w = mk(i, 'wall', Marker.LINE_STRIP, 0, 0, 0.0, 0.25, 0, 0, (0.85, 0.85, 0.85)); i += 1
        for px, py in [(0, 0), (ARENA_W, 0), (ARENA_W, ARENA_H), (0, ARENA_H), (0, 0)]:
            w.points.append(Point(x=float(px), y=float(py), z=0.0))
        arr.markers.append(w)
        c = mk(i, 'wall', Marker.LINE_STRIP, 0, 0, 0.0, 0.15, 0, 0, (1.0, 0.85, 0.1)); i += 1
        c.points.append(Point(x=ARENA_W / 2, y=0.0, z=0.0)); c.points.append(Point(x=ARENA_W / 2, y=ARENA_H, z=0.0))
        arr.markers.append(c)
        stamp = self.get_clock().now().to_msg()
        for m in arr.markers:
            m.header.stamp = stamp
        self.pub.publish(arr)
        self.n_tick = getattr(self, 'n_tick', 0) + 1
        if self.n_tick % 10 == 1:
            self.get_logger().info('publish %d marker lapangan ke /field/markers (frame map)' % len(arr.markers))

        pth = Path()
        pth.header.frame_id = 'map'
        for x, y in catmull_rom(get_lane(self.lane_name)['ctrl'], 0.2):
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            pth.poses.append(ps)
        self.pub_path.publish(pth)


def main():
    rclpy.init()
    node = FieldViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
