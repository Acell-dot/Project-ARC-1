#!/usr/bin/env python3
"""Node navigasi: membungkus Controller (asv_sim.controller) dengan topik ROS 2."""
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .controller import Controller
from .field import get_lane, wrap
from .odom_tf import yaw_of


class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')
        self.declare_parameter('lane', 'a')
        self.declare_parameter('v_nom', 0.55)
        self.declare_parameter('lookahead', 0.75)
        self.declare_parameter('start_delay', 3.0)
        lane = get_lane(self.get_parameter('lane').value)
        self.ctrl = Controller(lane, float(self.get_parameter('v_nom').value),
                               float(self.get_parameter('lookahead').value))
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.pose = None
        self.t_first = None
        self.dets, self.dets_t = [], -1e9
        self.front_min = None
        self.last_state = None
        self.create_subscription(PoseStamped, '/robot_pose', self.on_pose, 10)
        self.create_subscription(String, '/vision/detections', self.on_dets, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_trig = self.create_publisher(String, '/capture/trigger', 10)
        self.pub_status = self.create_publisher(String, '/nav/status', 10)
        self.pub_mk = self.create_publisher(MarkerArray, '/nav/markers', 5)
        self.create_timer(0.05, self.tick)
        self.get_logger().info('navigator siap, jalur %d titik, %d titik foto' %
                               (self.ctrl.n, len(self.ctrl.caps)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, m):
        p = m.pose.position
        self.pose = (p.x, p.y, yaw_of(m.pose.orientation))

    def on_dets(self, m):
        try:
            self.dets = json.loads(m.data)['dets']
            self.dets_t = self.now()
        except Exception:
            pass

    def tick(self):
        if self.pose is None:
            return
        t = self.now()
        if self.t_first is None:
            self.t_first = t
        cmd = Twist()
        if t - self.t_first < self.start_delay:
            self.pub_cmd.publish(cmd)
            return
        dets = self.dets if t - self.dets_t < 0.6 else []
        v, w, info = self.ctrl.step(self.pose, dets, self.front_min, t)
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub_cmd.publish(cmd)
        if info.get('trigger'):
            s = String()
            s.data = info['trigger']
            self.pub_trig.publish(s)
            self.get_logger().info('TRIGGER capture box %s' % info['trigger'])
        if info['state'] != self.last_state:
            self.get_logger().info('state -> %s (progress %d/%d)' % (info['state'], info['idx'], info['n']))
            self.last_state = info['state']
            if info['state'] == 'DONE':
                self.get_logger().info('FINISH: satu putaran selesai, robot berhenti di dock.')
        st = String()
        st.data = '%s | progress %.0f%% | gate=%s | box_terlihat=%s' % (
            info['state'], 100.0 * info['idx'] / max(1, info['n'] - 1),
            'ya' if info['gate'] else 'tidak', info.get('box_seen'))
        self.pub_status.publish(st)
        self.publish_markers(info)

    def publish_markers(self, info):
        arr = MarkerArray()
        x, y, th = self.pose
        txt = Marker()
        txt.header.frame_id = 'map'
        txt.ns, txt.id, txt.type, txt.action = 'nav', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = x, y, 1.2
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.5
        txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
        txt.text = info['state']
        arr.markers.append(txt)
        if info['look']:
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'nav', 1, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = info['look'][0], info['look'][1], 0.1
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.9, 0.0, 1.0
            arr.markers.append(m)
        if info['gate']:
            gx, gy = info['gate']
            c, s = math.cos(th), math.sin(th)
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'nav', 2, Marker.CYLINDER, Marker.ADD
            m.pose.position.x = x + c * gx - s * gy
            m.pose.position.y = y + s * gx + c * gy
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.35
            m.scale.z = 0.1
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 1.0, 0.9
            arr.markers.append(m)
        self.pub_mk.publish(arr)


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
