#!/usr/bin/env python3
"""Node kamera: deteksi bola/box, gambar anotasi, marker RViz, dan penyimpan foto box."""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .vision_core import detect, annotate, banner
from .odom_tf import yaw_of
from .field import CAM_FOV, CAM_PITCH, CAM_H, CAM_X

RGBA = {'red': (1.0, 0.1, 0.1), 'green': (0.1, 1.0, 0.1), 'blue': (0.2, 0.4, 1.0)}


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('lane', 'a')
        self.declare_parameter('capture_dir', os.path.expanduser('~/asv_captures'))
        self.declare_parameter('max_rate', 15.0)
        self.lane = str(self.get_parameter('lane').value).upper()
        self.cap_dir = self.get_parameter('capture_dir').value
        os.makedirs(self.cap_dir, exist_ok=True)
        self.min_dt = 1.0 / float(self.get_parameter('max_rate').value)
        self.last_t = 0.0
        self.last_raw = None
        self.last_ann = None
        self.last_dets = []
        self.last_hdr = None
        self.cap_msg = None
        self.cap_count = 0

        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, '/capture/trigger', self.on_trigger, 10)
        self.pose = None
        self.create_subscription(PoseStamped, '/robot_pose', self.on_pose, 10)
        self.n_prev = 0
        self.pub_ann = self.create_publisher(Image, '/vision/image_annotated', 5)
        self.pub_det = self.create_publisher(String, '/vision/detections', 5)
        self.pub_mk = self.create_publisher(MarkerArray, '/vision/markers', 5)
        self.pub_cap = self.create_publisher(Image, '/capture/image', 2)
        self.pub_info = self.create_publisher(String, '/capture/info', 10)
        self.create_timer(1.0, self.republish_capture)
        self.get_logger().info('vision_node siap (lane %s). Foto disimpan di %s' % (self.lane, self.cap_dir))

    # ------------------------------------------------------------
    def to_rgb(self, msg):
        arr = np.frombuffer(msg.data, np.uint8)
        ch = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
        img = arr.reshape(msg.height, msg.step // 1)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        if msg.encoding in ('bgr8', 'bgra8'):
            img = img[:, :, 2::-1]
        else:
            img = img[:, :, :3]
        return np.ascontiguousarray(img)

    def to_msg(self, rgb, header):
        m = Image()
        m.header = header
        m.height, m.width = rgb.shape[:2]
        m.encoding = 'rgb8'
        m.is_bigendian = 0
        m.step = m.width * 3
        m.data = rgb.tobytes()
        return m

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_t < self.min_dt:
            return
        self.last_t = now
        try:
            rgb = self.to_rgb(msg)
        except Exception as e:      # format tak terduga
            self.get_logger().warn('format gambar tidak didukung: %s' % e, throttle_duration_sec=5.0)
            return
        dets, hr = detect(rgb, fov=CAM_FOV, pitch=CAM_PITCH, cam_h=CAM_H, cam_x=CAM_X)
        ann = annotate(rgb, dets, hr, title='ASV lane %s' % self.lane)
        self.last_raw, self.last_ann, self.last_dets, self.last_hdr = rgb, ann, dets, msg.header
        self.pub_ann.publish(self.to_msg(ann, msg.header))
        out = String()
        out.data = json.dumps({'t': self.get_clock().now().nanoseconds * 1e-9,
                               'dets': [{k: v for k, v in d.items() if k != 'bbox'} for d in dets]})
        self.pub_det.publish(out)
        self.publish_markers(dets)

    def on_pose(self, m):
        p = m.pose.position
        self.pose = (p.x, p.y, yaw_of(m.pose.orientation))

    def publish_markers(self, dets):
        """Marker deteksi diletakkan di frame map memakai pose robot saat gambar diambil,
        jadi posisinya diam di dunia dan tidak ikut berayun saat robot berbelok."""
        if self.pose is None:
            return
        rx, ry, th = self.pose
        c, s_ = math.cos(th), math.sin(th)
        arr = MarkerArray()
        for i, d in enumerate(dets):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id = 'det', i
            m.type = Marker.SPHERE if d['kind'] == 'ball' else Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = rx + c * d['x'] - s_ * d['y']
            m.pose.position.y = ry + s_ * d['x'] + c * d['y']
            m.pose.position.z = 0.25 if d['kind'] == 'ball' else 0.06
            m.pose.orientation.w = 1.0
            sc = (0.55, 0.55, 0.55) if d['kind'] == 'ball' else (0.45, 0.65, 0.16)
            m.scale.x, m.scale.y, m.scale.z = sc
            r, g, b = RGBA[d['color']]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.6
            m.lifetime.sec = 1          # bertahan 1 dtk supaya tidak berkedip saat deteksi sesaat hilang
            arr.markers.append(m)
        for i in range(len(dets), self.n_prev):      # hapus hanya sisa id yang tidak terpakai
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.action = 'det', i, Marker.DELETE
            arr.markers.append(m)
        self.n_prev = len(dets)
        self.pub_mk.publish(arr)

    # ------------------------------------------------------------
    def on_trigger(self, msg):
        color = msg.data.strip().lower()
        if self.last_raw is None:
            self.get_logger().warn('trigger capture tapi belum ada gambar kamera')
            return
        boxes = [d for d in self.last_dets if d['kind'] == 'box' and d['color'] == color]
        found = bool(boxes)
        ann = self.last_ann.copy()
        if found:
            b = min(boxes, key=lambda d: d['range'])
            text = 'CAPTURED %s BOX  range %.2f m  bearing %.1f deg' % (
                color.upper(), b['range'], math.degrees(math.atan2(b['y'], b['x'])))
        else:
            text = 'CAPTURE %s BOX - TIDAK TERDETEKSI' % color.upper()
        ann = banner(ann, text, ok=found)
        self.cap_count += 1
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base = os.path.join(self.cap_dir, 'lane%s_%s_box_%02d_%s' % (self.lane, color, self.cap_count, stamp))
        cv2.imwrite(base + '_annotated.jpg', cv2.cvtColor(ann, cv2.COLOR_RGB2BGR))
        cv2.imwrite(base + '_raw.jpg', cv2.cvtColor(self.last_raw, cv2.COLOR_RGB2BGR))
        self.cap_msg = self.to_msg(ann, self.last_hdr)
        self.pub_cap.publish(self.cap_msg)
        info = String()
        info.data = json.dumps({'color': color, 'detected': found, 'file': base + '_annotated.jpg'})
        self.pub_info.publish(info)
        self.get_logger().info('CAPTURE %s box (terdeteksi=%s) -> %s_annotated.jpg' % (color, found, base))

    def republish_capture(self):
        if self.cap_msg is not None:
            self.pub_cap.publish(self.cap_msg)


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
