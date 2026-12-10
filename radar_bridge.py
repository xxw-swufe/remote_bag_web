#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Lightweight on-demand ROS 2 radar streamer running inside container.
Subscribes to:
  - /cloud_dynamic_map (sensor_msgs/msg/PointCloud2, world frame)
  - /laser_scan (sensor_msgs/msg/LaserScan, base_link frame)
  - /lidar_transfer (fallback if /laser_scan is absent, downsampled)
  - /aft_mapped_to_init (nav_msgs/msg/Odometry, fallback pose when MQTT is absent)
Emits compact JSON lines to stdout at ~5 Hz.
"""

import json
import math
import signal
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from nav_msgs.msg import Odometry


def parse_pc2_xy(msg: PointCloud2, max_points: int = 500, z_min: float = -0.3, z_max: float = 1.8):
    total = int(msg.width) * int(msg.height)
    if total <= 0 or not msg.data:
        return []
    offsets = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = int(f.offset)
    if "x" not in offsets or "y" not in offsets:
        return []
    ox, oy = offsets["x"], offsets["y"]
    oz = offsets.get("z")
    pstep = int(msg.point_step)
    if pstep < 8:
        return []
    buf = memoryview(msg.data)
    step = max(1, total // max_points)
    pts = []
    for i in range(0, total, step):
        base = i * pstep
        if base + max(ox, oy, oz or 0) + 4 > len(buf):
            break
        x = struct.unpack_from("<f", buf, base + ox)[0]
        y = struct.unpack_from("<f", buf, base + oy)[0]
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if oz is not None:
            z = struct.unpack_from("<f", buf, base + oz)[0]
            if not math.isfinite(z) or z < z_min or z > z_max:
                continue
        pts.append([round(x, 2), round(y, 2)])
    return pts


class RadarBridgeNode(Node):
    def __init__(self):
        super().__init__("remote_bag_web_radar_bridge")
        self.dyn_pts = []
        self.dyn_ts = 0.0
        self.scan_pts = []
        self.scan_ts = 0.0
        self.scan_source = ""
        self.pose = None
        self.pose_ts = 0.0

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(PointCloud2, "/cloud_dynamic_map", self._on_dyn, sensor_qos)
        self.create_subscription(LaserScan, "/laser_scan", self._on_scan, sensor_qos)
        self.create_subscription(PointCloud2, "/lidar_transfer", self._on_lidar, sensor_qos)
        self.create_subscription(Odometry, "/aft_mapped_to_init", self._on_odom, sensor_qos)
        self.create_timer(0.2, self._emit)

    def _on_dyn(self, msg: PointCloud2):
        self.dyn_pts = parse_pc2_xy(msg, max_points=600, z_min=-2.0, z_max=3.0)
        self.dyn_ts = time.time()

    def _on_scan(self, msg: LaserScan):
        n = len(msg.ranges)
        if n <= 0:
            return
        step = max(1, n // 450)
        rmin = float(msg.range_min)
        rmax = float(msg.range_max)
        amin = float(msg.angle_min)
        ainc = float(msg.angle_increment)
        pts = []
        for i in range(0, n, step):
            r = msg.ranges[i]
            if not math.isfinite(r) or r <= rmin or r >= rmax:
                continue
            ang = amin + i * ainc
            pts.append([round(r * math.cos(ang), 2), round(r * math.sin(ang), 2)])
        self.scan_pts = pts
        self.scan_ts = time.time()
        self.scan_source = "/laser_scan"

    def _on_lidar(self, msg: PointCloud2):
        # Fallback only if /laser_scan has not delivered recently
        if self.scan_source == "/laser_scan" and (time.time() - self.scan_ts < 1.5):
            return
        self.scan_pts = parse_pc2_xy(msg, max_points=450, z_min=-0.25, z_max=0.6)
        self.scan_ts = time.time()
        self.scan_source = "/lidar_transfer"

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        self.pose = [round(p.x, 3), round(p.y, 3), round(yaw, 4)]
        self.pose_ts = time.time()

    def _emit(self):
        now = time.time()
        payload = {
            "ts": round(now, 2),
            "dyn_pts": self.dyn_pts if (now - self.dyn_ts < 3.0) else [],
            "scan_pts": self.scan_pts if (now - self.scan_ts < 2.0) else [],
            "scan_source": self.scan_source if (now - self.scan_ts < 2.0) else "",
            "pose": self.pose if (now - self.pose_ts < 3.0) else None,
        }
        sys.stdout.write(json.dumps(payload, separators=(",", ":")) + "\n")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = RadarBridgeNode()
    running = True

    def handle_sig(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
