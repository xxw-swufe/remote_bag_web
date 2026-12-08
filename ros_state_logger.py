#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Lightweight ROS 2 /rosout & mapping/navigation state logger running inside container.
Writes:
  - <out_dir>/rosout.log
  - <out_dir>/state_events.jsonl
"""

import json
import os
import signal
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import Log
from std_msgs.msg import String

try:
    from rosidl_runtime_py.convert import message_to_ordereddict
except Exception:
    message_to_ordereddict = None

try:
    from robots_dog_msgs.msg import SlamState, LocalizationState
except Exception:
    SlamState = None
    LocalizationState = None

LEVEL_NAMES = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}


def msg_to_jsonable(msg):
    if message_to_ordereddict is not None:
        try:
            return json.loads(json.dumps(message_to_ordereddict(msg), default=str))
        except Exception:
            pass
    if hasattr(msg, "data"):
        return {"data": msg.data}
    out = {}
    if hasattr(msg, "get_fields_and_field_types"):
        for field in msg.get_fields_and_field_types().keys():
            try:
                val = getattr(msg, field)
                if isinstance(val, (str, int, float, bool)) or val is None:
                    out[field] = val
                else:
                    out[field] = str(val)
            except Exception:
                pass
    return out


class RosStateLoggerNode(Node):
    def __init__(self, out_dir: Path):
        super().__init__("remote_bag_web_perf_logger")
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.rosout_fp = open(self.out_dir / "rosout.log", "a", encoding="utf-8", buffering=1)
        self.state_fp = open(self.out_dir / "state_events.jsonl", "a", encoding="utf-8", buffering=1)
        self.last_state_json = {}
        self.rosout_count = 0
        self.state_count = 0

        rosout_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Log, "/rosout", self._on_rosout, rosout_qos)

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            String, "/planner/navigation_state",
            lambda m: self._on_state("/planner/navigation_state", m, dedup=True),
            state_qos,
        )
        self.create_subscription(
            String, "/pgo/state",
            lambda m: self._on_state("/pgo/state", m, dedup=True),
            state_qos,
        )
        if SlamState is not None:
            self.create_subscription(
                SlamState, "/pub_slam_state",
                lambda m: self._on_state("/pub_slam_state", m, dedup=True),
                state_qos,
            )
        if LocalizationState is not None:
            self.create_subscription(
                LocalizationState, "/localization_state",
                lambda m: self._on_state("/localization_state", m, dedup=True),
                state_qos,
            )

    def _on_rosout(self, msg: Log):
        # Skip messages emitted by this logger itself
        if msg.name == "remote_bag_web_perf_logger":
            return
        lvl = LEVEL_NAMES.get(int(msg.level), str(msg.level))
        ts = time.strftime("%Y-%m-%d %H:%M:%S")
        stamp_s = f"{msg.stamp.sec}.{msg.stamp.nanosec // 1000000:03d}"
        line = f"[{ts}] [{stamp_s}] [{lvl}] [{msg.name}] {msg.msg}\n"
        self.rosout_fp.write(line)
        self.rosout_count += 1

    def _on_state(self, topic: str, msg, dedup=True):
        payload = msg_to_jsonable(msg)
        canonical = json.dumps(payload, sort_keys=True, ensure_ascii=False)
        if dedup and self.last_state_json.get(topic) == canonical:
            return
        self.last_state_json[topic] = canonical
        rec = {
            "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
            "epoch": round(time.time(), 3),
            "topic": topic,
            "data": payload,
        }
        self.state_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self.state_count += 1

    def close(self):
        try:
            self.rosout_fp.flush()
            self.rosout_fp.close()
        except Exception:
            pass
        try:
            self.state_fp.flush()
            self.state_fp.close()
        except Exception:
            pass


def main():
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/tmp/perf_ros_capture")
    rclpy.init()
    node = RosStateLoggerNode(out_dir)
    running = True

    def handle_sig(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        node.close()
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
