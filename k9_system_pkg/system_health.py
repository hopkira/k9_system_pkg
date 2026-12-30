#!/usr/bin/env python3
"""Aggregate WARN/ERROR/FATAL ROS 2 logs for K9 health questions."""

from __future__ import annotations

import json
import time
from datetime import datetime, timezone

import rclpy
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String

from k9_system_pkg.health_state import (
    HealthLogStore,
    build_health_snapshot,
)


class SystemHealthNode(Node):
    def __init__(self) -> None:
        super().__init__("system_health")

        self.declare_parameter("rosout_topic", "/rosout")
        self.declare_parameter("health_topic", "/system/health")
        self.declare_parameter("min_severity", 30)
        self.declare_parameter("max_entries", 200)
        self.declare_parameter("publish_period", 2.0)
        self.declare_parameter("node_presence_grace_seconds", 5.0)
        self.declare_parameter(
            "camera_nodes",
            [
                "eye_camera",
                "face_detector",
                "face_tracker",
                "face_recogniser",
                "oak",
                "oak_container",
                "oak_floor_filter",
                "oak_pointcloud",
                "oak_state_publisher",
            ],
        )

        self.rosout_topic = str(
            self.get_parameter("rosout_topic").value
        )
        self.health_topic = str(
            self.get_parameter("health_topic").value
        )
        self.store = HealthLogStore(
            min_severity=int(self.get_parameter("min_severity").value),
            max_entries=int(self.get_parameter("max_entries").value),
        )
        self.camera_nodes = [
            str(node) for node in self.get_parameter("camera_nodes").value
        ]
        self.presence_grace = float(
            self.get_parameter("node_presence_grace_seconds").value
        )
        self._started_at = time.monotonic()

        rosout_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1000,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(
            Log,
            self.rosout_topic,
            self._log_callback,
            rosout_qos,
        )
        self.health_pub = self.create_publisher(
            String,
            self.health_topic,
            latched_qos,
        )
        self.create_timer(
            max(0.5, float(self.get_parameter("publish_period").value)),
            self._publish_health,
        )
        self._publish_health()
        self.get_logger().info(
            "System health monitor started: "
            f"capturing severity>={self.get_parameter('min_severity').value} "
            f"logs from {self.rosout_topic}"
        )

    def _log_callback(self, msg: Log) -> None:
        node = str(msg.name or "").lstrip("/")
        if node == self.get_name():
            return
        stamp = None
        try:
            seconds = float(msg.stamp.sec) + float(msg.stamp.nanosec) * 1e-9
            if seconds > 0.0:
                stamp = datetime.fromtimestamp(
                    seconds,
                    timezone.utc,
                ).isoformat(timespec="seconds")
        except Exception:
            stamp = None
        self.store.add(node, msg.level, msg.msg, stamp=stamp)

    def _publish_health(self) -> None:
        try:
            present_nodes = [
                str(name).lstrip("/")
                for name in self.get_node_names()
            ]
        except Exception:
            present_nodes = []
        check_ready = (
            time.monotonic() - self._started_at
            >= self.presence_grace
        )
        snapshot = build_health_snapshot(
            self.store,
            self.camera_nodes,
            present_nodes=present_nodes,
            camera_check_ready=check_ready,
            timestamp=datetime.now(timezone.utc).isoformat(
                timespec="seconds"
            ),
        )
        self.health_pub.publish(
            String(data=json.dumps(snapshot, separators=(",", ":")))
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SystemHealthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
