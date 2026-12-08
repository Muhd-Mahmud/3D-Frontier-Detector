#!/usr/bin/env python3
"""Minimal AVCE-side consumption example; prints regions and makes no plans.

Source install/setup.bash, then run: python3 scripts/read_frontiers.py
"""
import json
import time

from rclpy.node import Node
from std_msgs.msg import String

from frontier_detector_3d.infrastructure.ros2.runtime import run_node


class FrontierReader(Node):
    def __init__(self):
        super().__init__("frontier_data_reader")
        self._last_receipt = time.monotonic()
        self._sub = self.create_subscription(String, "/frontiers/data", self._receive, 1)
        self._timer = self.create_timer(1.0, self._watchdog)

    def _receive(self, message):
        data = json.loads(message.data)
        if data["schema_version"] != 1:
            self.get_logger().error("Unsupported frontier schema; ignore this report")
            return
        self._last_receipt = time.monotonic()
        if not data["map_valid"]:
            self.get_logger().warning(f"No usable map: {data['status']} — {data['reason']}")
            return
        # AVCE can keep the full record, then score/plan using its own objectives.
        descriptions = [f"id={c['id']} cells={c['voxel_count']} faces={c['exposed_face_count']} "
                        f"representative={c['representative_m']}" for c in data["clusters"]]
        self.get_logger().info(
            f"snapshot {data['sequence']}: {len(descriptions)} regions; " + "; ".join(descriptions))

    def _watchdog(self):
        if time.monotonic() - self._last_receipt > 3.0:
            self.get_logger().warning("No recent frontier report; do not reuse cached candidates",
                                      throttle_duration_sec=5.0)


if __name__ == "__main__":
    run_node(FrontierReader)
