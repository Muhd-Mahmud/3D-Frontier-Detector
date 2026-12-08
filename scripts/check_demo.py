#!/usr/bin/env python3
"""Bounded live ROS checks. Use an isolated ROS_DOMAIN_ID and source install/setup.bash.

Checks all three launch scenes, runtime controls, frontier data, input validity,
and latched OctoMap marker input. No robot, external map, GUI, or octomap_server
installation needed.
"""
import os
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

from frontier_detector_3d.domain import VoxelCoord
from frontier_detector_3d.infrastructure.ros2.synthetic_scene_publisher import _xyz_cloud


ROOT = Path(__file__).resolve().parents[1]


def wait_for(node, condition, description, timeout=12):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.1)
        if condition():
            return
    raise AssertionError(f"Timed out: {description}")


def spin_for(node, seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.05)


class Launch:
    def __init__(self, args):
        self.log = tempfile.NamedTemporaryFile(mode="w+", prefix="frontier-check-", suffix=".log", delete=False)
        env = dict(os.environ, ROS_LOG_DIR="/tmp/frontier-demo-check-ros")
        self.proc = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                     env=env, start_new_session=True)
    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)  # launch forwards exactly one SIGINT
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait()
                raise AssertionError(f"Shutdown timed out; inspect {self.log.name}")
        self.log.flush()
        text = Path(self.log.name).read_text()
        self.log.close()
        if self.proc.returncode != 0 or "Traceback" in text or "process has died" in text:
            raise AssertionError(f"Process failed ({self.proc.returncode}); {self.log.name}\n{text[-5000:]}")
        print(f"  clean shutdown; log: {self.log.name}", flush=True)


def scene_check(scene, expected_clusters):
    node = rclpy.create_node(f"check_{scene}")
    seen = {}
    def save(key):
        return lambda msg: seen.__setitem__(key, msg)
    node.create_subscription(PointCloud2, "/free_cells_centers", save("free"), 10)
    node.create_subscription(PointCloud2, "/octomap_point_cloud_centers", save("occupied"), 10)
    node.create_subscription(PoseArray, "/frontiers/goals", save("goals"), 10)
    node.create_subscription(MarkerArray, "/frontiers/markers", save("markers"), 10)
    node.create_subscription(String, "/frontiers/data",
                             lambda msg: seen.__setitem__("data", json.loads(msg.data)), 1)
    run = Launch(["ros2", "launch", "frontier_detector_3d", "demo.launch.py",
                  "rviz:=false", "paused:=true", f"scene:={scene}"])
    try:
        wait_for(node, lambda: all(k in seen for k in ("free", "occupied", "goals", "markers", "data"))
                 and len(seen["goals"].poses) == expected_clusters
                 and seen["data"]["map_valid"]
                 and len(seen["data"]["clusters"]) == expected_clusters, "initial scene")
        initial = bytes(seen["free"].data)
        client = AsyncParameterClient(node, "/synthetic_scene_publisher")
        assert client.wait_for_services(timeout_sec=5)
        state = client.get_parameters(["paused"])
        wait_for(node, state.done, "initial pause state")
        assert state.result().values[0].bool_value, "launch did not apply paused:=true"
        def cells(msg):
            return {VoxelCoord.from_world(p, 0.2, (0, 0, 0))
                    for p in point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))}
        free, occupied = cells(seen["free"]), cells(seen["occupied"])
        assert free.isdisjoint(occupied)
        known = free | occupied
        data = seen["data"]
        assert data["schema_version"] == 1 and data["status"] == "ready"
        assert data["source_stamps_ns"]["free"] == data["source_stamps_ns"]["occupied"]
        for cluster in data["clusters"]:
            assert cluster["voxel_count"] == len(cluster["voxels"])
            assert cluster["exposed_face_count"] == sum(v[3].bit_count() for v in cluster["voxels"])
            for i, j, k, mask in cluster["voxels"]:
                cell = VoxelCoord(i, j, k)
                assert cell in free
                expected_mask = sum(1 << face for face, neighbor in enumerate(cell.neighbors_6())
                                    if neighbor not in known)
                assert mask == expected_mask
        for pose in seen["goals"].poses:
            p = pose.position
            goal = VoxelCoord.from_world((p.x, p.y, p.z), 0.2, (0, 0, 0))
            assert goal in free
            assert any(n not in free | occupied for n in goal.neighbors_6())
        assert any(m.ns == "frontier_surface" for m in seen["markers"].markers)
        spin_for(node, 1.0)
        assert bytes(seen["free"].data) == initial, (
            f"paused scene moved: initial {len(initial)} bytes, "
            f"current {len(seen['free'].data)} bytes")
        future = client.set_parameters([Parameter("paused", value=False)])
        wait_for(node, future.done, "unpause service")
        assert all(r.successful for r in future.result().results)
        wait_for(node, lambda: bytes(seen["free"].data) != initial, "scene growth")
        future = client.set_parameters([Parameter("paused", value=True)])
        wait_for(node, future.done, "pause service")
        assert all(r.successful for r in future.result().results)
        reset = node.create_client(Trigger, "/synthetic_scene_publisher/reset")
        assert reset.wait_for_service(timeout_sec=5)
        future = reset.call_async(Trigger.Request())
        wait_for(node, future.done, "reset service")
        assert future.result().success
        wait_for(node, lambda: bytes(seen["free"].data) == initial, "reset geometry")
        print(f"PASS {scene}: {expected_clusters} regions, full data/face masks, pause/resume/reset", flush=True)
    finally:
        try:
            run.stop()
        finally:
            node.destroy_node()


def marker_check():
    node = rclpy.create_node("check_octomap_contract")
    seen = []
    node.create_subscription(PoseArray, "/frontiers/goals", seen.append, 10)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    occ = node.create_publisher(MarkerArray, "/occupied_cells_vis_array", qos)
    free = node.create_publisher(MarkerArray, "/free_cells_vis_array", qos)
    marker = Marker(type=Marker.CUBE_LIST, action=Marker.ADD)
    marker.header.frame_id = "map"
    marker.header.stamp = node.get_clock().now().to_msg()
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 0.4
    marker.points = [Point(x=0.2, y=0.2, z=0.2)]
    # Publish BEFORE the detector starts to check transient-local delivery.
    occ.publish(MarkerArray(markers=[Marker(header=marker.header, action=Marker.DELETE)]))
    free.publish(MarkerArray(markers=[marker]))
    run = Launch(["ros2", "launch", "frontier_detector_3d", "frontier_detector.launch.py",
                  f"params_file:={ROOT / 'config/octomap.yaml'}"])
    try:
        wait_for(node, lambda: bool(seen) and len(seen[-1].poses) == 1, "latched marker conversion")
        p = seen[-1].poses[0].position
        assert all(abs(v - 0.1) < 1e-6 or abs(v - 0.3) < 1e-6 for v in (p.x, p.y, p.z))
        occ.publish(MarkerArray())
        free.publish(MarkerArray())
        wait_for(node, lambda: bool(seen) and not seen[-1].poses, "empty map withdraws goals")
        print("PASS OctoMap message contract: latched coarse leaf, valid goal, empty reset", flush=True)
    finally:
        try:
            run.stop()
        finally:
            node.destroy_node()


def input_state_check():
    node = rclpy.create_node("check_frontier_input_states")
    seen = []
    node.create_subscription(String, "/frontiers/data", lambda msg: seen.append(json.loads(msg.data)), 1)
    occupied = node.create_publisher(PointCloud2, "/octomap_point_cloud_centers", 10)
    free = node.create_publisher(PointCloud2, "/free_cells_centers", 10)
    run = Launch(["ros2", "launch", "frontier_detector_3d", "frontier_detector.launch.py"])
    try:
        wait_for(node, lambda: bool(seen) and seen[-1]["status"] == "waiting", "waiting state")
        wait_for(node, lambda: occupied.get_subscription_count() > 0 and free.get_subscription_count() > 0,
                 "input subscriptions")
        header = Header(frame_id="wrong")
        free.publish(_xyz_cloud([], header))
        wait_for(node, lambda: seen[-1]["status"] == "invalid", "invalid frame state")
        header.frame_id = "map"
        header.stamp.sec = 1
        occupied.publish(_xyz_cloud([], header))
        header.stamp.sec = 2
        free.publish(_xyz_cloud([(0.1 + i * 0.2, 0.1, 0.1) for i in range(5)], header))
        wait_for(node, lambda: seen[-1]["status"] == "unsynchronized", "timestamp mismatch state")
        occupied.publish(_xyz_cloud([], header))
        wait_for(node, lambda: seen[-1]["map_valid"] and len(seen[-1]["clusters"]) == 1,
                 "valid recovery")
        wait_for(node, lambda: seen[-1]["status"] == "stale", "receipt timeout")
        assert not seen[-1]["map_valid"] and not seen[-1]["clusters"]
        header.stamp.sec = 3
        occupied.publish(_xyz_cloud([], header))
        free.publish(_xyz_cloud([], header))
        wait_for(node, lambda: seen[-1]["map_valid"] and seen[-1]["known_voxel_count"] == 0,
                 "valid empty recovery")
        assert seen[-1]["status"] == "ready" and seen[-1]["clusters"] == []
        assert len({d["session_id"] for d in seen}) == 1
        assert all(a["sequence"] < b["sequence"] for a, b in zip(seen, seen[1:]))
        print("PASS consumer states: waiting/invalid/unsynchronized/ready/stale/empty", flush=True)
    finally:
        try:
            run.stop()
        finally:
            node.destroy_node()


def main():
    rclpy.init()
    try:
        scene_check("branches", 2)
        scene_check("sphere", 1)
        scene_check("occlusion", 2)
        marker_check()
        input_state_check()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
