"""ROS message contracts without spinning nodes or opening DDS sockets."""
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy", reason="source ROS Jazzy to test message adapters")
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from frontier_detector_3d.domain import FrontierDetector, SparseVoxelGrid, VoxelCoord
from frontier_detector_3d.infrastructure.ros2.pointcloud_voxel_source import (
    PointCloudVoxelGridSource, marker_points,
)
from frontier_detector_3d.infrastructure.ros2.ros_frontier_publisher import RosFrontierPublisher
from frontier_detector_3d.infrastructure.ros2.synthetic_scene_publisher import _xyz_cloud


class FakeNode:
    def __init__(self):
        self.subscriptions = []
        self.warnings = []
    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions.append((message_type, topic, callback, qos))
    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None,
                               warning=lambda message, **k: self.warnings.append(message))


def cloud(points=(), frame="map", sec=1):
    header = Header(frame_id=frame)
    header.stamp.sec = sec
    return _xyz_cloud(points, header)


def cube(center=(0.2, 0.2, 0.2), size=0.4, sec=1):
    marker = Marker(type=Marker.CUBE_LIST, action=Marker.ADD)
    marker.header.frame_id = "map"
    marker.header.stamp.sec = sec
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = size
    marker.points = [Point(x=float(center[0]), y=float(center[1]), z=float(center[2]))]
    return marker


@pytest.fixture
def source():
    now = [0.0]
    node = FakeNode()
    obj = PointCloudVoxelGridSource(node, "occupied", "free", 0.2, clock=lambda: now[0])
    return obj, now, node


def test_requires_both_snapshots_and_accepts_explicit_empty(source):
    obj, _, _ = source
    obj._on_free(cloud([(0.1, 0.1, 0.1)]))
    assert obj.get_latest() is None
    obj._on_occupied(cloud())
    assert len(obj.get_latest()) == 1
    obj._on_free(cloud())
    assert len(obj.get_latest()) == 0


def test_occupied_wins_conflicting_free_voxel(source):
    obj, _, _ = source
    obj._on_free(cloud([(0.1, 0.1, 0.1)]))
    obj._on_occupied(cloud([(0.1, 0.1, 0.1)]))
    assert obj.get_latest().is_occupied(VoxelCoord(0, 0, 0))


def test_stale_mismatched_and_recovered_inputs(source):
    obj, now, _ = source
    obj._on_free(cloud([(0.1, 0.1, 0.1)], sec=2))
    obj._on_occupied(cloud(sec=1))
    assert obj.get_latest() is None
    obj._on_occupied(cloud(sec=2))
    assert obj.get_latest() is not None
    now[0] = 4.0
    assert obj.get_latest() is None
    obj._on_free(cloud(sec=3))
    assert obj.get_latest() is None  # occupied stream still stale
    obj._on_occupied(cloud(sec=3))
    assert len(obj.get_latest()) == 0


@pytest.mark.parametrize("bad", [cloud(frame="camera"), cloud([(float('nan'), 0, 0)]),
                                  cloud([(float('inf'), 0, 0)])])
def test_invalid_cloud_withdraws_previously_valid_snapshot(source, bad):
    obj, _, node = source
    obj._on_free(cloud([(0.1, 0.1, 0.1)]))
    obj._on_occupied(cloud())
    assert obj.get_latest() is not None
    obj._on_free(bad)
    assert obj.get_latest() is None
    assert node.warnings


def test_missing_xyz_field_rejected(source):
    obj, _, node = source
    bad = cloud([(0.1, 0.1, 0.1)])
    bad.fields = bad.fields[:2]
    obj._on_free(bad)
    assert obj.get_latest() is None
    assert node.warnings


def test_qos_matches_pointcloud_and_latched_marker_contracts(source):
    _, _, node = source
    assert node.subscriptions[0][-1].reliability == ReliabilityPolicy.BEST_EFFORT
    marker_node = FakeNode()
    PointCloudVoxelGridSource(marker_node, "occupied", "free", 0.2, input_mode="markers")
    qos = marker_node.subscriptions[0][-1]
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL


def test_coarse_octomap_leaf_is_expanded_to_all_eight_cells():
    points, stamp = marker_points(MarkerArray(markers=[cube()]), 0.2, (0, 0, 0), "map", 20)
    grid = SparseVoxelGrid(0.2)
    grid.add_free_points(points)
    assert stamp == 10**9
    assert set(grid.free_voxels()) == {VoxelCoord(i, j, k) for i in (0, 1)
                                     for j in (0, 1) for k in (0, 1)}


def test_coarse_negative_leaf_with_nonzero_origin():
    points, _ = marker_points(MarkerArray(markers=[cube((-0.8, -0.8, -0.8))]),
                             0.2, (1, 1, 1), "map", 20)
    grid = SparseVoxelGrid(0.2, (1, 1, 1))
    grid.add_free_points(points)
    assert len(grid) == 8
    assert grid.is_free(VoxelCoord(-10, -10, -10))


@pytest.mark.parametrize("change", ["frame", "scale", "pose", "align", "stamp", "capacity"])
def test_unsupported_markers_rejected(change):
    marker = cube()
    markers = [marker]
    limit = 100
    if change == "frame":
        marker.header.frame_id = "camera"
    elif change == "scale":
        marker.scale.x = 0.3
    elif change == "pose":
        marker.pose.position.x = 1.0
    elif change == "align":
        marker.points[0].x = 0.25
    elif change == "stamp":
        markers.append(cube(sec=2))
    elif change == "capacity":
        limit = 7
    with pytest.raises(ValueError):
        marker_points(MarkerArray(markers=markers), 0.2, (0, 0, 0), "map", limit)


def test_marker_mode_builds_grid_and_clears_after_reset():
    obj = PointCloudVoxelGridSource(FakeNode(), "occupied", "free", 0.2, input_mode="markers")
    occupied = cube((0.1, 0.1, 0.1), 0.2)
    obj._on_occupied(MarkerArray(markers=[occupied]))
    obj._on_free(MarkerArray(markers=[cube()]))
    grid = obj.get_latest()
    assert len(grid) == 8
    assert len(list(grid.free_voxels())) == 7
    obj._on_occupied(MarkerArray())
    obj._on_free(MarkerArray())
    assert len(obj.get_latest()) == 0


def test_published_goals_are_on_frontiers_and_ranked_and_markers_clear():
    grid = SparseVoxelGrid(0.2, (1, 2, 3))
    grid.mark_free(VoxelCoord(0, 0, 0))
    for i in range(10, 14):
        grid.mark_free(VoxelCoord(i, 0, 0))
    result = FrontierDetector(1).detect(grid)
    header = Header(frame_id="map")
    poses = RosFrontierPublisher._build_pose_array(result, header)
    ranked = result.top_k_by_gain(2)
    assert [(p.position.x, p.position.y, p.position.z) for p in poses.poses] == [
        c.goal_world for c in ranked]
    markers = RosFrontierPublisher._build_marker_array(result, header).markers
    assert markers[0].action == Marker.DELETEALL
    surface = next(m for m in markers if m.ns == "frontier_surface")
    assert surface.points[0].x >= 1.0  # nonzero origin retained
    empty = FrontierDetector().detect(SparseVoxelGrid(0.2))
    assert RosFrontierPublisher._build_pose_array(empty, header).poses == []
    assert len(RosFrontierPublisher._build_marker_array(empty, header).markers) == 1


def test_deleted_marker_depths_keep_snapshot_timestamp():
    deleted = cube(sec=7)
    deleted.action = Marker.DELETE
    points, stamp = marker_points(MarkerArray(markers=[deleted]), 0.2, (0, 0, 0), "map", 10)
    assert points == []
    assert stamp == 7 * 10**9


def test_oversize_pointcloud_is_rejected_before_decode(source):
    obj, _, node = source
    oversized = cloud()
    oversized.width = 500001
    obj._on_free(oversized)
    assert obj.get_latest() is None
    assert "max_input_voxels" in node.warnings[0]


def test_static_mode_retains_map_when_timeout_disabled():
    now = [0.0]
    obj = PointCloudVoxelGridSource(FakeNode(), "occupied", "free", 0.2,
                                    stale_after_sec=0.0, clock=lambda: now[0])
    obj._on_occupied(cloud())
    obj._on_free(cloud([(0.1, 0.1, 0.1)]))
    now[0] = 1000.0
    assert len(obj.get_latest()) == 1


def test_input_states_and_stamps_are_exposed(source):
    obj, now, _ = source
    assert obj.get_snapshot().state == "waiting"
    obj._on_occupied(cloud(sec=2))
    obj._on_free(cloud(sec=1))
    snapshot = obj.get_snapshot()
    assert snapshot.state == "unsynchronized"
    assert snapshot.occupied_stamp_ns == 2 * 10**9
    obj._on_free(cloud(sec=2, frame="wrong"))
    assert obj.get_snapshot().state == "invalid"
    assert "wrong" in obj.get_snapshot().reason
    obj._on_free(cloud(sec=2))
    assert obj.get_snapshot().valid
    now[0] = 4.0
    assert obj.get_snapshot().state == "stale"
