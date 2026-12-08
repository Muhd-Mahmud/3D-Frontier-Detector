"""Validated full-snapshot input from PointCloud2 or OctoMap MarkerArray pairs.

Both streams must use the configured frame and nearly matching timestamps.
No TF transformation or probabilistic mapping is performed here. Marker mode
expands coarse, axis-aligned OctoMap cubes onto the configured uniform grid.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray

from ...application import IVoxelGridSource
from ...application.reports import MapSnapshot
from ...domain import SparseVoxelGrid


@dataclass
class Snapshot:
    points: list
    stamp_ns: int
    received_at: float


def marker_points(message, resolution, origin, frame_id, max_voxels):
    """Decode one complete OctoMap marker snapshot, preserving leaf volume.

    This is not a general incremental RViz marker consumer. Only untransformed,
    axis-aligned CUBE_LIST markers on the target grid are supported.
    """
    points = []
    stamps = set()
    for marker in message.markers:
        if marker.action == Marker.DELETEALL:
            points.clear()
            stamps.clear()
            continue
        if marker.header.frame_id != frame_id:
            raise ValueError(f"expected frame '{frame_id}', got '{marker.header.frame_id}'")
        stamps.add(marker.header.stamp.sec * 10**9 + marker.header.stamp.nanosec)
        if marker.action == Marker.DELETE:
            continue  # preserve timestamp even when every depth is empty
        if marker.action != Marker.ADD or marker.type != Marker.CUBE_LIST:
            raise ValueError("marker input must be a full OctoMap CUBE_LIST snapshot")
        pose = marker.pose
        values = (pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z,
                  pose.orientation.w)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("marker pose must be finite")
        if any(abs(v) > 1e-8 for v in values[:6]) or not math.isclose(abs(values[6]), 1.0):
            raise ValueError("marker pose must be identity; transform into the map frame first")
        if not marker.points:
            continue
        counts = []
        for size in (marker.scale.x, marker.scale.y, marker.scale.z):
            ratio = size / resolution
            if not math.isfinite(ratio) or ratio < 1 or not math.isclose(ratio, round(ratio), abs_tol=1e-5):
                raise ValueError("marker size must be an integer multiple of resolution")
            counts.append(round(ratio))
        nx, ny, nz = counts
        if len(points) + len(marker.points) * nx * ny * nz > max_voxels:
            raise ValueError(f"expanded snapshot exceeds max_input_voxels={max_voxels}")
        for center in marker.points:
            starts = []
            for value, count, offset in zip((center.x, center.y, center.z), counts, origin):
                lower = (value - offset) / resolution - count / 2
                if not math.isfinite(lower) or not math.isclose(lower, round(lower), abs_tol=1e-4):
                    raise ValueError("marker cube boundaries do not align with resolution/origin")
                starts.append(round(lower))
            for i in range(starts[0], starts[0] + nx):
                for j in range(starts[1], starts[1] + ny):
                    for k in range(starts[2], starts[2] + nz):
                        points.append(tuple(o + (v + 0.5) * resolution
                                            for o, v in zip(origin, (i, j, k))))
    if len(stamps) > 1:
        raise ValueError("all markers in a snapshot must have the same timestamp")
    return points, next(iter(stamps), 0)


class PointCloudVoxelGridSource(IVoxelGridSource):
    """Two full snapshots; occupied cells win overlap conflicts.

    BEST_EFFORT accepts reliable and best-effort publishers. Marker mode uses
    RELIABLE + TRANSIENT_LOCAL for stock octomap_server's latched snapshots.
    A monotonic receipt timeout also works when simulation time is paused.
    """

    def __init__(self, node, occupied_topic, free_topic, resolution,
                 origin=(0.0, 0.0, 0.0), frame_id="map", input_mode="pointcloud",
                 stale_after_sec=3.0, max_stamp_skew_sec=0.25,
                 max_input_voxels=500000, clock=time.monotonic):
        SparseVoxelGrid(resolution, origin)  # validate before subscribing
        if input_mode not in ("pointcloud", "markers"):
            raise ValueError("input_mode must be 'pointcloud' or 'markers'")
        if not frame_id:
            raise ValueError("frame_id must not be empty")
        if any(not math.isfinite(v) or v < 0 for v in (stale_after_sec, max_stamp_skew_sec)):
            raise ValueError("timeouts must be finite and nonnegative")
        if max_input_voxels < 1:
            raise ValueError("max_input_voxels must be positive")
        self._node = node
        self._resolution = resolution
        self._origin = origin
        self._frame_id = frame_id
        self._input_mode = input_mode
        self._stale_after = stale_after_sec
        self._max_skew_ns = max_stamp_skew_sec * 10**9
        self._max_voxels = max_input_voxels
        self._clock = clock
        self._snapshots = {"occupied": None, "free": None}
        self._errors = {"occupied": None, "free": None}
        self._lock = threading.Lock()
        self.status = "waiting for both map streams"
        latched = input_mode == "markers"
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE if latched else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE,
        )
        message_type = MarkerArray if latched else PointCloud2
        self._occ_sub = node.create_subscription(message_type, occupied_topic, self._on_occupied, qos)
        self._free_sub = node.create_subscription(message_type, free_topic, self._on_free, qos)
        node.get_logger().info(
            f"Map input ({input_mode}): occupied='{occupied_topic}', free='{free_topic}', "
            f"frame='{frame_id}', resolution={resolution}m")

    def _on_occupied(self, msg):
        self._receive("occupied", msg)

    def _on_free(self, msg):
        self._receive("free", msg)

    def _receive(self, kind, message):
        try:
            if self._input_mode == "markers":
                points, stamp = marker_points(message, self._resolution, self._origin,
                                              self._frame_id, self._max_voxels)
            else:
                if message.header.frame_id != self._frame_id:
                    raise ValueError(f"expected frame '{self._frame_id}', got '{message.header.frame_id}'")
                if message.width * message.height > self._max_voxels:
                    raise ValueError(f"snapshot exceeds max_input_voxels={self._max_voxels}")
                points = self._read_points(message)
                stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            snapshot = Snapshot(points, stamp, self._clock())
        except (ValueError, AssertionError, TypeError, IndexError, KeyError) as exc:
            with self._lock:
                self._snapshots[kind] = None
                self._errors[kind] = str(exc)
            self._node.get_logger().warning(f"Rejected {kind} input: {exc}", throttle_duration_sec=5.0)
            return
        with self._lock:
            self._snapshots[kind] = snapshot
            self._errors[kind] = None

    @staticmethod
    def _read_points(msg):
        arr = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=False)
        if arr.size == 0:
            return []
        arr = np.asarray(arr, dtype=np.float64).reshape(-1, 3)
        if not np.isfinite(arr).all():
            raise ValueError("voxel centers must be finite (NaN/Inf found)")
        return [tuple(row) for row in arr]

    def get_latest(self):
        return self.get_snapshot().grid

    def get_snapshot(self):
        with self._lock:
            occupied, free = self._snapshots["occupied"], self._snapshots["free"]
            errors = dict(self._errors)

        def report(grid, state, reason=""):
            self.status = reason or state
            return MapSnapshot(grid, state, reason,
                               occupied.stamp_ns if occupied is not None else None,
                               free.stamp_ns if free is not None else None)

        if any(errors.values()):
            reason = "; ".join(f"{kind}: {error}" for kind, error in errors.items() if error)
            return report(None, "invalid", reason)
        if occupied is None or free is None:
            return report(None, "waiting", "waiting for both valid map streams")
        if self._stale_after and any(self._clock() - s.received_at > self._stale_after
                                     for s in (occupied, free)):
            return report(None, "stale", "map input stale; goals withdrawn")
        if abs(occupied.stamp_ns - free.stamp_ns) > self._max_skew_ns:
            return report(None, "unsynchronized", "map timestamps do not match; goals withdrawn")
        try:
            grid = SparseVoxelGrid(self._resolution, self._origin)
            grid.add_free_points(free.points)
            grid.add_occupied_points(occupied.points)
        except (ValueError, OverflowError) as exc:
            return report(None, "invalid", f"unable to index voxel centers: {exc}")
        return report(grid, "ready")

    @property
    def frame_id(self):
        return self._frame_id
