"""Repeatable synthetic map demo with pause and reset controls."""
import math

import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from ..demo_scene import cycle_limit, make_scene
from .runtime import run_node


class SyntheticScenePublisher(Node):
    def __init__(self):
        super().__init__("synthetic_scene_publisher")
        defaults = {
            "resolution": 0.2, "room_size_x": 30, "room_size_y": 30,
            "room_size_z": 12, "frame_id": "map", "publish_rate_hz": 2.0,
            "expand_per_tick": 0.5, "initial_radius": 4.0, "scene": "branches",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.declare_parameter("paused", False)
        self._params = {name: self.get_parameter(name).value for name in defaults}
        p = self._params
        for name in ("resolution", "publish_rate_hz", "initial_radius"):
            if not math.isfinite(p[name]) or p[name] <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not math.isfinite(p["expand_per_tick"]) or p["expand_per_tick"] < 0:
            raise ValueError("expand_per_tick must be finite and nonnegative")
        if any(p[f"room_size_{a}"] < 6 for a in "xyz"):
            raise ValueError("room dimensions must each be at least 6 voxels")
        if math.prod(p[f"room_size_{a}"] for a in "xyz") > 500000:
            raise ValueError("demo room is limited to 500000 cells")
        if p["scene"] not in ("branches", "sphere", "occlusion") or not p["frame_id"]:
            raise ValueError("scene must be branches/sphere/occlusion and frame_id must be nonempty")
        if p["scene"] == "occlusion" and (p["room_size_x"] < 12 or p["room_size_y"] < 12):
            raise ValueError("occlusion scene needs at least 12 x 12 x 6 cells")
        self._limit = cycle_limit(p["scene"], *(p[f"room_size_{a}"] for a in "xyz"))
        if p["initial_radius"] >= self._limit:
            raise ValueError("initial_radius must be below the scene cycle limit")
        self._radius = p["initial_radius"]
        self._occ_pub = self.create_publisher(PointCloud2, "octomap_point_cloud_centers", 10)
        self._free_pub = self.create_publisher(PointCloud2, "free_cells_centers", 10)
        self._reset_service = self.create_service(Trigger, "~/reset", self._reset)
        self._timer = self.create_timer(1 / p["publish_rate_hz"], self._tick)
        self.get_logger().info(
            f"Synthetic '{p['scene']}' scene (no robot or navigation). "
            "Pause with parameter 'paused'; restart with ~/reset.")

    def _reset(self, request, response):
        self._radius = self._params["initial_radius"]
        response.success = True
        response.message = "Scene reset; pause state preserved."
        return response

    def _tick(self):
        p = self._params
        occupied, free = make_scene(p["scene"], *(p[f"room_size_{a}"] for a in "xyz"),
                                    p["resolution"], self._radius)
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=p["frame_id"])
        self._occ_pub.publish(_xyz_cloud(occupied, header))
        self._free_pub.publish(_xyz_cloud(free, header))
        if not self.get_parameter("paused").value:
            self._radius += p["expand_per_tick"]
            if self._radius > self._limit:
                self._radius = p["initial_radius"]


def _xyz_cloud(points, header):
    arr = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    fields = [PointField(name=name, offset=offset * 4, datatype=PointField.FLOAT32, count=1)
              for offset, name in enumerate(("x", "y", "z"))]
    return point_cloud2.create_cloud(header, fields, arr)


def main():
    run_node(SyntheticScenePublisher)


if __name__ == "__main__":
    main()
