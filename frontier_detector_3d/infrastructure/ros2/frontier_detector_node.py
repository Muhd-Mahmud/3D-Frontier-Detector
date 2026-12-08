"""Composition root: ROS inputs -> pure-domain detection -> ROS outputs."""
import math
from time import perf_counter

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node

from ...application import DetectFrontiersUseCase
from ...domain import FrontierDetector
from .pointcloud_voxel_source import PointCloudVoxelGridSource
from .ros_frontier_publisher import RosFrontierPublisher
from .runtime import run_node


class FrontierDetectorNode(Node):
    def __init__(self):
        super().__init__("frontier_detector_3d")
        defaults = {
            "input_mode": "pointcloud",
            "occupied_topic": "octomap_point_cloud_centers",
            "free_topic": "free_cells_centers",
            "frame_id": "map", "resolution": 0.2,
            "min_cluster_size": 5, "detection_rate_hz": 2.0,
            "origin_x": 0.0, "origin_y": 0.0, "origin_z": 0.0,
            "stale_after_sec": 3.0, "max_stamp_skew_sec": 0.25,
            "max_input_voxels": 500000,
            "include_voxels": True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        params = {name: self.get_parameter(name).value for name in defaults}
        rate = params.pop("detection_rate_hz")
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError("detection_rate_hz must be finite and positive")
        min_cluster = params.pop("min_cluster_size")
        include_voxels = params.pop("include_voxels")
        detector = FrontierDetector(min_cluster_size=min_cluster)
        params["origin"] = tuple(params.pop(f"origin_{axis}") for axis in "xyz")
        self._source = PointCloudVoxelGridSource(self, **params)
        self._use_case = DetectFrontiersUseCase(
            self._source, RosFrontierPublisher(self, include_voxels=include_voxels),
            detector, params["frame_id"])
        self._timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f"Detector: {rate} Hz, {params['resolution']} m voxels, "
            f"minimum {min_cluster} frontier cells per cluster")

    def _tick(self):
        start = perf_counter()
        result = self._use_case.execute()
        elapsed_ms = (perf_counter() - start) * 1000
        if result is None:
            self.get_logger().info(self._source.status, throttle_duration_sec=5.0)
        else:
            self.get_logger().info(
                f"Detected {len(result.clusters)} clusters; {result.total_frontier_voxels} "
                f"frontier voxels; pipeline {elapsed_ms:.1f} ms",
                throttle_duration_sec=2.0,
            )


def main():
    run_node(FrontierDetectorNode)


if __name__ == "__main__":
    main()
