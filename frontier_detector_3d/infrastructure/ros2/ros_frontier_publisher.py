"""Visualize frontier surfaces and publish ranked member-voxel goal candidates."""
import json
from uuid import uuid4

from geometry_msgs.msg import Point, Pose, PoseArray, Quaternion
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from ...application import IFrontierPublisher
from ...application.frontier_data import build_frontier_data


class RosFrontierPublisher(IFrontierPublisher):
    def __init__(self, node, markers_topic="frontiers/markers", goals_topic="frontiers/goals",
                 data_topic="frontiers/data", include_voxels=True):
        self._node = node
        self._marker_pub = node.create_publisher(MarkerArray, markers_topic, 10)
        self._goal_pub = node.create_publisher(PoseArray, goals_topic, 10)
        self._data_pub = node.create_publisher(String, data_topic, 1)
        self._session_id = uuid4().hex
        self._sequence = 0
        self._include_voxels = include_voxels

    def publish_report(self, report, frame_id):
        self._sequence += 1
        data = build_frontier_data(report, frame_id, self._session_id, self._sequence,
                                   self._node.get_clock().now().nanoseconds, self._include_voxels)
        self._data_pub.publish(String(data=json.dumps(data, allow_nan=False, separators=(",", ":"))))
        self.publish(report.result, frame_id)

    def publish(self, result, frame_id):
        header = Header(stamp=self._node.get_clock().now().to_msg(), frame_id=frame_id)
        self._marker_pub.publish(self._build_marker_array(result, header))
        self._goal_pub.publish(self._build_pose_array(result, header))

    @staticmethod
    def _build_marker_array(result, header):
        clear = Marker(header=header, action=Marker.DELETEALL)
        markers = MarkerArray(markers=[clear])
        clusters = result.top_k_by_gain(len(result.clusters))
        max_gain = max((c.information_gain for c in clusters), default=1)
        for rank, cluster in enumerate(clusters, 1):
            normalized = cluster.information_gain / max(max_gain, 1)
            color = ColorRGBA(r=float(1 - normalized), g=float(normalized), b=0.15, a=0.9)
            surface = Marker(header=header, ns="frontier_surface", id=cluster.id,
                             type=Marker.CUBE_LIST, action=Marker.ADD)
            surface.pose.orientation.w = 1.0
            surface.scale.x = surface.scale.y = surface.scale.z = result.map_resolution * 0.8
            surface.color = color
            surface.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                              for p in (v.coord.to_world(result.map_resolution, result.map_origin)
                                        for v in cluster.voxels)]
            markers.markers.append(surface)
            goal = Marker(header=header, ns="frontier_goals", id=cluster.id,
                          type=Marker.SPHERE, action=Marker.ADD)
            x, y, z = cluster.goal_world
            goal.pose.position = Point(x=float(x), y=float(y), z=float(z))
            goal.pose.orientation.w = 1.0
            goal.scale.x = goal.scale.y = goal.scale.z = 0.18 + 0.15 * normalized
            goal.color = ColorRGBA(r=1.0, g=0.85, b=0.15, a=1.0)
            markers.markers.append(goal)
            label = Marker(header=header, ns="frontier_labels", id=cluster.id,
                           type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            label.pose.position = Point(x=float(x), y=float(y), z=float(z + 0.65))
            label.pose.orientation.w = 1.0
            label.scale.z = 0.18
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            label.text = f"#{rank}\ncells:{cluster.size}\nfaces:{cluster.information_gain}"
            markers.markers.append(label)
        return markers

    @staticmethod
    def _build_pose_array(result, header):
        poses = PoseArray(header=header)
        for cluster in result.top_k_by_gain(len(result.clusters)):
            x, y, z = cluster.goal_world
            poses.poses.append(Pose(position=Point(x=float(x), y=float(y), z=float(z)),
                                    orientation=Quaternion(w=1.0)))
        return poses
