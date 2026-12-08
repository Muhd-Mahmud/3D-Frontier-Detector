"""AVCE receives geometry and availability, not implicit navigation decisions."""
import json

import pytest

from frontier_detector_3d.application import DetectFrontiersUseCase, IFrontierPublisher, IVoxelGridSource
from frontier_detector_3d.application.frontier_data import build_frontier_data
from frontier_detector_3d.application.reports import FrontierReport, MapSnapshot
from frontier_detector_3d.domain import FrontierDetectionResult, FrontierDetector, SparseVoxelGrid, VoxelCoord


def data_for(grid, min_cluster_size=1, **options):
    report = FrontierReport(FrontierDetector(min_cluster_size).detect(grid),
                            MapSnapshot(grid, "ready", occupied_stamp_ns=100, free_stamp_ns=110))
    return build_frontier_data(report, "map", "session-test", 4, 200, **options)


def test_isolated_cell_geometry_faces_bounds_and_units():
    grid = SparseVoxelGrid(0.5, (1.0, 2.0, 3.0))
    grid.mark_free(VoxelCoord(0, 0, 0))
    data = json.loads(json.dumps(data_for(grid), allow_nan=False))
    assert data["schema_version"] == 1
    assert data["source_stamps_ns"] == {"occupied": 100, "free": 110}
    assert data["session_id"] == "session-test" and data["sequence"] == 4
    assert data["published_stamp_ns"] == 200 and data["frame_id"] == "map"
    assert data["map_valid"] and data["known_voxel_count"] == 1
    cluster = data["clusters"][0]
    assert cluster["representative_m"] == [1.25, 2.25, 3.25]
    assert cluster["centroid_m"] == cluster["representative_m"]
    assert cluster["bounds_m"] == {"min": [1, 2, 3], "max": [1.5, 2.5, 3.5]}
    assert cluster["exposed_face_count"] == 6
    assert cluster["surface_area_m2"] == pytest.approx(1.5)
    assert cluster["voxels"] == [[0, 0, 0, 63]]


def test_face_mask_has_documented_axis_order():
    grid = SparseVoxelGrid(1.0)
    center = VoxelCoord(0, 0, 0)
    grid.mark_free(center)
    for neighbor in center.neighbors_6():
        if neighbor != VoxelCoord(0, 0, 1):
            grid.mark_occupied(neighbor)
    data = data_for(grid)
    assert data["clusters"][0]["voxels"] == [[0, 0, 0, 16]]  # only +z
    assert data["clusters"][0]["exposed_face_count"] == 1


def test_full_geometry_reconstructs_cluster_count_and_score():
    grid = SparseVoxelGrid(0.2)
    for i in range(8):
        grid.mark_free(VoxelCoord(i, 0, 0))
    grid.mark_free(VoxelCoord(100, 0, 0))
    data = data_for(grid)
    assert [c["rank"] for c in data["clusters"]] == [1, 2]
    assert data["retained_frontier_voxels"] == data["total_frontier_voxels"] == 9
    for cluster in data["clusters"]:
        assert len(cluster["voxels"]) == cluster["voxel_count"]
        assert sum(v[3].bit_count() for v in cluster["voxels"]) == cluster["exposed_face_count"]
        assert len({tuple(v[:3]) for v in cluster["voxels"]}) == cluster["voxel_count"]
        goal = VoxelCoord.from_world(cluster["representative_m"], 0.2, (0, 0, 0))
        assert [goal.i, goal.j, goal.k] in [v[:3] for v in cluster["voxels"]]


def test_filtering_is_not_reported_as_no_raw_frontiers():
    grid = SparseVoxelGrid(0.2)
    grid.mark_free(VoxelCoord(0, 0, 0))
    data = data_for(grid, min_cluster_size=5)
    assert data["map_valid"] and data["status"] == "ready"
    assert data["clusters"] == []
    assert data["total_frontier_voxels"] == data["filtered_frontier_voxels"] == 1
    assert data["retained_frontier_voxels"] == 0


@pytest.mark.parametrize("state", ["waiting", "invalid", "stale", "unsynchronized"])
def test_unavailable_map_distinguished_from_valid_empty_map(state):
    report = FrontierReport(FrontierDetectionResult(), MapSnapshot(None, state, "test reason"))
    unavailable = build_frontier_data(report, "map", "session-test", 1, 10)
    empty = data_for(SparseVoxelGrid(0.2))
    assert unavailable["clusters"] == empty["clusters"] == []
    assert not unavailable["map_valid"] and empty["map_valid"]
    assert unavailable["status"] == state and unavailable["reason"] == "test reason"
    assert unavailable["total_frontier_voxels"] is None
    assert empty["total_frontier_voxels"] == 0


def test_optional_geometry_does_not_change_summary():
    grid = SparseVoxelGrid(1.0)
    grid.mark_free(VoxelCoord(0, 0, 0))
    full, compact = data_for(grid), data_for(grid, include_voxels=False)
    assert compact["voxel_geometry_included"] is False
    assert "voxels" not in compact["clusters"][0]
    assert {k: v for k, v in full["clusters"][0].items() if k != "voxels"} == compact["clusters"][0]


def test_application_preserves_input_state_and_stamps():
    class Source(IVoxelGridSource):
        snapshot = MapSnapshot(None, "stale", "source stopped", 12, 12)
        def get_latest(self):
            return self.snapshot.grid
        def get_snapshot(self):
            return self.snapshot
    class Publisher(IFrontierPublisher):
        report = None
        def publish(self, result, frame_id):
            raise AssertionError("metadata must not be discarded")
        def publish_report(self, report, frame_id):
            self.report = report
    source, publisher = Source(), Publisher()
    case = DetectFrontiersUseCase(source, publisher, FrontierDetector(1))
    assert case.execute() is None
    assert publisher.report.source.state == "stale"
    assert publisher.report.source.free_stamp_ns == 12
    source.snapshot = MapSnapshot(SparseVoxelGrid(0.2), "ready", "", 13, 13)
    assert case.execute().clusters == []
    assert publisher.report.source.valid
