"""Behavioral regressions for goal geometry, clearing, and synthetic scenes."""
import math

import pytest

from frontier_detector_3d.application import DetectFrontiersUseCase, IVoxelGridSource, IFrontierPublisher
from frontier_detector_3d.domain import FrontierDetector, SparseVoxelGrid, VoxelCoord, cluster_frontiers
from frontier_detector_3d.infrastructure.demo_scene import make_scene


def test_goal_stays_on_surface_when_centroid_is_occupied():
    grid = SparseVoxelGrid(0.2, (1.0, -2.0, 3.0))
    # A ring encloses an occupied center; averaging the ring is not a valid goal.
    for i, j in ((-1, 0), (0, -1), (1, 0), (0, 1)):
        grid.mark_free(VoxelCoord(i, j, 0))
    grid.mark_occupied(VoxelCoord(0, 0, 0))
    cluster = FrontierDetector(1).detect(grid).clusters[0]
    centroid_cell = VoxelCoord.from_world(cluster.centroid_world, grid.resolution, grid.origin)
    goal_cell = VoxelCoord.from_world(cluster.goal_world, grid.resolution, grid.origin)
    assert grid.is_occupied(centroid_cell)
    assert grid.is_free(goal_cell)
    assert goal_cell in {v.coord for v in cluster.voxels}
    assert cluster.goal_world != cluster.centroid_world


def test_snapshot_order_does_not_change_goal_or_cluster_ids():
    points = [(0.1, 0.1, 0.1), (1.1, 0.1, 0.1), (10.1, 0.1, 0.1)]
    results = []
    for order in (points, list(reversed(points))):
        grid = SparseVoxelGrid(1.0)
        grid.add_free_points(order)
        results.append([(c.id, c.goal_world, c.information_gain)
                        for c in FrontierDetector(1).detect(grid).clusters])
    assert results[0] == results[1]


@pytest.mark.parametrize("resolution", [float('nan'), float('inf'), -1, 0])
def test_invalid_resolution_rejected(resolution):
    with pytest.raises(ValueError):
        SparseVoxelGrid(resolution)


def test_invalid_origin_rejected():
    with pytest.raises(ValueError):
        SparseVoxelGrid(0.2, (0.0, float('nan'), 0.0))


def test_world_index_negative_and_exact_positive_boundary():
    assert VoxelCoord.from_world((-0.01, 1.0, 0.0), 0.2, (0, 0, 0)) == VoxelCoord(-1, 5, 0)
    with pytest.raises(ValueError):
        VoxelCoord.from_world((math.inf, 0, 0), 0.2, (0, 0, 0))


def test_invalid_cluster_filter_rejected_even_for_empty_input():
    with pytest.raises(ValueError):
        cluster_frontiers([], min_cluster_size=0)


def test_missing_or_empty_maps_withdraw_previous_results():
    class Source(IVoxelGridSource):
        grid = SparseVoxelGrid(1.0)
        def get_latest(self):
            return self.grid

    class Publisher(IFrontierPublisher):
        def __init__(self):
            self.results = []
        def publish(self, result, frame_id):
            self.results.append(result)

    source, publisher = Source(), Publisher()
    source.grid.mark_free(VoxelCoord(0, 0, 0))
    use_case = DetectFrontiersUseCase(source, publisher, FrontierDetector(1))
    assert len(use_case.execute().clusters) == 1
    source.grid = SparseVoxelGrid(1.0)
    assert use_case.execute().clusters == []
    source.grid = None
    assert use_case.execute() is None
    assert len(publisher.results) == 3
    assert publisher.results[-1].clusters == []


@pytest.mark.parametrize("scene,expected", [("branches", 2), ("sphere", 1)])
def test_demo_scenes_have_real_frontiers_and_finish(scene, expected):
    for radius in (4.0, 7.5, 10.0, 100.0):
        occupied, free = make_scene(scene, 30, 30, 12, 0.2, radius)
        assert set(occupied).isdisjoint(free)
        grid = SparseVoxelGrid(0.2)
        grid.add_free_points(free)
        grid.add_occupied_points(occupied)
        result = FrontierDetector(5).detect(grid)
        assert len(result.clusters) == (0 if radius == 100 else expected)
        for cluster in result.clusters:
            goal = VoxelCoord.from_world(cluster.goal_world, 0.2, (0, 0, 0))
            assert grid.is_free(goal)
            assert any(grid.is_unknown(n) for n in goal.neighbors_6())
        if scene == "branches" and radius < 100:
            assert len({c.information_gain for c in result.clusters}) == 2
