"""Independent geometric checks for simulated observations behind objects."""
import pytest

from frontier_detector_3d.domain import FrontierDetector, SparseVoxelGrid, VoxelCoord
from frontier_detector_3d.infrastructure.demo_scene import make_scene
from frontier_detector_3d.infrastructure.occlusion_scene import observe, observed_scene, obstacle_world, ray_cells


@pytest.mark.parametrize("start,end,expected", [
    ((0, 0, 0), (3, 0, 0), [(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)]),
    ((0, 0, 0), (0, 0, -2), [(0, 0, 0), (0, 0, -1), (0, 0, -2)]),
    ((0, 0, 0), (2, 2, 2), [(0, 0, 0), (1, 1, 1), (2, 2, 2)]),
    ((1, 2, 3), (1, 2, 3), [(1, 2, 3)]),
])
def test_ray_crossings(start, end, expected):
    assert list(ray_cells(start, end)) == expected


def test_ray_stops_at_first_hit_and_leaves_shadow_unknown():
    occupied, free = observe({(2, 0, 0), (4, 0, 0)}, [(5, 0, 0)], [(0, 0, 0)])
    assert occupied == {(2, 0, 0)}
    assert free == {(0, 0, 0), (1, 0, 0)}
    assert (3, 0, 0) not in occupied | free
    assert (4, 0, 0) not in occupied  # hidden second obstacle not disclosed


def test_pillar_shadow_revealed_from_later_observation():
    truth, _, _ = obstacle_world(30, 30, 12)
    first_occupied, first_free = map(set, observed_scene(30, 30, 12, 1))
    later_occupied, later_free = map(set, observed_scene(30, 30, 12, 3))
    behind = (19, 15, 6)
    assert behind not in truth
    assert behind not in first_occupied | first_free
    assert behind in later_free
    assert first_free <= later_free
    assert first_occupied <= later_occupied
    assert later_free.isdisjoint(truth)
    assert later_occupied <= truth
    assert truth - first_occupied  # not all ground truth is disclosed


def test_detector_candidates_remain_free_with_objects():
    occupied, free = make_scene("occlusion", 30, 30, 12, 0.2, 4.0)
    grid = SparseVoxelGrid(0.2)
    grid.add_free_points(free)
    grid.add_occupied_points(occupied)
    result = FrontierDetector(5).detect(grid)
    assert result.clusters
    for cluster in result.clusters:
        goal = VoxelCoord.from_world(cluster.goal_world, 0.2, (0, 0, 0))
        assert grid.is_free(goal)
        assert any(grid.is_unknown(n) for n in goal.neighbors_6())
