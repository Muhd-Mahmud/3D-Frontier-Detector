"""Ideal ray-observed voxel scene for detector validation, with no navigation.

Scans originate at four prescribed positions. Rays traverse voxel interiors
and stop at the first occupied cell. Only observed free/occupied cells leave
this module; hidden ground-truth geometry is never passed to the detector.
"""
from functools import lru_cache
import math


def ray_cells(start, end):
    """3D grid traversal between cell centers (not a vehicle collision test).

    At tied crossings, all tied axes advance. A ray touching only a voxel's
    edge/corner does not observe that voxel's interior.
    """
    cell = list(start)
    delta = [b - a for a, b in zip(start, end)]
    step = [(d > 0) - (d < 0) for d in delta]
    interval = [1 / abs(d) if d else math.inf for d in delta]
    crossing = [t * 0.5 for t in interval]
    yield tuple(cell)
    while tuple(cell) != tuple(end):
        first = min(crossing)
        for axis in range(3):
            if math.isclose(crossing[axis], first, rel_tol=0, abs_tol=1e-12):
                cell[axis] += step[axis]
                crossing[axis] += interval[axis]
        yield tuple(cell)


def observe(occupied_truth, targets, viewpoints):
    """Fuse ideal rays; unknown is everything not traversed or hit."""
    free, occupied = set(), set()
    for eye in viewpoints:
        if eye in occupied_truth:
            raise ValueError("synthetic observation position lies inside an obstacle")
        for target in targets:
            for cell in ray_cells(eye, target):
                if cell in occupied_truth:
                    occupied.add(cell)
                    break
                free.add(cell)
    return occupied, free


def obstacle_world(sx, sy, sz):
    """Closed room, full-height pillar, low box, and prescribed observation sites."""
    if sx < 12 or sy < 12 or sz < 6:
        raise ValueError("occlusion scene needs at least 12 x 12 x 6 cells")
    boundary = {(i, j, k) for i in range(sx) for j in range(sy) for k in range(sz)
                if i in (0, sx - 1) or j in (0, sy - 1) or k in (0, sz - 1)}
    pillar = {(i, j, k) for i in range(sx // 2, sx // 2 + 3)
              for j in range(sy // 2 - 2, sy // 2 + 3) for k in range(1, sz - 1)}
    box = {(i, j, k) for i in range(3 * sx // 4, min(3 * sx // 4 + 3, sx - 1))
           for j in range(sy // 4, sy // 4 + 3) for k in range(1, max(2, sz // 3))}
    views = ((sx // 4, sy // 2, sz // 2), (sx // 4, sy // 4, sz // 2),
             (3 * sx // 4, sy // 4, sz // 2), (3 * sx // 4, 3 * sy // 4, sz // 2))
    return boundary | pillar | box, boundary, views


@lru_cache(maxsize=16)
def observed_scene(sx, sy, sz, view_count):
    truth, targets, views = obstacle_world(sx, sy, sz)
    occupied, free = observe(truth, sorted(targets), views[:view_count])
    # Return immutable cached geometry; publication never changes these records.
    return tuple(sorted(occupied)), tuple(sorted(free))


def make_occlusion_scene(sx, sy, sz, resolution, progress):
    view_count = min(4, max(1, int(progress // 4)))
    occupied, free = observed_scene(sx, sy, sz, view_count)
    def world(cells):
        return [tuple((index + 0.5) * resolution for index in cell) for cell in cells]
    return world(occupied), world(free)
