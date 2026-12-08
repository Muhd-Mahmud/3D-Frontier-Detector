"""Deterministic teaching scenes; scripted map snapshots, not sensor simulation."""
import math
from .occlusion_scene import make_occlusion_scene


def make_scene(scene, size_x, size_y, size_z, resolution, radius):
    """Return disjoint occupied/free center lists for a closed room.

    'branches' has a fully known entrance hall and two partly explored aisles.
    'sphere' preserves the original expanding spherical region demonstration.
    All walls are supplied in advance, intentionally idealizing map acquisition.
    """
    if scene == "occlusion":
        return make_occlusion_scene(size_x, size_y, size_z, resolution, radius)
    occupied, free = [], []
    split_y = max(2, size_y // 3)
    hall_end = max(2, size_x // 4)
    center = (min(5, size_x // 3), min(5, size_y // 3), min(3, size_z // 2))
    for i in range(size_x):
        for j in range(size_y):
            for k in range(size_z):
                point = ((i + 0.5) * resolution, (j + 0.5) * resolution,
                         (k + 0.5) * resolution)
                wall = i in (0, size_x - 1) or j in (0, size_y - 1) or k in (0, size_z - 1)
                partition = scene == "branches" and i >= hall_end and j == split_y
                if wall or partition:
                    occupied.append(point)
                elif scene == "sphere":
                    if sum((a - b) ** 2 for a, b in zip((i, j, k), center)) <= radius**2:
                        free.append(point)
                elif scene == "branches":
                    extent = radius if j < split_y else radius * 0.65
                    if i < hall_end + extent:
                        free.append(point)
                else:
                    raise ValueError(f"unknown scene: {scene}")
    return occupied, free


def cycle_limit(scene, sx, sy, sz):
    if scene == "occlusion":
        return 20.0
    if scene == "branches":
        return (sx - max(2, sx // 4)) / 0.65 + 2.0
    return math.sqrt(sx*sx + sy*sy + sz*sz) + 2.0
