# Frontier detector interface for AVCE

The detector answers **where known-free space borders unknown space** and
provides the associated geometry. AVCE owns viewpoint selection, utility/cost
functions, task allocation, navigation, and motion planning. The detector's
representative points and face-count ordering are convenient geometric
summaries, not commands or mandatory choices for AVCE.

## Use over ROS 2

Subscribe to **`/frontiers/data`**, type **`std_msgs/msg/String`**. Its `data`
field contains a single JSON object using the contract below. This uses a
standard ROS message so a separate interface package is not required. It is a
versioned JSON protocol, not a custom strongly typed ROS message.

The publisher is reliable/volatile with depth 1. It publishes at the detector
rate (2 Hz by default), including reports that withdraw previous results when
map data becomes invalid. A late subscriber receives the next report.

```bash
# Terminal 1, from this repository:
bash scripts/demo.sh scene:=occlusion paused:=true

# Terminal 2, from this repository:
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/read_frontiers.py
```

The reader is an executable subscription example that prints region summaries.
It does not choose routes or command motion. Its three-second receipt watchdog
is for the default 2 Hz setup; adapt the timeout if using a slower detector.

`/frontiers/goals` (PoseArray) and `/frontiers/markers` (MarkerArray) remain
available for compatibility and visualization. Use `/frontiers/data` for the
complete detector-to-AVCE interface: a bare empty PoseArray cannot explain why
no positions are available.

## Snapshot envelope: schema version 1

| Field | Meaning |
| --- | --- |
| `schema_version` | Integer `1`; reject unsupported major versions |
| `session_id` | Random ID generated when the publisher starts |
| `sequence` | Increasing publication number within this session |
| `frame_id` | Common coordinate frame, normally `map` |
| `published_stamp_ns` | Publication time in the node's ROS clock, integer nanoseconds |
| `source_stamps_ns.occupied` / `.free` | Input message timestamps; null when absent |
| `map_valid` | Whether the report was computed from an accepted input map pair |
| `status` | `ready`, `waiting`, `invalid`, `stale`, or `unsynchronized` |
| `reason` | Human-readable explanation; do not parse this as a status code |
| `resolution_m` | Grid cell side length in metres, null for unavailable maps |
| `origin_m` | XYZ grid origin in metres, null for unavailable maps |
| `known_voxel_count` | Stored free + occupied cells; null when input is unavailable |
| `total_frontier_voxels` | All detected frontier cells, before cluster filtering |
| `retained_frontier_voxels` | Cells in retained clusters |
| `filtered_frontier_voxels` | Detected cells discarded by the minimum cluster size |
| `voxel_geometry_included` | Whether per-cell geometry is included |
| `clusters` | Array of retained regions ordered by exposed-face count |

Frontier count fields are null when `map_valid` is false. `clusters` is then
empty. All geometry and input metadata in this one message belong together;
there is no need to synchronize separate cluster/geometry topics.

A pair may have slightly different source timestamps if permitted by
`max_stamp_skew_sec`. The output preserves both; it does not invent an exact
common acquisition time. Timestamp zero is a value supplied by an input,
not proof of a functioning sensor clock. Receipt expiry uses monotonic wall
time, independently of ROS simulated time.

**A valid zero-frontier result is not proof that the entire environment is
explored.** It only describes the supplied map. The map may be empty, frontiers
may have been filtered, or upstream data may omit relevant regions. Inspect
known and raw/filtered counts and let AVCE define completion criteria.

## Each cluster

| Field | Meaning |
| --- | --- |
| `id` | ID local to this snapshot; not a persistent tracked region ID |
| `rank` | One-based convenience ordering by exposed-face count |
| `voxel_count` | Number of retained frontier cells in this region |
| `centroid_m` | Arithmetic mean of member cell centers |
| `representative_m` | Center of a member cell nearest the centroid |
| `bounds_m.min` / `.max` | Lower and upper outer corners of the cells' axis-aligned bounding box |
| `exposed_face_count` | Number of faces between known-free and unknown cells |
| `surface_area_m2` | `exposed_face_count * resolution_m²` (grid-face area) |
| `voxels` | Optional list of `[i, j, k, unknown_face_mask]` rows |

For `[i,j,k,mask]`, reconstruct the center using:

```text
x = origin_m[0] + (i + 0.5) * resolution_m
y = origin_m[1] + (j + 0.5) * resolution_m
z = origin_m[2] + (k + 0.5) * resolution_m
```

The mask identifies exactly which faces touch unknown neighbors:

| Bit | Value | Direction |
| --- | --- | --- |
| 0 | 1 | +X |
| 1 | 2 | -X |
| 2 | 4 | +Y |
| 3 | 8 | -Y |
| 4 | 16 | +Z |
| 5 | 32 | -Z |

For example, mask `17 = 1 + 16` means +X and +Z face unknown cells. Mask 63
means all six faces. In Python, `mask & 16` checks +Z, and `mask.bit_count()`
counts exposed faces. Summing those counts over the region reproduces
`exposed_face_count`. These directions describe local map boundaries, not
optimal sensor orientations.

By default every retained cell is included. Set startup parameter
`include_voxels: false` to omit the `voxels` field while retaining summaries.
The flag `voxel_geometry_included` tells the consumer which form it received.
Large geometry increases serialization and bandwidth costs; no large-map
throughput claim is made by this prototype.

## Consumer rules

1. Check the schema, `map_valid`, and `frame_id` before using geometry.
2. Replace the previous set of regions with each accepted report. On an invalid
   report, withdraw cached candidates rather than treating an old one as current.
3. Key a region by `(session_id, sequence, id)` when referring to a particular
   result. A repeated ID in another report does not imply the same physical region.
4. Check receipt freshness independently. If the detector stops, it cannot send
   a withdrawal message. ROS publication time can also pause with simulation time.
5. Empty `clusters` with `map_valid=true` differs from empty clusters because
   input is unavailable. Use the provided counts to distinguish empty maps and filtering.
6. AVCE may ignore the rank or representative and use the full surface to create
   its own viewpoints and objectives. It should combine this output with its map,
   robot/sensor state and planning constraints.

The representative is a known-free frontier cell. Its centroid may be off the
surface. Neither is guaranteed to have sufficient vehicle clearance, visibility,
or a reachable path. `/frontiers/goals` orientations remain identity placeholders.

## Use directly from Python

The core detector requires no ROS or JSON:

```python
from frontier_detector_3d.domain import FrontierDetector, SparseVoxelGrid

grid = SparseVoxelGrid(resolution=0.2)
grid.add_free_points(free_centers)
grid.add_occupied_points(occupied_centers)  # occupied wins overlap
result = FrontierDetector(min_cluster_size=5).detect(grid)

for region in result.clusters:
    boundary = region.voxels
    representative = region.goal_world
    face_count = region.information_gain  # legacy name; this is a face-count score
    # AVCE decides how to use these regions.
```

The application's `FrontierReport` and `MapSnapshot` additionally carry validity
and input timestamps. `application.frontier_data.build_frontier_data()` converts
that report to the same dictionary used by the ROS publisher.

## Input requirements

Both input streams are full snapshots, already expressed in the configured
frame. The detector does not integrate raw sensor scans or transform coordinates.
Point-cloud mode accepts occupied/free voxel centers. Marker mode accepts stock
OctoMap occupied/free CUBE_LIST snapshots and expands coarse leaves to the target
grid. Use `config/octomap.yaml` for marker mode; see README for its static-map
retention behavior and resolution/alignment constraints.

The demo generator and the detector are independent nodes. Replacing the demo
with a compatible map producer does not change the detection algorithm.
