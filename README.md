# 3D frontier detector

A ROS 2 Jazzy / Python package for detecting and ranking exploration boundaries
in a uniform 3D voxel map. Publishes complete frontier-region data for AVCE,
including boundary cells, unknown-facing directions and map validity. Includes
scripted and ray-observed demos, RViz surfaces, and pause/reset controls.
AVCE owns viewpoint selection, navigation, and motion planning.

**Integrating with AVCE?** Start with [the detector data interface](docs/DETECTOR_INTERFACE.md).

## Run the demo

On this machine, from the repository directory:

```bash
bash scripts/demo.sh paused:=true
```

The helper sources ROS and the local installation, building if it is absent.
To rebuild after changes or to use a conventional colcon workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select frontier_detector_3d
source install/setup.bash
ros2 launch frontier_detector_3d demo.launch.py paused:=true
```

Prerequisites: Ubuntu 24.04, ROS 2 Jazzy, colcon. In a fresh workspace, resolve
package dependencies with `rosdep install --from-paths . --ignore-src -r -y`
after ROS/rosdep setup. The manifest includes RViz, TF, message and launch dependencies.

The default `branches` scene has a connected entrance hall and two partly
explored aisles. Unequal widths produce different frontier scores. For the
original curved surface use `scene:=sphere`. Add `rviz:=false` for headless use.

To test objects and visibility, use:

```bash
bash scripts/demo.sh scene:=occlusion paused:=true
```

This scene contains a tall pillar and a low box. Ideal simulated rays stop at
the first obstacle, leaving unseen cells unknown. Resuming adds observations
from four prescribed positions; it does not plan or simulate vehicle motion.
At the default speed a new viewpoint is added about every four seconds, then
the scene resets. The geometry is cached between observation stages.

- Translucent grey: known occupied walls and partition.
- Small blue points: known free space.
- Green-to-red voxel surfaces: retained frontier clusters, colored by relative score.
- Gold spheres / arrows: candidate goals on actual free frontier cells.
- Labels: rank, retained cluster cell count, and exposed-face score.
- Empty interior beyond the surfaces: unknown space.

The room is 30 × 30 × 12 voxels at 0.2 m resolution: 6 × 6 × 2.4 m.
In `branches` and `sphere`, walls are known in advance and free space is
scripted. In `occlusion`, only ray-observed cells are supplied, including only
visible obstacle surfaces. Its sensor model is ideal, noiseless and omnidirectional;
it is not a calibrated camera/LiDAR or a flight simulator. All scenes loop.
A fully known closed room has zero frontiers, but four sampled views need not
observe every accessible cell in the occlusion scene.

[RViz demo screenshot / meeting backup](docs/demo-preview.png)

In another sourced terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 param set /synthetic_scene_publisher paused false
ros2 param set /synthetic_scene_publisher paused true
ros2 service call /synthetic_scene_publisher/reset std_srvs/srv/Trigger '{}'
ros2 topic echo /frontiers/goals --once
ros2 topic hz /frontiers/markers
```

Pause keeps publishing the same map with fresh timestamps. Reset preserves the
pause state. `Ctrl+C` stops the launch. If the scene is obscured, disable
Occupied Cells in RViz; the fixed frame is `map`.

## What the algorithm does

1. Store known FREE and OCCUPIED cells in a sparse dictionary. Missing means UNKNOWN.
2. A FREE cell is a frontier when at least one of its six face neighbors is UNKNOWN.
3. Breadth-first search groups frontier cells with 26-neighbor connectivity.
4. Discard components smaller than `min_cluster_size` (default 5).
5. Score a component by the sum of its cells' unknown-face counts.
6. Compute its centroid, then select the member cell nearest that centroid as a goal.
7. Publish goals ordered by decreasing score, and the complete retained surfaces.

The score counts exposed faces. It is not entropy reduction, unique unknown
volume, sensor-visible gain, or expected reconstruction accuracy. Ranking is
only comparable at a fixed map resolution. The nearest-member rule ensures a
goal lies on a free frontier cell, but provides no vehicle clearance or path
reachability guarantee. Pose orientations are identity placeholders.

IDs are deterministic for the same map, not tracked identities across map changes.
The detector scans stored cells, checks six neighbors per free cell, sorts
frontier coordinates for reproducibility, then checks up to 26 neighbors per
frontier cell. Expected dictionary-based cost is O(K + F + B log B), where K is
stored cells, F free cells and B frontier cells. Memory is O(K + B).

## Inputs and outputs

| Mode/direction | Default topic | Type |
| --- | --- | --- |
| Point-cloud input: occupied | `/octomap_point_cloud_centers` | `sensor_msgs/PointCloud2` |
| Point-cloud input: free | `/free_cells_centers` | `sensor_msgs/PointCloud2` |
| Marker input: occupied | `/occupied_cells_vis_array` | `visualization_msgs/MarkerArray` |
| Marker input: free | `/free_cells_vis_array` | `visualization_msgs/MarkerArray` |
| Output: ranked candidate positions | `/frontiers/goals` | `geometry_msgs/PoseArray` |
| Output: surfaces, candidates, labels | `/frontiers/markers` | `visualization_msgs/MarkerArray` |
| Output: AVCE frontier-region snapshots | `/frontiers/data` | `std_msgs/String` (versioned JSON) |

`/frontiers/data` is one coherent snapshot containing the map frame, both input
timestamps, validity/status, raw/retained/filtered cell counts, and region
geometry. Each cluster includes its centroid, a representative member position,
bounds, face count, exposed area and (by default) every frontier cell with a
six-bit unknown-face mask. This lets AVCE choose its own objectives and viewpoints.
Cluster IDs are local to a snapshot; they are not persistent tracking IDs.

To inspect this data without dumping all cell coordinates:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/read_frontiers.py
```

The protocol distinguishes `ready` (including valid empty maps) from `waiting`,
`invalid`, `stale` and `unsynchronized`. Empty retained clusters alone do not
prove exploration is complete. See [field definitions and consumer rules](docs/DETECTOR_INTERFACE.md).

Both input streams must be complete map snapshots in the configured frame.
This adapter does not transform frames or accumulate sensor scans. Occupied
wins conflicting free/occupied assignments. Both inputs must arrive before
any goals are offered. Invalid frames, nonfinite centers, timestamp skew, or
stale receipt times withdraw goals. Valid empty maps also clear old results.

Default point-cloud QoS is best-effort/volatile, compatible with both reliable
and best-effort publishers. This mode expects periodically republished snapshots;
it does not request historical latched messages.

## Stock OctoMap integration

Stock `octomap_server` publishes free cells as **MarkerArray**, not as the
`/free_cells_centers` PointCloud2 described in the original report. Use marker
mode for both occupied and free data. It preserves the volume of larger octree
leaves by expanding them onto the uniform detector grid.

With an existing, correctly configured mapping pipeline, enable
`publish_free_space: true` and `latch: true` on `octomap_server`, then run:

```bash
ros2 launch frontier_detector_3d frontier_detector.launch.py \
  params_file:="$PWD/config/octomap.yaml"
```

Match `resolution` and `frame_id` to the server. With simulated `/clock`, add
`use_sim_time:=true`. A server also needs real sensor input and TF; the detector
launch does not start a mapping pipeline. RViz's demo input cloud displays do
not show marker-mode inputs automatically; add MarkerArray displays for the two
input topics when inspecting a real map.

Marker mode requests reliable/transient-local data, matching the stock latched
server. It supports complete, identity-pose CUBE_LIST snapshots, including
DELETE entries for empty depths. It rejects rotated, misaligned, finer-than-grid,
or oversized input rather than silently misrepresenting the map. This is not a
general incremental MarkerArray consumer. `max_input_voxels` bounds expansion
per stream (500,000 by default); large maps can require a different adapter.

The OctoMap config disables the receipt timeout because static maps may only
be published once. Therefore publisher disappearance does not invalidate a
retained static map in that mode. Set a positive timeout only if your upstream
publisher refreshes both streams periodically. Equal timestamps are required.

Upstream contract: [OctoMap ROS 2 server source](https://github.com/OctoMap/octomap_mapping/blob/ros2/octomap_server/src/octomap_server.cpp).
The adapter has message-level and live DDS fixture checks; an actual
`octomap_server` mapping session has not been validated in this workspace.

## Configuration and architecture

[config/params.yaml](config/params.yaml) controls the demo and detector.
[config/octomap.yaml](config/octomap.yaml) selects stock OctoMap marker input.
All custom parameters are startup-only except `paused` on the synthetic node.
ROS's `use_sim_time` parameter retains normal ROS behavior.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `resolution` | 0.2 m | Must match the supplied uniform grid / finest supported leaves |
| `min_cluster_size` | 5 | Discard smaller frontier components |
| `detection_rate_hz` | 2.0 | Recompute / republish frequency |
| `frame_id` | map | Required input frame and output frame |
| `stale_after_sec` | 3.0 | Receipt timeout; 0 disables |
| `max_stamp_skew_sec` | 0.25 | Allowed occupied/free timestamp difference |
| `max_input_voxels` | 500000 | Limit per snapshot after marker expansion |
| `include_voxels` | true | Include complete boundary cells and face masks in `/frontiers/data` |

`domain/` contains the ROS-free grid and algorithm; `application/` coordinates
input, detection and publication through interfaces; `infrastructure/ros2/`
contains the message adapters and nodes. `infrastructure/demo_scene.py` generates
the test scenes without ROS. Domain tests can run without ROS installed.

## Verification and learning material

```bash
source /opt/ros/jazzy/setup.bash
python3 -m pytest test/ -q
# After building (uses isolated ROS domain 173; no GUI):
bash scripts/check_demo.sh
```

Without ROS, the message-adapter test module skips; the pure Python tests still
run. The live script tests all three scenes, full frontier-data geometry and face
masks, pause/resume/reset, clean shutdown, latched coarse-leaf conversion, and
the consumer-visible map validity states and recovery.
It must have local network access for ROS discovery.

- [Start here: project explained](docs/PROJECT_WALKTHROUGH.md)
- [AVCE data interface and Python usage](docs/DETECTOR_INTERFACE.md)
- [Validation evidence and remaining limits](docs/VALIDATION.md)
- [Original April 2026 report](docs/3D_Frontier_Detector.pdf) — historical;
  its centroid-goal and direct free-cloud OctoMap claims are superseded above.

## Research scope

Implemented: geometric detection, clustering, exposed-face scoring, representative
positions, full region geometry, map-validity reporting, ROS inputs/outputs,
scripted and ideal ray-observed demonstrations, and regression tests.
SLAM and raw-scan integration belong to the upstream map producer. Path planning,
vehicle clearance, robot dynamics, sensor-aware viewpoint utility and coordination
belong to AVCE or its supporting components. This package does not claim to
implement those responsibilities or establish flight performance.

Apache-2.0.
