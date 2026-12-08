# Understand the detector before presenting it

Read this with the paused demo open. Try to explain each section in your own
words before moving on. The purpose is to understand a small system well enough
to inspect and change it, not to memorize a polished claim.

## 1. The question this project answers

Imagine a drone has a partial map of a room. It knows some places are empty,
some contain walls, and others have not been observed. Where is the boundary
between observed free space and the unexplored region?

This package finds those boundaries and produces candidate positions. A planner
would still need to decide whether, and how, a drone should reach a candidate.
There is no drone moving in this demo: a program supplies changing map snapshots.
The optional `occlusion` scene uses ideal rays from prescribed observation
positions to build those snapshots; it demonstrates visibility around objects.

**Thirty-second explanation:**

> This is my ROS 2 prototype for 3D frontier detection. It takes known free and
> occupied cells, finds free cells next to unknown space, groups those into
> regions, and ranks the regions using an exposed-face score. I publish both
> the surfaces and candidate positions. It is a tested building block for my
> AVCE idea; path planning, viewpoint control, and flight validation are still
> research work to do.

## 2. Voxels, states, and coordinates

### Read the RViz scene first

The two gold/yellow balls are candidate exploration positions, one per cluster.
They are visual markers, not drones, sensors or obstacles. Each is placed at an
actual free frontier cell near its cluster's centroid. The detector sends these
positions to `/frontiers/goals`, with the highest-scoring candidate first. A
future planner would check clearance and reachability before using one.

The green and mustard-yellow voxel surfaces are both frontiers: known-free
cells bordering unknown space. They are not walls. The green surface has the
highest exposed-face score; the mustard surface has a lower relative score.
The gold ball color is independent of the surface ranking colors.

The room contains outer walls and an internal partition, with no furniture or
other interior objects. The partition splits part of the room into two aisles,
joined by a known-free entrance hall. Each partly explored aisle has its own
free/unknown boundary. Those two boundaries do not touch, so they form two
clusters. Two is a property of this scene, not a limit built into the algorithm.

At the initial default snapshot, the wider aisle has 180 frontier cells and
the narrower one has 90. Each has one exposed unknown face per frontier cell,
so the face scores also happen to be 180 and 90. On a curved surface, those
two numbers need not be equal.

The generator defines an empty interior outside its partition, but the detector
is only given the current free and occupied snapshots. It treats the unreported
interior as unknown. In a real map, that unknown area could contain obstacles.
When playback resumes, the generator progressively marks more interior cells
free; the boundary surfaces and their goal markers advance. Once both aisles
are fully known, there are no frontiers until the scripted scene resets.

A voxel is a small cube, like a 3D pixel. At resolution 0.2 m, each cube has
20 cm sides. The demo has 30 × 30 × 12 cells, so its physical dimensions are
6 × 6 × 2.4 m.

- FREE: the input map says this cube is empty.
- OCCUPIED: the input map says something is in this cube.
- UNKNOWN: no classification is supplied for this cube.

Unknown does not mean occupied or safe. The map stores only known cells in a
Python dictionary keyed by integer coordinates `(i, j, k)`. Missing keys mean
UNKNOWN. This saves space when much of a large environment has not been mapped.

An index is not a metre coordinate. With origin `o` and resolution `r`:

```text
cell index = floor((world position - origin) / resolution)
cell center = origin + (cell index + 0.5) * resolution
```

For origin `(0,0,0)`, index `(2,3,1)` and r=0.2, the center is
`(0.5, 0.7, 0.3)` metres. Flooring matters for negative coordinates:
`-0.01 m` belongs to cell `-1`, not cell `0`.

Files: `domain/voxel.py` and `domain/voxel_grid.py`.

## 3. What makes one cell a frontier?

Take a FREE voxel and look through its six faces: left, right, forward,
backward, up and down. If at least one neighbor is UNKNOWN, keep this cell.

```text
if cell is FREE:
    count UNKNOWN neighbors among its 6 face neighbors
    if count > 0:
        record frontier cell and that count
```

An isolated free cell has six unknown neighbors and score 6. The middle of a
fully known free block has score 0. A free cell surrounded on all six sides by
walls is not a frontier. Occupied cells are never frontiers under this package's
definition, even if they border unknown space.

Six-neighbor detection is a design convention for exposed faces. It does not
prove that unknown space is physically reachable. Different definitions are
possible; do not describe this choice as universally correct for every task.

File: `find_frontier_voxels()` in `domain/frontier_detector.py`.

## 4. Why cluster, and why 26 neighbors?

A frontier surface may contain hundreds of cells. Sending hundreds of separate
goals is inconvenient. We group cells that touch by a face, edge or corner:
these are the 26 surrounding locations in a 3 × 3 × 3 block, excluding itself.

Breadth-first search (BFS) starts from an unvisited frontier cell, adds its
frontier neighbors to a queue, and keeps expanding until the component is
complete. Each cell is visited once. Repeat for the next unvisited seed.

Six neighbors define exposed faces; 26 neighbors group touching surface samples.
Corner connectivity can merge regions that a vehicle cannot traverse between.
Clustering is geometry, not a test of flight connectivity.

Small components are filtered with `min_cluster_size`. This can remove noisy
fragments, but can also remove real narrow opportunities. Five is a configurable
demo choice, not a scientifically established universal threshold.

File: `cluster_frontiers()`.

## 5. What does the score measure?

```text
cluster score = sum of unknown face-neighbor counts over its frontier cells
```

It counts exposed free/unknown faces. At a fixed resolution, broad exposed
boundaries tend to score higher. An unknown cell touching two frontier cells
can be counted twice. That is consistent with counting faces, but it is not
unique unknown volume. The score ignores occlusion, field of view, sensor range,
travel distance, energy, uncertainty, and robot dynamics.

Multiplying the score by r² gives a grid-face area in square metres. This still
does not turn it into measured information gain. Keep the distinction between
this cheap heuristic and the future sensor-aware objective clear.

In the default scene, the wider aisle has 180 frontier cells / exposed faces;
the narrower aisle has 90 at the initial snapshot. Both end surfaces have one
unknown face per cell. It demonstrates ranking without needing a learned policy.

## 6. Why the goal is no longer the centroid

A centroid is the average position of a cluster's cells. An average can land in
an obstacle or in the interior of a curved surface. Think of averaging points
around a ring: the average is its center, not part of the ring.

The implementation keeps the centroid as a summary, but selects the actual
frontier cell nearest it as the candidate goal. Ties use coordinate order so
the same snapshot gives the same choice. This establishes that the candidate
is a known-free frontier cell. It does not establish sufficient space for a
vehicle, a collision-free path, a good camera orientation, or dynamic feasibility.

The goal quaternion is identity, not an optimized viewing direction. Cluster
IDs are recomputed each snapshot and are not persistent tracking IDs.

For AVCE, these positions are optional summaries. `/frontiers/data` additionally
provides all boundary cells and the faces that touch unknown space, so AVCE can
create its own candidate viewpoints instead of using the gold markers.

Files: `domain/frontier.py`, `cluster_frontiers()`, `ros_frontier_publisher.py`.

## 7. How data moves through ROS

```mermaid
flowchart LR
    A[Scripted scene or map producer] --> B[Occupied and free snapshots]
    B --> C[Validate frames, timing, sizes]
    C --> D[Sparse voxel grid]
    D --> E[6-neighbor frontier detection]
    E --> F[26-neighbor BFS clusters]
    F --> G[Score and select member goals]
    G --> H[RViz surfaces and labels]
    G --> I[Ranked PoseArray for a future planner]
    G --> J[Full frontier snapshot for AVCE]
```

A ROS node is a process component that communicates by topics and services.
The synthetic node publishes two topics; the detector subscribes to them.
The detector's timer runs at 2 Hz, meaning a 0.5-second interval. A timer rate
is a requested frequency, not proof of a deadline under every map size.

A `PointCloud2` is a binary list of point fields; here XYZ points are voxel
centers. A `PoseArray` is a list of positions and orientations. A `MarkerArray`
tells RViz what shapes and labels to draw. RViz visualizes messages; it is not
simulating the robot's physics.

Input points must already be in the `map` frame. The adapter checks the frame
name, not whether the upstream transform was physically correct. It does not
run TF lookups. The demo's identity `world -> map` transform is only a convenience.

Both streams must describe full snapshots with sufficiently close timestamps.
Occupied overrides free if both assign the same cell. The adapter clears output
when input is invalid, missing, or stale. Empty valid maps also clear output.
A matching timestamp does not prove acquisition consistency; upstream still
owns that contract.

For real OctoMap input, use the separate marker configuration. OctoMap leaves
can be larger than one grid cell. The adapter fills their volume rather than
representing a large free cube by a single center cell, which would otherwise
invent unknown holes and false frontiers. Expansion can be expensive, so it is
bounded. A direct octree adapter would be more suitable for large maps.

## 8. Why split the code into layers?

- Domain: map types and algorithm. No ROS imports. Test with tiny hand-made grids.
- Application: get a map, detect, publish. Interfaces let tests substitute simple objects.
- Infrastructure: ROS messages, subscriptions, timers, drawing, and demo generation.

This separation lets you change input transport without rewriting frontier
logic. It does not guarantee correctness by itself. Tests and live observations
are the evidence. Avoid treating “clean architecture” as the research contribution.

Start reading these functions in this order:

1. `VoxelCoord.neighbors_6()` — what locations are checked?
2. `SparseVoxelGrid.state_at()` — what does a missing key mean?
3. `find_frontier_voxels()` — which cells are selected?
4. `cluster_frontiers()` — how does the queue grow and terminate?
5. `DetectFrontiersUseCase.execute()` — when are goals withdrawn?
6. `PointCloudVoxelGridSource.get_latest()` — which input guarantees are enforced?
7. `RosFrontierPublisher._build_pose_array()` — how is ranking represented?
8. `SyntheticScenePublisher._tick()` — what changes in the synthetic world?

## 9. What this establishes about AVCE

The report describes AVCE as jointly considering UAV motion and an articulated
sensor's viewpoint, with later learning and multi-UAV extensions. This package
supplies candidate exploration regions. It does not implement that joint policy.

A testable next research question is: under a fixed flight/time budget, does
joint body-and-camera viewpoint selection improve reconstruction completeness
compared with fixed-camera frontier exploration? That is a hypothesis, not a
result. A reasonable first experiment uses one simulated vehicle and an explicit
sensor model before adding learning or swarm coordination.

Measure coverage/completeness against ground truth, travel distance, elapsed
time, collisions/near-collisions, and compute cost. Compare matched budgets,
multiple layouts and seeds. Separate the benefit of a movable sensor from the
benefit of a different planner. Do not promise novelty before reviewing related
work or claim a quantitative improvement without experiments.

## 10. Practice without AI doing the next step

Do these on paper first, then in a small scratch file. Keep the production code
unchanged until you can predict what the exercise should do.

1. Draw three free cells in a line. Count unknown neighbors: 5, 4, 5. Total 14.
2. List the six neighbors of `(2,3,1)` without looking at the source.
3. Write a function that counts unknown neighbors using a dictionary and six offsets.
4. Explain every queue operation in BFS with a three-cell example.
5. Predict what happens when `min_cluster_size` changes from 5 to 500 in this demo.
6. Explain why a goal in a free cell can still be unsafe for a drone.
7. Run one regression test and explain what wrong implementation it would catch.
8. Change one test fixture and predict the expected output before running it.

If you cannot do one yet, that identifies the next practice target. It does not
invalidate the whole project. For a research meeting, saying “I haven't tested
that yet; here is how I would test it” is more useful than guessing.
