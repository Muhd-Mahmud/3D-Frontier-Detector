# Validation record — December 9, 2026

Environment: Ubuntu 24.04, ROS 2 Jazzy, Python 3.12. Local desktop checks;
no robot and no running octomap_server. This record describes observed evidence,
not a claim of production readiness or AVCE research performance.

## Acceptance checks

| Check | Evidence | Result |
| --- | --- | --- |
| Build from this checkout | `colcon build --symlink-install --packages-select frontier_detector_3d` | Passed |
| Algorithm, scenes, orchestration, message contracts | `python3 -m pytest test/ -q` after sourcing Jazzy | 77 passed |
| Two distinct branch goals, both on actual free/unknown boundaries | `bash scripts/check_demo.sh` | Passed |
| Original sphere scene produces a frontier member goal | Same live script | Passed |
| Occlusion scene detects boundaries around unseen space behind objects | Ideal ray fixtures and live scene | Passed |
| Pause retains geometry; resume changes it; reset restores initial geometry | All three scenes, real ROS parameter/service calls | Passed |
| Complete region data matches the input map | Live reconstruction of frontier cells and all six unknown-face bits | Passed |
| Consumer distinguishes unavailable maps from valid empty maps | Live waiting, invalid, unsynchronized, ready, stale, and empty input sequence | Passed |
| Clean node and launch shutdown | Live checks inspect exit status and logs for tracebacks | Passed |
| Historical OctoMap delivery and coarse-leaf expansion | Publish reliable/transient-local fixture before detector starts; 0.4 m cube at 0.2 m resolution | Passed |
| Empty marker map removes prior goals | Same live fixture | Passed |
| Goal may not use an occupied centroid | Ring fixture around an occupied center | Passed |
| Invalid/stale/incomplete map withdraws goals | Adapter/application regressions, fake monotonic clock | Passed |
| RViz draws the frontier surfaces, goals and labels | December 8 branches-scene OpenGL desktop inspection, screenshot in `demo-preview.png` | Observed |
| Whitespace errors | `git diff --check` | Passed |

The 77 tests include the original 26. Without ROS imports, the adapter module
is skipped; use a sourced Jazzy environment for the full count.

New focused checks cover JSON serialization, geometry units and bounds, input
timestamps, filtering counts, unavailable-state reports, and optional per-cell
geometry. Ray tests verify that observations stop at obstacles and that a cell
behind the pillar stays unknown until observed from a later position. These
checks exercise ideal synthetic visibility, not a physical sensor model.

Final live run logs from this machine (temporary files, not portable artifacts):

- Branches: `/tmp/frontier-check-s7tv9kio.log`
- Sphere: `/tmp/frontier-check-25wgjc32.log`
- Occlusion: `/tmp/frontier-check-5appukyu.log`
- OctoMap contract: `/tmp/frontier-check-67ula86p.log`
- Consumer states: `/tmp/frontier-check-jgh0jcgs.log`

The new GitHub Actions workflow builds and runs unit plus live checks on ROS
Jazzy. It has been added locally; no hosted CI run has been observed or claimed.

## Changes that matter

- Retain the centroid for analysis, but publish a nearest frontier-member cell
  as the candidate goal. Deterministic coordinate ties stabilize repeated snapshots.
- Draw retained frontier cells, candidate spheres, and rank/cell/face labels.
- Add an unequal-width two-branch scene while retaining the sphere scene.
- Add an obstacle scene that supplies only ray-observed free and occupied cells.
- Publish versioned `/frontiers/data` snapshots with complete retained regions,
  unknown-face directions, source timestamps, filtering counts and validity.
  AVCE can consume region geometry and choose its own viewpoints and objectives.
- Add pause/resume and reset, and remove conflicting YAML launch overrides.
- Validate input frame, finite coordinates, snapshot presence, receipt timeout
  and timestamp skew. Occupied wins conflicts. Empty/unavailable maps clear output.
- Support stock OctoMap occupied/free MarkerArray snapshots with volume-preserving
  expansion, alignment checks, latched QoS and a per-stream capacity bound.
- Stop ROS nodes between callbacks; avoid asynchronous DDS teardown during a
  callback and duplicate `rclpy.shutdown()` calls.
- Declare launch, RViz, TF, service and parameter message dependencies.
- Replace unsupported integration/research claims in the README and add study material.

## What remains unvalidated or intentionally limited

- **Actual OctoMap mapping session:** adapter tested against its message contract,
  not a running mapping server. End-to-end sensor input, TF, octree updates and
  real-map scale need a separate integration session.
- **AVCE integration:** the consumer contract and example subscriber are provided;
  no running AVCE application was available for end-to-end integration testing.
- **Vehicle safety:** no obstacle inflation, clearance, reachability, trajectory
  optimization or dynamics. A free frontier cell is only a candidate.
- **Information quality:** face-count score is a heuristic, not entropy gain,
  a visibility calculation or measured improvement in coverage.
- **Large environments:** all snapshots are rebuilt and detections recomputed.
  The 500,000-cell-per-stream limit bounds marker expansion but does not establish
  an acceptable real-time deadline or a large-map benchmark.
- **Timing/frame contract:** near-equal timestamps and matching frame names are
  checks, not proof of correct upstream acquisition or calibration. No TF conversion.
- **Static maps:** OctoMap config disables receipt expiry; old valid maps persist
  if the publisher disappears. Set an appropriate expiry only with periodic upstream refresh.
- **Tracking:** cluster IDs can change with topology; no persistent region tracking.
- **Research:** no flight, sensor-viewpoint policy, RL, multi-UAV coordination,
  baseline comparison or quantitative AVCE result.

## Original report corrections

`3D_Frontier_Detector.pdf` is retained as the historical April 2026 report.
Use the README and walkthrough for the current implementation.

1. Stock OctoMap free-space output is a MarkerArray, not `/free_cells_centers` PointCloud2.
2. A cluster's mean position need not lie on a frontier. The current goal is a member cell.
3. The dictionary free-cell iterator scans all known cells, and deterministic
   clustering now sorts boundary cells. O(F) alone is not the whole pipeline cost.
4. A scripted growing region is not closed-loop robotic exploration.
5. The face-count score is not a validated information-gain or coverage estimator.
6. Claims that this is the only maintained ROS 2 3D detector, that it beats
   other systems, or that the AVCE contribution is novel are not established
   by this repository or its tests.
