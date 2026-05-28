# Project Milestones

---

## Final Project Deliverables

This is what a complete, successful project looks like. Every milestone below is a step toward this.

**The demo:**
A single command (`ros2 launch launch/full_system.launch.py`) launches the complete system. A quadrotor drone autonomously takes off in the Gazebo tank farm simulation, orbits a storage tank at a 7-meter standoff, and returns to land — without any human input. During the orbit, RViz2 shows the 3D point cloud reconstruction of the tank growing in real-time. Red sphere markers appear at the rust/corrosion patch on the tank wall. Yellow cube markers appear at the geometric dent. When the system is stopped, two files are written to disk: a JSON inspection report listing each unique defect with its 3D coordinates, and a `.pcd` file of the complete 3D reconstruction.

**Concrete success criteria:**
- [ ] One launch command starts the entire system with no manual steps
- [ ] Drone completes a full 12-waypoint orbit of `storage_tank_2` autonomously
- [ ] `/rtabmap/cloud_map` publishes a recognizable point cloud of the tank in RViz2
- [ ] At least one `/defects/visual` marker appears at the rust patch location (±1m)
- [ ] At least one `/defects/geometric` marker appears at the dent proxy location (±1m)
- [ ] `report.json` written on shutdown with `total_defects >= 2`
- [ ] `map.pcd` written on shutdown, loadable in Open3D or CloudCompare
- [ ] A `ros2 bag` recording of a complete orbit exists for the portfolio

---

## Milestone 1 — Verified Simulation Foundation

**Status: Complete.**

**What it is:** The simulation environment is running and all sensor data is flowing into ROS2. Gazebo has the tank farm world, the x500_depth drone is spawned and physically simulated, PX4 SITL is controlling the drone's flight dynamics, and the RGB-D camera topics are bridged to ROS2.

**Why this comes first:** Everything else in this project depends on having real sensor data. You cannot write a perception algorithm without `/camera/image` and `/camera/depth_image` publishing. You cannot write a flight controller without `/fmu/out/vehicle_local_position`. This milestone establishes the "hardware" your code will run on — except it's simulated.

**End deliverable:**
```bash
ros2 launch inspection_sim sim.launch.py
# Then verify:
ros2 topic hz /camera/image         # ~30 Hz
ros2 topic hz /camera/depth_image   # ~30 Hz
ros2 topic echo /fmu/out/vehicle_status --once  # arming_state visible
```
All three commands show live data. The drone sits on the ground in Gazebo. Nothing flies yet.

---

## Milestone 2 — Autonomous Orbital Flight

**What you're building:** The `inspection_mission` package — a ROS2 node that commands PX4 to fly a precise 12-waypoint orbit around the tank.

**Why this comes before perception:** You need the drone to move before there is meaningful sensor data to perceive. A drone sitting stationary on the ground only sees the ground. The orbit is what creates the viewpoint diversity needed for 3D reconstruction and multi-angle defect detection. Getting flight working first also lets you verify that your simulation environment is functioning correctly before adding perception complexity.

**What you need to understand before building this:**
- ROS2 publishers and subscribers (Unit 1)
- PX4 offboard mode: the arm sequence, `OffboardControlMode`, `TrajectorySetpoint`, `VehicleCommand` (Unit 3)
- NED coordinate frame and the z-negation for altitude (Unit 3)
- The 10-setpoint warmup requirement before arming (Unit 3)

**Building approach:**
1. Write and test `waypoint_generator.py` in isolation — pure math, no ROS2, fully unit-testable
2. Write `mission_executor.py` as a ROS2 node that uses the generator
3. Launch with the sim running and watch the drone fly

**End deliverable:**
```bash
ros2 launch inspection_sim sim.launch.py       # terminal 1
ros2 launch inspection_mission inspect.launch.py   # terminal 2
```
The drone arms, climbs to 5m, and visits all 12 waypoints around `storage_tank_2`. Log prints `Waypoint N/12` at each step. The drone does not crash or fly erratically. You can watch it orbit the tank in Gazebo.

---

## Milestone 3 — Live 3D Reconstruction

**What you're building:** Integration of RTAB-Map into the `perception_3d` package so it subscribes to the drone's camera and builds a dense 3D map of the tank in real-time.

**Why this comes before defect detection:** Both detection systems depend on knowing the 3D geometry of what the drone is looking at. The visual detector needs depth data to project 2D detections into 3D space. The geometric detector reads directly from the accumulated point cloud that RTAB-Map builds. RTAB-Map is the shared 3D foundation that feeds both perception branches.

**What you need to understand before building this:**
- RGB-D SLAM and why raw point cloud accumulation is insufficient (Unit 5)
- RTAB-Map's key parameters: `frame_id`, `approx_sync`, `subscribe_depth`, `Grid/CellSize` (Unit 5)
- How to remap ROS2 topic names in a launch file (Unit 1)
- What `/rtabmap/cloud_map` publishes and how to visualize it in RViz2 (Unit 5)

**Building approach:**
1. Add an RTAB-Map node to `perception.launch.py` with topic remappings to `/camera/*`
2. Launch the sim + mission + RTAB-Map together
3. Watch the point cloud grow in RViz2 as the drone orbits

**End deliverable:**
```bash
ros2 launch inspection_sim sim.launch.py
ros2 launch inspection_mission inspect.launch.py
ros2 launch perception_3d perception.launch.py
rviz2   # add PointCloud2 display on /rtabmap/cloud_map
```
RViz2 shows a recognizable cylindrical point cloud of the tank building as the drone moves. After a full orbit, you can see the full tank geometry. `ros2 topic hz /rtabmap/cloud_map` confirms it's publishing.

---

## Milestone 4 — Visual Defect Detection in 3D

**What you're building:** The `visual_defect_detector` node in `perception_3d` — processes RGB frames with SAM2, classifies segments with CLIP, and projects detections into 3D using the depth image.

**Why this comes before geometric detection:** The visual detector is the more foundational perception component for this inspection scenario. It introduces the full SAM2 → CLIP → depth projection pipeline, which is the core novel skill of the project. Geometric detection is built on similar principles but is simpler once you understand the 3D data structures. Getting visual detection right first also confirms your camera bridge and intrinsics are working correctly.

**What you need to understand before building this:**
- Camera intrinsics and the K matrix (Unit 4)
- How to convert `(pixel_x, pixel_y, depth)` to a 3D point — the projection equations (Unit 4)
- SAM2 automatic mask generator: how it works, key parameters, GPU loading (Unit 6)
- CLIP: text/image embeddings, cosine similarity, zero-shot classification (Unit 6)
- `message_filters.ApproximateTimeSynchronizer` for syncing RGB + depth (Unit 8)
- Publishing `visualization_msgs/MarkerArray` for RViz2 (Unit 8)

**Building approach:**
1. Write a standalone Python test script (no ROS2) that runs SAM2 + CLIP on a single saved image — confirm you get sensible labels before adding ROS2 complexity
2. Write the projection math functions (`build_camera_matrix`, `mask_to_3d_point`) with unit tests
3. Build the ROS2 node that subscribes to synchronized RGB + depth, runs the pipeline, and publishes markers

**End deliverable:**
```bash
# With sim + mission + RTAB-Map already running:
ros2 launch perception_3d perception.launch.py
ros2 topic echo /defects/visual --once   # should print marker(s)
```
Red sphere markers appear in RViz2 at the location of the rust patch on `storage_tank_2`. The marker's `text` field contains a label like `"corrosion"` or `"rust"`. The marker position is within ~1m of the actual rust patch geometry in the world.

---

## Milestone 5 — Geometric Defect Detection in 3D

**What you're building:** The `geometric_defect_detector` node — reads the accumulated point cloud from RTAB-Map, computes surface normals, and flags regions of high normal deviation as structural anomalies.

**Why this comes after visual detection:** It reads from `/rtabmap/cloud_map`, which means RTAB-Map (Milestone 3) must already exist. It also introduces Open3D, which is the third ML library in the stack — learning one library at a time reduces cognitive load. By Milestone 5 you already understand the marker publishing pattern from visual detection, so the output side of this node is familiar.

**What you need to understand before building this:**
- What surface normals are and what they represent geometrically (Unit 7)
- Open3D normal estimation with `KDTreeSearchParamHybrid` (Unit 7)
- KDTree radius search — finding neighbors within a distance (Unit 7)
- Mean angular deviation as an anomaly signal (Unit 7)
- DBSCAN clustering: `eps`, `min_points`, interpreting label `-1` as noise (Unit 7)

**Building approach:**
1. Write `compute_normal_deviations` and `cluster_anomaly_points` as pure functions with unit tests using synthetic point clouds (flat plane vs. bumped plane)
2. Build the ROS2 node that wraps them, subscribing to `/rtabmap/cloud_map` and publishing markers
3. Tune `DEVIATION_THRESHOLD` by running the system and checking what value catches the dent without flooding with false positives

**End deliverable:**
```bash
ros2 topic echo /defects/geometric --once
```
Yellow cube markers appear in RViz2 at the dent proxy location on `storage_tank_2`. Importantly, no markers appear on the smooth sections of the tank — if too many false positives appear, tune the threshold higher.

---

## Milestone 6 — Full Pipeline Integration

**What you're building:** The `defect_aggregator` node, the `report_writer` node, and the `full_system.launch.py` that ties everything together into a single command.

**Why this comes last among the code milestones:** The aggregator has no work to do until both detection streams exist. The report writer has nothing to report until the aggregator has a registry. This milestone is about connecting the outputs of Milestones 4 and 5 into a single coherent result and proving the full system runs end-to-end without manual steps.

**What you need to understand before building this:**
- Spatial deduplication logic — checking distance between 3D points (Unit 8)
- ROS2 `destroy_node()` shutdown hook for triggering file writes (Unit 8)
- Composing multiple launch files with `IncludeLaunchDescription` and `TimerAction` (Unit 8)
- Open3D `.pcd` file write with `o3d.io.write_point_cloud` (Unit 7)

**Building approach:**
1. Build and test `DefectRegistry` as a pure Python class with unit tests for deduplication logic
2. Wrap it in the `DefectAggregator` ROS2 node
3. Build `ReportWriter` with the `destroy_node` shutdown hook and test the JSON/pcd output
4. Write `full_system.launch.py` with timed startup sequence
5. Run the complete system, stop it with Ctrl+C, and verify both output files exist

**End deliverable:**
```bash
ros2 launch launch/full_system.launch.py
# Let it run one full orbit (~5 minutes), then Ctrl+C
cat /tmp/inspection_reports/report_*.json
```
The JSON file exists and contains `"total_defects": 2` (or more). `map.pcd` exists and is non-empty. The entire system launched from one command with no manual steps. RViz2 opened automatically with the correct display configuration.

---

## Milestone 7 — Demo-Ready Polish

**What you're building:** Nothing functionally new — this milestone is about making the existing system presentable, debugged, and recorded.

**Why this matters:** The project is a portfolio piece. A technically correct system that crashes on launch, produces no visible output, or requires 10 manual setup steps is not demonstrable in an interview. This milestone ensures the demo is reproducible and that you can speak confidently about every part of it.

**Tasks:**
1. **Verify robustness** — run the full system 3 times from scratch; fix anything that fails intermittently (race conditions in launch timing, RTAB-Map not initializing, etc.)
2. **Tune detection thresholds** — adjust SAM2 `pred_iou_thresh`, CLIP similarity threshold, and Open3D deviation threshold until detections are clean with minimal false positives
3. **RViz2 config** — finalize `inspection.rviz` so it opens with the right camera angle, topic displays, and color settings automatically
4. **Record a demo bag**:
   ```bash
   ros2 bag record /camera/image /rtabmap/cloud_map /defects/all /defects/visual /defects/geometric
   ```
   Record one complete orbit. This bag file can be played back to demonstrate the system without running the full simulation.
5. **Write a README** — two paragraphs: what the system does and how to run it. One `ros2 launch` command. A screenshot of RViz2 with defects visible.

**End deliverable:**
- Clean RViz2 screenshot showing the 3D tank reconstruction with red and yellow markers
- `report.json` with ≥ 2 defects
- A `ros2 bag` recording of a complete orbit
- A project README with one-command launch instructions

---

## Milestone Summary

| # | Milestone | Depends On | Key Output |
|---|---|---|---|
| 1 | Simulation foundation | — | Camera + PX4 topics live in ROS2 |
| 2 | Autonomous orbital flight | M1 | Drone orbits tank unassisted |
| 3 | Live 3D reconstruction | M2 | `/rtabmap/cloud_map` visible in RViz2 |
| 4 | Visual defect detection | M3 | Red sphere markers at rust patch |
| 5 | Geometric defect detection | M3 | Yellow cube markers at dent |
| 6 | Full pipeline integration | M4, M5 | One-command launch + report.json + map.pcd |
| 7 | Demo polish | M6 | Reproducible demo + bag recording + README |

**Why the order is fixed:** M2 must precede M3 because the drone must move to generate reconstruction data. M3 must precede both M4 and M5 because they both depend on either depth data quality (M4) or the accumulated point cloud (M5). M4 and M5 can be built in parallel if you want, but both must exist before M6. M7 is always last.
