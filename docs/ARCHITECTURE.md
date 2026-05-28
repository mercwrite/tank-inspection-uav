# System Architecture

---

## The Problem This System Solves

A drone needs to autonomously fly around an industrial structure, build a 3D model of it, and identify two categories of defects: **visual defects** (corrosion, rust, discoloration — detectable by color/texture) and **geometric defects** (dents, deformations — detectable by shape anomalies in the point cloud). All detections must be localized in 3D space with their exact position, not just flagged as "defect found in frame 47."

This requires solving three sub-problems simultaneously:
1. **Motion** — the drone needs to fly a controlled orbit without a human pilot
2. **Geometry** — the system needs to know the 3D shape of the structure
3. **Detection** — two different sensing modalities need to find two different defect types

The architecture assigns one tool to each sub-problem and connects them through ROS2.

---

## System Architecture Diagram

```
┌─────────────────────────────────────────────────────────────────────┐
│  SIMULATION LAYER                                                    │
│                                                                      │
│  ┌──────────────────────┐      ┌────────────────────────────────┐   │
│  │   Gazebo Harmonic    │      │        PX4 SITL                │   │
│  │                      │      │                                │   │
│  │  tank_farm.sdf       │      │  Flight controller +           │   │
│  │  (world geometry +   │      │  state estimator               │   │
│  │   sensor simulation) │      │  (position, velocity,          │   │
│  │                      │      │   attitude, arming)            │   │
│  └──────────┬───────────┘      └───────────────┬────────────────┘   │
│             │                                  │                     │
└─────────────┼──────────────────────────────────┼─────────────────────┘
              │                                  │
     ros_gz_bridge                     Micro XRCE-DDS
   (sensor topics)                    (flight state + commands)
              │                                  │
              ▼                                  ▼
┌──────────────────────────────────────────────────────────────────────┐
│  ROS2 JAZZY (middleware — everything communicates through here)       │
│                                                                       │
│  Topics carrying sensor data:           Topics carrying flight data: │
│  /camera/image          (RGB)           /fmu/out/vehicle_status      │
│  /camera/depth_image    (depth)         /fmu/out/vehicle_local_pos   │
│  /camera/camera_info    (intrinsics)    /fmu/in/trajectory_setpoint  │
│  /camera/points         (raw cloud)     /fmu/in/offboard_ctrl_mode   │
│                                         /fmu/in/vehicle_command      │
└──────┬───────────────────────┬──────────────────────┬────────────────┘
       │                       │                      │
       ▼                       ▼                      ▼
┌────────────┐    ┌────────────────────┐    ┌──────────────────────────┐
│  MISSION   │    │  3D RECONSTRUCTION │    │  VISUAL DETECTION        │
│  EXECUTOR  │    │                    │    │                          │
│            │    │  RTAB-Map          │    │  SAM2 (segmentation)     │
│  Reads     │    │                    │    │  +                       │
│  position  │    │  RGB-D SLAM:       │    │  CLIP (classification)   │
│  from PX4, │    │  builds dense 3D   │    │                          │
│  sends     │    │  map of structure  │    │  Finds texture defects   │
│  waypoint  │    │  as drone orbits   │    │  in RGB frames, projects │
│  setpoints │    │                    │    │  them into 3D via depth  │
│  back      │    │  → /rtabmap/       │    │                          │
└────────────┘    │    cloud_map       │    │  → /defects/visual       │
                  └────────┬───────────┘    └──────────────┬───────────┘
                           │                               │
                           ▼                               │
                  ┌─────────────────────┐                  │
                  │  GEOMETRIC          │                  │
                  │  DETECTION          │                  │
                  │                     │                  │
                  │  Open3D             │                  │
                  │                     │                  │
                  │  Analyzes point     │                  │
                  │  cloud normals for  │                  │
                  │  surface anomalies  │                  │
                  │                     │                  │
                  │  → /defects/        │                  │
                  │    geometric        │                  │
                  └────────┬────────────┘                  │
                           │                               │
                           └──────────────┬────────────────┘
                                          ▼
                                 ┌─────────────────────┐
                                 │  DEFECT AGGREGATOR  │
                                 │                     │
                                 │  Deduplicates       │
                                 │  detections from    │
                                 │  both pipelines,    │
                                 │  maintains registry │
                                 │                     │
                                 │  → /defects/all     │
                                 │  → /defects/        │
                                 │    registry         │
                                 └──────────┬──────────┘
                                            │
                              ┌─────────────┴──────────────┐
                              │                            │
                              ▼                            ▼
                    ┌─────────────────┐          ┌─────────────────┐
                    │  RViz2          │          │  Report Writer  │
                    │                 │          │                 │
                    │  Live view:     │          │  On shutdown:   │
                    │  3D map +       │          │  report.json    │
                    │  defect markers │          │  map.pcd        │
                    └─────────────────┘          └─────────────────┘
```

---

## Component Breakdown

### Gazebo Harmonic
**Problem it solves:** Provides a physically realistic world with real sensor simulation so you can develop and test without hardware.

Gazebo simulates the physics of the drone, the geometry of the tank farm, and the output of the RGB-D camera (both color and depth images). Without Gazebo, you'd have no sensor data to feed into your perception pipeline. It is not "just a visualizer" — it is computing what the camera would actually see given the 3D geometry of the world and the drone's position in it.

**What it produces:**
- Depth images (float32, in meters) via the StereoOV7251 sensor simulation
- RGB images via the IMX214 sensor simulation
- Physics state of the drone (consumed by PX4 SITL)

**Interface to the rest of the system:** `ros_gz_bridge` (see below). Gazebo topics are not ROS2 topics natively — the bridge translates them.

---

### PX4 SITL
**Problem it solves:** Acts as the flight controller, replacing the real embedded firmware that would run on physical drone hardware.

PX4 handles everything related to actually flying: motor mixing, attitude control (keeping the drone level), velocity control, arming/disarming, and state estimation (combining IMU + GPS to know where the drone is). Your mission executor does not compute motor commands — it sends high-level position setpoints to PX4 and trusts PX4 to figure out how to get there.

**What it produces:**
- `/fmu/out/vehicle_local_position` — estimated NED position and velocity
- `/fmu/out/vehicle_status` — arming state, flight mode, nav state

**What it consumes:**
- `/fmu/in/trajectory_setpoint` — target position (x, y, z in NED)
- `/fmu/in/offboard_control_mode` — tells PX4 you are commanding it externally
- `/fmu/in/vehicle_command` — arm/disarm and mode change commands

---

### Micro XRCE-DDS Agent
**Problem it solves:** PX4's internal message bus (uORB) is not ROS2. This agent translates between them.

PX4 runs a Micro XRCE-DDS *client* internally that publishes/subscribes to uORB topics. The `MicroXRCEAgent` process running separately acts as the *server* that bridges those messages into the ROS2 DDS network. Without it, your ROS2 nodes cannot see any PX4 topics and cannot send any flight commands.

This replaced MAVROS in PX4 v1.14+. It is lower latency and more direct than MAVROS but requires that `MicroXRCEAgent` is always running whenever you want PX4 ↔ ROS2 communication.

---

### ros_gz_bridge
**Problem it solves:** Gazebo sensor topics use Gazebo's own message format (`gz.msgs`), not ROS2 message types. This bridge converts them.

The bridge is configured via `bridge_params.yaml` which declares each mapping explicitly: the Gazebo topic name, the ROS2 topic name, the message type on each side, and the direction. Once bridged, your ROS2 nodes subscribe to `/camera/image` just like any other ROS2 image topic and never know it came from Gazebo.

**Key mapping for this project:**
```
Gazebo /depth_camera           →  ROS2 /camera/depth_image
Gazebo /depth_camera/points    →  ROS2 /camera/points
Gazebo /depth_camera/camera_info → ROS2 /camera/camera_info
Gazebo /world/tank_farm/model/x500_depth_0/.../IMX214/image → ROS2 /camera/image
```

---

### inspection_mission — Mission Executor
**Problem it solves:** The drone needs to position itself at a series of locations around the tank without a human pilot.

The mission executor computes 12 evenly-spaced waypoints on a circle around the target tank (orbital radius = tank radius + 2m standoff), then sends them to PX4 one at a time via offboard mode. It reads the drone's current position from PX4 to detect when a waypoint is reached, waits 3 seconds at each point to let the perception pipeline accumulate data, then advances to the next.

**Critical detail about offboard mode:** PX4 will reject offboard commands unless the node has been publishing setpoints at >2 Hz for at least 1 second before the mode switch. The executor publishes 10 setpoints before sending the arm+mode command. If you ever rewrite this node, this sequencing is mandatory.

**Coordinate frame:** PX4 uses NED (x=North, y=East, z=Down). Altitude is a *negative* z value in NED — `z = -5.0` means 5 meters above the ground. Getting this wrong will crash the simulated drone.

---

### perception_3d — RTAB-Map
**Problem it solves:** Builds a 3D map of the structure so you know its geometry.

RTAB-Map is a full RGB-D SLAM system. As the drone orbits the tank, it takes the synchronized RGB image, depth image, and odometry (from PX4's local position), and registers each new depth frame into a growing 3D point cloud. It also performs loop closure — when the drone passes a location it's seen before, it corrects accumulated drift so the map is globally consistent.

**Why not just accumulate the raw `/camera/points` topic directly?** Raw point cloud accumulation without odometry correction produces a blurry, drifted mess. RTAB-Map uses visual features for registration, giving you a clean reconstruction even if PX4's odometry has small errors.

**What it produces:**
- `/rtabmap/cloud_map` — the complete accumulated point cloud, updated continuously

---

### perception_3d — Visual Defect Detector (SAM2 + CLIP)
**Problem it solves:** Finds texture-based defects (corrosion, rust, discoloration) visible in the RGB image and localizes them in 3D.

**Why two models, not one?**
YOLO would give you bounding boxes — but you'd need labeled training data of rust/corrosion to fine-tune it, and bounding boxes are imprecise for 3D projection. SAM2 + CLIP splits the problem:

- **SAM2** handles *where*: it segments every distinct region in the image without any prior knowledge of what defects look like. It uses a point-grid prompt internally to generate candidate masks at multiple scales.
- **CLIP** handles *what*: it classifies each mask by comparing the image crop embedding against text embeddings of your label set (`"corrosion"`, `"rust"`, `"crack"`, `"clean surface"`). No training data needed — just write the text labels.

**The 3D projection step:** Once SAM2 gives a mask and CLIP confirms it is a defect, the system looks up the depth value at the mask's centroid pixel, then applies the camera intrinsic equations to convert `(pixel_x, pixel_y, depth)` → `(X, Y, Z)` in camera space. This 3D point is published as a RViz2 marker.

**What it produces:**
- `/defects/visual` — `MarkerArray` of 3D sphere markers, one per detected defect, labeled with the CLIP classification

---

### perception_3d — Geometric Defect Detector (Open3D)
**Problem it solves:** Finds structural deformations (dents, protrusions) that are invisible to color cameras but visible as surface irregularities in the point cloud.

A smooth cylindrical tank surface has consistent surface normals — every normal vector on the cylinder points radially outward. A dent or protrusion disrupts this consistency: the normal at the anomaly points in a different direction than its neighbors. Open3D detects this by:

1. Estimating normals for every point in the accumulated cloud
2. For each point, computing the mean angular deviation between its normal and its neighbors' normals
3. Flagging points where this deviation exceeds a threshold (25°)
4. Clustering flagged points with DBSCAN to group them into distinct defect regions
5. Publishing the centroid of each cluster as a 3D marker

**Why not use the visual detector for this?** A dent in a gray metal surface looks identical to undented gray metal surface in a color image — there is no texture signal. The shape information only exists in the 3D point cloud.

**What it produces:**
- `/defects/geometric` — `MarkerArray` of 3D cube markers at deformation locations

---

### perception_3d — Defect Aggregator
**Problem it solves:** The drone orbits the tank multiple times worth of data — the same defect will be detected many times from different angles. The aggregator deduplicates these into a single registry.

Both detector nodes publish to separate topics continuously. The aggregator subscribes to both, and when a new detection arrives, checks whether a defect already exists within 0.5m of that location. If yes, it's a duplicate and is dropped. If no, it's added to the registry. This prevents the report from listing the same rust patch 30 times.

**What it produces:**
- `/defects/all` — combined `MarkerArray` for RViz2
- `/defects/registry` — JSON string of all unique defects, consumed by the report writer

---

### inspection_viz — Report Writer
**Problem it solves:** Persists the results of the inspection so they exist after the nodes shut down.

The report writer subscribes to `/defects/registry` to stay updated on the current defect list, and to `/rtabmap/cloud_map` to capture the final point cloud. When the system is shut down (Ctrl+C), the node's `destroy_node()` method is called before exit, which triggers the write. This produces:

- `report.json` — timestamp, total defect count, and per-defect records (type, 3D position, source)
- `map.pcd` — the full 3D reconstruction, viewable in Open3D or CloudCompare

---

## Data Flow Summary

```
Drone orbits tank
        │
        ▼
Gazebo simulates RGB + depth frames
        │
        ▼ ros_gz_bridge
/camera/image + /camera/depth_image + /camera/camera_info
        │
        ├──────────────────────────────────────────────────────┐
        │                                                      │
        ▼                                                      ▼
  RTAB-Map                                     SAM2AutomaticMaskGenerator
  (+ PX4 odometry)                             runs on every 10th RGB frame
        │                                                      │
        ▼                                                      ▼ open_clip
  /rtabmap/cloud_map                       masks → CLIP cosine similarity
  (growing 3D map)                               → label + score
        │                                                      │
        ├──────────────────────┐                               │ depth lookup
        │                      │                               ▼
        ▼                      ▼                       (u, v, d) → (X, Y, Z)
  Open3D normals         /defects/visual                       │
  deviation analysis              │                            │
        │                         └────────────────────────────┘
        ▼                                                      │
  /defects/geometric                                           │
        │                                                      │
        └──────────────────────┬───────────────────────────────┘
                               ▼
                       DefectAggregator
                       (spatial dedup, 0.5m radius)
                               │
                               ├──► /defects/all ──► RViz2 markers
                               │
                               └──► /defects/registry ──► ReportWriter
                                                                │
                                                                ▼
                                                     report.json + map.pcd
```

---

## Design Decisions Worth Understanding

**Why ROS2 as middleware?**
Every component (PX4, Gazebo, RTAB-Map, your nodes) speaks a different native language. ROS2's topic system is the universal adapter — everything publishes and subscribes to typed topics without knowing who else is listening. This also means you can swap components: if you wanted to replace RTAB-Map with a different mapper, you only need to match the `/rtabmap/cloud_map` output topic.

**Why keep visual and geometric detection separate?**
They operate on different data (RGB frames vs. accumulated point cloud) at different frequencies (per-frame vs. per-cloud-update) with different failure modes. Keeping them as separate nodes means one can fail without taking down the other, and each is easier to test and tune independently.

**Why not do everything in one "big" node?**
A single monolithic perception node would be impossible to test, debug, or modify without understanding all of it at once. The current design lets you run just RTAB-Map to debug the map, or just the geometric detector to tune the threshold, without launching the entire system.

**Why does the mission executor not do any perception?**
Separation of concerns. The mission executor's job is positioning the drone. Whether the drone is looking at corrosion or a clean wall is irrelevant to it. The perception pipeline runs independently and passively — it just processes whatever the camera sees as the drone moves.
