# Autonomous UAV Tank Inspection System

A simulation-based autonomous drone inspection system built on ROS 2 Jazzy, PX4 SITL, and Gazebo Harmonic. The drone takes off, transits to a storage tank, flies a multi-layer camera orbit around it, then returns home and lands — while a perception stack reconstructs the tank in 3D and flags visual and geometric defects (rust/corrosion and dents/deformation) in real time.

Perception stack: RTAB-Map for RGB-D 3D reconstruction, SAM2 + CLIP for visual defect detection, Open3D for geometric deformation detection, and a spatial-deduplication aggregator that merges both detector streams into a single defect registry. RViz2 and a JSON/PCD report writer provide live visualization and post-mission output.

---

## Stack

| Layer | Technology |
|---|---|
| OS | Ubuntu 24.04 (WSL2) |
| Middleware | ROS 2 Jazzy |
| Flight controller | PX4 v1.15 SITL |
| Simulator | Gazebo Harmonic 8.11 |
| PX4 ↔ ROS 2 bridge | Micro XRCE-DDS |
| Sensor bridge | ros_gz_bridge (RGB-D camera, odometry, clock) |
| GCS heartbeat | MAVProxy |
| 3D reconstruction | RTAB-Map (RGB-D SLAM) |
| Visual defect detection | SAM2 + OpenCLIP, 3D-projected via TF |
| Geometric defect detection | Open3D (point cloud deformation analysis) |
| Visualization / reporting | RViz2, JSON + PCD report export |
| GPU | NVIDIA GPU with CUDA (tested on RTX 3060 12 GB) |

---

## Repository Structure

```
launch/                         # inspection_bringup: top-level system launch
└── full_system.launch.py          # Launches sim, mission, perception, and viz together

src/
├── inspection_sim/        # Simulation environment
│   ├── launch/
│   │   └── sim.launch.py          # Launches Gazebo, PX4 SITL, XRCE-DDS, MAVProxy
│   ├── worlds/
│   │   └── tank_farm.sdf          # Two storage tanks, rust patch, dent, pipeline
│   ├── models/
│   │   ├── x500_inspection/        # Base inspection drone model
│   │   └── x500_depth_rgbd/        # x500 + OakD-Lite RGB-D camera (16:9 depth/RGB match)
│   └── config/
│       └── bridge_params.yaml     # ros_gz_bridge topic mappings (camera, odom, clock)
│
├── inspection_mission/    # Mission execution
│   ├── launch/
│   │   └── inspect.launch.py      # Launches the mission executor node
│   └── inspection_mission/
│       ├── mission_executor.py    # ROS 2 node: arms, flies waypoints, lands
│       └── waypoint_generator.py  # Generates multi-layer orbital waypoint rings
│
├── perception_3d/          # 3D reconstruction and defect detection
│   ├── launch/
│   │   └── perception.launch.py   # RTAB-Map + visual/geometric detectors + aggregator
│   └── perception_3d/
│       ├── odom_to_tf.py           # Republishes /odom as odom→base_link TF
│       ├── visual_detector.py      # SAM2 + CLIP defect classification, 3D-projected to /map
│       ├── geometric_detector.py   # Open3D-based geometric deformation detection
│       ├── cloud_nan_filter.py     # Filters invalid points from depth-derived clouds
│       └── defect_aggregator.py    # Merges visual + geometric detections, spatial dedup
│
└── inspection_viz/         # Visualization and reporting
    ├── launch/
    │   └── viz.launch.py          # Launches RViz2 + report writer
    ├── rviz/
    │   └── inspection.rviz        # Preconfigured RViz2 layout
    └── inspection_viz/
        └── report_writer.py        # Exports defect registry (JSON) and map cloud (PCD)
```

---

## World Layout

The tank farm world is anchored to the PX4 default SITL GPS origin (Zurich, 47.397742°N 8.545594°E). All positions are in Gazebo ENU (x = east, y = north).

| Object | Position (ENU) | Notes |
|---|---|---|
| Drone home | (0, 0) | Spawn and landing point, `x500_depth_rgbd` (OakD-Lite camera) |
| Tank 1 — reference | (30, 0) | Clean tank, 5 m radius, 8 m tall |
| Tank 2 — target | (50, 0) | Inspection target |
| Rust patch | (55, 0) | Orange defect on Tank 2 east face |
| Dent proxy | (50, −5) | Geometric anomaly on Tank 2 south face |
| Pipeline | (40, −3) | Connects the two tanks |

---

## Mission Profile

```
1. Liftoff        — climb to transit altitude (orbit altitude + 8 m) at home
2. Transit        — fly horizontally to the point above the first orbit waypoint
3. Descend        — drop into the top orbit ring around Tank 2
4. Orbit          — multi-layer circle, 6 m standoff from tank radius
                    3 altitude layers (top/mid/low, 3 m apart) spanning the
                    full 8 m tank height, 16 waypoints per layer (~48%
                    horizontal overlap); drone yaws inward to keep the
                    camera on the tank wall throughout
5. Exit           — climb back to transit altitude above the last orbit waypoint
6. Return         — fly to transit altitude above home
7. Land           — PX4 autonomous landing at home position
```

Orbit radius, altitude, layer count/spacing, and waypoint density are all runtime parameters — no rebuild needed (`src/inspection_mission/config/mission_params.yaml`).

---

## Perception Pipeline

```
camera/image, camera/depth_image, camera/camera_info ──┐
                                                        ├─► RTAB-Map ──► /rtabmap/cloud_map (3D reconstruction)
/odom ──► odom_to_tf ──► TF odom→base_link ────────────┘                rtabmap_viz

camera/image + camera/depth_image
        │
        ├─► visual_detector (SAM2 + CLIP) ──► /defects/visual    (rust/corrosion, projected to /map via TF)
        └─► geometric_detector (Open3D)   ──► /defects/geometric (dents/deformation)

/defects/visual + /defects/geometric ──► defect_aggregator ──► /defects/registry (deduplicated JSON)
                                                             └─► /defects/all (combined RViz markers)

/defects/registry + /rtabmap/cloud_map ──► report_writer ──► JSON report + PCD map export
```

- **visual_detector** segments the RGB frame with SAM2, classifies each mask with CLIP against a set of defect labels, back-projects the masked region to a 3D point using the depth image and camera intrinsics, and transforms it into the `map` frame via TF.
- **geometric_detector** analyzes the reconstructed point cloud with Open3D to flag regions that deviate geometrically from the expected tank surface (dents/deformation).
- **defect_aggregator** subscribes to both detector streams, deduplicates detections that fall within a configurable spatial radius, and publishes a merged JSON registry plus a combined marker array for visualization.
- **report_writer** (in `inspection_viz`) listens for the final defect registry and the RTAB-Map point cloud, and on shutdown writes a timestamped JSON defect report and a PCD point cloud to `/tmp/inspection_reports/`.

---

## Prerequisites

- ROS 2 Jazzy
- PX4 v1.15 built at `~/PX4-Autopilot/`
- Gazebo Harmonic (`gz-sim8`)
- Micro XRCE-DDS Agent (`MicroXRCEAgent`)
- MAVProxy (`mavproxy.py`)
- `px4_msgs` cloned into `src/px4_msgs/`
- RTAB-Map ROS 2 packages (`rtabmap_slam`, `rtabmap_viz`)
- Python: `open3d`, `open_clip`, SAM2 and its model checkpoints, `cv_bridge`, `tf2_ros`, `tf2_geometry_msgs`

---

## Running

**1. Clone and build**
```bash
git clone <repo-url>
cd <repo>
cp -r /path/to/px4_msgs src/px4_msgs   # or clone from https://github.com/PX4/px4_msgs
colcon build
source install/setup.bash
```

**2. Kill any leftover processes from a previous run**
```bash
pkill -9 gz; pkill -9 px4; pkill -9 MicroXRCEAgent; pkill -9 mavproxy.py
```

**3. Launch the full system (recommended)**
```bash
ros2 launch inspection_bringup full_system.launch.py
```
This brings up the simulation, then after a short delay starts the mission executor, the perception pipeline (RTAB-Map + defect detectors + aggregator), and RViz2 + report writer.

**Or launch components individually:**

Simulation only:
```bash
ros2 launch inspection_sim sim.launch.py
```
Wait ~15 seconds for Gazebo, PX4, and the XRCE-DDS bridge to fully initialize.

Mission:
```bash
ros2 launch inspection_mission inspect.launch.py
```

Perception (RTAB-Map + defect detectors):
```bash
ros2 launch perception_3d perception.launch.py
```

Visualization + report export:
```bash
ros2 launch inspection_viz viz.launch.py
```

The drone will arm once the EKF has a valid GPS position fix, then execute the full mission profile automatically. On shutdown, the report writer saves a JSON defect report and PCD map to `/tmp/inspection_reports/`.

**Optional — override mission parameters at runtime**
```bash
ros2 launch inspection_mission inspect.launch.py \
  tank_center_x:=50.0 \
  tank_center_y:=0.0 \
  tank_radius:=5.0 \
  flight_altitude:=11.0 \
  n_waypoints:=16 \
  altitude_layers:=3 \
  altitude_step:=3.0 \
  standoff:=6.0 \
  dwell_time:=1.0
```

---

## Key Design Notes

**Coordinate systems**

- Gazebo world frame: ENU (x = east, y = north, z = up)
- PX4 local frame: NED (x = north, y = east, z = down, negative z = altitude)
- `waypoint_generator.py` computes in Gazebo ENU and returns `(NED_north, NED_east, -altitude)` tuples ready for `TrajectorySetpoint`

**GPS anchoring**

The world SDF sets `<spherical_coordinates>` to the PX4 default SITL location. Without this, the GPS reference initializes at the Gazebo world origin rather than the drone spawn point, causing NED (0, 0) to map to the wrong location.

**PX4 model and camera**

The drone is the custom `x500_depth_rgbd` model (`PX4_SYS_AUTOSTART=4002`, instance `x500_depth_0`), included directly in `tank_farm.sdf` rather than spawned dynamically — PX4 attaches to the pre-included model via `PX4_GZ_MODEL_NAME` so the camera sensors initialize correctly with the world renderer. The model's StereoOV7251 depth resolution is changed to 640x360 (16:9) to match the IMX214 RGB sensor's 1920x1080 aspect ratio, satisfying RTAB-Map's scale-factor assertion. `inspection_sim/models` is prepended to `GZ_SIM_RESOURCE_PATH` so Gazebo finds this model before PX4's stock `x500_depth`.

**Odometry and TF**

Ground-truth odometry from Gazebo (`/model/x500_depth_0/odometry`) is bridged to `/odom` and republished as an `odom → base_link` TF by `odom_to_tf`, rather than relying on RTAB-Map's ICP odometry — ICP drifts badly on the underconstrained flat ground plane. A static TF (`base_link → camera_link`) encodes the camera's mount offset and the optical-frame rotation (Z=forward, X=right, Y=down) needed for correct depth backprojection.

**Defect deduplication**

`defect_aggregator` maintains a registry keyed by 3D position; new detections within a configurable radius (default 0.5 m) of an existing entry are treated as the same defect rather than duplicated, regardless of whether they came from the visual or geometric detector.
