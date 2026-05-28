# Autonomous UAV Inspection System with 3D Perception

**Date:** 2026-05-28  
**Status:** Approved  

---

## Goal

Build a simulation-based autonomous drone inspection system targeting industrial oil storage infrastructure. The primary showcase is a multi-modal 3D perception pipeline that detects and localizes both visual defects (corrosion, discoloration) and geometric defects (dents, deformations) in 3D space. Autonomy is functional but secondary to perception depth.

---

## Architecture

Five ROS2 packages communicate over standard ROS2 topics and services:

```
Gazebo Harmonic (simulation world + drone physics)
    └── PX4 v1.15 SITL (flight controller)
            └── Micro XRCE-DDS bridge
                    └── ROS2 Jazzy
                            ├── inspection_sim     (world + drone model)
                            ├── inspection_mission (waypoint gen + offboard control)
                            ├── perception_3d      (RTAB-Map + SAM2 + Open3D pipeline)
                            └── inspection_viz     (RViz2 config + report generator)
```

### Packages

| Package | Responsibility |
|---|---|
| `inspection_sim` | Gazebo world (tank farm), quadrotor URDF with RGB-D camera, defect textures |
| `inspection_mission` | Generates circular orbit waypoints around a target tank, executes via PX4 offboard mode |
| `perception_3d` | Runs the full 3D perception pipeline: reconstruction, visual defect detection, geometric analysis |
| `inspection_viz` | RViz2 display config, post-mission report writer (`.pcd` map + JSON defect log) |

---

## Tech Stack

| Layer | Tool | Version / Notes |
|---|---|---|
| OS | Ubuntu 24.04 LTS | WSL2 with RTX 3060 12GB GPU passthrough |
| ROS2 | Jazzy | Already installed |
| Simulator | Gazebo Harmonic | Paired with ROS2 Jazzy |
| Flight stack | PX4 v1.15 SITL | Offboard mode via Micro XRCE-DDS |
| ROS2↔PX4 bridge | Micro XRCE-DDS agent + `px4_msgs` | Replaces MAVROS for PX4 v1.15+ |
| 3D reconstruction | RTAB-Map | RGB-D SLAM → dense 3D map, ROS2 Jazzy package available |
| Visual segmentation | SAM2 (Meta) | GPU-accelerated, zero-shot — no labeled training data required |
| Defect classification | CLIP (OpenAI, via `open_clip`) | Zero-shot label assignment to SAM2 segments |
| Geometric analysis | Open3D | Surface normal deviation detection on accumulated point cloud |
| Visualization | RViz2 | 3D map, drone pose, defect markers |

---

## Simulation Environment

**World:** Oil tank farm with 2–3 large cylindrical storage tanks and a connecting pipeline section.

**Defects baked into the world:**
- Visual: rust/corrosion texture patches on tank walls (detectable by SAM2 + CLIP)
- Geometric: one slightly dented panel on a tank (detectable via surface normal deviation)

**Drone model:** PX4 `x500` quadrotor base with an Intel RealSense D435-equivalent sensor attached:
- RGB stream: 640×480 @ 30Hz
- Depth stream: 640×480 @ 30Hz, range 0.2–10m

No LiDAR. The RGB-D camera is sufficient for the perception pipeline and keeps the sensor suite realistic for commercial inspection drones.

---

## Perception Pipeline

The core of the project. Three concurrent processes feed a shared 3D scene:

### 1. 3D Reconstruction (RTAB-Map)
- Input: RGB-D stream from drone camera + drone odometry from PX4
- Output: Dense point cloud map of the inspected structure, updated in real-time
- Exported post-mission as a `.pcd` file

### 2. Visual Defect Detection (SAM2 + CLIP)
- Input: RGB frames
- SAM2 generates segmentation masks for anomalous regions (zero-shot)
- CLIP classifies each mask: `corrosion | crack | discoloration | clean`
- Detections below 0.6 CLIP cosine similarity are discarded
- Each detection is projected into 3D using the corresponding depth frame
- Output: 3D point (x, y, z) + label + confidence, published as a ROS2 marker

### 3. Geometric Defect Detection (Open3D)
- Input: Accumulated point cloud from RTAB-Map
- Computes surface normals across the tank surface
- Flags regions where normal deviation exceeds a configurable threshold (indicates denting/deformation)
- Output: 3D region + `geometric_deformation` label, published as a ROS2 marker

### Defect Aggregation
A lightweight aggregator node deduplicates overlapping detections (visual + geometric at same location) and maintains the defect registry used by the report generator.

---

## Mission Autonomy

**Waypoint generation:** Given a tank center position and radius from the world config, the mission planner computes 12 equally-spaced waypoints (30° apart) on a circular orbit at a fixed altitude (default: 5m above ground) and standoff distance (default: tank radius + 2m).

**Execution:** PX4 offboard mode. The drone visits each waypoint sequentially, hovering for a configurable dwell time (default: 3 seconds) to allow the perception pipeline to accumulate sufficient point cloud data before moving on.

**No replanning.** Sequential execution only. The perception pipeline is always running during flight — there is no separate "scan" mode.

---

## Deliverables

### Demo flow
1. `ros2 launch inspection_sim sim.launch.py` → Gazebo opens with tank farm, drone spawns
2. `ros2 launch inspection_mission inspect.launch.py tank:=tank_1` → drone takes off, begins orbit
3. RViz2 shows the 3D reconstruction growing in real-time; defect markers appear as the drone passes defect regions
4. Drone completes orbit and lands; post-mission report is written automatically

### Outputs
- **RViz2 live view:** 3D point cloud map + drone trajectory + color-coded defect markers (red = corrosion, yellow = geometric deformation)
- **`map.pcd`:** Full 3D reconstruction of the inspected tank
- **`report.json`:** List of detected defects with type, 3D position (x, y, z), confidence, and timestamp

---

## Out of Scope

- Obstacle avoidance / replanning
- Multi-tank sequential missions
- Real hardware deployment
- Training custom models (SAM2 and CLIP are used zero-shot)
