# Autonomous UAV Tank Inspection System

A simulation-based autonomous drone inspection system built on ROS 2 Jazzy, PX4 SITL, and Gazebo Harmonic. The drone performs a full orbital inspection of an oil storage tank — taking off, transiting at altitude, flying a 12-point camera orbit around the tank, then returning home and landing autonomously.

Planned perception stack: RTAB-Map for 3D reconstruction, SAM2 + CLIP for visual defect detection (rust, corrosion), and Open3D for geometric defect detection (dents, deformation).

---

## Stack

| Layer | Technology |
|---|---|
| OS | Ubuntu 24.04 (WSL2) |
| Middleware | ROS 2 Jazzy |
| Flight controller | PX4 v1.15 SITL |
| Simulator | Gazebo Harmonic 8.11 |
| PX4 ↔ ROS 2 bridge | Micro XRCE-DDS |
| GCS heartbeat | MAVProxy |
| GPU | NVIDIA GPU with CUDA (tested on RTX 3060 12 GB) |

---

## Repository Structure

```
src/
├── inspection_sim/        # Simulation environment
│   ├── launch/
│   │   └── sim.launch.py          # Launches Gazebo, PX4 SITL, XRCE-DDS, MAVProxy
│   ├── worlds/
│   │   └── tank_farm.sdf          # Two storage tanks, rust patch, dent, pipeline
│   └── config/
│       └── bridge_params.yaml     # ros_gz_bridge topic mappings
│
└── inspection_mission/    # Mission execution
    ├── launch/
    │   └── inspect.launch.py      # Launches the mission executor node
    └── inspection_mission/
        ├── mission_executor.py    # ROS 2 node: arms, flies waypoints, lands
        └── waypoint_generator.py  # Generates orbital waypoint ring around tank
```

---

## World Layout

The tank farm world is anchored to the PX4 default SITL GPS origin (Zurich, 47.397742°N 8.545594°E). All positions are in Gazebo ENU (x = east, y = north).

| Object | Position (ENU) | Notes |
|---|---|---|
| Drone home | (0, 0) | Spawn and landing point |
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
3. Descend        — drop into the orbit ring around Tank 2
4. Orbit          — 12-point circle, 9 m standoff from tank center, ~11 m altitude
                    drone yaws inward to keep camera on the tank wall throughout
5. Exit           — climb back to transit altitude above last orbit waypoint
6. Return         — fly to transit altitude above home
7. Land           — PX4 autonomous landing at home position
```

The orbit radius and altitude are runtime parameters — no rebuild needed.

---

## Prerequisites

- ROS 2 Jazzy
- PX4 v1.15 built at `~/PX4-Autopilot/`
- Gazebo Harmonic (`gz-sim8`)
- Micro XRCE-DDS Agent (`MicroXRCEAgent`)
- MAVProxy (`mavproxy.py`)
- `px4_msgs` cloned into `src/px4_msgs/`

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

**3. Launch the simulation**
```bash
ros2 launch inspection_sim sim.launch.py
```

Wait ~15 seconds for Gazebo, PX4, and the XRCE-DDS bridge to fully initialize.

**4. Run the mission**
```bash
ros2 launch inspection_mission inspect.launch.py
```

The drone will arm once the EKF has a valid GPS position fix, then execute the full mission profile automatically.

**Optional — override mission parameters at runtime**
```bash
ros2 launch inspection_mission inspect.launch.py \
  tank_center_x:=50.0 \
  tank_center_y:=0.0 \
  tank_radius:=5.0 \
  flight_altitude:=11.0 \
  dwell_time:=3.0
```

---

## Key Design Notes

**Coordinate systems**

- Gazebo world frame: ENU (x = east, y = north, z = up)
- PX4 local frame: NED (x = north, y = east, z = down, negative z = altitude)
- `waypoint_generator.py` computes in Gazebo ENU and returns `(NED_north, NED_east, -altitude)` tuples ready for `TrajectorySetpoint`

**GPS anchoring**

The world SDF sets `<spherical_coordinates>` to the PX4 default SITL location. Without this, the GPS reference initializes at the Gazebo world origin rather than the drone spawn point, causing NED (0, 0) to map to the wrong location.

**PX4 model**

`PX4_GZ_MODEL=x500` is used rather than a depth-camera variant. Gazebo Harmonic's `merge='true'` SDF directive with nested includes creates sensor topics under the innermost model's name, which breaks the model name PX4 subscribes to. The plain `x500` model spawns as a single entity with predictable topic paths.
