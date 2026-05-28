# Project Reference

---

## Essential Commands

### Environment Setup (run in every new terminal)

```bash
source /opt/ros/jazzy/setup.bash
```
Loads the ROS2 Jazzy environment so all `ros2` CLI commands and ROS2 Python packages are available.

```bash
source ~/projects/robotics-one/install/setup.bash
```
Loads your workspace packages (inspection_sim, inspection_mission, etc.) on top of ROS2.

```bash
source ~/robotics-venv/bin/activate
```
Activates the Python virtual environment where PyTorch, SAM2, CLIP, and Open3D are installed. Required for any node that imports these libraries.

---

### Running the Simulation

```bash
ros2 launch inspection_sim sim.launch.py
```
Starts the full simulation stack: Gazebo Harmonic (tank farm world), PX4 SITL (spawns x500_depth drone), Micro XRCE-DDS bridge (PX4 ↔ ROS2), and the ros_gz sensor bridge. This is always your first launch.

```bash
MicroXRCEAgent udp4 -p 8888
```
Starts the Micro XRCE-DDS agent that bridges PX4 uORB messages to ROS2 topics. Run this separately if you're not using the full sim launch.

```bash
ros2 launch inspection_mission inspect.launch.py
```
Starts the mission executor node — the drone arms, takes off, and begins orbiting the target tank.

```bash
ros2 launch perception_3d perception.launch.py
```
Starts the perception pipeline: RTAB-Map 3D reconstruction + visual defect detector + geometric detector + aggregator.

```bash
ros2 launch inspection_viz viz.launch.py
```
Opens RViz2 with the pre-configured inspection display and starts the report writer node.

---

### Building Packages

```bash
colcon build --symlink-install
```
Builds all packages in the workspace. `--symlink-install` means Python file changes take effect immediately without rebuilding.

```bash
colcon build --packages-select <package_name> --symlink-install
```
Builds a single package — faster during development.

```bash
source install/setup.bash
```
Re-sources the workspace after a build to pick up newly built packages.

---

### Debugging & Inspection

```bash
ros2 topic list
```
Lists every active ROS2 topic. Use this to confirm sensors and nodes are publishing after launch.

```bash
ros2 topic hz /camera/image
```
Prints the publish rate of a topic. Use this to verify the camera bridge is working (~30 Hz expected).

```bash
ros2 topic echo /defects/all --once
```
Prints one message from the defects topic to inspect what the aggregator is publishing.

```bash
ros2 node list
```
Lists all running ROS2 nodes. Use this to confirm every node in your pipeline started successfully.

```bash
ros2 node info /visual_defect_detector
```
Shows a node's subscriptions, publications, and parameters — useful for tracing data flow.

```bash
gz topic -l
```
Lists all Gazebo internal topics. Use this when the ros_gz bridge isn't working to find the actual Gazebo topic name.

```bash
rqt_graph
```
Opens a graphical view of all nodes and topics — the fastest way to see if your pipeline is connected correctly.

```bash
colcon test --packages-select <package_name> && colcon test-result --verbose
```
Runs unit tests for a package and prints pass/fail results.

---

### PX4-Specific

```bash
cd ~/PX4-Autopilot && PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500_depth ./build/px4_sitl_default/bin/px4
```
Launches PX4 SITL manually (outside the sim launch file). Useful for debugging PX4 in isolation.

```bash
ros2 topic echo /fmu/out/vehicle_status --once
```
Prints current PX4 vehicle status — check `arming_state` and `nav_state` to confirm the drone has armed and entered offboard mode.

```bash
ros2 topic echo /fmu/out/vehicle_local_position --once
```
Prints the drone's current NED position estimate from PX4.

---

## Course Outline

If you were studying this project as a course, these are the units — in the order you should learn them.

---

### Unit 1 — ROS2 Jazzy Fundamentals

Everything you build uses ROS2. Understand the core communication model before writing any code.

- **Nodes, Topics, Publishers, Subscribers** — the basic execution and data-exchange units
- **Messages** — typed data structures (`sensor_msgs/Image`, `geometry_msgs/Pose`, etc.)
- **Launch files** — Python scripts that start multiple nodes with parameters
- **Parameters** — runtime-configurable values declared in nodes, loadable from YAML
- **colcon** — the ROS2 build system; how `package.xml`, `setup.py`, and `CMakeLists.txt` fit together
- **QoS (Quality of Service)** — reliability and durability settings for topics; matters when bridging sensor data
- **message_filters** — `ApproximateTimeSynchronizer` for aligning RGB and depth frames by timestamp
- **Key tools**: `ros2 topic`, `ros2 node`, `rqt_graph`, `rviz2`

---

### Unit 2 — Gazebo Harmonic Simulation

The simulation environment. You need to understand it well enough to create worlds and debug sensor output.

- **SDF (Simulation Description Format)** — XML format for defining worlds, models, joints, and sensors
- **Plugins** — Gazebo system plugins that enable physics, sensors, scene broadcasting; how to declare them in SDF
- **Sensor simulation** — how depth cameras, RGB cameras, and IMUs are simulated; sensor `<topic>` naming rules
- **ros_gz_bridge** — how to map Gazebo topics (`gz.msgs.Image`) to ROS2 topics (`sensor_msgs/msg/Image`); the YAML config format and `direction` field
- **gz CLI** — `gz sim`, `gz topic -l`, `gz service`; how to inspect a running world
- **Model composition** — how `<include>` and `<merge>` work; understanding the x500_depth = x500 base + OakD-Lite camera

---

### Unit 3 — PX4 & Offboard Flight Control

PX4 is an industry-standard flight controller. Understanding how it communicates with ROS2 is essential for the mission executor.

- **PX4 architecture** — flight modes, arming state machine, NED coordinate frame (x=North, y=East, z=Down)
- **SITL (Software In The Loop)** — how PX4 runs in simulation without hardware; the `make px4_sitl` target
- **uORB** — PX4's internal publish/subscribe bus; `px4_msgs` exposes these as ROS2 message types
- **Micro XRCE-DDS** — the bridge between PX4 uORB and ROS2 DDS; replaces MAVROS in PX4 v1.14+
- **Key px4_msgs types**: `OffboardControlMode`, `TrajectorySetpoint`, `VehicleCommand`, `VehicleLocalPosition`, `VehicleStatus`
- **Offboard mode sequence** — you must publish setpoints at >2 Hz *before* sending the arm/offboard commands; the 10-tick warmup pattern
- **NED ↔ ENU conversion** — ROS2 uses ENU (x=East, y=North, z=Up); PX4 uses NED — z must be negated for altitude setpoints

---

### Unit 4 — RGB-D Sensing & 3D Projection

The core of the perception pipeline. Understanding how a depth camera produces 3D data is the foundation for everything else.

- **Camera intrinsics** — focal length (fx, fy) and principal point (cx, cy); the `K` matrix in `sensor_msgs/CameraInfo`
- **Depth image formats** — `32FC1` (float meters); how to read depth at a pixel with `cv_bridge`
- **3D projection** — how to convert a 2D pixel (u, v) + depth d into a 3D point: `X = (u - cx) * d / fx`
- **Point cloud basics** — `sensor_msgs/PointCloud2`; how to read points with `sensor_msgs_py.point_cloud2`
- **cv_bridge** — converting between `sensor_msgs/Image` and `numpy`/`cv2` arrays
- **Coordinate frames** — camera frame vs. world frame; how `tf2` manages transforms between them
- **OakD-Lite specifics** — the actual sensor on the x500_depth drone; RGB at 1920×1080, depth at 640×480

---

### Unit 5 — 3D Mapping with RTAB-Map

RTAB-Map builds the 3D reconstruction of the tank as the drone orbits. You need to understand what it does and how to configure it.

- **SLAM (Simultaneous Localization and Mapping)** — the problem of building a map while tracking your position in it
- **RGB-D SLAM** — using a depth camera + color camera together for both geometry and appearance
- **Loop closure** — detecting when you've returned to a previously visited location; how RTAB-Map uses visual features for this
- **RTAB-Map ROS2 configuration** — key parameters: `frame_id`, `subscribe_depth`, `approx_sync`, `Grid/CellSize`, `RGBD/LinearUpdate`
- **Published topics** — `/rtabmap/cloud_map` (accumulated point cloud), `/rtabmap/grid_map` (2D occupancy), `/rtabmap/odom` (visual odometry)
- **Odometry source** — RTAB-Map needs odometry; you'll provide it from PX4's `vehicle_local_position`
- **Map export** — how to save the map as `.pcd` using Open3D

---

### Unit 6 — Foundation Models: SAM2 + CLIP

The visual defect detector. These are state-of-the-art zero-shot models — no training data required.

**SAM2 (Segment Anything Model 2)**
- **What it does** — produces pixel-level segmentation masks for every object in an image, zero-shot
- **Automatic mask generator** — `SAM2AutomaticMaskGenerator`; key parameters: `points_per_side`, `pred_iou_thresh`, `min_mask_region_area`
- **Output format** — list of dicts with `segmentation` (boolean mask), `bbox`, `predicted_iou`, `stability_score`
- **GPU inference** — loading the model with `device="cuda"`; the correct config path: `"configs/sam2.1/sam2.1_hiera_s.yaml"`
- **Checkpoint**: `~/.cache/sam2/sam2.1_hiera_small.pt`

**CLIP (Contrastive Language-Image Pretraining)**
- **What it does** — embeds both images and text into a shared vector space; enables zero-shot classification by comparing an image crop to text label embeddings
- **open_clip library** — `create_model_and_transforms`, `get_tokenizer`; using `ViT-B-32` pretrained on OpenAI's dataset
- **Zero-shot classification pipeline** — encode text labels once at startup → encode each image crop at inference → cosine similarity → argmax
- **Cosine similarity threshold** — why 0.6 is a reasonable cutoff; how to tune it by visualizing scores
- **Combining SAM2 + CLIP** — SAM2 finds *where* things are; CLIP decides *what* they are

---

### Unit 7 — 3D Geometric Analysis with Open3D

The geometric defect detector. Detects deformations (dents) that are invisible to cameras but visible in the point cloud geometry.

- **Open3D PointCloud object** — loading, downsampling (`voxel_down_sample`), and visualizing point clouds
- **Normal estimation** — `estimate_normals` with `KDTreeSearchParamHybrid`; what surface normals represent geometrically
- **KDTree search** — `search_radius_vector_3d`; finding neighboring points within a radius
- **Normal deviation as anomaly signal** — on a smooth cylinder, neighboring normals align; a dent causes normals to diverge; measuring mean angular deviation
- **DBSCAN clustering** — `cluster_dbscan`; grouping anomalous points into distinct defect regions; the `eps` and `min_points` parameters
- **Centroid computation** — finding the 3D center of a cluster as the reported defect location
- **Tuning thresholds** — how to set `DEVIATION_THRESHOLD` (degrees) and `MIN_CLUSTER_POINTS` based on your world geometry

---

### Unit 8 — ROS2 Node Design & Pipeline Integration

How to assemble everything into a working, well-structured ROS2 system.

- **Node lifecycle** — `__init__` setup, timer callbacks, subscription callbacks, `destroy_node` cleanup
- **Synchronized subscriptions** — `message_filters.ApproximateTimeSynchronizer` for matching RGB + depth frames; `slop` parameter
- **Marker publishing** — `visualization_msgs/MarkerArray` and `Marker`; types (SPHERE, CUBE), namespaces, IDs, colors, and lifetimes for RViz2 display
- **Defect deduplication** — spatial proximity check to avoid publishing the same defect multiple times as the drone orbits
- **Parameter-driven design** — using `declare_parameter` / `get_parameter` so thresholds are tunable from launch files without code changes
- **Shutdown hooks** — using `destroy_node` to trigger report writing when the system is stopped with Ctrl+C
- **Composing launch files** — `IncludeLaunchDescription` + `TimerAction` for ordered startup; why ordering matters (Gazebo before PX4, PX4 before XRCE-DDS)

---

### Unit 9 — Putting It All Together

The final unit is building and running the system end-to-end, debugging the full pipeline, and producing a clean demo.

- **RViz2 configuration** — creating a `.rviz` config file; adding PointCloud2, MarkerArray, and TF displays; setting the fixed frame to `map`
- **End-to-end data flow** — trace one defect detection from camera pixel → SAM2 mask → CLIP label → depth lookup → 3D marker → aggregator → report JSON
- **Debugging a silent pipeline** — using `ros2 topic hz` and `ros2 topic echo` to find where data stops flowing
- **Performance on RTX 3060** — SAM2 at ~3-5 FPS on 640×480; processing every Nth frame; keeping GPU memory under 12GB while running SAM2 + CLIP + RTAB-Map simultaneously
- **Demo recording** — capturing a RViz2 session with `ros2 bag record` for the resume portfolio; what to highlight (map building, marker appearance, final report)
- **What to explain in an interview** — the design decisions: why SAM2 over YOLO, why Open3D normals for geometric defects, why RTAB-Map over a simple point cloud accumulator
