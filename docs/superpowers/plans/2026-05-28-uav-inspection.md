# Autonomous UAV Inspection System Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a simulation-based autonomous drone inspection system that detects and localizes visual defects (SAM2 + CLIP) and geometric deformations (Open3D) in 3D space, orbiting an oil storage tank in Gazebo Harmonic with PX4 SITL.

**Architecture:** Four ROS2 Jazzy packages — simulation world, mission executor, 3D perception pipeline, and visualization/reporting — connected by standard ROS2 topics. PX4 SITL handles flight control via Micro XRCE-DDS bridge. RTAB-Map builds the 3D reconstruction; SAM2+CLIP and Open3D run as separate detector nodes publishing MarkerArrays.

**Tech Stack:** Ubuntu 24.04, ROS2 Jazzy, PX4 v1.15 SITL, Gazebo Harmonic, ros_gz_bridge, RTAB-Map, SAM2, open_clip (ViT-B/32), Open3D, PCL, colcon

---

## Phase 1: Environment Setup

### Task 1: Initialize colcon workspace

**Files:**
- Create: `src/` (directory)

- [ ] **Step 1: Create workspace and verify ROS2**

```bash
cd ~/projects/robotics-one
mkdir -p src
source /opt/ros/jazzy/setup.bash
ros2 --help | head -5
```
Expected: ros2 help text prints without errors.

- [ ] **Step 2: Initialize empty workspace build**

```bash
cd ~/projects/robotics-one
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install 2>&1 | tail -5
```
Expected: `Summary: 0 packages finished` (no packages yet, no errors).

- [ ] **Step 3: Add workspace source to shell**

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/projects/robotics-one/install/setup.bash 2>/dev/null || true" >> ~/.bashrc
source ~/.bashrc
```

- [ ] **Step 4: Commit**

```bash
cd ~/projects/robotics-one
git init
echo "build/\ninstall/\nlog/\n.superpowers/\n__pycache__/\n*.pyc" > .gitignore
git add .gitignore docs/
git commit -m "chore: initialize workspace with spec and plan"
```

---

### Task 2: Install simulation dependencies

**Files:** None created — system packages.

- [ ] **Step 1: Install Gazebo Harmonic + ROS2 bridge**

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-image \
  gz-harmonic
```
Expected: All packages install without errors.

- [ ] **Step 2: Install ROS2 perception + RTAB-Map**

```bash
sudo apt install -y \
  ros-jazzy-rtabmap-ros \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-cv-bridge \
  ros-jazzy-image-transport \
  ros-jazzy-vision-opencv \
  ros-jazzy-message-filters
```

- [ ] **Step 3: Verify Gazebo opens**

```bash
gz sim --version
gz sim empty.sdf &
sleep 5 && pkill -f "gz sim"
```
Expected: Version string prints; Gazebo launches (may be slow first run) and closes cleanly.

---

### Task 3: Install PX4 SITL

**Files:** None in workspace — PX4 lives at `~/PX4-Autopilot/`.

- [ ] **Step 1: Clone PX4**

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
git checkout v1.15.4  # or latest v1.15.x tag; check: git tag | grep v1.15
```

- [ ] **Step 2: Run PX4 Ubuntu setup script**

```bash
cd ~/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh --no-nuttx
```
Expected: Installs build dependencies; ends with "All finished!" (may take 5-10 min).

- [ ] **Step 3: Build PX4 SITL for Gazebo Harmonic**

```bash
cd ~/PX4-Autopilot
make px4_sitl
```
Expected: Build completes. `build/px4_sitl_default/bin/px4` exists.

- [ ] **Step 4: Smoke-test SITL launch**

```bash
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500_depth ./build/px4_sitl_default/bin/px4 &
sleep 8 && pkill -f "px4" && echo "SITL OK"
```
Expected: PX4 starts, prints flight mode info, then exits cleanly on kill.

---

### Task 4: Install Micro XRCE-DDS agent and px4_msgs

**Files:**
- Create: `src/px4_msgs/` (cloned into workspace)

- [ ] **Step 1: Build Micro XRCE-DDS agent**

```bash
cd ~
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git --recursive
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake .. -DUXRCE_BUILD_TESTS=OFF
make -j$(nproc)
sudo make install
sudo ldconfig
```
Expected: `MicroXRCEAgent --help` prints usage.

- [ ] **Step 2: Clone px4_msgs into workspace**

```bash
cd ~/projects/robotics-one/src
git clone https://github.com/PX4/px4_msgs.git
# Verify it has a jazzy-compatible branch or use main
cd px4_msgs && git log --oneline -3
```

- [ ] **Step 3: Build px4_msgs**

```bash
cd ~/projects/robotics-one
source /opt/ros/jazzy/setup.bash
colcon build --packages-select px4_msgs --symlink-install
```
Expected: `1 package finished`.

- [ ] **Step 4: Commit**

```bash
cd ~/projects/robotics-one
git add src/px4_msgs
git commit -m "chore: add px4_msgs as workspace dependency"
```

---

### Task 5: Install Python ML stack

**Files:** None — pip packages.

- [ ] **Step 1: Install PyTorch with CUDA**

```bash
pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cu124
python3 -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```
Expected: `True NVIDIA GeForce RTX 3060`

- [ ] **Step 2: Install SAM2**

```bash
pip3 install git+https://github.com/facebookresearch/sam2.git
```

- [ ] **Step 3: Download SAM2 checkpoint**

```bash
mkdir -p ~/.cache/sam2
cd ~/.cache/sam2
# Check https://github.com/facebookresearch/sam2 for current checkpoint URLs
wget -q "https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_small.pt" -O ~/.cache/sam2/sam2.1_hiera_small.pt
ls -lh ~/.cache/sam2/
```
Expected: `sam2.1_hiera_small.pt` exists, ~180MB.

- [ ] **Step 4: Install CLIP and Open3D**

```bash
pip3 install open-clip-torch open3d
python3 -c "import open_clip; print('CLIP OK')"
python3 -c "import open3d; print('Open3D', open3d.__version__)"
```
Expected: Both print without errors.

- [ ] **Step 5: Verify SAM2 loads on GPU**

```bash
python3 - <<'EOF'
import torch
from sam2.build_sam import build_sam2
from sam2.automatic_mask_generator import SAM2AutomaticMaskGenerator
model = build_sam2("configs/sam2.1/sam2.1_hiera_s.yaml",
                   os.path.expanduser("~/.cache/sam2/sam2.1_hiera_small.pt"),
                   device="cuda")
print("SAM2 loaded on", next(model.parameters()).device)
EOF
```
Expected: `SAM2 loaded on cuda:0`

---

## Phase 2: Simulation Environment

### Task 6: Create inspection_sim package

**Files:**
- Create: `src/inspection_sim/package.xml`
- Create: `src/inspection_sim/setup.py`
- Create: `src/inspection_sim/setup.cfg`
- Create: `src/inspection_sim/worlds/tank_farm.sdf`
- Create: `src/inspection_sim/config/bridge_params.yaml`
- Create: `src/inspection_sim/launch/sim.launch.py`

- [ ] **Step 1: Scaffold package**

```bash
cd ~/projects/robotics-one/src
ros2 pkg create inspection_sim --build-type ament_python
mkdir -p inspection_sim/worlds inspection_sim/config inspection_sim/launch
```

- [ ] **Step 2: Write package.xml**

```xml
<!-- src/inspection_sim/package.xml -->
<?xml version="1.0"?>
<package format="3">
  <name>inspection_sim</name>
  <version>0.1.0</version>
  <description>Gazebo world and drone model for tank inspection</description>
  <maintainer email="user@example.com">user</maintainer>
  <license>Apache-2.0</license>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <exec_depend>ros2launch</exec_depend>
  <ament_python>
    <build_type>ament_python</build_type>
  </ament_python>
</package>
```

- [ ] **Step 3: Write setup.py**

```python
# src/inspection_sim/setup.py
from setuptools import setup
import os
from glob import glob

package_name = 'inspection_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': []},
)
```

Also create `src/inspection_sim/setup.cfg`:
```ini
[develop]
script_dir=$base/lib/inspection_sim
[install]
install_scripts=$base/lib/inspection_sim
```

And `src/inspection_sim/resource/inspection_sim` (empty file):
```bash
touch src/inspection_sim/resource/inspection_sim
mkdir -p src/inspection_sim/inspection_sim
touch src/inspection_sim/inspection_sim/__init__.py
```

- [ ] **Step 4: Write tank_farm.sdf**

```xml
<!-- src/inspection_sim/worlds/tank_farm.sdf -->
<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="tank_farm">
    <physics name="default" type="dart">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system"
            name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.3 0.3 0.3 1</ambient></material>
        </visual>
      </link>
    </model>

    <!-- Tank 1: clean reference tank, center at (0, 0) -->
    <model name="storage_tank_1">
      <static>true</static>
      <pose>0 0 4 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>5.0</radius><length>8.0</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>5.0</radius><length>8.0</length></cylinder></geometry>
          <material>
            <ambient>0.72 0.72 0.76 1</ambient>
            <diffuse>0.72 0.72 0.76 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Tank 2: visual defects (rust-colored patch) + geometric dent, center at (18, 0) -->
    <model name="storage_tank_2">
      <static>true</static>
      <pose>18 0 4 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>5.0</radius><length>8.0</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>5.0</radius><length>8.0</length></cylinder></geometry>
          <material>
            <ambient>0.72 0.72 0.76 1</ambient>
            <diffuse>0.72 0.72 0.76 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Rust patch on tank 2 (orange-brown box flush against surface) -->
    <model name="rust_patch">
      <static>true</static>
      <pose>23 0 5 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>0.05 1.5 1.2</size></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.05 1.5 1.2</size></geometry></visual>
          <material>
            <ambient>0.72 0.35 0.1 1</ambient>
            <diffuse>0.72 0.35 0.1 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Dent proxy on tank 2 (recessed box — geometry anomaly for Open3D) -->
    <model name="dent_proxy">
      <static>true</static>
      <pose>18 -5 4.5 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>0.3 0.3 1.5</size></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.3 0.3 1.5</size></geometry></visual>
          <material><ambient>0.5 0.5 0.55 1</ambient></material>
        </visual>
      </link>
    </model>

    <!-- Pipeline connecting tanks -->
    <model name="pipeline">
      <static>true</static>
      <pose>9 -3 1.5 0 1.5707963 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>0.3</radius><length>18.0</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>0.3</radius><length>18.0</length></cylinder></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient></material>
        </visual>
      </link>
    </model>

  </world>
</sdf>
```

- [ ] **Step 5: Write bridge_params.yaml**

These map Gazebo camera topics to ROS2 topics. Topic names depend on the PX4 x500_depth model's sensor names — verify with `gz topic -l` after launching SITL, and adjust if different.

```yaml
# src/inspection_sim/config/bridge_params.yaml
- ros_topic_name: /camera/image
  gz_topic_name: /camera
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS

- ros_topic_name: /camera/depth_image
  gz_topic_name: /depth_camera
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS

- ros_topic_name: /camera/camera_info
  gz_topic_name: /camera_info
  ros_type_name: sensor_msgs/msg/CameraInfo
  gz_type_name: gz.msgs.CameraInfo
  direction: GZ_TO_ROS

- ros_topic_name: /camera/points
  gz_topic_name: /rgbd_camera/points
  ros_type_name: sensor_msgs/msg/PointCloud2
  gz_type_name: gz.msgs.PointCloudPacked
  direction: GZ_TO_ROS
```

- [ ] **Step 6: Write sim.launch.py**

```python
# src/inspection_sim/launch/sim.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('inspection_sim')
    world_file = os.path.join(pkg_dir, 'worlds', 'tank_farm.sdf')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge_params.yaml')

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
        output='screen'
    )

    return LaunchDescription([gz_sim, ros_gz_bridge])
```

- [ ] **Step 7: Build and verify world loads**

```bash
cd ~/projects/robotics-one
source /opt/ros/jazzy/setup.bash
colcon build --packages-select inspection_sim --symlink-install
source install/setup.bash
ros2 launch inspection_sim sim.launch.py
```
Expected: Gazebo opens with ground plane, two cylinders, a pipeline, and color patches visible. Ctrl+C to stop.

- [ ] **Step 8: Commit**

```bash
cd ~/projects/robotics-one
git add src/inspection_sim/
git commit -m "feat: add tank farm simulation world"
```

---

### Task 7: Configure PX4 drone in simulation world

**Files:**
- Modify: `src/inspection_sim/launch/sim.launch.py`
- Create: `src/inspection_sim/config/px4_params.yaml`

- [ ] **Step 1: Verify x500_depth model exists in PX4**

```bash
ls ~/PX4-Autopilot/Tools/simulation/gz/models/ | grep x500
```
Expected: See `x500`, `x500_depth` (or similar). If `x500_depth` is absent, use `x500_mono_cam` and note the depth topic name will differ.

- [ ] **Step 2: Launch PX4 SITL targeting the tank_farm world**

Open a new terminal:
```bash
cd ~/PX4-Autopilot
export PX4_SYS_AUTOSTART=4001
export PX4_GZ_MODEL=x500_depth
export PX4_GZ_WORLD=empty  # PX4 launches its own gz; we'll spawn into our world next
./build/px4_sitl_default/bin/px4
```

In another terminal, spawn the drone into the already-running gz world:
```bash
# Use gz service to spawn the model
gz service -s /world/tank_farm/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean \
  --timeout 5000 \
  --req 'sdf_filename: "/home/mercwrite/PX4-Autopilot/Tools/simulation/gz/models/x500_depth/model.sdf" pose: {position: {x: 0, y: -10, z: 0.3}}'
```

- [ ] **Step 3: Find actual camera topic names**

```bash
gz topic -l | grep -E "camera|depth|image"
```
Note the exact topic names and update `bridge_params.yaml` if they differ from what was written in Task 6, Step 5.

- [ ] **Step 4: Verify camera topics bridge to ROS2**

With Gazebo + bridge running:
```bash
source ~/projects/robotics-one/install/setup.bash
ros2 topic list | grep camera
ros2 topic hz /camera/image
```
Expected: `/camera/image` publishes at ~30Hz.

- [ ] **Step 5: Update sim.launch.py to spawn drone automatically**

```python
# src/inspection_sim/launch/sim.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('inspection_sim')
    world_file = os.path.join(pkg_dir, 'worlds', 'tank_farm.sdf')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge_params.yaml')
    px4_dir = os.path.expanduser('~/PX4-Autopilot')

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    # PX4 SITL connects to the already-running gz instance
    px4_sitl = TimerAction(
        period=3.0,
        actions=[ExecuteProcess(
            cmd=[
                f'{px4_dir}/build/px4_sitl_default/bin/px4',
                f'{px4_dir}/build/px4_sitl_default/etc',
                '-s', 'etc/init.d-posix/rcS',
            ],
            additional_env={
                'PX4_SYS_AUTOSTART': '4001',
                'PX4_GZ_MODEL': 'x500_depth',
                'PX4_GZ_MODEL_POSE': '0,-10,0.3,0,0,0',
                'PX4_GZ_WORLD': 'tank_farm',
            },
            cwd=px4_dir,
            output='screen'
        )]
    )

    uxrce_agent = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='screen'
        )]
    )

    ros_gz_bridge = TimerAction(
        period=4.0,
        actions=[Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
            output='screen'
        )]
    )

    return LaunchDescription([gz_sim, px4_sitl, uxrce_agent, ros_gz_bridge])
```

- [ ] **Step 6: Rebuild and verify full launch**

```bash
cd ~/projects/robotics-one
colcon build --packages-select inspection_sim --symlink-install
source install/setup.bash
ros2 launch inspection_sim sim.launch.py
```
Expected: Gazebo opens with tank farm; drone spawns and sits on ground; PX4 boots; px4_msgs flow on ROS2 (`ros2 topic list | grep fmu`).

- [ ] **Step 7: Commit**

```bash
git add src/inspection_sim/
git commit -m "feat: integrate PX4 SITL drone spawn into simulation launch"
```

---

## Phase 3: Mission Planner

### Task 8: Waypoint generator (TDD)

**Files:**
- Create: `src/inspection_mission/inspection_mission/waypoint_generator.py`
- Create: `src/inspection_mission/test/test_waypoint_generator.py`
- Create: `src/inspection_mission/package.xml`
- Create: `src/inspection_mission/setup.py`
- Create: `src/inspection_mission/setup.cfg`

- [ ] **Step 1: Scaffold package**

```bash
cd ~/projects/robotics-one/src
ros2 pkg create inspection_mission --build-type ament_python \
  --dependencies rclpy px4_msgs geometry_msgs std_msgs
mkdir -p inspection_mission/test inspection_mission/config inspection_mission/launch
```

- [ ] **Step 2: Write failing tests**

```python
# src/inspection_mission/test/test_waypoint_generator.py
import math
import pytest
from inspection_mission.waypoint_generator import generate_orbit_waypoints


def test_generates_12_waypoints():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0)
    assert len(wps) == 12


def test_waypoints_at_correct_orbital_radius():
    center_x, center_y, tank_radius = 10.0, 5.0, 3.0
    wps = generate_orbit_waypoints(center_x, center_y, tank_radius)
    expected_radius = tank_radius + 2.0
    for x, y, _ in wps:
        dist = math.sqrt((x - center_x) ** 2 + (y - center_y) ** 2)
        assert abs(dist - expected_radius) < 1e-6


def test_waypoints_at_specified_altitude():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0, altitude=7.0)
    assert all(z == 7.0 for _, _, z in wps)


def test_default_altitude_is_5m():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0)
    assert all(z == 5.0 for _, _, z in wps)


def test_waypoints_evenly_spaced():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0)
    radius = 7.0  # 5 + 2 standoff
    expected_chord = 2 * radius * math.sin(math.pi / 12)
    for i in range(len(wps)):
        x1, y1, _ = wps[i]
        x2, y2, _ = wps[(i + 1) % len(wps)]
        chord = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
        assert abs(chord - expected_chord) < 1e-5


def test_custom_n_waypoints():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0, n_waypoints=8)
    assert len(wps) == 8
```

- [ ] **Step 3: Run tests — verify they fail**

```bash
cd ~/projects/robotics-one
source install/setup.bash
python3 -m pytest src/inspection_mission/test/test_waypoint_generator.py -v 2>&1 | tail -10
```
Expected: All 6 tests FAIL with `ModuleNotFoundError` or `ImportError`.

- [ ] **Step 4: Implement waypoint_generator.py**

```python
# src/inspection_mission/inspection_mission/waypoint_generator.py
import math
from typing import List, Tuple


def generate_orbit_waypoints(
    center_x: float,
    center_y: float,
    tank_radius: float,
    altitude: float = 5.0,
    n_waypoints: int = 12,
    standoff: float = 2.0,
) -> List[Tuple[float, float, float]]:
    orbit_radius = tank_radius + standoff
    waypoints = []
    for i in range(n_waypoints):
        angle = 2 * math.pi * i / n_waypoints
        x = center_x + orbit_radius * math.cos(angle)
        y = center_y + orbit_radius * math.sin(angle)
        waypoints.append((x, y, altitude))
    return waypoints
```

- [ ] **Step 5: Run tests — verify they pass**

```bash
cd ~/projects/robotics-one
colcon build --packages-select inspection_mission --symlink-install
source install/setup.bash
python3 -m pytest src/inspection_mission/test/test_waypoint_generator.py -v
```
Expected: All 6 tests PASS.

- [ ] **Step 6: Commit**

```bash
git add src/inspection_mission/
git commit -m "feat: add waypoint generator with orbital path computation"
```

---

### Task 9: Mission executor node

**Files:**
- Create: `src/inspection_mission/inspection_mission/mission_executor.py`
- Create: `src/inspection_mission/config/mission_params.yaml`
- Create: `src/inspection_mission/launch/inspect.launch.py`

- [ ] **Step 1: Write mission_params.yaml**

```yaml
# src/inspection_mission/config/mission_params.yaml
mission_executor:
  ros__parameters:
    tank_center_x: 18.0    # matches storage_tank_2 in tank_farm.sdf
    tank_center_y: 0.0
    tank_radius: 5.0
    flight_altitude: 5.0
    dwell_time: 3.0
    waypoint_threshold: 0.5
```

- [ ] **Step 2: Implement mission_executor.py**

```python
# src/inspection_mission/inspection_mission/mission_executor.py
import rclpy
from rclpy.node import Node
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from inspection_mission.waypoint_generator import generate_orbit_waypoints
import math


class MissionExecutor(Node):
    def __init__(self):
        super().__init__('mission_executor')

        self.declare_parameter('tank_center_x', 0.0)
        self.declare_parameter('tank_center_y', 0.0)
        self.declare_parameter('tank_radius', 5.0)
        self.declare_parameter('flight_altitude', 5.0)
        self.declare_parameter('dwell_time', 3.0)
        self.declare_parameter('waypoint_threshold', 0.5)

        self._offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self._trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self._vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status',
                                 self._on_status, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position',
                                 self._on_position, 10)

        self._status = VehicleStatus()
        self._position = VehicleLocalPosition()
        self._waypoints = []
        self._wp_idx = 0
        self._wp_arrival_time = None
        self._counter = 0

        self._build_mission()
        self.create_timer(0.1, self._tick)

    def _build_mission(self):
        self._waypoints = generate_orbit_waypoints(
            self.get_parameter('tank_center_x').value,
            self.get_parameter('tank_center_y').value,
            self.get_parameter('tank_radius').value,
            self.get_parameter('flight_altitude').value,
        )
        self.get_logger().info(f'Mission: {len(self._waypoints)} waypoints')

    def _on_status(self, msg):
        self._status = msg

    def _on_position(self, msg):
        self._position = msg

    def _tick(self):
        self._publish_offboard_mode()

        if self._counter < 10:
            if self._waypoints:
                self._publish_setpoint(*self._waypoints[0])
            self._counter += 1
            return

        if self._counter == 10:
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                                       param1=1.0, param2=6.0)
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                       param1=1.0)
            self._counter += 1
            return

        if not self._waypoints or self._wp_idx >= len(self._waypoints):
            return

        wp = self._waypoints[self._wp_idx]
        self._publish_setpoint(*wp)

        if self._at_waypoint(*wp):
            if self._wp_arrival_time is None:
                self._wp_arrival_time = self.get_clock().now()
            elapsed = (self.get_clock().now() - self._wp_arrival_time).nanoseconds / 1e9
            if elapsed >= self.get_parameter('dwell_time').value:
                self._wp_idx += 1
                self._wp_arrival_time = None
                self.get_logger().info(f'Waypoint {self._wp_idx}/{len(self._waypoints)}')

    def _at_waypoint(self, x, y, z):
        threshold = self.get_parameter('waypoint_threshold').value
        dx = self._position.x - x
        dy = self._position.y - y
        dz = self._position.z - (-z)  # PX4 NED: positive down
        return math.sqrt(dx**2 + dy**2 + dz**2) < threshold

    def _publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = self._ts()
        self._offboard_mode_pub.publish(msg)

    def _publish_setpoint(self, x, y, z, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.position = [x, y, -z]  # NED: negate z
        msg.yaw = yaw
        msg.timestamp = self._ts()
        self._trajectory_pub.publish(msg)

    def _send_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._ts()
        self._vehicle_command_pub.publish(msg)

    def _ts(self):
        return int(self.get_clock().now().nanoseconds / 1000)


def main(args=None):
    rclpy.init(args=args)
    node = MissionExecutor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

- [ ] **Step 3: Write inspect.launch.py**

```python
# src/inspection_mission/launch/inspect.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('inspection_mission'),
        'config', 'mission_params.yaml'
    )
    # tank argument selects which tank config to use (reserved for future multi-tank support;
    # currently only tank_2 params are defined in mission_params.yaml)
    tank_arg = DeclareLaunchArgument('tank', default_value='tank_2',
                                     description='Target tank name')
    return LaunchDescription([
        tank_arg,
        Node(
            package='inspection_mission',
            executable='mission_executor',
            name='mission_executor',
            parameters=[config],
            output='screen',
        )
    ])
```

- [ ] **Step 4: Update setup.py to include config/launch and register entry point**

```python
# src/inspection_mission/setup.py
from setuptools import setup
import os
from glob import glob

package_name = 'inspection_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'mission_executor = inspection_mission.mission_executor:main',
        ],
    },
)
```

Create `src/inspection_mission/setup.cfg`:
```ini
[develop]
script_dir=$base/lib/inspection_mission
[install]
install_scripts=$base/lib/inspection_mission
```

And `src/inspection_mission/resource/inspection_mission` (empty file):
```bash
mkdir -p src/inspection_mission/resource
touch src/inspection_mission/resource/inspection_mission
```

- [ ] **Step 5: Build and test flight**

Terminal 1 — start simulation:
```bash
ros2 launch inspection_sim sim.launch.py
```

Terminal 2 — after PX4 is running, start mission:
```bash
source ~/projects/robotics-one/install/setup.bash
colcon build --packages-select inspection_mission --symlink-install
source install/setup.bash
ros2 launch inspection_mission inspect.launch.py
```
Expected: Drone arms, takes off, begins orbiting the tank. Log prints `Waypoint N/12` each time a waypoint is reached.

- [ ] **Step 6: Commit**

```bash
git add src/inspection_mission/
git commit -m "feat: add PX4 offboard mission executor for orbital inspection"
```

---

## Phase 4: 3D Perception Pipeline

### Task 10: Create perception_3d package + RTAB-Map integration

**Files:**
- Create: `src/perception_3d/` (full package)
- Create: `src/perception_3d/launch/perception.launch.py`
- Create: `src/perception_3d/config/rtabmap_params.yaml`

- [ ] **Step 1: Scaffold package**

```bash
cd ~/projects/robotics-one/src
ros2 pkg create perception_3d --build-type ament_python \
  --dependencies rclpy sensor_msgs visualization_msgs geometry_msgs std_msgs cv_bridge
mkdir -p perception_3d/test perception_3d/config perception_3d/launch
mkdir -p perception_3d/perception_3d
touch perception_3d/perception_3d/__init__.py
mkdir -p perception_3d/resource
touch perception_3d/resource/perception_3d
```

- [ ] **Step 2: Write rtabmap_params.yaml**

```yaml
# src/perception_3d/config/rtabmap_params.yaml
rtabmap:
  ros__parameters:
    frame_id: base_link
    odom_frame_id: odom
    subscribe_depth: true
    subscribe_rgb: true
    subscribe_odom_info: false
    approx_sync: true
    Rtabmap/DetectionRate: "1.0"
    Reg/Strategy: "1"
    Grid/CellSize: "0.05"
    Grid/RangeMax: "10.0"
    RGBD/LinearUpdate: "0.1"
    RGBD/AngularUpdate: "0.05"
```

- [ ] **Step 3: Write perception.launch.py**

```python
# src/perception_3d/launch/perception.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('perception_3d'),
        'config', 'rtabmap_params.yaml'
    )
    return LaunchDescription([
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[config],
            remappings=[
                ('rgb/image', '/camera/image'),
                ('rgb/camera_info', '/camera/camera_info'),
                ('depth/image', '/camera/depth_image'),
            ],
        ),
        Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            remappings=[
                ('rgb/image', '/camera/image'),
                ('rgb/camera_info', '/camera/camera_info'),
                ('depth/image', '/camera/depth_image'),
            ],
        ),
    ])
```

- [ ] **Step 4: Add setup.py for perception_3d**

```python
# src/perception_3d/setup.py
from setuptools import setup
import os
from glob import glob

package_name = 'perception_3d'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': []},
)
```

```ini
# src/perception_3d/setup.cfg
[develop]
script_dir=$base/lib/perception_3d
[install]
install_scripts=$base/lib/perception_3d
```

- [ ] **Step 5: Build and verify RTAB-Map reconstructs**

With sim running and drone orbiting:
```bash
colcon build --packages-select perception_3d --symlink-install
source install/setup.bash
ros2 launch perception_3d perception.launch.py
```
Then check:
```bash
ros2 topic hz /rtabmap/cloud_map
```
Expected: `/rtabmap/cloud_map` publishes point cloud updates as drone moves.

- [ ] **Step 6: Commit**

```bash
git add src/perception_3d/
git commit -m "feat: add RTAB-Map RGB-D 3D reconstruction"
```

---

### Task 11: Visual defect detector — SAM2 + CLIP (TDD)

**Files:**
- Create: `src/perception_3d/perception_3d/visual_detector.py`
- Create: `src/perception_3d/test/test_visual_detector.py`

- [ ] **Step 1: Write failing tests**

```python
# src/perception_3d/test/test_visual_detector.py
import numpy as np
import pytest
from perception_3d.visual_detector import (
    mask_to_3d_point,
    build_camera_matrix,
)


def test_mask_to_3d_projects_center_pixel():
    # Camera intrinsics: fx=fy=500, cx=320, cy=240
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    # Mask: single pixel at image center (row=240, col=320), depth=2.0m
    mask = np.zeros((480, 640), dtype=bool)
    mask[240, 320] = True
    depth = np.full((480, 640), 2.0, dtype=np.float32)

    point = mask_to_3d_point(mask, depth, K)

    # At image center, X and Y should be ~0, Z should be depth
    assert point is not None
    assert abs(point[0]) < 1e-6  # X ≈ 0
    assert abs(point[1]) < 1e-6  # Y ≈ 0
    assert abs(point[2] - 2.0) < 1e-6  # Z = depth


def test_mask_to_3d_projects_off_center_pixel():
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    mask = np.zeros((480, 640), dtype=bool)
    mask[240, 420] = True  # 100px right of center
    depth = np.full((480, 640), 1.0, dtype=np.float32)

    point = mask_to_3d_point(mask, depth, K)

    # X = (col - cx) * Z / fx = (420 - 320) * 1.0 / 500 = 0.2
    assert point is not None
    assert abs(point[0] - 0.2) < 1e-5
    assert abs(point[2] - 1.0) < 1e-5


def test_mask_to_3d_returns_none_for_invalid_depth():
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    mask = np.zeros((480, 640), dtype=bool)
    mask[240, 320] = True
    depth = np.zeros((480, 640), dtype=np.float32)  # zero depth = invalid

    point = mask_to_3d_point(mask, depth, K)
    assert point is None


def test_mask_to_3d_returns_none_for_empty_mask():
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    mask = np.zeros((480, 640), dtype=bool)
    depth = np.full((480, 640), 2.0, dtype=np.float32)

    point = mask_to_3d_point(mask, depth, K)
    assert point is None


def test_build_camera_matrix_shape():
    K = build_camera_matrix(fx=600.0, fy=600.0, cx=320.0, cy=240.0)
    assert K.shape == (3, 3)
    assert K[0, 0] == 600.0
    assert K[1, 1] == 600.0
    assert K[0, 2] == 320.0
    assert K[1, 2] == 240.0
```

- [ ] **Step 2: Run tests — verify they fail**

```bash
python3 -m pytest src/perception_3d/test/test_visual_detector.py -v 2>&1 | tail -6
```
Expected: All 5 FAIL with ImportError.

- [ ] **Step 3: Implement testable functions in visual_detector.py**

```python
# src/perception_3d/perception_3d/visual_detector.py
import numpy as np
import torch
import cv2
from typing import Optional, Tuple
import open_clip
from cv_bridge import CvBridge
import message_filters
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import MarkerArray, Marker
import rclpy
from rclpy.node import Node


def build_camera_matrix(fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    return np.array([
        [fx,  0, cx],
        [ 0, fy, cy],
        [ 0,  0,  1],
    ], dtype=np.float64)


def mask_to_3d_point(
    mask: np.ndarray,
    depth: np.ndarray,
    K: np.ndarray,
) -> Optional[Tuple[float, float, float]]:
    rows, cols = np.where(mask)
    if len(rows) == 0:
        return None

    center_row = int(np.mean(rows))
    center_col = int(np.mean(cols))

    z = float(depth[center_row, center_col])
    if z <= 0 or not np.isfinite(z):
        return None

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    x = (center_col - cx) * z / fx
    y = (center_row - cy) * z / fy
    return (x, y, z)


class VisualDefectDetector(Node):
    DEFECT_LABELS = ["corrosion", "rust", "crack", "discoloration", "clean surface"]
    CLEAN_LABEL = "clean surface"
    CLIP_THRESHOLD = 0.6
    PROCESS_EVERY_N_FRAMES = 10

    def __init__(self):
        super().__init__('visual_defect_detector')

        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.get_logger().info(f'Visual detector using: {device}')

        from sam2.build_sam import build_sam2
        from sam2.automatic_mask_generator import SAM2AutomaticMaskGenerator
        sam2_model = build_sam2('configs/sam2.1/sam2.1_hiera_s.yaml',
                        os.path.expanduser('~/.cache/sam2/sam2.1_hiera_small.pt'),
                        device=device)
        self._mask_generator = SAM2AutomaticMaskGenerator(
            model=sam2_model,
            points_per_side=16,
            pred_iou_thresh=0.86,
            stability_score_thresh=0.92,
            min_mask_region_area=500,
        )

        self._clip_model, _, self._clip_preprocess = open_clip.create_model_and_transforms(
            'ViT-B-32', pretrained='openai', device=device
        )
        self._clip_tokenizer = open_clip.get_tokenizer('ViT-B-32')
        self._device = device

        tokens = self._clip_tokenizer(self.DEFECT_LABELS).to(device)
        with torch.no_grad():
            self._text_features = self._clip_model.encode_text(tokens)
            self._text_features /= self._text_features.norm(dim=-1, keepdim=True)

        self._bridge = CvBridge()
        self._K: Optional[np.ndarray] = None
        self._frame_count = 0
        self._marker_id = 0

        rgb_sub = message_filters.Subscriber(self, Image, '/camera/image')
        depth_sub = message_filters.Subscriber(self, Image, '/camera/depth_image')
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=0.1
        )
        self._sync.registerCallback(self._on_images)

        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 self._on_camera_info, 10)
        self._marker_pub = self.create_publisher(MarkerArray, '/defects/visual', 10)

    def _on_camera_info(self, msg: CameraInfo):
        if self._K is None:
            k = msg.k
            self._K = build_camera_matrix(k[0], k[4], k[2], k[5])

    def _on_images(self, rgb_msg: Image, depth_msg: Image):
        self._frame_count += 1
        if self._frame_count % self.PROCESS_EVERY_N_FRAMES != 0:
            return
        if self._K is None:
            return

        rgb = self._bridge.imgmsg_to_cv2(rgb_msg, 'rgb8')
        depth = self._bridge.imgmsg_to_cv2(depth_msg, '32FC1')

        masks = self._mask_generator.generate(rgb)
        marker_array = MarkerArray()

        for mask_data in masks:
            mask = mask_data['segmentation']
            label, similarity = self._classify_mask(rgb, mask)

            if label == self.CLEAN_LABEL or similarity < self.CLIP_THRESHOLD:
                continue

            point = mask_to_3d_point(mask, depth, self._K)
            if point is None:
                continue

            marker_array.markers.append(
                self._make_marker(point, label, rgb_msg.header)
            )

        if marker_array.markers:
            self._marker_pub.publish(marker_array)

    def _classify_mask(self, rgb: np.ndarray, mask: np.ndarray) -> Tuple[str, float]:
        rows, cols = np.where(mask)
        if len(rows) == 0:
            return self.CLEAN_LABEL, 0.0

        cropped = rgb[rows.min():rows.max() + 1, cols.min():cols.max() + 1]
        import PIL.Image
        pil_img = self._clip_preprocess(
            PIL.Image.fromarray(cropped)
        ).unsqueeze(0).to(self._device)

        with torch.no_grad():
            img_feat = self._clip_model.encode_image(pil_img)
            img_feat /= img_feat.norm(dim=-1, keepdim=True)
            sims = (img_feat @ self._text_features.T).squeeze(0)

        best = sims.argmax().item()
        return self.DEFECT_LABELS[best], float(sims[best])

    def _make_marker(self, point, label, header) -> Marker:
        m = Marker()
        m.header = header
        m.ns = 'visual_defects'
        m.id = self._marker_id
        self._marker_id += 1
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = point
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.25
        m.color.a = 1.0
        m.color.r = 1.0
        m.text = label
        return m


def main(args=None):
    rclpy.init(args=args)
    node = VisualDefectDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

- [ ] **Step 4: Run tests — verify they pass**

```bash
colcon build --packages-select perception_3d --symlink-install
source install/setup.bash
python3 -m pytest src/perception_3d/test/test_visual_detector.py -v
```
Expected: All 5 PASS.

- [ ] **Step 5: Register entry point in setup.py**

Add to `entry_points['console_scripts']` in `src/perception_3d/setup.py`:
```python
'visual_defect_detector = perception_3d.visual_detector:main',
```

- [ ] **Step 6: Commit**

```bash
git add src/perception_3d/
git commit -m "feat: add SAM2+CLIP visual defect detector with 3D projection"
```

---

### Task 12: Geometric defect detector — Open3D (TDD)

**Files:**
- Create: `src/perception_3d/perception_3d/geometric_detector.py`
- Create: `src/perception_3d/test/test_geometric_detector.py`

- [ ] **Step 1: Write failing tests**

```python
# src/perception_3d/test/test_geometric_detector.py
import numpy as np
import pytest
from perception_3d.geometric_detector import (
    compute_normal_deviations,
    cluster_anomaly_points,
)


def _flat_plane(n=200):
    """200 points on a flat Z=0 plane — no deformation."""
    xs = np.random.uniform(-1, 1, n)
    ys = np.random.uniform(-1, 1, n)
    zs = np.zeros(n)
    return np.column_stack([xs, ys, zs])


def _plane_with_bump(n=200, bump_height=0.5):
    """Flat plane with a small spherical bump — deformation present."""
    points = _flat_plane(n)
    bump_center = np.array([0.0, 0.0])
    bump_radius = 0.2
    dists = np.linalg.norm(points[:, :2] - bump_center, axis=1)
    bump_mask = dists < bump_radius
    points[bump_mask, 2] += bump_height * (1 - dists[bump_mask] / bump_radius)
    return points


def test_flat_plane_has_low_normal_deviation():
    points = _flat_plane(300)
    deviations = compute_normal_deviations(points, search_radius=0.3)
    # Flat plane: almost all normal deviations should be < 10 degrees
    assert np.percentile(deviations, 95) < 10.0


def test_bumped_plane_has_high_deviation_at_bump():
    points = _plane_with_bump(400)
    deviations = compute_normal_deviations(points, search_radius=0.3)
    # At least some points should have high deviation (the bump region)
    assert np.max(deviations) > 20.0


def test_cluster_anomaly_points_finds_bump_centroid():
    points = _plane_with_bump(500)
    deviations = compute_normal_deviations(points, search_radius=0.3)
    anomaly_mask = deviations > 20.0
    centroids = cluster_anomaly_points(points[anomaly_mask], eps=0.15, min_points=5)
    # Should find at least one cluster near (0, 0)
    assert len(centroids) >= 1
    nearest = min(centroids, key=lambda c: np.linalg.norm(c[:2]))
    assert np.linalg.norm(nearest[:2]) < 0.3


def test_cluster_returns_empty_for_sparse_anomalies():
    # Only 3 anomaly points — below min_points, should form no cluster
    points = np.random.rand(3, 3)
    centroids = cluster_anomaly_points(points, eps=0.15, min_points=5)
    assert len(centroids) == 0
```

- [ ] **Step 2: Run tests — verify they fail**

```bash
python3 -m pytest src/perception_3d/test/test_geometric_detector.py -v 2>&1 | tail -6
```
Expected: All 4 FAIL with ImportError.

- [ ] **Step 3: Implement geometric_detector.py**

```python
# src/perception_3d/perception_3d/geometric_detector.py
import numpy as np
import open3d as o3d
from typing import List
import sensor_msgs_py.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray, Marker
import rclpy
from rclpy.node import Node


def compute_normal_deviations(
    points: np.ndarray,
    search_radius: float = 0.15,
    max_nn: int = 30,
) -> np.ndarray:
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(
            radius=search_radius, max_nn=max_nn
        )
    )
    normals = np.asarray(pcd.normals)
    if len(normals) == 0:
        return np.zeros(len(points))

    kdtree = o3d.geometry.KDTreeFlann(pcd)
    deviations = np.zeros(len(points))

    for i in range(len(points)):
        _, idx, _ = kdtree.search_radius_vector_3d(pcd.points[i], search_radius)
        if len(idx) < 3:
            continue
        neighbor_normals = normals[np.array(idx)]
        mean_normal = neighbor_normals.mean(axis=0)
        norm = np.linalg.norm(mean_normal)
        if norm < 1e-8:
            continue
        mean_normal /= norm
        dots = np.clip(neighbor_normals @ mean_normal, -1.0, 1.0)
        deviations[i] = float(np.degrees(np.arccos(np.abs(dots)).mean()))

    return deviations


def cluster_anomaly_points(
    points: np.ndarray,
    eps: float = 0.2,
    min_points: int = 10,
) -> List[np.ndarray]:
    if len(points) < min_points:
        return []

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    labels = np.array(pcd.cluster_dbscan(eps=eps, min_points=min_points))

    centroids = []
    for label in set(labels):
        if label < 0:
            continue
        cluster = points[labels == label]
        centroids.append(cluster.mean(axis=0))
    return centroids


class GeometricDefectDetector(Node):
    DEVIATION_THRESHOLD = 25.0  # degrees
    MIN_CLUSTER_POINTS = 20

    def __init__(self):
        super().__init__('geometric_defect_detector')
        self._marker_id = 0

        self.create_subscription(PointCloud2, '/rtabmap/cloud_map',
                                 self._on_cloud, 1)
        self._marker_pub = self.create_publisher(MarkerArray, '/defects/geometric', 10)

    def _on_cloud(self, msg: PointCloud2):
        pts = np.array([
            [p[0], p[1], p[2]]
            for p in pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        ])
        if len(pts) < 50:
            return

        deviations = compute_normal_deviations(pts)
        anomaly_pts = pts[deviations > self.DEVIATION_THRESHOLD]
        centroids = cluster_anomaly_points(anomaly_pts, min_points=self.MIN_CLUSTER_POINTS)

        if not centroids:
            return

        marker_array = MarkerArray()
        for centroid in centroids:
            marker_array.markers.append(self._make_marker(centroid, msg.header))
        self._marker_pub.publish(marker_array)

    def _make_marker(self, centroid: np.ndarray, header) -> Marker:
        m = Marker()
        m.header = header
        m.ns = 'geometric_defects'
        m.id = self._marker_id
        self._marker_id += 1
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(centroid[0])
        m.pose.position.y = float(centroid[1])
        m.pose.position.z = float(centroid[2])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.35
        m.color.a = 1.0
        m.color.r = 1.0
        m.color.g = 1.0  # yellow
        return m


def main(args=None):
    rclpy.init(args=args)
    node = GeometricDefectDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

- [ ] **Step 4: Run tests — verify they pass**

```bash
colcon build --packages-select perception_3d --symlink-install
source install/setup.bash
python3 -m pytest src/perception_3d/test/test_geometric_detector.py -v
```
Expected: All 4 PASS.

- [ ] **Step 5: Register entry point**

Add to `entry_points['console_scripts']` in `src/perception_3d/setup.py`:
```python
'geometric_defect_detector = perception_3d.geometric_detector:main',
```

- [ ] **Step 6: Commit**

```bash
git add src/perception_3d/
git commit -m "feat: add Open3D geometric deformation detector"
```

---

### Task 13: Defect aggregator (TDD)

**Files:**
- Create: `src/perception_3d/perception_3d/defect_aggregator.py`
- Create: `src/perception_3d/test/test_defect_aggregator.py`

- [ ] **Step 1: Write failing tests**

```python
# src/perception_3d/test/test_defect_aggregator.py
import pytest
from perception_3d.defect_aggregator import DefectRegistry, DefectRecord


def test_adds_first_detection():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    assert len(registry) == 1


def test_deduplicates_nearby_detection():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    registry.add('rust', (1.1, 2.0, 3.0), 'visual')  # 0.1m away — duplicate
    assert len(registry) == 1


def test_keeps_distant_detection():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    registry.add('rust', (5.0, 2.0, 3.0), 'visual')  # 4m away — new defect
    assert len(registry) == 2


def test_mixed_sources_deduplicated():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    registry.add('geometric_deformation', (1.0, 2.0, 3.0), 'geometric')
    assert len(registry) == 1  # same location = deduplicated


def test_to_dict_list_contains_correct_fields():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    records = registry.to_dict_list()
    assert len(records) == 1
    assert records[0]['defect_type'] == 'corrosion'
    assert records[0]['source'] == 'visual'
    assert abs(records[0]['x'] - 1.0) < 1e-6
```

- [ ] **Step 2: Run tests — verify they fail**

```bash
python3 -m pytest src/perception_3d/test/test_defect_aggregator.py -v 2>&1 | tail -6
```
Expected: All 5 FAIL with ImportError.

- [ ] **Step 3: Implement defect_aggregator.py**

```python
# src/perception_3d/perception_3d/defect_aggregator.py
import json
import math
from dataclasses import dataclass, asdict
from typing import List, Tuple
from visualization_msgs.msg import MarkerArray, Marker
from std_msgs.msg import String
import rclpy
from rclpy.node import Node


@dataclass
class DefectRecord:
    defect_type: str
    x: float
    y: float
    z: float
    source: str


class DefectRegistry:
    def __init__(self, dedup_radius: float = 0.5):
        self._records: List[DefectRecord] = []
        self._dedup_radius = dedup_radius

    def add(self, defect_type: str, position: Tuple[float, float, float], source: str):
        x, y, z = position
        for existing in self._records:
            dist = math.sqrt(
                (existing.x - x) ** 2 +
                (existing.y - y) ** 2 +
                (existing.z - z) ** 2
            )
            if dist < self._dedup_radius:
                return
        self._records.append(DefectRecord(defect_type=defect_type, x=x, y=y, z=z, source=source))

    def __len__(self):
        return len(self._records)

    def to_dict_list(self) -> List[dict]:
        return [asdict(r) for r in self._records]


class DefectAggregator(Node):
    def __init__(self):
        super().__init__('defect_aggregator')
        self._registry = DefectRegistry(dedup_radius=0.5)
        self._marker_id = 0

        self.create_subscription(MarkerArray, '/defects/visual', self._on_visual, 10)
        self.create_subscription(MarkerArray, '/defects/geometric', self._on_geometric, 10)

        self._all_pub = self.create_publisher(MarkerArray, '/defects/all', 10)
        self._registry_pub = self.create_publisher(String, '/defects/registry', 10)

    def _on_visual(self, msg: MarkerArray):
        for marker in msg.markers:
            p = marker.pose.position
            self._registry.add(marker.text or 'unknown', (p.x, p.y, p.z), 'visual')
            self.get_logger().info(f'Visual defect: {marker.text} ({len(self._registry)} total)')
        self._publish()

    def _on_geometric(self, msg: MarkerArray):
        for marker in msg.markers:
            p = marker.pose.position
            self._registry.add('geometric_deformation', (p.x, p.y, p.z), 'geometric')
            self.get_logger().info(f'Geometric defect at ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')
        self._publish()

    def _publish(self):
        registry_msg = String()
        registry_msg.data = json.dumps(self._registry.to_dict_list())
        self._registry_pub.publish(registry_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DefectAggregator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

- [ ] **Step 4: Run tests — verify they pass**

```bash
colcon build --packages-select perception_3d --symlink-install
source install/setup.bash
python3 -m pytest src/perception_3d/test/test_defect_aggregator.py -v
```
Expected: All 5 PASS.

- [ ] **Step 5: Register entry point and update perception.launch.py**

Add to `entry_points['console_scripts']` in `src/perception_3d/setup.py`:
```python
'defect_aggregator = perception_3d.defect_aggregator:main',
'visual_defect_detector = perception_3d.visual_detector:main',
'geometric_defect_detector = perception_3d.geometric_detector:main',
```

Update `src/perception_3d/launch/perception.launch.py` to add all three nodes:
```python
# src/perception_3d/launch/perception.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('perception_3d'),
        'config', 'rtabmap_params.yaml'
    )
    return LaunchDescription([
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[config],
            remappings=[
                ('rgb/image', '/camera/image'),
                ('rgb/camera_info', '/camera/camera_info'),
                ('depth/image', '/camera/depth_image'),
            ],
        ),
        Node(
            package='perception_3d',
            executable='visual_defect_detector',
            name='visual_defect_detector',
            output='screen',
        ),
        Node(
            package='perception_3d',
            executable='geometric_defect_detector',
            name='geometric_defect_detector',
            output='screen',
        ),
        Node(
            package='perception_3d',
            executable='defect_aggregator',
            name='defect_aggregator',
            output='screen',
        ),
    ])
```

- [ ] **Step 6: Commit**

```bash
git add src/perception_3d/
git commit -m "feat: add defect aggregator with spatial deduplication"
```

---

## Phase 5: Visualization and Reporting

### Task 14: inspection_viz package — report writer + RViz2 (TDD)

**Files:**
- Create: `src/inspection_viz/inspection_viz/report_writer.py`
- Create: `src/inspection_viz/test/test_report_writer.py`
- Create: `src/inspection_viz/rviz/inspection.rviz`
- Create: `src/inspection_viz/launch/viz.launch.py`

- [ ] **Step 1: Scaffold package**

```bash
cd ~/projects/robotics-one/src
ros2 pkg create inspection_viz --build-type ament_python \
  --dependencies rclpy std_msgs visualization_msgs
mkdir -p inspection_viz/test inspection_viz/rviz inspection_viz/launch inspection_viz/resource
touch inspection_viz/resource/inspection_viz
mkdir -p inspection_viz/inspection_viz
touch inspection_viz/inspection_viz/__init__.py
```

- [ ] **Step 2: Write failing tests**

```python
# src/inspection_viz/test/test_report_writer.py
import json
import os
import tempfile
import pytest
from inspection_viz.report_writer import write_report


def test_writes_json_file():
    defects = [
        {'defect_type': 'corrosion', 'x': 1.0, 'y': 2.0, 'z': 3.0, 'source': 'visual'},
    ]
    with tempfile.TemporaryDirectory() as tmpdir:
        path = write_report(defects, output_dir=tmpdir)
        assert os.path.exists(path)
        assert path.endswith('.json')


def test_report_contains_defect_list():
    defects = [
        {'defect_type': 'rust', 'x': 0.5, 'y': 1.5, 'z': 4.0, 'source': 'visual'},
        {'defect_type': 'geometric_deformation', 'x': 2.0, 'y': 0.0, 'z': 3.5, 'source': 'geometric'},
    ]
    with tempfile.TemporaryDirectory() as tmpdir:
        path = write_report(defects, output_dir=tmpdir)
        with open(path) as f:
            report = json.load(f)
        assert report['total_defects'] == 2
        assert len(report['defects']) == 2
        assert report['defects'][0]['defect_type'] == 'rust'


def test_report_has_timestamp():
    with tempfile.TemporaryDirectory() as tmpdir:
        path = write_report([], output_dir=tmpdir)
        with open(path) as f:
            report = json.load(f)
        assert 'timestamp' in report


def test_creates_output_dir_if_missing():
    with tempfile.TemporaryDirectory() as tmpdir:
        nested = os.path.join(tmpdir, 'a', 'b', 'c')
        path = write_report([], output_dir=nested)
        assert os.path.exists(path)


def test_save_pcd_writes_file():
    import numpy as np
    from inspection_viz.report_writer import save_pcd
    points = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    with tempfile.TemporaryDirectory() as tmpdir:
        path = save_pcd(points, output_dir=tmpdir)
        assert os.path.exists(path)
        assert path.endswith('.pcd')
```

- [ ] **Step 3: Run tests — verify they fail**

```bash
python3 -m pytest src/inspection_viz/test/test_report_writer.py -v 2>&1 | tail -8
```
Expected: All 5 FAIL with ImportError.

- [ ] **Step 4: Implement report_writer.py**

```python
# src/inspection_viz/inspection_viz/report_writer.py
import json
import os
from datetime import datetime
from typing import List
from std_msgs.msg import String
import rclpy
from rclpy.node import Node


def write_report(defects: List[dict], output_dir: str = '/tmp/inspection_reports') -> str:
    os.makedirs(output_dir, exist_ok=True)
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(output_dir, f'report_{timestamp}.json')
    report = {
        'timestamp': timestamp,
        'total_defects': len(defects),
        'defects': defects,
    }
    with open(path, 'w') as f:
        json.dump(report, f, indent=2)
    return path


def save_pcd(points: 'np.ndarray', output_dir: str = '/tmp/inspection_reports') -> str:
    import numpy as np
    import open3d as o3d
    os.makedirs(output_dir, exist_ok=True)
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(output_dir, f'map_{timestamp}.pcd')
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
    o3d.io.write_point_cloud(path, pcd)
    return path


class ReportWriter(Node):
    def __init__(self):
        super().__init__('report_writer')
        self.declare_parameter('output_dir', '/tmp/inspection_reports')
        self._defects: List[dict] = []
        self._cloud_points = None

        self.create_subscription(String, '/defects/registry', self._on_registry, 10)
        # Subscribe to the final map cloud for .pcd export
        from sensor_msgs.msg import PointCloud2
        import sensor_msgs_py.point_cloud2 as pc2
        self._pc2 = pc2
        self.create_subscription(PointCloud2, '/rtabmap/cloud_map',
                                 self._on_cloud, 1)

    def _on_registry(self, msg: String):
        self._defects = json.loads(msg.data)

    def _on_cloud(self, msg):
        import numpy as np
        pts = list(self._pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True))
        if pts:
            self._cloud_points = np.array([[p[0], p[1], p[2]] for p in pts], dtype=np.float32)

    def destroy_node(self):
        import numpy as np
        output_dir = self.get_parameter('output_dir').value
        path = write_report(self._defects, output_dir)
        self.get_logger().info(f'Report saved: {path} ({len(self._defects)} defects)')
        if self._cloud_points is not None:
            pcd_path = save_pcd(self._cloud_points, output_dir)
            self.get_logger().info(f'Map saved: {pcd_path}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ReportWriter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

- [ ] **Step 5: Run tests — verify they pass**

```bash
colcon build --packages-select inspection_viz --symlink-install
source install/setup.bash
python3 -m pytest src/inspection_viz/test/test_report_writer.py -v
```
Expected: All 5 PASS.

- [ ] **Step 6: Write setup.py and viz.launch.py**

```python
# src/inspection_viz/setup.py
from setuptools import setup
import os
from glob import glob

package_name = 'inspection_viz'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'report_writer = inspection_viz.report_writer:main',
        ],
    },
)
```

```ini
# src/inspection_viz/setup.cfg
[develop]
script_dir=$base/lib/inspection_viz
[install]
install_scripts=$base/lib/inspection_viz
```

```python
# src/inspection_viz/launch/viz.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('inspection_viz'),
        'rviz', 'inspection.rviz'
    )
    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
        Node(
            package='inspection_viz',
            executable='report_writer',
            name='report_writer',
            output='screen',
        ),
    ])
```

- [ ] **Step 7: Create minimal inspection.rviz**

```yaml
# src/inspection_viz/rviz/inspection.rviz
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Displays:
    - Class: rviz_default_plugins/PointCloud2
      Name: 3D Map
      Topic:
        Value: /rtabmap/cloud_map
      Color Transformer: RGB8
    - Class: rviz_default_plugins/MarkerArray
      Name: Visual Defects
      Topic:
        Value: /defects/visual
    - Class: rviz_default_plugins/MarkerArray
      Name: Geometric Defects
      Topic:
        Value: /defects/geometric
    - Class: rviz_default_plugins/MarkerArray
      Name: All Defects
      Topic:
        Value: /defects/all
    - Class: rviz_default_plugins/TF
      Name: TF
  Global Options:
    Fixed Frame: map
  Value: true
```

- [ ] **Step 8: Commit**

```bash
git add src/inspection_viz/
git commit -m "feat: add report writer and RViz2 visualization config"
```

---

## Phase 6: Full System Integration

### Task 15: Full system launch

**Files:**
- Create: `launch/full_system.launch.py`

- [ ] **Step 1: Write full_system.launch.py**

```python
# launch/full_system.launch.py
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('inspection_sim'),
                         'launch', 'sim.launch.py')
        )
    )
    # Wait for sim + PX4 to boot before starting mission and perception
    mission = TimerAction(
        period=10.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('inspection_mission'),
                             'launch', 'inspect.launch.py')
            )
        )]
    )
    perception = TimerAction(
        period=10.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('perception_3d'),
                             'launch', 'perception.launch.py')
            )
        )]
    )
    viz = TimerAction(
        period=12.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('inspection_viz'),
                             'launch', 'viz.launch.py')
            )
        )]
    )
    return LaunchDescription([sim, mission, perception, viz])
```

- [ ] **Step 2: Add launch to root package**

Create `launch/__init__.py` is not needed; add the `launch/` dir to `install/` via a top-level `setup.py` if desired, or run from source:

```bash
cd ~/projects/robotics-one
colcon build --symlink-install
source install/setup.bash
```

- [ ] **Step 3: Run full system end-to-end**

```bash
cd ~/projects/robotics-one
source install/setup.bash
ros2 launch launch/full_system.launch.py
```

Expected sequence over ~2 minutes:
1. Gazebo opens with tank farm
2. Drone spawns, PX4 boots
3. Drone arms, takes off, begins orbit of tank 2
4. RViz2 opens; 3D point cloud map grows in real-time
5. Red sphere markers appear near rust patch location
6. Yellow cube markers appear near dent location
7. Terminal logs: `Waypoint N/12`, `Visual defect: corrosion`, `Geometric defect at (...)`

- [ ] **Step 4: Verify report output on Ctrl+C**

After stopping the system with Ctrl+C:
```bash
ls /tmp/inspection_reports/
cat /tmp/inspection_reports/report_*.json
```
Expected: JSON file exists with `total_defects > 0` and defect records with 3D positions.

- [ ] **Step 5: Run all unit tests**

```bash
cd ~/projects/robotics-one
source install/setup.bash
colcon test --packages-select inspection_mission perception_3d inspection_viz
colcon test-result --verbose
```
Expected: All tests pass.

- [ ] **Step 6: Final commit**

```bash
git add launch/ src/
git commit -m "feat: add full system launch and integration"
```

---

## Troubleshooting Notes

**PX4 SITL fails to connect to Gazebo:**
- Ensure Gazebo is fully started before PX4 by increasing the `TimerAction` delay.
- Check `echo $GZ_IP` — may need `export GZ_IP=127.0.0.1`.

**Camera topics not bridging:**
- Run `gz topic -l | grep camera` while Gazebo is running to find the exact topic names.
- Update `bridge_params.yaml` to match. The x500_depth model's exact topic path may differ by PX4 version.

**SAM2 checkpoint not found:**
- Check `~/.cache/sam2/`. The model config file (`sam2_hiera_s.yaml`) is in the sam2 Python package — pass it explicitly: `build_sam2("sam2_hiera_small.pt", config_file="sam2_hiera_s.yaml", device=device)`.

**RTAB-Map not building map:**
- Verify `/camera/image`, `/camera/camera_info`, and `/camera/depth_image` are all publishing with `ros2 topic hz`.
- RTAB-Map needs odometry; if drone odometry isn't available, set `subscribe_odom: false` and let RTAB-Map use visual odometry only.

**WSL2 display issues with Gazebo:**
- Ensure WSLg is active: `echo $DISPLAY` should print `:0` or similar.
- If blank window: `export LIBGL_ALWAYS_SOFTWARE=0` and verify NVIDIA drivers are loaded.
