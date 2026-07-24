# AeroHalo360

> ROS 2-based omnidirectional obstacle avoidance and global path planning for ArduPilot drones.

Converts **Livox Mid-360** (and other 360° LiDAR) point clouds into **MAVLink OBSTACLE_DISTANCE** messages, enabling ArduPilot Proximity, BendyRuler local avoidance, and GUIDED-mode global path planning via A* on an accumulated occupancy grid map.

**v2 adds:** global path planner (grid map + A* + GUIDED execution), multi-sensor fusion architecture (LiDAR + mmWave + ultrasonic), and a full sensor degradation matrix.

---

## Features

- **7-stage perception pipeline** — confidence filtering, attitude compensation, spatial cropping, voxel downsampling, 72-sector binning, temporal filtering with spatial correlation, and angular inflation
- **MAVLink OBSTACLE_DISTANCE** — 72-sector output @ 10 Hz, directly consumed by ArduPilot BendyRuler
- **Global path planning** — accumulated Cartesian grid map (sliding window, Bresenham ray casting) + A* search with obstacle-distance cost penalty + Douglas-Peucker waypoint simplification
- **GUIDED mode execution** — waypoints sent one-by-one via `SET_POSITION_TARGET_GLOBAL_INT`, with in-flight replanning when new obstacles block the path
- **Zero MAVROS dependency** — pure pymavlink bridge, self-requests data streams from the flight controller
- **Watchdog with degradation** — per-flight-mode degraded behavior when sensors time out
- **Self-masking** — CropBox filters remove airframe points from the LiDAR view
- **Speed-adaptive range** — lookahead distance scales with groundspeed
- **Mid-360 tag filtering** — rain/fog/dust rejection using the built-in confidence tag

---

## Architecture

```
Mid-360 LiDAR (10 Hz)
    │
    ▼
ProcessorNode ──── 7-stage pipeline ────► /aerohalo/distances (72 floats)
    │                                               │
    │                                               ▼
    │                                        MavlinkNode
    │                                     ◄── OBSTACLE_DISTANCE ──► ArduPilot (BendyRuler)
    │                                     ◄── GUIDED targets ────► PlannerNode
    │                                               │
    ▼                                               ▼
WatchdogNode                                  PlannerNode
  (heartbeat monitor)                         ├── GridMap (accumulated occupancy)
                                              ├── AStarPlanner (global search)
                                              └── PathMonitor (execution + replan)
```

---

## Quick Start

### 1. Prerequisites

```bash
# Ubuntu 22.04 + ROS 2 Humble
sudo apt install ros-humble-ros-base python3-pip
pip install numpy pymavlink pyyaml scipy

# Livox SDK2 + ROS driver (follow official docs)
# https://github.com/Livox-SDK/Livox-SDK2
# https://github.com/Livox-SDK/livox_ros_driver2
```

### 2. Build

```bash
cd ~/ros2_ws/src
git clone https://github.com/cym560/pinecone360.git
cd ~/ros2_ws
colcon build --packages-select aerohalo360
source install/setup.bash
```

### 3. Calibrate Self-Masking

```bash
# Power on the aircraft (stationary), start the LiDAR driver, record a bag:
ros2 bag record -o self_mask_calib /livox/lidar/pointcloud

# Inspect in RViz, adjust self_masks in config/params.yaml
```

### 4. Configure ArduPilot

```
PRX1_TYPE = 2          # MAVLink distance sensor
AVOID_ENABLE = 7       # all modes
OA_TYPE = 1            # BendyRuler (set to 2 for Dijkstra on 4.5+)
SERIAL2_BAUD = 921     # TELEM2 baud rate
SERIAL2_PROTOCOL = 2   # MAVLink 2
```

### 5. Run

```bash
# All nodes
ros2 launch aerohalo360 aerohalo360.launch.py

# Send a global planning goal (lat, lon, alt_msl):
ros2 topic pub /aerohalo/goal std_msgs/msg/Float32MultiArray \
  "{data: [31.2304, 121.4737, 50.0]}"

# Monitor planner status:
ros2 topic echo /aerohalo/planner_status
```

### 6. Desktop test (no ROS, Windows OK)

```bash
python test/test_pipeline.py
```

---

## Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/livox/lidar/pointcloud` | PointCloud2 | in | Raw LiDAR input |
| `/aerohalo/distances` | Float32MultiArray[72] | out | Obstacle distances per 5° sector (m) |
| `/aerohalo/position` | Float32MultiArray[4] | out | [lat, lon, alt, heading] from MAVLink |
| `/aerohalo/goal` | Float32MultiArray[3] | in | Global planner goal [lat, lon, alt] |
| `/aerohalo/guided_target` | Float32MultiArray[4] | out | Next GUIDED waypoint |
| `/aerohalo/planner_status` | String | out | Planner state machine status |
| `/aerohalo/flight_mode` | String | out | Current ArduPilot flight mode |
| `/aerohalo/attitude` | Vector3 | out | [pitch, roll, yaw] in degrees |
| `/aerohalo/groundspeed` | Float32MultiArray | out | [groundspeed] in m/s |

---

## Parameters

All tunable parameters are in `config/params.yaml`. Key sections:

| Section | Controls |
|---------|----------|
| `range_filter` / `height_filter` | Spatial cropping |
| `self_masks` | Airframe point removal |
| `voxel_filter` / `radius_outlier` | Downsampling and denoising |
| `sector` | Sector binning resolution and percentile |
| `temporal_filter` | Temporal smoothing and spatial correlation |
| `inflation` | Angular inflation (vehicle radius + safety margin) |
| `attitude_compensation` | Pitch/roll correction threshold |
| `speed_adaptive` | Lookahead range vs. groundspeed |
| `tag_filter` | Rain/fog/dust confidence rejection |
| `watchdog` | Timeout thresholds and degraded behavior |

---

## License

Apache-2.0
