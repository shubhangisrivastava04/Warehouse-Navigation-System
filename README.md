# 🏭 Warehouse Navigation System — ROS2

**Course Project | Mobile & Autonomous Robotics (MAR)**

---

## 📐 System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                    Warehouse Navigation System                   │
├─────────────────────────────────────────────────────────────────┤
│                                                                   │
│  ┌──────────────────┐     /warehouse_layout    ┌──────────────┐ │
│  │ warehouse_map_   │ ──────────────────────→  │   task_      │ │
│  │    server        │                           │  manager     │ │
│  │                  │ ──── /map ──────────────→ │              │ │
│  │ • Builds grid    │                           │ • PICK tasks │ │
│  │ • Shelf markers  │                           │ • DROP tasks │ │
│  │ • Latched pub    │                           │ • PATROL     │ │
│  └──────────────────┘                           └──────┬───────┘ │
│           │                                           │          │
│           │ /map                              /warehouse_task    │
│           ↓                                           ↓          │
│  ┌──────────────────┐   /cmd_vel    ┌──────────────────────┐   │
│  │  robot_navigator │ ──────────→   │   simulated_robot    │   │
│  │                  │               │                       │   │
│  │ • A* planner     │ ←── /odom ─── │ • Kinematics update  │   │
│  │ • P controller   │               │ • TF broadcaster      │   │
│  │ • Path publisher │               │ • Odometry publisher  │   │
│  └──────────────────┘               └──────────────────────┘   │
│           │                                      │               │
│   /planned_path                           /robot_marker          │
│   /waypoint_markers                       /odom                  │
│           │                                      │               │
│           └──────────────────┬───────────────────┘               │
│                              ↓                                    │
│                         ┌─────────┐                              │
│                         │  RViz2  │                              │
│                         └─────────┘                              │
└─────────────────────────────────────────────────────────────────┘
```

## Run:

#### 1. Prerequisites

```bash
# ROS2 (any recent distro, tested on Humble)
# https://docs.ros.org/en/humble/Installation.html

sudo apt install python3-colcon-common-extensions python3-pip
pip3 install numpy
```

#### 2. Build

```bash
cd warehouse_nav_ws
source /opt/ros/humble/setup.bash      # change distro if needed
colcon build --packages-select warehouse_navigation
source install/setup.bash
```

#### 3. Launch

```bash
# Full system with RViz2
ros2 launch warehouse_navigation warehouse_navigation.launch.py
```

#### 4. Send a manual goal 

```bash
# Send a task
ros2 topic pub --once /warehouse_task std_msgs/String \
  'data: "{\"task\": \"PICK\", \"location\": \"B3\", \"x\": 9.4, \"y\": 6.3}"'
ros2 topic pub --once /warehouse_task std_msgs/String \
  'data: "{\"task\": \"DROP\", \"location\": \"DOCK\", \"x\": 1.0, \"y\": 1.0}"'
```

#### 5. Monitor status

```bash
ros2 topic echo /navigator_status
ros2 topic echo /warehouse_layout
ros2 topic list
```

---

## 🗺️ Warehouse Layout

```
Y ↑
  │  ┌──────────────────────────────────────────┐
  │  │  A1   A2   A3   A4   A5   A6             │
  │  │  ─    ─    ─    ─    ─    ─              │
  │  │                                           │
  │  │  B1   B2   B3   B4   B5   B6             │
  │  │  ─    ─    ─    ─    ─    ─              │
  │  │                                           │
  │  │  C1   C2   C3   C4   C5   C6             │
  │  │  ─    ─    ─    ─    ─    ─              │
  │  │                                           │
  │  │  [DOCK]                                   │
  │  └──────────────────────────────────────────┘
  └────────────────────────────────────────────→ X
```

- **20m × 15m** warehouse
- **18 shelf locations** across 3 aisles (A–C), 6 columns each
- **1 loading dock** at (1.0, 1.0)
- 0.1 m/cell occupancy grid resolution

---

## 🧠 Algorithm Details

### A\* Path Planning

- **Graph**: 8-connected occupancy grid (allows diagonal moves)
- **Heuristic**: Euclidean distance to goal
- **Obstacle inflation**: Cells with occupancy > 50 treated as blocked
- **Complexity**: O((W×H) log(W×H)) per query

### Robot Controller

- **Type**: Proportional (P) controller
- **Angular**: `ω = Kp_ang × (desired_yaw − current_yaw)`
- **Linear**: `v = Kp_lin × distance_to_waypoint` (scaled down when turning)
- **Waypoint switching**: tolerance 0.30 m

### Task Manager Workflow

```
IDLE → PICK@ShelfXY → DOCK → PICK@ShelfXY → DOCK → ... → PATROL → IDLE
```

---

## 📡 Topics Reference

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | Map Server → | Warehouse occupancy grid |
| `/odom` | `nav_msgs/Odometry` | Sim Robot → | Robot pose & velocity |
| `/cmd_vel` | `geometry_msgs/Twist` | Navigator → | Velocity commands |
| `/goal_pose` | `geometry_msgs/PoseStamped` | User/Manager → | Navigation goal |
| `/planned_path` | `nav_msgs/Path` | Navigator → | A* path for RViz |
| `/warehouse_task` | `std_msgs/String` (JSON) | Manager → | Task commands |
| `/navigator_status` | `std_msgs/String` | Navigator → | Status feedback |
| `/shelf_markers` | `visualization_msgs/MarkerArray` | Map Server → | 3D shelf visuals |
| `/waypoint_markers` | `visualization_msgs/MarkerArray` | Navigator → | Path waypoints |
| `/robot_marker` | `visualization_msgs/Marker` | Sim Robot → | Robot arrow marker |
| `/warehouse_layout` | `std_msgs/String` (JSON) | Map Server → | Shelf coordinates |

---

