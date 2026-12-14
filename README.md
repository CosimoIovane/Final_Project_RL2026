# Biology Lab Automated Sample Logistics: Collaborative Multi-Robot Sample Delivery

**Robotics Lab 2026 — Final Technical Project** (ROS 2 Humble + Ignition Gazebo Fortress)

A self-contained, modular ROS 2 collaborative multi-robot simulation using **Armando** (4-DoF manipulator) and **Fra2mo** (differential-drive mobile carrier). Armando selects a color-coded laboratory reagent vial (**red**, **yellow**, or **blue**), places it vertically onto Fra2mo's carrier tray, and Fra2mo transports the sample autonomously along a green floor lane—avoiding the corridor cart obstacle via 2D LiDAR—to the analysis bench, unloads it, and returns visually to the purple home wall ready for the next vial.

---

## System Overview & Key Technical Features

| Subsystem | Approach | Project Implementation |
| :--- | :--- | :--- |
| **Multi-Robot Coordination** | **Collaboration** | Parallel task execution + overhead-measured adaptive handover onto Fra2mo's tray, followed by coordinated wait-for-homing before departure. |
| **ROS 2 Communication** | **Actions & Services** | Custom `bio_lab_interfaces` package with 3 ROS 2 Actions (`SampleMission`, `MoveCartesian`, `VisualNavigate`), 1 Service (`SetGripper`), and 2 custom Messages (`DetectedObject`, `DetectedObjectArray`), including non-interruptible arm safety (`REJECT`) and Fra2mo cancel + automatic recovery. |
| **Simulation Environment** | **Custom Gazebo World** | Custom `bio_lab.sdf` laboratory environment: walls, corridor markings, loading bench, vial rack with 3 dynamic reagent vials (`vial_red`, `vial_yellow`, `vial_blue`), instrument cart obstacle, green floor lane + stop bar, purple home beacon, overhead camera, and analysis bench. |
| **Manipulator Control** | **Effort Control** | `ign_ros2_control` `effort` interface (`JointGroupEffortController`) driven at 200 Hz by a C++ KDL **Operational-Space Inverse Dynamics** controller (`M(q), C(q,dq), G(q)` + payload gravity feedforward + vertical wrist null-space `pitch_sum = pi`), plus `cartesian_impedance` mode. |
| **Manipulator Planning** | **Cartesian Trajectories** | `C²`-smooth quintic trajectories in 3D Cartesian space with automatic collision-free cylindrical arc around `+X` when crossing between `+Y` and `-Y`. |
| **Mobile Navigation** | **Vision-Based + LiDAR** | Markerless **IBVS** on cyan/purple beacons + **green floor lane following** (`fra2mo_vision_node.py`) fused with reactive 2D LiDAR obstacle avoidance and bench stop-bar docking. |
| **Perception** | **Markerless Vision** | OpenCV HSV segmentation + morphological filtering + circularity/centroid + exact pinhole 3D deprojection (`overhead_vision_node.py`, `fra2mo_vision_node.py`) with zero fiducial markers. |
| **Software Organization** | **Configurable Launch** | Master launch `lab_mission.launch.py` with CLI arguments (`vial_color`, `control_mode`, `auto_start`, `enable_fine_alignment`, `record_metrics`, `use_rviz`, `headless`), YAML parameter files, and incremental step launches (`world_only` -> `step4_navigation`). |

---

## System Architecture

```mermaid
flowchart LR
    GZ["Ignition Gazebo Fortress<br/>bio_lab.sdf + armando + fra2mo"] <--> BR["ros_gz_bridge<br/>(cameras, /lidar, /cmd_vel, odom, DetachableJoints)"]
    GZ <--> CM["ign_ros2_control<br/>effort_controller (500 Hz)"]

    BR --> OV["overhead_vision_node.py<br/>(Markerless Vials + Fra2mo Tray 3D)"]
    BR --> FV["fra2mo_vision_node.py<br/>(Markerless Cyan/Green/Purple Beacons & Lane)"]

    OV --> COORD["lab_coordinator.py<br/>Action: /lab/sample_mission"]
    OV --> NAV["visual_nav_server.py<br/>Action: /fra2mo/visual_navigate"]
    FV --> NAV
    BR --> NAV

    COORD <-->|"MoveCartesian Action"| ARM["armando_cartesian_effort (C++ KDL)<br/>Action: /armando/move_cartesian"]
    COORD <-->|"VisualNavigate Action"| NAV
    COORD <-->|"SetGripper Service"| GRIP["gripper_service_node.py<br/>Srv: /lab/set_gripper"]

    ARM -->|"/effort_controller/commands"| CM
    NAV -->|"/cmd_vel"| BR
    GRIP -->|"/armando|fra2mo/attach|detach_*"| BR
```

---

## Build Instructions (ROS 2 Humble + Ignition Fortress)

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select bio_lab_interfaces bio_lab_logistics
source install/setup.bash
```

---

## Running the Full Collaborative Mission

### 1. Spawn & Trigger Manually by Color (Multi-Vial Loop)
```bash
# Terminal 1: Launch world, robots, effort controller, vision, and navigation
ros2 launch bio_lab_logistics lab_mission.launch.py

# Terminal 2: Choose red, yellow, or blue vial (can be sent sequentially in the same session)
ros2 action send_goal /lab/sample_mission bio_lab_interfaces/action/SampleMission "{vial_color: 'red'}" --feedback
```

### 2. Action Cancellation & Recovery Demo
- **Armando** rejects cancel requests (`CancelResponse::REJECT`) so a grasped vial is never dropped mid-air.
- Canceling `/lab/sample_mission` stops **Fra2mo** safely; if canceled before handover, Armando finishes placing the vial on Fra2mo and returns `home`. Re-sending the same `vial_color` resumes delivery directly to the analysis bench:
```bash
ros2 service call /lab/sample_mission/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

### 3. Optional Auto-Start Mode
```bash
ros2 launch bio_lab_logistics lab_mission.launch.py auto_start:=true vial_color:=yellow control_mode:=cartesian_impedance
```

---

## Modular Step-by-Step Verification Launches

Each subsystem can be launched and tested independently:
1. **Step 0 — Custom World Only**: `ros2 launch bio_lab_logistics world_only.launch.py`
2. **Step 1 — World + Armando + Fra2mo**: `ros2 launch bio_lab_logistics step1_robots.launch.py`
3. **Step 2 — KDL Cartesian Effort Control**: `ros2 launch bio_lab_logistics step2_arm_control.launch.py`
4. **Step 3 — Markerless OpenCV Vision**: `ros2 launch bio_lab_logistics step3_vision.launch.py`
5. **Step 4 — Vision-Based Navigation + LiDAR**: `ros2 launch bio_lab_logistics step4_navigation.launch.py`
6. **Step 5 — Full Collaborative Mission**: `ros2 launch bio_lab_logistics lab_mission.launch.py`

---

## Quantitative KPIs & Plots

Each run records 10 Hz telemetry to `/tmp/lab_mission_metrics_<color>.csv`. Success thresholds:
- **Armando Cartesian Tracking RMSE**: `< 25 mm`
- **Collaborative Handover Alignment Error**: `< 30 mm`
- **Minimum 2D LiDAR Obstacle Clearance**: `> 0.15 m` (at least `4 cm` physical margin around the `0.11 m` Fra2mo chassis)
- **Total Mission Duration**: `< 120 s` (including unloading + autonomous return to purple home beacon)

Generate the 4-panel KPI plot for the README and presentation:

```bash
ros2 run bio_lab_logistics plot_metrics.py /tmp/lab_mission_metrics_red.csv --out-dir docs/figures
```

---

## Simulation Results

Verified end-to-end run (`vial_color:=red`, `operational_space_id` mode, full round-trip with return to purple home beacon):
- **Total Mission Duration**: `61.3 s` (threshold `< 120 s`)
- **Armando Cartesian Tracking RMSE**: `15.8 mm` active motion / `10.8 mm` full run (threshold `< 25 mm`)
- **Handover Alignment Error**: `1.9 mm` (threshold `< 30 mm`)
- **Minimum 2D LiDAR Obstacle Clearance**: `0.17 m` (threshold `> 0.15 m`, `~6 cm` physical margin around `0.11 m` chassis)

![Biology Lab Automated Sample Logistics KPIs](docs/figures/lab_mission_kpis.png)

- **Simulation Video**: [Watch Demo Video (Google Drive)](https://drive.google.com/file/d/1NJs_WloHtCxgqD6XTD-ZCf-MmrezcCE3/view?usp=sharing)
