# CALANDIS 6-DOF Robotic Arm — Color Sorting System (ROS 2 Jazzy)

An automated color-sorting pick-and-place system built with the **6-DOF CALANDIS robotic arm**, developed using a simulation-first workflow in **ROS 2 Jazzy**, **MoveIt 2**, and **RViz** on Ubuntu 24.04.

This repository documents the project stage by stage—validating kinematics, trajectories, and object handling in simulation before deploying to physical hardware (Logitech Brio 100 camera, YOLO perception, and ESP32/PCA9685 servo controller).

---

## Project Roadmap

- [x] **Phase 1 — Stage 1 (Simulation Pick-and-Place):** Automated 8-waypoint pick-and-place for Red, Green, and Yellow cubes into three color-matched containers (`BOX 1`–`BOX 3`) with kinematic attach/detach in RViz.
- [ ] **Phase 1 — Stage 2 (Dynamic Simulation):** Transition from hardcoded YAML waypoints to dynamic MoveIt 2 Inverse Kinematics (`/compute_ik`) for arbitrary tabletop coordinates.
- [ ] **Phase 2 (Physical Hardware & Perception):** Camera intrinsic calibration, tabletop homography mapping, vision-guided detection, and real-world deployment.

---

## Tech Stack

* **OS:** Ubuntu 24.04 LTS
* **Middleware:** ROS 2 Jazzy
* **Motion Planning & Visualization:** MoveIt 2, RViz2, `tf2_ros`
* **Languages & Config:** Python 3, CMake (`ament_cmake`), YAML, URDF/Xacro

---

## Repository Structure

```text
master_ros2_ws/
├── .gitignore
├── README.md
└── src/
    ├── calandis_description/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/
    │   │   └── pick_place_poses.yaml   # 8-step waypoints for Red, Green, Yellow cubes
    │   ├── launch/
    │   ├── rviz/
    │   ├── urdf/
    │   └── scripts/
    │       ├── workstation_scene.py    # Publishes tabletop, boxes, and static scene
    │       ├── record_poses.py         # Captures TF2 transforms + /joint_states to YAML
    │       ├── sort_red_cube.py        # Individual Red cube sorter
    │       ├── sort_green_cube.py      # Individual Green cube sorter
    │       ├── sort_yellow_cube.py     # Individual Yellow cube sorter
    │       └── sort_all_cubes.py       # Sequential master sorter (Red -> Green -> Yellow)
    └── calandis_moveit_config/
        ├── config/
        └── launch/
            └── demo.launch.py

1. Build the Workspace
cd ~/master_ros2_ws
colcon build --packages-select calandis_description calandis_moveit_config
source install/setup.bash

2. Launch the Simulation (3 Terminals)

Terminal 1 — MoveIt 2 & RViz2:
source ~/master_ros2_ws/install/setup.bash
ros2 launch calandis_moveit_config demo.launch.py

Terminal 2 — Workstation Scene (tabletop, containers, and reference markers):
source ~/master_ros2_ws/install/setup.bash
ros2 run calandis_description workstation_scene.py

Terminal 3 — Run Sequential Sorting (Red → Green → Yellow):
source ~/master_ros2_ws/install/setup.bash
ros2 run calandis_description sort_all_cubes.py

Utility: Recording New Waypoints

To capture custom 8-waypoint sequences (1_home through 8_return_home) automatically from RViz:
ros2 run calandis_description record_poses.py <red_cube|green_cube|yellow_cube>


Author

Rugved Bairagi

B.Tech Computer Science Engineering





