# Robotic cell for nuclear waste handling

## 1. Overview

Handling radioactive waste is dangerous for people, so this project simulates a cell where two robots do the job on their own, with no human inside.

- A **fra2mo** mobile robot receives a waste disk on its tray and carries it to the arm, navigating with Nav2 on a map of the cell.
- A **KUKA iiwa** arm with a wrist camera reads the ArUco tag on the disk, finds out the waste class (**LLW**, low-level waste, or **ILW**, intermediate-level waste) and places the disk with its suction gripper into the drum of that class.
- When a drum is full, its **conveyor** carries it to the storage area.

A coordinator node connects the two robots: it tells the fra2mo where to go, asks the KUKA for the pick and place when the fra2mo has arrived, and counts the disks in each drum. Everything runs in Ignition Gazebo Fortress with ROS 2 Humble.

## 2. Installation

Clone the repository with its submodules into the `src` folder of a ROS 2 workspace and build it:

```bash
cd ~/ros2_ws/src
git clone --recurse-submodules https://github.com/Maverikoo/RL_Technical_Project.git .
cd ~/ros2_ws
colcon build
source install/setup.bash
```

## 3. Running the simulation and the mission

Open two terminals and run `source install/setup.bash` in each.

**Terminal 1: simulation** (Gazebo with the cell, the fra2mo, the KUKA, the drums and the bridges)

```bash
ros2 launch nuclear_world progetto_launch.py
```

**Terminal 2: mission** (once Gazebo is up: Nav2 and RViz, KUKA pick and place, ArUco detection, camera view and coordinator)

```bash
ros2 launch nuclear_world mission.launch.py
```

The mission runs 4 cycles. In each cycle:

1. the fra2mo goes from the charging station to a random collection point and a LLW or ILW disk appears on its tray;
2. the fra2mo carries the disk to the KUKA;
3. the KUKA looks for the Aruco tag with the camera, reads the class, picks the disk and drops it into the matching drum;
4. when a drum holds 2 disks, it leaves on its conveyor toward storage.

At the end the fra2mo returns to its start point.

## 4. Nodes and topics

![Nodes and topics](docs/nodes_topics.png)

## 5. Repository structure

```
RL_Technical_Project/
├── nuclear_world/                 # project package
│   ├── launch/
│   │   ├── progetto_launch.py     # simulation
│   │   ├── mission.launch.py      # mission (includes the two below)
│   │   ├── navigation.launch.py   # Nav2 + AMCL
│   │   └── pick_place.launch.py   # KUKA pick and place + ArUco
│   ├── src/kuka_pick_place.cpp    # KUKA pick and place with KDL
│   ├── scripts/
│   │   ├── coordinator.py         # mission coordinator
│   │   └── aruco_detector.py      # tag detection with OpenCV
│   ├── config/                    # YAML parameters (mission, KUKA, ArUco, Nav2)
│   ├── maps/                      # cell map built with SLAM
│   ├── models/                    # drums, conveyors, tagged disks, floor
│   ├── worlds/nuclear_cell.sdf    # Gazebo world
│   ├── urdf/                      # fra2mo with tray, KUKA with gripper and camera
│   └── rviz/
├── docs/
│   ├── nodes_topics.png           # main nodes and topics
│   └── rosgraph.png               # full ROS node graph
├── ros2_fra2mo/                   # submodule: fra2mo package from the course
└── ros2_iiwa/                     # submodule: KUKA iiwa packages from the course
```

## 6. Mission video

[![Mission video](https://img.youtube.com/vi/OmWCttL3ktA/hqdefault.jpg)](https://youtu.be/OmWCttL3ktA)

Full mission run (4 disks) on YouTube: https://youtu.be/OmWCttL3ktA
