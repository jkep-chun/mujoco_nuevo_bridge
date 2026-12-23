# MuJoCo-NUEVO Bridge

This package provides a bridge node to allow [Project-NUEVO](https://github.com/pochihh/Project-NUEVO) users to test navigation strategies in a simulated environment, MuJoCo.
Also included is simulation of ROS2 'heartbeat' type messages expected from Arduino (as parsed by `bridge`)

## Prerequisites

* **ROS 2 Distro:** Jazzy (Ubuntu 24.04)
* **External Dependencies:** mujoco

## Installation & Build

**Install mujoco**
```bash
pip install --break-system-packages mujoco
```

**Build the package**
```bash
colcon build
```

## Usage

### Generating a model (optional)
To generate a new, custom model, simply edit parameters in `hardware_map.py` from the `robot` package in Project-NUEVO, or make adjustments in [`generate_robot_xml.py`](mujoco_nuevo_bridge/generate_robot_xml.py).
In either case, run `python3 ./mujoco_nuevo_bridge/generate_robot_xml.py` to generate the updated `nuevo_robot.xml`.
This can be run either from the native workspace or the Docker container and the resultant generated `nuevo_robot.xml` also persists in the latter case.
To better understand the `.xml` format, see [`sample_robot.xml`](mujoco_nuevo_bridge/models/sample_robot.xml) and the included comments.

### Running the simulation node
```bash
ros2 run mujoco_nuevo_bridge mujoco_nuevo_bridge
```
To verify it's working, publish velocity commands to see the simulation respond.
```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.2}}"
```
To run a simulation in a custom environment,
```bash
ros2 run mujoco_nuevo_bridge mujoco_nuevo_bridge --ros-args -p model:="nuevo_environment.xml"
```

## Future work

### Accommodation of opt-in sensor topics
Ordered by priority,
1. `/tag_detections`
2. `/sensor_imu`

#### `/tag_detections`
- Add site

#### `/sensor_imu`
- Add site
- Add noise/nonidealities