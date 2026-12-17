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
```bash
ros2 run mujoco_nuevo_bridge mujoco_nuevo_bridge
```

## Future work

### Accommodation of opt-in sensor topics
Ordered by priority,
1. `/scan`
2. `/tag_detections`
3. `/sensor_imu`

#### `/tag_detections`
- Add site

#### `/sensor_imu`
- Add site