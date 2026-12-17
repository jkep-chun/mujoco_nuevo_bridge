# MuJoCo-NUEVO Bridge

This package provides a bridge node to allow [Project-NUEVO](https://github.com/pochihh/Project-NUEVO) users to test navigation strategies in a simulated environment, MuJoCo.

## Prerequisites

* **ROS 2 Distro:** Jazzy (Ubuntu 24.04)
* **External Dependencies:** mujoco

## Installation & Build
**Install mujoco**
```
pip install --break-system-packages mujoco
```
**Build the package**
```
colcon build
```


## Usage
```bash
ros2 run mujoco_nuevo_bridge mujoco_nuevo_bridge
```