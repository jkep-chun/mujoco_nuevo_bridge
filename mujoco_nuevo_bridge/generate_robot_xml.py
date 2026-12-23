import sys
from pathlib import Path
import math
try:
    import robot.hardware_map as hm
except ModuleNotFoundError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "robot"))
    import robot.hardware_map as hm

# Body
body_width = 288 * 1e-3
body_length = 288 * 1e-3
body_half_length = body_length / 2
body_half_width = body_width / 2
body_half_height = 25.4 * 1e-3
body_height = 2 * body_half_height

# Wheels
wheel_diameter = hm.WHEEL_DIAMETER * 1e-3
wheel_radius = wheel_diameter / 2
half_wheel_base = (hm.WHEEL_BASE / 2.0) * 1e-3
half_wheel_width = 25.4 / 2 * 1e-3

# LIDAR
lidar_body_x = hm.LIDAR_MOUNT_X_MM * 1e-3
lidar_body_y = hm.LIDAR_MOUNT_Y_MM * 1e-3
lidar_body_z = wheel_diameter + body_height / 2
nrays = 360 # Number of scans in full rotation
step_ang = (360 / nrays) * math.pi / 180.0
lidar_half_length = 55.6 / 2 * 1e-3
lidar_base_height = 21 * 1e-3
lidar_half_base_height = 21 / 2* 1e-3
lidar_half_top_height = 20.3 / 2 * 1e-3

xml_content = f"""
<mujoco model="nuevo_robot">
  <compiler angle="radian"/>

  <option timestep="0.01"/>

  <asset>
    <texture type="2d" colorspace="auto" name="grid" builtin="checker" rgb1="0.2 0.3 0.4" rgb2="0.3 0.4 0.5" width="128" height="128"/>
    <material name="grid_mat" texture="grid" texrepeat="3 3"/>
    <material name="body_mat" rgba="0.5 0.5 0.5 1"/>
    <material name="wheel_mat" rgba="0.15 0.15 0.15 1"/>
    <material name="lidar_mat" rgba="0.1 0.1 0.1 1"/>
  </asset>

  <worldbody>
    <geom name="floor" size="3 3 0.5" type="plane" material="grid_mat"/>
    <light castshadow="false" pos="0 0 3"/>
    <body name="base_link" pos="0 0 {wheel_radius}">
      <joint name="base_free" type="free"/>
      <geom name="chassis" size="{body_half_length:.4f} {body_half_width:.4f} {body_half_height:.4f}" pos="{body_half_length:.4f} 0 {wheel_diameter}" type="box" material="body_mat"/>
      <site name="imu_site"/>
      <geom name="left_wheel_geom" pos="0 {half_wheel_base} 0" size="{wheel_radius} {half_wheel_width}" euler="{(math.pi / 2):.4f} 0 0" type="cylinder" material="wheel_mat"/>
      <geom name="right_wheel_geom" pos="0 -{half_wheel_base} 0" size="{wheel_radius} {half_wheel_width}" euler="{(math.pi / 2):.4f} 0 0" type="cylinder" material="wheel_mat"/>
      <geom name="left_omni_geom" pos="{body_length:.4f} {half_wheel_base:.4f} 0" type="sphere" size="{wheel_radius}" material="wheel_mat"/>
      <geom name="right_omni_geom" pos="{body_length:.4f} -{half_wheel_base:.4f} 0" type="sphere" size="{wheel_radius}" material="wheel_mat"/>
      <body name="lidar_body" pos="{lidar_body_x} {lidar_body_y} {lidar_body_z:.4f}">
        <geom name="lidar_housing_top" type="cylinder" pos="0 0 {(lidar_base_height + lidar_half_top_height):.4f}" size="{lidar_half_length:.4f} {lidar_half_top_height:.4f}" material="lidar_mat"/>
        <geom name="lidar_housing_base" type="box" pos="0 0 {lidar_half_base_height:.4f}" size="{lidar_half_length:.4f} {lidar_half_length:.4f} {lidar_half_base_height:.4f}" material="lidar_mat"/>
        <replicate count="{nrays}" sep="-" offset="0 0 0" euler="0 0 {step_ang:.4f}">
            <site name="lidar_site" pos="0 0 {lidar_base_height}" zaxis="1 0 0" size="0.0002" rgba="1 0 0 0.2"/>
        </replicate>
      </body>
    </body>
  </worldbody>

  <sensor>
    <velocimeter site="imu_site" name="body_lin_vel"/>
    <gyro site="imu_site" name="body_ang_vel"/>
    <rangefinder name="lidar_rangefinder" site="lidar_site"/>
  </sensor>
</mujoco>
"""

def main() -> None:
    output_path = Path(__file__).parent / "models" / "nuevo_robot.xml"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(xml_content, encoding="utf-8")

if __name__ == "__main__":
    main()
