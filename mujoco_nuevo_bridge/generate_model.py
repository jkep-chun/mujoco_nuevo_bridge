import sys
from pathlib import Path
import mujoco as mj
try:
    import robot.hardware_map as hm
except ModuleNotFoundError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "robot"))
    import robot.hardware_map as hm

wheel_diameter = hm.WHEEL_DIAMETER * 1e-3
wheel_radius = wheel_diameter / 2
half_wheel_base = (hm.WHEEL_BASE / 2.0) * 1e-3
half_wheel_width = 25.4 / 2 * 1e-3
body_width = 288 * 1e-3
body_length = 288 * 1e-3

spec = mj.MjSpec()
spec.modelname = "nuevo_robot"
spec.option.timestep = 0.01

# Texture and material settings for minimal rendering overhead
spec.add_texture(
    name="grid",
    type=mj.mjtTexture.mjTEXTURE_2D,
    builtin=mj.mjtBuiltin.mjBUILTIN_CHECKER,
    rgb1=[0.2, 0.3, 0.4],
    rgb2=[0.3, 0.4, 0.5],
    width=300,
    height=300,
)
grid_mat = spec.add_material(
    name="grid_mat",
    texrepeat=[8, 8],
    reflectance=0.0,
)
grid_mat.textures[mj.mjtTextureRole.mjTEXROLE_RGB] = "grid"
spec.add_material(
    name="body_mat",
    rgba=[0.2, 0.5, 0.8, 1.0],
)
spec.add_material(
    name="wheel_mat",
    rgba=[0.15, 0.15, 0.15, 1.0],
)

spec.worldbody.add_light(
    pos=[0, 0, 3],
    dir=[0, 0, -1],
    castshadow=False,
)
spec.worldbody.add_geom(
    name="floor",
    type=mj.mjtGeom.mjGEOM_PLANE,
    size=[10, 10, 0.1],
    material="grid_mat",
)

# Base link at z = wheel_radius
base_link = spec.worldbody.add_body(
    name="base_link",
    pos=[0, 0, wheel_radius],
)
base_link.add_freejoint(name="base_free")
base_link.add_geom(
    name="chassis",
    type=mj.mjtGeom.mjGEOM_BOX,
    size=[body_length / 2, body_width / 2, wheel_diameter],
    pos=[body_length / 2, 0, wheel_diameter],
    material="body_mat",
)
base_link.add_site(
    name="imu_site",
    pos=[0, 0, 0],
)

# Left wheel
left_wheel = base_link.add_body(
    name="left_wheel",
    pos=[0, half_wheel_base, 0],
)
left_wheel.add_joint(
    name="left_wheel_joint",
    type=mj.mjtJoint.mjJNT_HINGE,
    axis=[0, 1, 0],
)
left_wheel.add_geom(
    name="left_wheel_geom",
    type=mj.mjtGeom.mjGEOM_CYLINDER,
    fromto=[0, -half_wheel_width, 0, 0, half_wheel_width, 0],
    size=[wheel_radius, 0.0, 0.0],
    material="wheel_mat",
)

# Right wheel
right_wheel = base_link.add_body(
    name="right_wheel",
    pos=[0, -half_wheel_base, 0],
)
right_wheel.add_joint(
    name="right_wheel_joint",
    type=mj.mjtJoint.mjJNT_HINGE,
    axis=[0, 1, 0],
)
right_wheel.add_geom(
    name="right_wheel_geom",
    type=mj.mjtGeom.mjGEOM_CYLINDER,
    fromto=[0, -half_wheel_width, 0, 0, half_wheel_width, 0],
    size=[wheel_radius, 0.0, 0.0],
    material="wheel_mat",
)

# 'Fake' sensors to publish kinematics data
spec.add_sensor(
    name="body_lin_vel",
    type=mj.mjtSensor.mjSENS_VELOCIMETER,
    objtype=mj.mjtObj.mjOBJ_SITE,
    objname="imu_site",
)
spec.add_sensor(
    name="body_ang_vel",
    type=mj.mjtSensor.mjSENS_GYRO,
    objtype=mj.mjtObj.mjOBJ_SITE,
    objname="imu_site",
)

output_path = Path(__file__).parent / "models" / f"{spec.modelname}.xml"
output_path.parent.mkdir(parents=True, exist_ok=True)
output_path.write_text(spec.to_xml(), encoding="utf-8")
