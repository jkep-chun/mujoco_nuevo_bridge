import os
from ament_index_python.packages import get_package_share_directory
import math
import time
import mujoco
import mujoco.viewer
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from builtin_interfaces.msg import Time
from bridge_interfaces.msg import SensorKinematics
from bridge.ros_conversions import to_sensor_kinematics

def _yaw_to_quat(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))

def _quat_to_yaw(qw: float, qx: float, qy: float, qz: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return float(math.atan2(siny_cosp, cosy_cosp))

class MujocoNuevoBridge(Node):
    def __init__(self):
        super().__init__("mujoco_nuevo_bridge")

        kinematic_model_path = os.path.join(
            get_package_share_directory("mujoco_nuevo_bridge"),
            "models",
            "kinematic_nuevo_robot.xml",
        )

        self.declare_parameter("model_path", kinematic_model_path)
        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("wheel_separation", 0.28)
        self.declare_parameter("cmd_timeout", 0.4) # TODO: (MED) match with Arduino

        model_path = self.get_parameter("model_path").value
        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.wheel_sep = float(self.get_parameter("wheel_separation").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)

        # Load MuJoCo model and data
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        self.dt = self.model.opt.timestep

        # TODO: Differentiate between each of these, and their purposes
        self.base_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        self.base_free_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "base_free"
        )

        # qvel addresses
        self.base_body_dof_adr = self.model.jnt_dofadr[self.base_free_id]
        # qpos addresses
        self.base_body_qpos_adr = self.model.jnt_qposadr[self.base_free_id]
        # TODO: wheel_l_qpos_adr = self.model.jnt_qposadr[wheel_l_id]
        # TODO: wheel_r_qpos_adr = self.model.jnt_qposadr[wheel_r_id]

        # Initial state
        self.x, self.y, self.z = self.model.qpos0[self.base_body_qpos_adr : self.base_body_qpos_adr + 3]
        qw, qx, qy, qz = self.model.qpos0[self.base_body_qpos_adr + 3 : self.base_body_qpos_adr + 7]
        self.theta = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy**2 + qz**2)) 

        # Command state
        self.target_v = 0.0
        self.target_w = 0.0
        self.last_cmd_time = self.get_clock().now()

        # ROS interfaces
        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.sensor_kinematics_pub = self.create_publisher(SensorKinematics, "/sensor_kinematics", 10)

    def cmd_vel_callback(self, msg: Twist):
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def compute_kinematics(self):
        # Zero commands if /cmd_vel goes stale for safety
        # TODO: Match timeout with actual Arduino
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if elapsed > self.cmd_timeout:
            v, w = 0.0, 0.0
        else:
            v, w = self.target_v, self.target_w

        self.x += v * math.cos(self.theta) * self.dt
        self.y += v * math.sin(self.theta) * self.dt
        self.theta += w * self.dt

        # Base link position
        self.data.qpos[self.base_free_id : self.base_free_id + 7] = [
            self.x,
            self.y,
            self.get_parameter("wheel_radius").value,
            math.cos(self.theta / 2.0),
            0.0,
            0.0,
            math.sin(self.theta / 2.0)
        ]

        # Base link velocity
        self.data.qvel[self.base_body_dof_adr : self.base_body_dof_adr + 6] = [
            v * math.cos(self.theta),
            v * math.sin(self.theta),
            0.0,
            0.0,
            0.0,
            w
        ]

        self.data.time += self.dt
        # TODO: hinge angles for no slip

    def publish_sim_state(self):
        sim_time = float(self.data.time)
        sec, nanosec = divmod(round(sim_time * 1e9), 1_000_000_000)

        # Publish /clock
        clock_msg = Clock()
        clock_msg.clock.sec = sec
        clock_msg.clock.nanosec = nanosec
        self.clock_pub.publish(clock_msg)

        # Publish /odom 
        # Ground-truth pose & twist of base_link from MuJoCo
        pos = self.data.xpos[self.base_body_id]
        quat = self.data.xquat[self.base_body_id]  # (w, x, y, z)
        # Convert MuJoCo (w, x, y, z) -> ROS (x, y, z, w)
        qx, qy, qz, qw = quat[1], quat[2], quat[3], quat[0]

        t = TransformStamped()
        t.header.stamp.sec = sec
        t.header.stamp.nanosec = nanosec
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(pos[2])
        t.transform.rotation.x = float(qx)
        t.transform.rotation.y = float(qy)
        t.transform.rotation.z = float(qz)
        t.transform.rotation.w = float(qw)
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(pos[0])
        odom.pose.pose.position.y = float(pos[1])
        odom.pose.pose.position.z = float(pos[2])
        odom.pose.pose.orientation.x = float(qx)
        odom.pose.pose.orientation.y = float(qy)
        odom.pose.pose.orientation.z = float(qz)
        odom.pose.pose.orientation.w = float(qw)

        cvel = self.data.cvel[self.base_body_id]
        odom.twist.twist.angular.x = float(cvel[0])
        odom.twist.twist.angular.y = float(cvel[1])
        odom.twist.twist.angular.z = float(cvel[2])
        odom.twist.twist.linear.x = float(cvel[3])
        odom.twist.twist.linear.y = float(cvel[4])
        odom.twist.twist.linear.z = float(cvel[5])
        self.odom_pub.publish(odom)

        # Publish /sensor_kinematics
        # Assumes units in MM
        # Since MuJoCo works in M, must convert
        lin_vel = self.data.sensor("body_lin_vel").data
        ang_vel = self.data.sensor("body_ang_vel").data
        sensor_kinematics_data = {
            "x": float(pos[0]) * 1e3,
            "y": float(pos[1]) * 1e3,
            "theta": _quat_to_yaw(qw=qw, qx=qx, qy=qy, qz=qz),
            "vx": lin_vel[0] * 1e3,
            "vy": 0.0, # Should be zero
            "vTheta": ang_vel[2],
            "timestamp": int(sim_time * 1e6) & 0xFFFFFFFF,
        }
        sensor_kinematics = to_sensor_kinematics(data=sensor_kinematics_data, stamp=clock_msg.clock)
        self.sensor_kinematics_pub.publish(sensor_kinematics)


def main(args=None):
    rclpy.init(args=args)
    node = MujocoNuevoBridge()

    dt = node.model.opt.timestep
    with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
        while rclpy.ok() and viewer.is_running():
            loop_start = time.monotonic()

            rclpy.spin_once(node, timeout_sec=0.0)
            node.compute_kinematics()
            mujoco.mj_forward(node.model, node.data)
            node.publish_sim_state()
            viewer.sync()

            # Pace loop roughly to real-time wall clock
            elapsed = time.monotonic() - loop_start
            if elapsed < dt:
                time.sleep(dt - elapsed)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()