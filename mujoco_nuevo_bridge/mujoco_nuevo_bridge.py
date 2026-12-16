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

KINEMATIC = 0
DYNAMIC = 1

def yaw_to_quat(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class MujocoNuevoBridge(Node):
    def __init__(self):
        super().__init__("mujoco_nuevo_bridge")

        kinematic_model_path = os.path.join(
            get_package_share_directory("mujoco_nuevo_bridge"),
            "models",
            "kinematic_nuevo_robot.xml",
        )
        dynamic_model_path = os.path.join(
            get_package_share_directory("mujoco_nuevo_bridge"),
            "models",
            "dynamic_nuevo_robot.xml",
        )

        self.declare_parameter("model_type", KINEMATIC)
        self.declare_parameter("model_path", kinematic_model_path)
        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("wheel_separation", 0.28)
        self.declare_parameter("cmd_timeout", 0.5)

        model_path = self.get_parameter("model_path").value
        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.wheel_sep = float(self.get_parameter("wheel_separation").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)

        # Load MuJoCo model and data
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        self.dt = self.model.opt.timestep

        self.left_act_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_wheel_vel"
        )
        self.right_act_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_wheel_vel"
        )
        self.base_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        self.base_free_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "base_free"
        )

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

    def cmd_vel_callback(self, msg: Twist):
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def compute_dynamics(self):
        # Zero commands if /cmd_vel goes stale for safety
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if elapsed > self.cmd_timeout:
            v, w = 0.0, 0.0
        else:
            v, w = self.target_v, self.target_w

        omega_l = (v - w * (self.wheel_sep * 0.5)) / self.wheel_radius
        omega_r = (v + w * (self.wheel_sep * 0.5)) / self.wheel_radius

        if self.left_act_id >= 0:
            self.data.ctrl[self.left_act_id] = omega_l
        if self.right_act_id >= 0:
            self.data.ctrl[self.right_act_id] = omega_r

    def compute_kinematics(self):
        # Zero commands if /cmd_vel goes stale for safety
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
        # TODO: hinge angles for no slip

    def publish_sim_state(self):
        sim_time = float(self.data.time)
        sec = int(sim_time)
        nanosec = int((sim_time - sec) * 1e9)

        # Publish /clock
        clock_msg = Clock()
        clock_msg.clock.sec = sec
        clock_msg.clock.nanosec = nanosec
        self.clock_pub.publish(clock_msg)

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

        # Body-frame linear & angular velocity from cvel (6-vector: angular, linear)
        cvel = self.data.cvel[self.base_body_id]
        odom.twist.twist.angular.x = float(cvel[0])
        odom.twist.twist.angular.y = float(cvel[1])
        odom.twist.twist.angular.z = float(cvel[2])
        odom.twist.twist.linear.x = float(cvel[3])
        odom.twist.twist.linear.y = float(cvel[4])
        odom.twist.twist.linear.z = float(cvel[5])
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = MujocoNuevoBridge()

    dt = node.model.opt.timestep
    with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
        while rclpy.ok() and viewer.is_running():
            loop_start = time.monotonic()

            rclpy.spin_once(node, timeout_sec=0.0)
            if node.get_parameter("model_type").value == KINEMATIC:
                node.compute_kinematics()
                mujoco.mj_forward(node.model, node.data)
            elif node.get_parameter("model_type").value == DYNAMIC:
                node.compute_dynamics()
                mujoco.mj_step(node.model, node.data)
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