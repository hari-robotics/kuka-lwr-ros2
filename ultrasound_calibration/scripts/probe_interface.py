"""
ROS interface of the probe frame P (ultrasound image frame: origin at the top-left pixel, x along the width, y along
the depth): the only node that applies the probe calibration T_P_to_E online, so that the other nodes work in the
probe frame without reading the calibration.

    in:  /cartesian_position/pose/end_effector  lwr_controllers/PoseRPYStamped (lwr_7_link in lwr_base_link, m, rpy)
    out: /probe/pose                            geometry_msgs/PoseStamped: T_base_P = T_base_E @ T_P_to_E (m,
                                                quaternion x y z w), in lwr_base_link, the stamp of the end-effector pose

    in:  /probe_impedance_controller/impedance/command   lwr_controllers/CartesianImpedancePoint: k_fri, d_fri,
                                                f_fri (end-effector frame, as the controller reads them); x_fri
                                                ignored. Kept as the current impedance, nothing sent
    in:  /probe_impedance_controller/pose/command        geometry_msgs/PoseStamped: commanded probe pose T_base_P in
                                                the base frame
    out: /lwr/cartesian_impedance_controller/command     at every pose command: its header, x_fri the end-effector
                                                pose T_base_E = T_base_P @ T_P_to_E^-1, k_fri, d_fri, f_fri of the
                                                current impedance

The two inputs are updated separately; only a pose command sends a command to the controller, so an impedance update
takes effect with the next pose command (publishers: the impedance first, then the pose). A pose command before any
impedance is dropped (error). The two topics are not ordered with each other: a publisher that sends its last
command (a hold, e.g. the contact force released) sends the pair again shortly after, so that the last pose surely
carries the last impedance.

Force control along z of the end effector: with f_fri.force.z != 0 in the current impedance, the commanded
end-effector position along z of the measured end-effector frame is replaced by the measured one (no spring along it,
only the commanded force), as linear_traj_node_Luca / trajectory_interpolation_node did. That needs a measured
end-effector pose at most ~pose_timeout old: without one the pose command is dropped (error). With
f_fri.force.z == 0 (position control, e.g. a hold) the pose is converted only.

T_P_to_E: config/calibrated_transformation.yaml of this package (us_image_frame_calibration), read once at start with
probe_calibration.load_probe_calibration (rotation made exactly orthonormal, translation in m), broadcast on /tf_static
as ~ee_frame (lwr_7_link) -> ~probe_frame (probe), so the probe frame is in the TF tree (RViz, tf2 listeners). The
transformations are those of tf2: the poses composed with tf2_geometry_msgs.do_transform_pose, the inverse
calibration looked up in a tf2 buffer, RPY -> quaternion with tf_transformations (sxyz, as KDL GetRPY).

Run (ROS sourced, cartesian_position_node running), before any node that uses the probe topics:
    ros2 run ultrasound_calibration probe_interface [--ros-args -p probe_calibration:=<file>]
"""
import copy
import math
from pathlib import Path

import numpy as np
import rclpy
import tf_transformations
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped, Vector3Stamped
from lwr_controllers.msg import CartesianImpedancePoint, PoseRPYStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose, do_transform_vector3
from tf2_ros import Buffer, StaticTransformBroadcaster

from ultrasound_calibration.probe_calibration import PROBE_CALIBRATION, load_probe_calibration

BASE_FRAME = "lwr_base_link"


def pose_to_transform(pose: Pose, frame_id: str, child_frame_id: str, stamp=None) -> TransformStamped:
    """
    Pose of child_frame_id in frame_id -> TransformStamped frame_id -> child_frame_id (same numbers, tf2 message)
    """
    t = TransformStamped()
    if stamp is not None:
        t.header.stamp = stamp
    t.header.frame_id, t.child_frame_id = frame_id, child_frame_id
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
        pose.position.x, pose.position.y, pose.position.z)
    t.transform.rotation = pose.orientation
    return t


def transform_to_pose(t: TransformStamped) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
    pose.orientation = t.transform.rotation
    return pose


def normalized_pose(msg: Pose) -> Pose | None:
    """
    msg with its quaternion normalized; None if not finite or of zero norm
    """
    p, o = msg.position, msg.orientation
    norm = math.sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w)
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, norm)) or norm < 1e-9:
        return None
    out = Pose()
    out.position = msg.position
    out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = (
        o.x / norm, o.y / norm, o.z / norm, o.w / norm)
    return out


class ProbeInterfaceNode(Node):
    def __init__(self) -> None:
        super().__init__("probe_interface")
        calibration = Path(self.declare_parameter("probe_calibration", str(PROBE_CALIBRATION)).value)
        pose_topic = self.declare_parameter("pose_topic", "/cartesian_position/pose/end_effector").value
        probe_pose_topic = self.declare_parameter("probe_pose_topic", "/probe/pose").value
        pose_command_topic = self.declare_parameter("pose_command_topic",
                                                    "/probe_impedance_controller/pose/command").value
        impedance_command_topic = self.declare_parameter("impedance_command_topic",
                                                         "/probe_impedance_controller/impedance/command").value
        command_topic = self.declare_parameter("command_topic", "/lwr/cartesian_impedance_controller/command").value
        self.ee_frame = self.declare_parameter("ee_frame", "lwr_7_link").value
        self.probe_frame = self.declare_parameter("probe_frame", "probe").value
        self.pose_timeout = float(self.declare_parameter("pose_timeout", 0.5).value)  # [s]
        if self.pose_timeout <= 0.0:
            raise ValueError("pose_timeout must be > 0")

        # Calibration: static transform ee_frame -> probe_frame, broadcast and kept in a tf2 buffer of this node
        T_P_to_E = load_probe_calibration(calibration)  # [4, 4], m
        calibration_tf = TransformStamped()
        calibration_tf.header.stamp = self.get_clock().now().to_msg()
        calibration_tf.header.frame_id, calibration_tf.child_frame_id = self.ee_frame, self.probe_frame
        t, q = calibration_tf.transform.translation, calibration_tf.transform.rotation
        t.x, t.y, t.z = (float(v) for v in T_P_to_E[:3, 3])
        q.x, q.y, q.z, q.w = (float(v) for v in tf_transformations.quaternion_from_matrix(T_P_to_E))  # x, y, z, w
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.static_broadcaster.sendTransform(calibration_tf)
        self.buffer = Buffer()  # not listening: the calibration only, its inverse looked up by tf2
        self.buffer.set_transform_static(calibration_tf, "probe_interface")
        self.probe_in_ee = transform_to_pose(calibration_tf)  # T_P_to_E as the pose of P in E
        self.ee_in_probe = transform_to_pose(
            self.buffer.lookup_transform(self.probe_frame, self.ee_frame, Time()))  # T_P_to_E^-1
        self.get_logger().info(f"Probe calibration {calibration}, T_P_to_E [m]\n{T_P_to_E}\n"
                               f"broadcast on /tf_static: {self.ee_frame} -> {self.probe_frame}")

        self.measured: TransformStamped | None = None  # newest base -> end effector
        self.measured_arrival: Time | None = None
        self.impedance: CartesianImpedancePoint | None = None  # current k_fri, d_fri, f_fri (x_fri unused)

        self.probe_pose_pub = self.create_publisher(PoseStamped, probe_pose_topic, 10)
        self.command_pub = self.create_publisher(CartesianImpedancePoint, command_topic, 10)
        self.create_subscription(PoseRPYStamped, pose_topic, self.pose_callback, 10)
        # Impedance subscribed before the pose: of the two ready at once, the executor takes the impedance first
        self.create_subscription(CartesianImpedancePoint, impedance_command_topic, self.impedance_callback, 10)
        self.create_subscription(PoseStamped, pose_command_topic, self.pose_command_callback, 10)
        self.get_logger().info(f"{pose_topic} -> {probe_pose_topic}; {impedance_command_topic} + {pose_command_topic} "
                               f"-> {command_topic}")

    def pose_callback(self, msg: PoseRPYStamped) -> None:
        # PoseRPY: R = Rz(yaw) Ry(pitch) Rx(roll) (KDL GetRPY) = tf_transformations "sxyz"
        o = msg.pose.orientation
        ee = Pose()
        ee.position.x, ee.position.y, ee.position.z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        ee.orientation.x, ee.orientation.y, ee.orientation.z, ee.orientation.w = (
            float(v) for v in tf_transformations.quaternion_from_euler(o.roll, o.pitch, o.yaw))
        measured = pose_to_transform(ee, BASE_FRAME, self.ee_frame, msg.header.stamp)
        self.measured, self.measured_arrival = measured, self.get_clock().now()
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, BASE_FRAME
        out.pose = do_transform_pose(self.probe_in_ee, measured)  # T_base_P = T_base_E @ T_P_to_E
        self.probe_pose_pub.publish(out)

    def impedance_callback(self, msg: CartesianImpedancePoint) -> None:
        self.impedance = msg

    def pose_command_callback(self, msg: PoseStamped) -> None:
        impedance = self.impedance
        if impedance is None:
            self.get_logger().error("Probe pose command dropped: no impedance command yet",
                                    throttle_duration_sec=1.0)
            return
        probe = normalized_pose(msg.pose)
        if probe is None:
            self.get_logger().error("Probe pose command dropped: not finite or of zero quaternion",
                                    throttle_duration_sec=1.0)
            return
        # T_base_E = T_base_P @ T_P_to_E^-1
        ee = do_transform_pose(self.ee_in_probe, pose_to_transform(probe, BASE_FRAME, self.probe_frame))
        if impedance.f_fri.force.z != 0.0:
            measured = self.measured
            fresh = (measured is not None and self.measured_arrival is not None
                     and (self.get_clock().now() - self.measured_arrival).nanoseconds * 1e-9 < self.pose_timeout)
            if not fresh:
                self.get_logger().error("Force controlled probe pose command dropped: no recent end-effector pose",
                                        throttle_duration_sec=1.0)
                return
            # Position along z of the measured end-effector frame set to the measured one
            unit_z = Vector3Stamped()
            unit_z.vector.z = 1.0
            # copy: do_transform_vector3 (Humble) sets the translation of the transform it is given to zero
            z = do_transform_vector3(unit_z, copy.deepcopy(measured)).vector
            axis = np.array([z.x, z.y, z.z])
            p_measured = np.array([measured.transform.translation.x, measured.transform.translation.y,
                                   measured.transform.translation.z])
            p = np.array([ee.position.x, ee.position.y, ee.position.z])
            p -= axis * float(axis @ (p - p_measured))
            ee.position.x, ee.position.y, ee.position.z = (float(v) for v in p)
        out = CartesianImpedancePoint()
        out.header, out.k_fri, out.d_fri, out.f_fri = msg.header, impedance.k_fri, impedance.d_fri, impedance.f_fri
        out.x_fri = ee
        self.command_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ProbeInterfaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
