#!/usr/bin/env python3
"""
Keyboard teleoperation of the ultrasound probe in the probe (ultrasound image) frame P: origin at the top-left pixel of
the image, x along the image width, y along the image depth. The node works in the probe frame only, through the
topics of ultrasound_calibration/probe_interface (which applies the probe calibration): it reads /probe/pose and
sends /probe_impedance_controller/impedance/command (k_fri, d_fri, f_fri) then
/probe_impedance_controller/pose/command (the probe pose) every cycle.

    w / s : +z / -z of the image (out of the image plane)
    d / a : +x / -x of the image (along the width)
    e / q : +/- rotation about the image depth y, through the point ~rotation_center_x along the width (default
            0.02 m: the middle of the 40 mm wide image)
    space : stop (target back to the smoothed pose, the motion slows down to rest)
    Ctrl+C: hold the measured pose, release the contact force and exit

z of the end effector (~ the image depth) is force controlled as in trajectory_interpolation_node: f_fri.force.z =
~contact_force [N] (ramped up over ~force_ramp_time) with stiffness ~stiffness_z (k_fri, d_fri, f_fri in the
end-effector frame, passed through by probe_interface, which also sets the commanded position along that axis to the
measured one). The other degrees of freedom not driven by the keyboard keep the initial pose.

Each key press (terminal autorepeat while held) moves the target by ~linear_step / ~angular_step, at most
~max_lead ahead of the command. The key target is smoothed at ~command_rate by two cascaded interpolation stages,
lerp for the position and slerp for the orientation: each cycle the smoothed pose moves the fraction
1 - exp(-dt / ~smoothing_time) of the way to the target, and the command the same fraction of the way to the
smoothed pose (continuous velocity: smooth start and stop of the motion, also on a key release), the command step
limited by ~max_linear_vel / ~max_angular_vel (of the probe frame origin). Contact lost: a measured travel along the
image depth of more than ~max_z_travel stops the node (hold).

    ros2 run ultrasound_calibration probe_interface
    ros2 run ultrasound_trajectory teleop_demonstration.py --ros-args -p contact_force:=3.0

Run it in a terminal (keys read from stdin).
"""
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
import tf_transformations
from geometry_msgs.msg import PoseStamped
from lwr_controllers.msg import CartesianImpedancePoint
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions

# key: (axis of the probe frame, sign); translation for x / z, rotation about y (image depth)
KEYS = {
    "w": ("z", +1.0), "s": ("z", -1.0),
    "d": ("x", +1.0), "a": ("x", -1.0),
    "e": ("ry", +1.0), "q": ("ry", -1.0),
}


# ------------------------------------------- SE(3), tf_transformations ------------------------------------------
# Poses: [4, 4] homogeneous matrices; quaternions [x, y, z, w] (tf_transformations)
def angle_between(T0, T1) -> float:
    """Rotation angle [rad] from T0 to T1"""
    q = tf_transformations.quaternion_multiply(tf_transformations.quaternion_inverse(
        tf_transformations.quaternion_from_matrix(T0)), tf_transformations.quaternion_from_matrix(T1))
    return 2.0 * math.atan2(float(np.linalg.norm(q[:3])), abs(float(q[3])))


def lead(T_from, T_to):
    """Linear [m] and angular [rad] distance between two poses"""
    return float(np.linalg.norm(T_to[:3, 3] - T_from[:3, 3])), angle_between(T_from, T_to)


def interpolate(T0, T1, s, max_linear=math.inf, max_angular=math.inf) -> np.ndarray:
    """
    Fraction s of the way from T0 to T1, lerp for the position and slerp for the rotation (shortest path), s reduced
    so that the step is at most max_linear [m] and max_angular [rad] (the same s for both: straight path kept)
    """
    linear, angular = lead(T0, T1)
    if linear > 1e-12:
        s = min(s, max_linear / linear)
    if angular > 1e-12:
        s = min(s, max_angular / angular)
    q = tf_transformations.quaternion_slerp(tf_transformations.quaternion_from_matrix(T0),
                                            tf_transformations.quaternion_from_matrix(T1), s)
    T = tf_transformations.quaternion_matrix(q)
    T[:3, 3] = T0[:3, 3] + s * (T1[:3, 3] - T0[:3, 3])
    return T


# ------------------------------------------- Keyboard ------------------------------------------------------------
class Keyboard:
    """Characters of stdin in cbreak mode (Ctrl+C still raises SIGINT), queued for the command loop"""

    def __init__(self):
        if not sys.stdin.isatty():
            raise RuntimeError("stdin is not a terminal: run the node with ros2 run in a terminal")
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)
        self.lock = threading.Lock()
        self.keys = []
        self.running = True
        tty.setcbreak(self.fd)
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        while self.running:
            ready, _, _ = select.select([self.fd], [], [], 0.05)
            if ready:
                c = os.read(self.fd, 1).decode(errors="ignore").lower()
                with self.lock:
                    self.keys.append(c)

    def pop(self):
        with self.lock:
            keys, self.keys = self.keys, []
        return keys

    def restore(self):
        self.running = False
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)


# ------------------------------------------- Node ----------------------------------------------------------------
measured = None  # T_base_P [4, 4] of the last probe pose
measured_time = None


def get_probe_pose(data: PoseStamped):
    global measured, measured_time
    o = data.pose.orientation
    p = data.pose.position
    q = np.array([o.x, o.y, o.z, o.w])
    norm = float(np.linalg.norm(q))
    if not np.isfinite(norm) or norm < 1e-9:
        return
    T = tf_transformations.quaternion_matrix(q / norm)
    T[:3, 3] = (p.x, p.y, p.z)
    measured = T
    measured_time = time.monotonic()


def spin(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main():
    # No rclpy signal handler: Ctrl+C raises KeyboardInterrupt in this loop, which publishes the hold before shutdown
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('teleop_demonstration')
    log = node.get_logger()

    linear_step = node.declare_parameter('linear_step', 0.002).value              # [m] per key press
    angular_step = math.radians(node.declare_parameter('angular_step', 2.0).value)  # [deg] per key press
    rotation_center_x = node.declare_parameter('rotation_center_x', 0.02).value  # [m] along the image width
    max_lead_linear = node.declare_parameter('max_lead_linear', 0.006).value      # [m] target ahead of command
    max_lead_angular = math.radians(node.declare_parameter('max_lead_angular', 3.5).value)  # [deg]
    max_linear_vel = node.declare_parameter('max_linear_vel', 0.03).value         # [m/s] safety cap
    max_angular_vel = node.declare_parameter('max_angular_vel', 0.3).value        # [rad/s] safety cap
    smoothing_time = node.declare_parameter('smoothing_time', 0.15).value         # [s] of each smoothing stage
    command_rate = node.declare_parameter('command_rate', 100.0).value            # [Hz]
    if min(max_linear_vel, max_angular_vel, smoothing_time, command_rate) <= 0.0:
        raise ValueError("max_*_vel, smoothing_time and command_rate must be > 0")
    stiffness_linear = node.declare_parameter('stiffness_linear', 4500.0).value   # [N/m]
    stiffness_angular = node.declare_parameter('stiffness_angular', 250.0).value  # [Nm/rad]
    damping = node.declare_parameter('damping', 0.8).value
    contact_force = node.declare_parameter('contact_force', 3.0).value            # [N] along +z of the EE
    force_ramp_time = node.declare_parameter('force_ramp_time', 2.0).value        # [s]
    stiffness_z = node.declare_parameter('stiffness_z', 20.0).value               # [N/m] force controlled axis
    max_contact_force = node.declare_parameter('max_contact_force', 15.0).value   # [N]
    max_z_travel = node.declare_parameter('max_z_travel', 0.03).value             # [m] along the depth, contact lost
    pose_timeout = node.declare_parameter('pose_timeout', 0.5).value              # [s]
    if abs(contact_force) > max_contact_force:
        raise ValueError("|contact_force| > max_contact_force")

    # Rotation about the image depth through (rotation_center_x, 0, 0) of the probe frame
    rotation_center = np.array([rotation_center_x, 0.0, 0.0])

    node.create_subscription(PoseStamped, '/probe/pose', get_probe_pose, 10)
    impedance_pub = node.create_publisher(CartesianImpedancePoint, '/probe_impedance_controller/impedance/command', 10)
    pose_pub = node.create_publisher(PoseStamped, '/probe_impedance_controller/pose/command', 10)
    preview_pub = node.create_publisher(PoseStamped, '~/command_preview', 10)
    spin_thread = threading.Thread(target=spin, args=(node,), daemon=True)
    spin_thread.start()
    dt = 1.0 / command_rate
    # Fraction of the way to the goal per cycle of each smoothing stage (first order, time constant smoothing_time)
    alpha = 1.0 - math.exp(-dt / smoothing_time)

    def publish(T, force):
        """T: commanded T_base_P; force: [N] along z of the EE (that axis force controlled), None: position control"""
        # Impedance first: probe_interface applies it with the next pose command
        msg = CartesianImpedancePoint()  # x_fri unused
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base'
        msg.k_fri.x = msg.k_fri.y = msg.k_fri.z = float(stiffness_linear)
        msg.k_fri.rx = msg.k_fri.ry = msg.k_fri.rz = float(stiffness_angular)
        msg.d_fri.x = msg.d_fri.y = msg.d_fri.z = float(damping)
        msg.d_fri.rx = msg.d_fri.ry = msg.d_fri.rz = float(damping)
        if force is not None:
            msg.k_fri.z = float(stiffness_z)
            msg.f_fri.force.z = float(force)
        impedance_pub.publish(msg)
        pose = PoseStamped(header=msg.header)
        q = tf_transformations.quaternion_from_matrix(T)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in T[:3, 3])
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = (
            float(v) for v in q)
        preview_pub.publish(pose)
        pose_pub.publish(pose)

    keyboard = None
    try:
        while rclpy.ok() and measured is None:
            log.info('Waiting for /probe/pose (probe_interface running?) ...', throttle_duration_sec=2.0)
            time.sleep(0.1)
        if not rclpy.ok():
            return

        keyboard = Keyboard()
        print(__doc__.split("\n\n")[1], flush=True)
        command = measured.copy()    # T_base_P
        target = command.copy()      # key target
        smoothed = command.copy()    # first smoothing stage, followed by the command
        last_measured = measured.copy()
        z_travel = 0.0
        start = time.monotonic()
        next_step = start

        while rclpy.ok():
            if time.monotonic() - measured_time > pose_timeout:
                log.error("No recent probe pose: stopping")
                break
            T_m = measured
            # Contact lost: nothing else stops the probe under the contact force
            z_travel += float(T_m[:3, 1] @ (T_m[:3, 3] - last_measured[:3, 3]))
            last_measured = T_m
            if abs(z_travel) > max_z_travel:
                log.error(f"Measured pose moved {z_travel * 1000.0:.1f} mm along the image depth "
                          f"(> max_z_travel): stopping")
                break

            for key in keyboard.pop():
                if key == " ":
                    target = smoothed.copy()
                    continue
                if key not in KEYS:
                    continue
                linear, angular = lead(command, target)
                if linear > max_lead_linear or angular > max_lead_angular:
                    continue  # key held: the command catches up first
                axis, sign = KEYS[key]
                # Steps along x / z of the image, rotation about its depth y through rotation_center (probe frame)
                if axis == "x":
                    delta = tf_transformations.translation_matrix([sign * linear_step, 0.0, 0.0])
                elif axis == "z":
                    delta = tf_transformations.translation_matrix([0.0, 0.0, sign * linear_step])
                else:
                    delta = tf_transformations.rotation_matrix(sign * angular_step, [0.0, 1.0, 0.0], rotation_center)
                target = target @ delta

            # Two cascaded lerp / slerp stages: target -> smoothed -> command
            smoothed = interpolate(smoothed, target, alpha)
            command = interpolate(command, smoothed, alpha, max_linear_vel * dt, max_angular_vel * dt)
            # Depth by the force: probe_interface sets the command along z of the EE to the measured one
            ramp = 1.0 if force_ramp_time <= 0.0 else min(1.0, (time.monotonic() - start) / force_ramp_time)
            publish(command, ramp * contact_force)
            next_step += dt
            time.sleep(max(0.0, next_step - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        if keyboard is not None:
            keyboard.restore()
        # Hold where the robot is, contact force released, z position controlled again
        if measured is not None and rclpy.ok():
            hold = measured.copy()
            publish(hold, None)
            # Again: the two topics are not ordered with each other, the last pose must carry the released force
            time.sleep(0.05)
            publish(hold, None)
            log.info("Holding the measured pose, contact force released")
            time.sleep(0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
