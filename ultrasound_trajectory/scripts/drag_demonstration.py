#!/usr/bin/env python3
import rclpy
import time
import threading
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Point
from lwr_controllers.msg import PoseRPYStamped
from lwr_controllers.msg import CartesianImpedancePoint
from lwr_controllers.msg import Stiffness
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Wrench

# ---------------- Settings (defaults, overridable with --ros-args -p ...) ----------------
# Draggable axes of the tool frame (True: can be dragged, False: locked)
DRAG_DEFAULT = {'x': True, 'y': True, 'z': True, 'rx': True, 'ry': True, 'rz': True}
# Stiffness of a locked axis, as a fraction of MAX_STIFFNESS
LOCKED_STIFFNESS_RATIO = 0.9

# Axes of the KRC Cartesian impedance, expressed in the #TOOL frame (here the flange, tool data zero)
AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')
# FRI Cartesian stiffness limits: 5000 N/m, 300 Nm/rad
MAX_STIFFNESS = {'x': 5000.0, 'y': 5000.0, 'z': 5000.0, 'rx': 300.0, 'ry': 300.0, 'rz': 300.0}
# Stiffness of a draggable axis
DRAG_STIFFNESS = {'x': 20.0, 'y': 20.0, 'z': 20.0, 'rx': 20.0, 'ry': 20.0, 'rz': 0.1}
# ------------------------------------------------------------------------------------------

ee_position = None
ee_orientation = None

def get_ee_position(data: PoseRPYStamped):
    global ee_position, ee_orientation
    ee_position = data.pose.position
    ee_orientation = data.pose.orientation



def current_pose():
    p = np.array([ee_position.x, ee_position.y, ee_position.z])
    # roll/pitch/yaw are sxyz (tf.transformations convention): R = Rz(yaw) Ry(pitch) Rx(roll)
    R = Rotation.from_euler('xyz', [ee_orientation.roll, ee_orientation.pitch, ee_orientation.yaw])
    return p, R


def follow_free_axes(p_ref, R_ref, p, R, free):
    """Move the reference with the current pose along the draggable axes only.

    The deviation of the current pose from the reference is taken in the reference (tool) frame and the
    components of the locked axes are dropped, so the reference of a locked axis does not move."""
    dp = R_ref.inv().apply(p - p_ref) * free[:3]
    dw = (R_ref.inv() * R).as_rotvec() * free[3:]
    return p_ref + R_ref.apply(dp), R_ref * Rotation.from_rotvec(dw)


def spin(node):
    # Ctrl-C / SIGTERM shut the context down under the spinning executor
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main():
   global ee_position
   global ee_orientation
   # --------------Initialization, subscribers and publisher, rate -------------------------------------------
   # Init the node
   # Only SIGINT: on SIGTERM rclpy would shut down the context and leave rate.sleep() blocked forever
   rclpy.init(signal_handler_options=SignalHandlerOptions.SIGINT)
   node = rclpy.create_node('Cartesian_trajectory')
   # Subscriber: reads the current pose of the robot
   sub1 = node.create_subscription(PoseRPYStamped, '/cartesian_position/pose/end_effector', get_ee_position, 10)


   # Publisher for the reference
   pub = node.create_publisher(CartesianImpedancePoint, '/lwr/cartesian_impedance_controller/command', 10)
   # ROS 2: callbacks and Rate need the node spun in another thread; the loop below stays as in ROS 1
   spin_thread = threading.Thread(target=spin, args=(node,), daemon=True)
   spin_thread.start()
   time.sleep(1)

   # Define the node execution frequency
   rate = node.create_rate(100)

   # Switches, one per axis of the tool frame; can be changed while running, e.g.
   #   ros2 param set /Cartesian_trajectory drag_z false
   # A locked axis holds its reference with locked_stiffness_ratio of the maximum stiffness.
   for axis in AXES:
       node.declare_parameter('drag_' + axis, DRAG_DEFAULT[axis])
   node.declare_parameter('locked_stiffness_ratio', LOCKED_STIFFNESS_RATIO)

   pose = Pose()
   stiffness = Stiffness()
   damping = Stiffness()
   wrench = Wrench()
   reference = CartesianImpedancePoint()

   #d = [0.8, 0.8, 0.8, 0.8, 0.8, 0.8]
   damping.x = 0.8
   damping.y = 0.8
   damping.z = 0.8
   damping.rx = 0.8
   damping.ry = 0.8
   damping.rz = 0.7

      # wrench
   wrench.force.x = 0.0
   wrench.force.y = 0.0
   wrench.force.z = 0.0
   wrench.torque.x = 0.0
   wrench.torque.y = 0.0
   wrench.torque.z = 0.0

   try:
    # Without a pose the first command would be invalid (ROS 1 crashed with NameError here)
    while rclpy.ok() and ee_position is None:
     node.get_logger().info('Waiting for /cartesian_position/pose/end_effector ...', throttle_duration_sec=2.0)
     rate.sleep()

    # Reference held by the controller; it starts at the current pose
    p_ref, R_ref = current_pose()
    last_free = None
    while rclpy.ok():
     free = np.array([node.get_parameter('drag_' + a).value for a in AXES], dtype=float)
     ratio = float(node.get_parameter('locked_stiffness_ratio').value)
     if last_free is None or not np.array_equal(free, last_free):
      node.get_logger().info('draggable: [%s], locked: [%s] (%.0f%% of max stiffness)' % (
          ', '.join(a for a, f in zip(AXES, free) if f),
          ', '.join(a for a, f in zip(AXES, free) if not f), ratio * 100))
      last_free = free

     # rclpy float64 fields reject int
     for axis, f in zip(AXES, free):
      setattr(stiffness, axis, float(DRAG_STIFFNESS[axis] if f else ratio * MAX_STIFFNESS[axis]))

     p, R = current_pose()
     p_ref, R_ref = follow_free_axes(p_ref, R_ref, p, R, free)

     # PoseRPY.position is a Vector3; rclpy requires a Point for Pose.position
     pose.position = Point(x=float(p_ref[0]), y=float(p_ref[1]), z=float(p_ref[2]))
     quaternion = R_ref.as_quat()   # [x, y, z, w]
     pose.orientation.x = float(quaternion[0])
     pose.orientation.y = float(quaternion[1])
     pose.orientation.z = float(quaternion[2])
     pose.orientation.w = float(quaternion[3])
     reference.x_fri = pose
     reference.k_fri = stiffness
     reference.d_fri = damping
     reference.f_fri = wrench
     pub.publish(reference)
     rate.sleep()
   except KeyboardInterrupt:
    pass
   finally:
    node.destroy_node()
    if rclpy.ok():
     rclpy.shutdown()


if __name__ == '__main__':
    main()
