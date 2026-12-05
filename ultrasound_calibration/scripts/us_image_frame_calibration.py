# this script used to calibrate the ultrasound image frame with respect to the end-effector frame
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from lwr_controllers.msg import PoseRPYStamped
import cv2
from cv_bridge import CvBridge
import numpy as np
import tf_transformations
import yaml
import time
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ultrasound_calibration.probe_calibration import CALIB_MANUAL, PROBE_CALIBRATION

# Unknowns: rotation (3), translation (3), sx, sy: at least 4 clicks (3 clicks fit any data exactly)
MIN_POINTS = 4

# Landmark position (record_landmark) and calibration result, in config/ of this package
LANDMARK_CONFIG = CALIB_MANUAL
CALIBRATION_OUTPUT = PROBE_CALIBRATION

def estimate_calibration(uv, q):
    """
    Joint estimate of the probe calibration and the pixel spacing from the clicked pixels and the landmark:
    q_i = R @ (sx * u_i, sy * v_i, 0) + t, least squares over R, t, sx, sy.

    uv: [N, 2] clicked pixels (u column, v row); q: [N, 3] landmark in the end-effector frame [mm].
    Returns (T_P_to_E [4, 4] (translation in mm), sx, sy [mm/pixel], residuals [N] [mm]).
    """
    uv, q = np.asarray(uv, dtype=np.float64), np.asarray(q, dtype=np.float64)

    # Linear initial guess: q_i = a1 u_i + a2 v_i + t, with a1 = sx r1, a2 = sy r2 (r1, r2: x, y axes of P in E)
    design = np.column_stack([uv, np.ones(len(uv))])
    A, *_ = np.linalg.lstsq(design, q, rcond=None)  # rows a1, a2, t
    a1, a2, t0 = A
    sx0, sy0 = np.linalg.norm(a1), np.linalg.norm(a2)
    r1, r2 = a1 / sx0, a2 / sy0
    U, _, Vt = np.linalg.svd(np.column_stack([r1, r2, np.cross(r1, r2)]))  # nearest rotation
    R0 = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt

    def residual(x):
        R = Rotation.from_rotvec(x[:3]).as_matrix()
        p = np.column_stack([x[6] * uv[:, 0], x[7] * uv[:, 1], np.zeros(len(uv))])
        return (p @ R.T + x[3:6] - q).ravel()

    x0 = np.concatenate([Rotation.from_matrix(R0).as_rotvec(), t0, [sx0, sy0]])
    x = least_squares(residual, x0, method="lm").x

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
    T[:3, 3] = x[3:6]
    residuals = np.linalg.norm(residual(x).reshape(-1, 3), axis=1)
    return T, float(x[6]), float(x[7]), residuals


def estimate_calibration_with_landmark(uv, ee_poses, landmark0, init, sigma_click=0.5, sigma_landmark=50.0):
    """
    Joint estimate of the probe calibration, the pixel spacing and the landmark position L in the base frame:
    T_E_i @ (R @ (sx * u_i, sy * v_i, 0) + t) = L, least squares over R, t, sx, sy, L. The recorded landmark
    landmark0 is a weak prior (std sigma_landmark [mm], against sigma_click [mm] for a click): L is only determined by
    the data if the probe orientation varies, otherwise it stays near landmark0.

    uv: [N, 2] clicked pixels; ee_poses: [N, 4, 4] end-effector poses in the base frame (translation in mm);
    landmark0: [3] recorded landmark [mm]; init: (T_P_to_E, sx, sy) initial guess (estimate_calibration).
    Returns (T_P_to_E [4, 4], sx, sy, L [3] [mm], residuals [N] [mm], in the base frame).
    """
    uv, ee_poses = np.asarray(uv, dtype=np.float64), np.asarray(ee_poses, dtype=np.float64)
    landmark0 = np.asarray(landmark0, dtype=np.float64)

    def points(x):
        R = Rotation.from_rotvec(x[:3]).as_matrix()
        p = np.column_stack([x[6] * uv[:, 0], x[7] * uv[:, 1], np.zeros(len(uv))])
        in_ee = p @ R.T + x[3:6]
        return np.einsum("nij,nj->ni", ee_poses[:, :3, :3], in_ee) + ee_poses[:, :3, 3]  # in the base frame

    def residual(x):
        data = (points(x) - x[8:11]).ravel() / sigma_click
        prior = (x[8:11] - landmark0) / sigma_landmark
        return np.concatenate([data, prior])

    T0, sx0, sy0 = init
    x0 = np.concatenate([Rotation.from_matrix(T0[:3, :3]).as_rotvec(), T0[:3, 3], [sx0, sy0], landmark0])
    x = least_squares(residual, x0, method="lm").x

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
    T[:3, 3] = x[3:6]
    residuals = np.linalg.norm(points(x) - x[8:11], axis=1)
    return T, float(x[6]), float(x[7]), x[8:11].copy(), residuals


def orientation_spread(ee_poses):
    """ largest rotation angle [deg] between the end-effector orientations, with respect to their mean """
    rotations = Rotation.from_matrix(np.asarray(ee_poses)[:, :3, :3])
    return float(np.degrees((rotations * rotations.mean().inv()).magnitude().max()))


class UltrasoundImageFrameCalibrationNode(Node):
    def __init__(self):
        super().__init__('ultrasound_image_frame_calibration')

        # we should set the value of this target point (we need mark this point in ultrasound images), unit: mm
        landmark = yaml.safe_load(LANDMARK_CONFIG.read_text())["landmark_position"]
        self.target_point_in_robot_base_frame = np.array([landmark["x"], landmark["y"], landmark["z"], 1.0], dtype=np.float64)
        self.get_logger().info("Landmark position in the robot base frame (mm) from {}: {}".format(
            LANDMARK_CONFIG, self.target_point_in_robot_base_frame[:3]))
        # The landmark is estimated with the calibration, the recorded one is a prior of this std [mm]
        self.landmark_prior_std = float(self.declare_parameter("landmark_prior_std", 50.0).value)
        self.ee_poses = []  # end-effector pose in the base frame at each click [4, 4], mm

        self.bridge = CvBridge()

        # save the end-effector pose and (u,v) pixel coordinates of the clicked point in the US image
        self.p_array = []
        self.q_array = []

        self.end_effector_pose = None

        end_effector_pose_subscriber = self.create_subscription(PoseRPYStamped, '/cartesian_position/pose/end_effector', self.end_effector_pose_callback, 5)
        us_image_subscriber = self.create_subscription(Image, '/us_image', self.us_image_callback, 5)

        # Every new calibration is broadcast on /tf_static as ee_frame -> probe_frame (the frames of probe_interface),
        # the landmark as base_frame -> landmark_frame, to check the calibration in RViz: the landmark seen in the
        # image plane (x-y of the probe frame) should lie at the landmark frame
        self.base_frame = self.declare_parameter("base_frame", "lwr_base_link").value
        self.ee_frame = self.declare_parameter("ee_frame", "lwr_7_link").value
        self.probe_frame = self.declare_parameter("probe_frame", "probe").value
        self.landmark_frame = self.declare_parameter("landmark_frame", "landmark").value
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        # Humble rclpy: each sendTransform replaces the latched /tf_static message, so every send carries them all
        self.static_transforms = {}  # child frame -> TransformStamped
        landmark_transform = np.eye(4, dtype=np.float64)
        landmark_transform[:3, 3] = self.target_point_in_robot_base_frame[:3]
        self.broadcast_transform(landmark_transform, self.base_frame, self.landmark_frame)

        self.window_name = "Ultrasound Image Visualization"
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_click_callback)


    def end_effector_pose_callback(self, msg: PoseRPYStamped):
        # Extract the end-effector pose from the message
        self.end_effector_pose = msg
        return
    
    def us_image_callback(self, msg: Image):
        # ---- US image (BGR), used in full ----
        us_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        cv2.imshow(self.window_name, us_image)
        cv2.waitKey(1) # during this interval, cv2 will go to the operating system to check if there is any mouse click event, and if so, it will call the mouse_click_callback function

        return

    def mouse_click_callback(self, event, u, v, flags, param):
        # when the left mouse button is clicked, record the pixel coordinates (u,v) of the clicked point
        if event == cv2.EVENT_LBUTTONDOWN:
            if self.end_effector_pose is None:
                self.get_logger().warn("No end-effector pose received yet, click ignored")
                return

            # u is the column index, v is the row index (pixels; the mm per pixel scale is estimated with the calibration)
            self.p_array.append(np.array([u, v], dtype=np.float64))

            # convert the end-effector pose to a transformation matrix
            end_effector_to_robot_base = self.pose_rpy_stamped_to_transformation_matrix(self.end_effector_pose)
            q_i = (np.linalg.inv(end_effector_to_robot_base) @ self.target_point_in_robot_base_frame)[:3]
            self.q_array.append(q_i)
            self.ee_poses.append(end_effector_to_robot_base)

            self.get_logger().info("The pixel coordinates of the clicked point in the US image: (u,v) = ({}, {}) recorded.".format(u, v))
            self.us_image_frame_computation()

            return

    def us_image_frame_computation(self):
        """ joint estimate of the transformation from the ultrasound image frame to the end-effector frame and of the
        pixel spacing (sx, sy) from the recorded data """
        if len(self.p_array) != len(self.q_array):
            self.get_logger().error("The length of two arrays not equal!!!")
            return
        if len(self.p_array) < MIN_POINTS:
            self.get_logger().info("{} / {} points before the first estimate".format(len(self.p_array), MIN_POINTS))
            return

        # Landmark fixed at the recorded position (initial guess), then landmark estimated too
        fixed = estimate_calibration(self.p_array, self.q_array)
        rms_fixed = float(np.sqrt(np.mean(np.square(fixed[3]))))
        probe_frame_to_ee_frame, sx, sy, landmark, residuals = estimate_calibration_with_landmark(
            self.p_array, self.ee_poses, self.target_point_in_robot_base_frame[:3], fixed[:3],
            sigma_landmark=self.landmark_prior_std)
        spread = orientation_spread(self.ee_poses)

        # Spread of the data: singular values of the cross-covariance of the image points (mm) and the landmark in the
        # end-effector frame; sigma_2 == 0 (planar image points), sigma_0 and sigma_1 should not be too small
        p = np.array(self.p_array) * [sx, sy]
        p = np.column_stack([p, np.zeros(len(p))])
        C = (p - p.mean(axis=0)).T @ (np.array(self.q_array) - np.mean(self.q_array, axis=0))
        Sigma = np.linalg.svd(C, compute_uv=False)
        rms = float(np.sqrt(np.mean(np.square(residuals))))
        landmark_offset = landmark - self.target_point_in_robot_base_frame[:3]

        print("Singular values of C:\n", Sigma)
        print("Orientation spread of the clicks: {:.1f} deg{}".format(
            spread, "" if spread >= 20.0 else " (< 20 deg: the landmark is hardly determined, it stays near the recorded one)"))
        print("Residual RMS (mm): landmark fixed = {:.3f}, landmark estimated = {:.3f}, max = {:.3f} (point {})".format(
            rms_fixed, rms, float(residuals.max()), int(residuals.argmax())))
        print("Landmark (mm): estimated {}, offset to the recorded {} (|offset| = {:.2f})".format(
            np.round(landmark, 2), np.round(landmark_offset, 2), float(np.linalg.norm(landmark_offset))))
        print("Pixel spacing (mm/pixel): sx = {:.5f}, sy = {:.5f}".format(sx, sy))
        print("Transformation matrix of probe frame with respect to end effector frame:\n", probe_frame_to_ee_frame)

        self.export_calibration(probe_frame_to_ee_frame, sx, sy, landmark, Sigma, rms)
        self.broadcast_transform(probe_frame_to_ee_frame, self.ee_frame, self.probe_frame)
        landmark_transform = np.eye(4, dtype=np.float64)
        landmark_transform[:3, 3] = landmark
        self.broadcast_transform(landmark_transform, self.base_frame, self.landmark_frame + "_estimated")


    def export_calibration(self, probe_frame_to_ee_frame, sx, sy, landmark, Sigma, rms):
        """ write the transformation matrix and the pixel spacing to CALIBRATION_OUTPUT, overwritten at every new click
        so it holds the latest result """
        result = {
            # ultrasound image frame with respect to the end-effector frame, translation in mm
            "probe_frame_to_ee_frame": [[float(v) for v in row] for row in probe_frame_to_ee_frame],
            # mm per pixel of /us_image: pixel (u, v) is the point (sx * u, sy * v, 0) of the probe frame
            "pixel_spacing": [float(sx), float(sy)],
            # landmark in the base frame estimated with the calibration [mm] (recorded one: config/calib_manual.yaml)
            "landmark_estimated": [float(v) for v in landmark],
        }
        # Calibration details only as comments
        header = ("# AUTOGENERATED by ultrasound_calibration/us_image_frame_calibration.py, do not edit by hand:\n"
                  "# it is overwritten by the next calibration\n"
                  "# generated_at: {}\n"
                  "# num_points: {}\n"
                  "# singular_values: {}\n"
                  "# rms_residual: {}\n"
                  "# probe_frame_to_ee_frame: ultrasound image frame with respect to the end-effector frame, translation in mm\n"
                  "# pixel_spacing: [sx, sy] mm per pixel of /us_image (valid for its current resolution and depth)\n"
                  "# landmark_estimated: landmark in the base frame estimated with the calibration, mm\n"
                  ).format(time.strftime("%Y-%m-%d %H:%M:%S"), len(self.p_array), [float(s) for s in Sigma], rms)
        CALIBRATION_OUTPUT.write_text(header + yaml.safe_dump(result, sort_keys=False, default_flow_style=None))
        self.get_logger().info("Calibration with {} points written to {}".format(len(self.p_array), CALIBRATION_OUTPUT))


    def broadcast_transform(self, transformation_matrix, parent_frame, child_frame):
        """ transformation matrix (translation in mm) -> /tf_static parent_frame -> child_frame, replacing the previous
        transform of child_frame (the other frames sent again with it) """
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = parent_frame, child_frame
        t, q = transform.transform.translation, transform.transform.rotation
        t.x, t.y, t.z = (float(v) / 1000.0 for v in transformation_matrix[:3, 3])
        q.x, q.y, q.z, q.w = (float(v) for v in tf_transformations.quaternion_from_matrix(transformation_matrix))
        self.static_transforms[child_frame] = transform
        self.tf_broadcaster.sendTransform(list(self.static_transforms.values()))
        self.get_logger().info("Broadcast on /tf_static: {} -> {}".format(parent_frame, child_frame))


    def pose_rpy_stamped_to_transformation_matrix(self, pose_rpy_stamped):
        """ PoseRPYStamped (lwr_7_link in lwr_base_link, from cartesian_position_node) -> transformation matrix, translation in mm """
        position = pose_rpy_stamped.pose.position
        orientation = pose_rpy_stamped.pose.orientation
        # "sxyz": rotations about the fixed axes x (roll), y (pitch), z (yaw), R = Rz(yaw) * Ry(pitch) * Rx(roll),
        # the convention of KDL::Rotation::GetRPY used by cartesian_position_node
        transformation_matrix = tf_transformations.euler_matrix(orientation.roll, orientation.pitch, orientation.yaw, "sxyz")
        transformation_matrix[:3, 3] = np.array([position.x, position.y, position.z], dtype=np.float64) * 1000.0
        return transformation_matrix


    def destroy_node(self):
        cv2.destroyAllWindows()
        #self.us_image_frame_computation()

        super().destroy_node()
        return



def main():
    rclpy.init()
    node = UltrasoundImageFrameCalibrationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()