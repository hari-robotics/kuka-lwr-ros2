# this script used to validate the ultrasound image calibration: it shows the position in the robot base frame of the point clicked in the ultrasound image
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from lwr_controllers.msg import PoseRPYStamped
import cv2
from cv_bridge import CvBridge
import numpy as np
import yaml

from ultrasound_calibration.probe_calibration import CALIB_MANUAL, PROBE_CALIBRATION, load_pixel_spacing
import tf_transformations

# Landmark position (record_landmark) and calibration result, in config/ of this package
LANDMARK_CONFIG = CALIB_MANUAL
CALIBRATION_OUTPUT = PROBE_CALIBRATION

class UltrasoundImageFrameValidationNode(Node):
    def __init__(self):
        super().__init__('ultrasound_image_frame_validation')

        # ultrasound image frame with respect to the end-effector frame, translation in mm
        self.probe_frame_to_ee_frame = np.array(yaml.safe_load(CALIBRATION_OUTPUT.read_text())["probe_frame_to_ee_frame"], dtype=np.float64)
        # mm per pixel, estimated with the calibration
        self.sx, self.sy = load_pixel_spacing(CALIBRATION_OUTPUT)
        self.get_logger().info("Calibration loaded from {}:\n{}\npixel spacing (mm/pixel): sx = {}, sy = {}".format(
            CALIBRATION_OUTPUT, self.probe_frame_to_ee_frame, self.sx, self.sy))
        # landmark estimated with the calibration (None for a calibration without it)
        estimated = yaml.safe_load(CALIBRATION_OUTPUT.read_text()).get("landmark_estimated")
        self.landmark_estimated = None if estimated is None else np.array(estimated, dtype=np.float64)
        self.get_logger().info("Estimated landmark (mm): {}".format(self.landmark_estimated))

        # actual position of the landmark, compared with the clicked points, unit: mm
        landmark = yaml.safe_load(LANDMARK_CONFIG.read_text())["landmark_position"]
        self.target_point_in_robot_base_frame = np.array([landmark["x"], landmark["y"], landmark["z"]], dtype=np.float64)
        self.get_logger().info("Landmark position in the robot base frame (mm) from {}: {}".format(
            LANDMARK_CONFIG, self.target_point_in_robot_base_frame))

        self.bridge = CvBridge()

        self.end_effector_pose = None

        # Last clicked pixel (u,v) and its position in the robot base frame (mm)
        self.clicked_pixel = None
        self.clicked_point_in_robot_base_frame = None

        end_effector_pose_subscriber = self.create_subscription(PoseRPYStamped, '/cartesian_position/pose/end_effector', self.end_effector_pose_callback, 5)
        us_image_subscriber = self.create_subscription(Image, '/us_image', self.us_image_callback, 5)

        self.window_name = "Ultrasound Image Validation"
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_click_callback)


    def end_effector_pose_callback(self, msg: PoseRPYStamped):
        # Extract the end-effector pose from the message
        self.end_effector_pose = msg
        return

    def us_image_callback(self, msg: Image):
        # ---- US image (BGR), used in full ----
        us_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        if self.clicked_pixel is not None:
            x, y, z = self.clicked_point_in_robot_base_frame
            cv2.drawMarker(us_image, self.clicked_pixel, (0, 255, 0), cv2.MARKER_CROSS, 20, 1)
            cv2.putText(us_image, "x={:.1f} y={:.1f} z={:.1f} mm".format(x, y, z), (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        cv2.imshow(self.window_name, us_image)
        cv2.waitKey(1) # during this interval, cv2 will go to the operating system to check if there is any mouse click event, and if so, it will call the mouse_click_callback function

        return

    def mouse_click_callback(self, event, u, v, flags, param):
        # when the left mouse button is clicked, compute the position of the clicked point (u,v) in the robot base frame
        if event == cv2.EVENT_LBUTTONDOWN:
            if self.end_effector_pose is None:
                self.get_logger().warn("No end-effector pose received yet, click ignored")
                return

            # u is the column index, v is the row index
            p_i = np.array([u * self.sx, v * self.sy, 0.0, 1.0], dtype=np.float64) # convert pixel coordinates to physical coordinates in the US image frame

            end_effector_to_robot_base = self.pose_rpy_stamped_to_transformation_matrix(self.end_effector_pose)
            self.clicked_point_in_robot_base_frame = (end_effector_to_robot_base @ self.probe_frame_to_ee_frame @ p_i)[:3]
            self.clicked_pixel = (u, v)

            self.get_logger().info("Clicked point (u,v) = ({}, {}), position in the robot base frame (mm): {}".format(
                u, v, np.round(self.clicked_point_in_robot_base_frame, 3)))

            # RMSE of this click over the x, y, z components of its error to the landmark
            error = self.clicked_point_in_robot_base_frame - self.target_point_in_robot_base_frame
            rmse = np.sqrt(np.mean(np.square(error)))
            self.get_logger().info("Error to the recorded landmark (mm): {}, xyz RMSE = {:.3f}, |error| = {:.3f}".format(
                np.round(error, 3), rmse, float(np.linalg.norm(error))))
            if self.landmark_estimated is not None:
                error = self.clicked_point_in_robot_base_frame - self.landmark_estimated
                self.get_logger().info("Error to the estimated landmark (mm): {}, xyz RMSE = {:.3f}, |error| = {:.3f}".format(
                    np.round(error, 3), float(np.sqrt(np.mean(np.square(error)))), float(np.linalg.norm(error))))

            return

    def pose_rpy_stamped_to_transformation_matrix(self, pose_rpy_stamped):
        """ PoseRPYStamped (lwr_7_link in lwr_base_link, from cartesian_position_node) -> transformation matrix, translation in mm """
        position = pose_rpy_stamped.pose.position
        orientation = pose_rpy_stamped.pose.orientation
        # "sxyz": R = Rz(yaw) * Ry(pitch) * Rx(roll), as KDL::Rotation::GetRPY
        transformation_matrix = tf_transformations.euler_matrix(orientation.roll, orientation.pitch, orientation.yaw, "sxyz")
        transformation_matrix[:3, 3] = np.array([position.x, position.y, position.z], dtype=np.float64) * 1000.0
        return transformation_matrix


    def destroy_node(self):
        cv2.destroyAllWindows()

        super().destroy_node()
        return



def main():
    rclpy.init()
    node = UltrasoundImageFrameValidationNode()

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
