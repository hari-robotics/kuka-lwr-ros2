# this script used to calibrate the ultrasound image frame with respect to the end-effector frame
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from lwr_controllers.msg import PoseRPYStamped
import cv2
from cv_bridge import CvBridge
import numpy as np
import tf_transformations
import yaml
import time

from ultrasound_calibration.probe_calibration import CALIB_MANUAL, PROBE_CALIBRATION

# Landmark position (record_landmark) and calibration result, in config/ of this package
LANDMARK_CONFIG = CALIB_MANUAL
CALIBRATION_OUTPUT = PROBE_CALIBRATION

class UltrasoundImageFrameCalibrationNode(Node):
    def __init__(self):
        super().__init__('ultrasound_image_frame_calibration')

        # we should set the value of this target point (we need mark this point in ultrasound images), unit: mm
        landmark = yaml.safe_load(LANDMARK_CONFIG.read_text())["landmark_position"]
        self.target_point_in_robot_base_frame = np.array([landmark["x"], landmark["y"], landmark["z"], 1.0], dtype=np.float64)
        self.get_logger().info("Landmark position in the robot base frame (mm) from {}: {}".format(
            LANDMARK_CONFIG, self.target_point_in_robot_base_frame[:3]))

        self.bridge = CvBridge()

        # save the end-effector pose and (u,v) pixel coordinates of the clicked point in the US image
        self.p_array = []
        self.q_array = []

        self.end_effector_pose = None

        # Physical size of the full US image (mm); the mm per pixel scale factors are set from the size of the received image
        self.physical_depth, self.physical_width = 40.0, 40.0
        self.height_scale_factor = None
        self.width_scale_factor = None

        end_effector_pose_subscriber = self.create_subscription(PoseRPYStamped, '/cartesian_position/pose/end_effector', self.end_effector_pose_callback, 5)
        us_image_subscriber = self.create_subscription(Image, '/us_image', self.us_image_callback, 5)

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
        height, width = us_image.shape[:2]
        self.height_scale_factor = self.physical_depth / height
        self.width_scale_factor = self.physical_width / width

        # print("Scale factors: height_scale_factor = {}, width_scale_factor = {}".format(self.height_scale_factor, self.width_scale_factor))

        cv2.imshow(self.window_name, us_image)
        cv2.waitKey(1) # during this interval, cv2 will go to the operating system to check if there is any mouse click event, and if so, it will call the mouse_click_callback function

        return

    def mouse_click_callback(self, event, u, v, flags, param):
        # when the left mouse button is clicked, record the pixel coordinates (u,v) of the clicked point
        if event == cv2.EVENT_LBUTTONDOWN:
            if self.end_effector_pose is None:
                self.get_logger().warn("No end-effector pose received yet, click ignored")
                return

            # u is the column index, v is the row index
            p_i = np.array([u * self.width_scale_factor, v * self.height_scale_factor, 0.0], dtype=np.float64) # convert pixel coordinates to physical coordinates in the US image frame
            self.p_array.append(p_i)

            # convert the end-effector pose to a transformation matrix
            end_effector_to_robot_base = self.pose_rpy_stamped_to_transformation_matrix(self.end_effector_pose)
            q_i = (np.linalg.inv(end_effector_to_robot_base) @ self.target_point_in_robot_base_frame)[:3]
            self.q_array.append(q_i)

            self.get_logger().info("The pixel coordinates of the clicked point in the US image: (u,v) = ({}, {}) recorded.".format(u, v))
            self.us_image_frame_computation()

            return

    def us_image_frame_computation(self):
        """ compute the transformation matrix from the ultrasound image frame to the end-effector frame based on the recorded data """
        if len(self.p_array) != len(self.q_array):
            self.get_logger().error("The length of two arrays not equal!!!")
            return

        p_mean = np.mean(self.p_array, axis=0)
        q_mean = np.mean(self.q_array, axis=0)

        p_array = np.array(self.p_array) - p_mean
        q_array = np.array(self.q_array) - q_mean

        C = sum([np.outer(p_i, q_i) for p_i, q_i in zip(p_array, q_array)])
        U, Sigma, Vt = np.linalg.svd(C)

        Q = np.array([[1, 0, 0],
                      [0, 1, 0],
                      [0, 0, np.linalg.det(Vt.T @ U.T)]])
        
        R = Vt.T @ Q @ U.T
        t = q_mean - R @ p_mean

        probe_frame_to_ee_frame = np.eye(4, dtype=np.float64)
        probe_frame_to_ee_frame[:3, :3] = R
        probe_frame_to_ee_frame[:3, 3] = t

        # Sigma = [sigma_0; sigma_1; sigma_2], sigma_2 == 0 is already known. we should guarantee that sigma_0 and sigma_1 are not too small.
        print("Singular values of C:\n", Sigma)
        print("Transformation matrix of probe frame with respect to end effector frame:\n", probe_frame_to_ee_frame)

        # The image points lie on a plane, so at least 3 non collinear clicks are needed for a meaningful result
        if len(self.p_array) >= 3:
            self.export_calibration(probe_frame_to_ee_frame, Sigma)


    def export_calibration(self, probe_frame_to_ee_frame, Sigma):
        """ write the transformation matrix to CALIBRATION_OUTPUT, overwritten at every new click so it holds the latest result """
        result = {
            # ultrasound image frame with respect to the end-effector frame, translation in mm
            "probe_frame_to_ee_frame": [[float(v) for v in row] for row in probe_frame_to_ee_frame],
        }
        # Calibration details only as comments, the file holds just the transformation
        header = ("# AUTOGENERATED by ultrasound_calibration/us_image_frame_calibration.py, do not edit by hand:\n"
                  "# it is overwritten by the next calibration\n"
                  "# generated_at: {}\n"
                  "# num_points: {}\n"
                  "# singular_values: {}\n"
                  "# probe_frame_to_ee_frame: ultrasound image frame with respect to the end-effector frame, translation in mm\n"
                  ).format(time.strftime("%Y-%m-%d %H:%M:%S"), len(self.p_array), [float(s) for s in Sigma])
        CALIBRATION_OUTPUT.write_text(header + yaml.safe_dump(result, sort_keys=False, default_flow_style=None))
        self.get_logger().info("Calibration with {} points written to {}".format(len(self.p_array), CALIBRATION_OUTPUT))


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
        rclpy.shutdown()

if __name__ == '__main__':
    main()