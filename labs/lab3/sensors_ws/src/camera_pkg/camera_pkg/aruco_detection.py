import numpy as np
import json
import cv2
from pathlib import Path
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from camera_pkg.math_utils import rot_to_quat
from visualization_msgs.msg import Marker
from ament_index_python.packages import get_package_share_directory

class ArucoDetector(Node):
    def __init__(self):
        super().__init__("aruco_detector")

        self.bridge = CvBridge()
        self.declare_parameter("camera_params_num", 1)
        self.declare_parameter("marker_length", 0.10)
        self.declare_parameter("smoothing", True)
        self.declare_parameter("alpha", 0.3)

        camera_params_num = self.get_parameter("camera_params_num").value
        marker_length = self.get_parameter("marker_length").value
        alpha = self.get_parameter("alpha").value
        if marker_length <= 0.0:
            raise ValueError("marker_length must be greater than zero")
        if not 0.0 <= alpha <= 1.0:
            raise ValueError("alpha must be between 0.0 and 1.0")

        # Create subscriber
        self.image_subscriber = self.create_subscription(
            Image, "/image_raw", self.image_callback, 10
        )

        # Create publisher
        self.marker_publisher = self.create_publisher(Marker, "/marker", 10)
        
        self.tf_broadcaster = TransformBroadcaster(self)

        # Aruco dictionary + parameters
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.aruco_detector = cv2.aruco.ArucoDetector(
                self.aruco_dict, self.aruco_params
            )
        else:
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.aruco_detector = None

        # Load JSON file
        params_path = (
            Path(get_package_share_directory("camera_pkg"))
            / "camera_params.json"
        )
        with params_path.open("r", encoding="utf-8") as f:
            data = json.load(f)

        # Input your camera number
        camera_parameters = data.get("camera_parameters", {})
        if str(camera_params_num) not in camera_parameters:
            available = ", ".join(sorted(camera_parameters)) or "none"
            raise ValueError(
                f"Camera calibration {camera_params_num!r} was not found. "
                f"Available calibration IDs: {available}"
            )

        calibration = camera_parameters[str(camera_params_num)]
        self.camera_matrix = np.asarray(calibration["camera_matrix"], dtype=float)
        self.dist_coeffs = np.asarray(calibration["dist_coeffs"], dtype=float)
        if self.camera_matrix.shape != (3, 3) or self.dist_coeffs.size == 0:
            raise ValueError(
                f"Camera calibration {camera_params_num!r} has invalid matrix "
                "or distortion coefficients"
            )

        self.marker_length = float(marker_length)

        # Smoothing state
        self.filtered_tvec = None
        self.filtered_q = None

    def image_callback(self, msg: Image):
        """
        This method is called whenever the subscriber receives a new image.
        Convert it to CV Image frame and try to detect an aruco marker.
        """

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        self.detect_aruco(frame, msg.header)
    
    def filter_pose(self, tvec: np.ndarray, q: np.ndarray):
        """
        Apply exponential moving average to translation and quaternion.
        tvec: shape (3,)
        q:    shape (4,) [x, y, z, w]
        """

        use_smoothing = self.get_parameter("smoothing").get_parameter_value().bool_value
        alpha = self.get_parameter("alpha").get_parameter_value().double_value

        if not use_smoothing:
            # Do not apply filter
            return tvec, q
        
        # Initialize the first time
        if self.filtered_tvec is None or self.filtered_q is None:
            self.filtered_tvec = tvec.copy()
            self.filtered_q = q.copy()
            return tvec, q
        
        # Exponential moving average
        if np.dot(self.filtered_q, q) < 0.0:
            q = -q
        self.filtered_tvec = (1. - alpha) * self.filtered_tvec + alpha * tvec
        self.filtered_q = (1.0 - alpha) * self.filtered_q + alpha * q

        # Renormalize quaternion
        self.filtered_q = self.filtered_q / np.linalg.norm(self.filtered_q)

        return self.filtered_tvec, self.filtered_q
    
    def detect_aruco(self, frame, header):
        """
        Detects ArUco markers in the given image frame, estimates the 3D pose
        (rotation and translation) of the first detected marker relative to the
        camera frame, and publishes the corresponding TF transform.
        """

        if self.aruco_detector is not None:
            corners, ids, _ = self.aruco_detector.detectMarkers(frame)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                frame, self.aruco_dict, parameters=self.aruco_params
            )

        if ids is not None:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, self.marker_length,
                self.camera_matrix, self.dist_coeffs
            )

            # First detected aruco marker pose
            tvec = tvecs[0][0]
            rvec = rvecs[0][0]

            # Calculate rotation matrix and convert to quaternion
            R, _ = cv2.Rodrigues(rvec)
            q = rot_to_quat(R)

            # Apply filter
            tvec, q = self.filter_pose(tvec, q)

            # Construct message
            t = TransformStamped()
            t.header = header
            t.header.stamp = header.stamp
            t.child_frame_id = "aruco_marker"

            # Put spatial info in message
            t.transform.translation.x = float(tvec[0])
            t.transform.translation.y = float(tvec[1])
            t.transform.translation.z = float(tvec[2])
            t.transform.rotation.x = float(q[0])
            t.transform.rotation.y = float(q[1])
            t.transform.rotation.z = float(q[2])
            t.transform.rotation.w = float(q[3])

            # Publish message to /tf
            self.tf_broadcaster.sendTransform(t)

            # Create the marker message
            marker = Marker()
            marker.header.stamp = t.header.stamp
            marker.header.frame_id = t.header.frame_id

            marker.ns = "aruco_board"
            marker.id = 0
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            # Marker pose in camera frame
            marker.pose.position.x = float(tvec[0])
            marker.pose.position.y = float(tvec[1])
            marker.pose.position.z = float(tvec[2])
            marker.pose.orientation.x = float(q[0])
            marker.pose.orientation.y = float(q[1])
            marker.pose.orientation.z = float(q[2])
            marker.pose.orientation.w = float(q[3])

            
            # Marker size
            marker.scale.x = self.marker_length
            marker.scale.y = self.marker_length
            marker.scale.z = 0.001

            # Marker colour
            marker.color.r = 0.8
            marker.color.g = 0.8
            marker.color.b = 0.8
            marker.color.a = 1.0

            self.marker_publisher.publish(marker)
        else:
            self.filtered_tvec = None
            self.filtered_q = None
            marker = Marker()
            marker.header = header
            marker.ns = "aruco_board"
            marker.id = 0
            marker.action = Marker.DELETE
            self.marker_publisher.publish(marker)


def main(args = None):
    node = None
    try:
        rclpy.init(args = args)
        node = ArucoDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()