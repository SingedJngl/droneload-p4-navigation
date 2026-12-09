#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from sensor_msgs.msg import CameraInfo

from cv_bridge import CvBridge


class ArucoDetectorNode(Node):

    def __init__(self):

        super().__init__("aruco_detector_node")

        self.bridge = CvBridge()

        self.camera_matrix = None
        self.dist_coeffs = None

        self.last_detected = False

        self.create_subscription(
            Image,
            "/camera_avant/image",
            self.image_callback,
            10
        )

        self.create_subscription(
            CameraInfo,
            "/camera_avant/camera_info",
            self.camera_info_callback,
            10
        )

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )

        self.aruco_params = cv2.aruco.DetectorParameters()

        self.detector = cv2.aruco.ArucoDetector(
            self.aruco_dict,
            self.aruco_params
        )

        self.get_logger().info(
            "Aruco detector started"
        )

    def camera_info_callback(self, msg):

        if self.camera_matrix is not None:
            return

        self.camera_matrix = (
            np.array(msg.k)
            .reshape(3, 3)
        )

        self.dist_coeffs = np.array(msg.d)

        self.get_logger().info(
            "Camera info recue"
        )

        self.get_logger().info(
            f"fx = {self.camera_matrix[0,0]:.2f}"
        )

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding="bgr8"
        )

        corners, ids, _ = self.detector.detectMarkers(
            frame
        )

        image_height, image_width = frame.shape[:2]

        image_center_x = image_width / 2
        image_center_y = image_height / 2

        if ids is not None:

            cv2.aruco.drawDetectedMarkers(
                frame,
                corners,
                ids
            )

            marker_id = int(ids.flatten()[0])

            marker_corners = corners[0][0]

            center_x = int(
                marker_corners[:, 0].mean()
            )

            center_y = int(
                marker_corners[:, 1].mean()
            )

            cv2.circle(
                frame,
                (center_x, center_y),
                6,
                (0, 0, 255),
                -1
            )

            error_x = center_x - image_center_x
            error_y = center_y - image_center_y

            if self.camera_matrix is not None:

                fx = self.camera_matrix[0, 0]
                fy = self.camera_matrix[1, 1]

                angle_x = np.degrees(
                    np.arctan(error_x / fx)
                )

                angle_y = np.degrees(
                    np.arctan(error_y / fy)
                )

            else:

                angle_x = 0.0
                angle_y = 0.0

            if not self.last_detected:

                self.get_logger().info(
                    f"Aruco detecte : ID={marker_id}"
                )

            self.get_logger().info(
                f"Angle X = {angle_x:.2f} deg | "
                f"Angle Y = {angle_y:.2f} deg"
            )

            self.last_detected = True

        else:

            self.last_detected = False

        cv2.imshow(
            "Camera Drone",
            frame
        )

        cv2.waitKey(1)


def main():

    rclpy.init()

    node = ArucoDetectorNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    cv2.destroyAllWindows()

    rclpy.shutdown()


if __name__ == "__main__":
    main()