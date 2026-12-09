#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import Point

from cv_bridge import CvBridge


MARKER_SIZE = 0.20  # mètres


class ArucoDetectorNode(Node):

    def __init__(self):

        super().__init__("aruco_detector_node")

        self.bridge = CvBridge()

        self.camera_matrix = None
        self.dist_coeffs = None

        self.last_detected = False

        half = MARKER_SIZE / 2.0

        self.obj_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float32)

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

        self.aruco_pub = self.create_publisher(
            Point,
            "/aruco_pose",
            10
        )

    def camera_info_callback(self, msg):

        if self.camera_matrix is not None:
            return

        self.camera_matrix = (
            np.array(msg.k).reshape(3, 3)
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

        if ids is None:

            self.last_detected = False

            cv2.imshow(
                "Camera Drone",
                frame
            )

            cv2.waitKey(1)

            return

        cv2.aruco.drawDetectedMarkers(
            frame,
            corners,
            ids
        )

        marker_id = int(ids.flatten()[0])

        marker_corners = corners[0][0]

        center_x = float(
            marker_corners[:, 0].mean()
        )

        center_y = float(
            marker_corners[:, 1].mean()
        )

        cv2.circle(
            frame,
            (int(center_x), int(center_y)),
            5,
            (0, 0, 255),
            -1
        )

        if not self.last_detected:

            self.get_logger().info(
                f"Aruco detecte : ID={marker_id}"
            )

        self.last_detected = True

        if self.camera_matrix is not None:

            fx = self.camera_matrix[0, 0]
            fy = self.camera_matrix[1, 1]

            cx = self.camera_matrix[0, 2]
            cy = self.camera_matrix[1, 2]

            angle_x = np.degrees(
                np.arctan(
                    (center_x - cx) / fx
                )
            )

            angle_y = np.degrees(
                np.arctan(
                    (center_y - cy) / fy
                )
            )

            success, rvec, tvec = cv2.solvePnP(
                self.obj_points,
                marker_corners.astype(np.float32),
                self.camera_matrix,
                self.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE
            )

            if success:

                x = float(tvec[0][0])
                y = float(tvec[1][0])
                z = float(tvec[2][0])

                distance = float(
                    np.linalg.norm(tvec)
                )

                cv2.drawFrameAxes(
                    frame,
                    self.camera_matrix,
                    self.dist_coeffs,
                    rvec,
                    tvec,
                    MARKER_SIZE / 2.0
                )

                cv2.putText(
                    frame,
                    f"D={distance:.2f}m",
                    (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (0, 255, 255),
                    2
                )

                cv2.putText(
                    frame,
                    f"AX={angle_x:.1f}deg",
                    (20, 80),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (0, 255, 255),
                    2
                )

                cv2.putText(
                    frame,
                    f"AY={angle_y:.1f}deg",
                    (20, 120),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (0, 255, 255),
                    2
                )

                self.get_logger().info(
                    f"ID={marker_id} | "
                    f"X={x:.2f}m "
                    f"Y={y:.2f}m "
                    f"Z={z:.2f}m "
                    f"D={distance:.2f}m "
                    f"AX={angle_x:.1f}deg "
                    f"AY={angle_y:.1f}deg"
                )

        cv2.imshow(
            "Camera Drone",
            frame
        )


        msg = Point()

        msg.x = angle_x
        msg.y = angle_y
        msg.z = distance

        self.aruco_pub.publish(msg)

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