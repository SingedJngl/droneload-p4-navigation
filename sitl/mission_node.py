#!/usr/bin/env python3

from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from geometry_msgs.msg import Point, Twist
from mavros_msgs.msg import State
from mavros_msgs.srv import (
    SetMode,
    CommandBool,
    CommandTOL
)

ALTITUDE = 1.5


class MissionState(Enum):
    WAITING_FCU = auto()
    SET_GUIDED = auto()
    WAIT_GUIDED = auto()

    ARMING = auto()
    WAIT_ARMING = auto()

    TAKEOFF = auto()
    WAIT_TAKEOFF = auto()

    SEARCH_ARUCO = auto()
    TRACK_ARUCO = auto()

    LANDING = auto()
    WAIT_LANDING = auto()

    FINISHED = auto()


class MissionNode(Node):

    def __init__(self):

        super().__init__("mission_node")

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.current_state = State()

        self.create_subscription(
            State,
            "/mavros/state",
            self.state_callback,
            qos
        )

        self.create_subscription(
            Point,
            "/aruco_pose",
            self.aruco_callback,
            10
        )

        self.set_mode_client = self.create_client(
            SetMode,
            "/mavros/set_mode"
        )

        self.arm_client = self.create_client(
            CommandBool,
            "/mavros/cmd/arming"
        )

        self.takeoff_client = self.create_client(
            CommandTOL,
            "/mavros/cmd/takeoff"
        )

        self.cmd_vel_pub = self.create_publisher(
            Twist,
            "/mavros/setpoint_velocity/cmd_vel_unstamped",
            10
        )

        self.future = None

        self.aruco_detected = False

        self.aruco_angle_x = 0.0
        self.aruco_angle_y = 0.0
        self.aruco_distance = 999.0

        self.mission_state = (
            MissionState.WAITING_FCU
        )

        self.timer = self.create_timer(
            0.5,
            self.run_state_machine
        )

    def state_callback(self, msg):

        self.current_state = msg

    def aruco_callback(self, msg):

        self.aruco_detected = True

        self.aruco_angle_x = msg.x
        self.aruco_angle_y = msg.y
        self.aruco_distance = msg.z

    def run_state_machine(self):

        #
        # FCU
        #
        if self.mission_state == MissionState.WAITING_FCU:

            if self.current_state.connected:

                self.get_logger().info(
                    "FCU connectée"
                )

                self.mission_state = (
                    MissionState.SET_GUIDED
                )

        #
        # GUIDED
        #
        elif self.mission_state == MissionState.SET_GUIDED:

            self.get_logger().info(
                "Passage en mode GUIDED"
            )

            request = SetMode.Request()
            request.custom_mode = "GUIDED"

            self.future = (
                self.set_mode_client.call_async(
                    request
                )
            )

            self.mission_state = (
                MissionState.WAIT_GUIDED
            )

        elif self.mission_state == MissionState.WAIT_GUIDED:

            if self.future.done():

                result = self.future.result()

                if result and result.mode_sent:

                    self.get_logger().info(
                        "GUIDED activé"
                    )

                    self.mission_state = (
                        MissionState.ARMING
                    )

        #
        # ARMING
        #
        elif self.mission_state == MissionState.ARMING:

            self.get_logger().info(
                "Armement du drone"
            )

            request = CommandBool.Request()
            request.value = True

            self.future = (
                self.arm_client.call_async(
                    request
                )
            )

            self.mission_state = (
                MissionState.WAIT_ARMING
            )

        elif self.mission_state == MissionState.WAIT_ARMING:

            if self.future.done():

                result = self.future.result()

                if result and result.success:

                    self.get_logger().info(
                        "Drone armé"
                    )

                    self.mission_state = (
                        MissionState.TAKEOFF
                    )

        #
        # TAKEOFF
        #
        elif self.mission_state == MissionState.TAKEOFF:

            self.get_logger().info(
                f"Décollage à {ALTITUDE} m"
            )

            request = CommandTOL.Request()
            request.altitude = ALTITUDE

            self.future = (
                self.takeoff_client.call_async(
                    request
                )
            )

            self.mission_state = (
                MissionState.WAIT_TAKEOFF
            )

        elif self.mission_state == MissionState.WAIT_TAKEOFF:

            if self.future.done():

                result = self.future.result()

                if result and result.success:

                    self.get_logger().info(
                        "Décollage accepté"
                    )

                    self.mission_state = (
                        MissionState.SEARCH_ARUCO
                    )

        #
        # SEARCH ARUCO
        #
        elif self.mission_state == MissionState.SEARCH_ARUCO:

            if self.aruco_detected:

                self.get_logger().info(
                    f"Aruco trouvé | "
                    f"D={self.aruco_distance:.2f}m "
                    f"AX={self.aruco_angle_x:.2f}"
                )

                self.mission_state = (
                    MissionState.TRACK_ARUCO
                )

        #
        # TRACK ARUCO
        #
        elif self.mission_state == MissionState.TRACK_ARUCO:

            cmd = Twist()

            #
            # Correction gauche / droite
            #
            if self.aruco_angle_x > 2.0:
                cmd.linear.y = 0.20

            elif self.aruco_angle_x < -2.0:
                cmd.linear.y = -0.20

            #
            # Avancer tant que le marqueur est loin
            #
            if self.aruco_distance > 0.2:
                cmd.linear.x = 0.30

            self.cmd_vel_pub.publish(cmd)

            self.get_logger().info(
                f"TRACK | "
                f"D={self.aruco_distance:.2f}m "
                f"AX={self.aruco_angle_x:.2f} "
                f"AY={self.aruco_angle_y:.2f}"
            )

            if self.aruco_distance < 0.2:

                self.get_logger().info(
                    "Cible atteinte"
                )

                self.mission_state = (
                    MissionState.LANDING
                )
      

        #
        # LAND
        #
        elif self.mission_state == MissionState.LANDING:

            self.get_logger().info(
                "Passage en mode LAND"
            )

            request = SetMode.Request()
            request.custom_mode = "LAND"

            self.future = (
                self.set_mode_client.call_async(
                    request
                )
            )

            self.mission_state = (
                MissionState.WAIT_LANDING
            )

        elif self.mission_state == MissionState.WAIT_LANDING:

            if self.future.done():

                result = self.future.result()

                if result and result.mode_sent:

                    self.get_logger().info(
                        "Mode LAND activé"
                    )

                    self.mission_state = (
                        MissionState.FINISHED
                    )

        #
        # FIN
        #
        elif self.mission_state == MissionState.FINISHED:

            self.get_logger().info(
                "Mission terminée"
            )

            self.timer.cancel()

            self.destroy_node()

            rclpy.shutdown()


def main():

    rclpy.init()

    node = MissionNode()

    rclpy.spin(node)


if __name__ == "__main__":
    main()