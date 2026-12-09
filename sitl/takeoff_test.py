#!/usr/bin/env python3

import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool, CommandTOL


ALTITUDE = 1.5
HOVER_TIME = 60.0


class MissionState(Enum):
    WAITING_FCU = auto()
    SET_GUIDED = auto()
    WAIT_GUIDED = auto()
    ARMING = auto()
    WAIT_ARMING = auto()
    TAKEOFF = auto()
    WAIT_TAKEOFF = auto()
    HOVER = auto()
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

        self.mission_state = MissionState.WAITING_FCU

        self.future = None
        self.hover_start_time = None

        self.timer = self.create_timer(
            0.5,
            self.run_state_machine
        )

    def state_callback(self, msg):
        self.current_state = msg

    def run_state_machine(self):

        #
        # Attente connexion FCU
        #
        if self.mission_state == MissionState.WAITING_FCU:

            if self.current_state.connected:
                self.get_logger().info("FCU connectée")

                self.mission_state = MissionState.SET_GUIDED

        #
        # Envoi GUIDED
        #
        elif self.mission_state == MissionState.SET_GUIDED:

            self.get_logger().info("Passage en mode GUIDED")

            request = SetMode.Request()
            request.custom_mode = "GUIDED"

            self.future = self.set_mode_client.call_async(
                request
            )

            self.mission_state = MissionState.WAIT_GUIDED

        #
        # Attente réponse GUIDED
        #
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
        # Armement
        #
        elif self.mission_state == MissionState.ARMING:

            self.get_logger().info(
                "Armement du drone"
            )

            request = CommandBool.Request()
            request.value = True

            self.future = self.arm_client.call_async(
                request
            )

            self.mission_state = (
                MissionState.WAIT_ARMING
            )

        #
        # Attente armement
        #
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
        # Décollage
        #
        elif self.mission_state == MissionState.TAKEOFF:

            self.get_logger().info(
                f"Décollage à {ALTITUDE} m"
            )

            request = CommandTOL.Request()
            request.altitude = ALTITUDE

            self.future = self.takeoff_client.call_async(
                request
            )

            self.mission_state = (
                MissionState.WAIT_TAKEOFF
            )

        #
        # Attente validation takeoff
        #
        elif self.mission_state == MissionState.WAIT_TAKEOFF:

            if self.future.done():

                result = self.future.result()

                if result and result.success:

                    self.get_logger().info(
                        "Décollage accepté"
                    )

                    self.hover_start_time = time.time()

                    self.mission_state = (
                        MissionState.HOVER
                    )

        #
        # Stationnaire
        #
        elif self.mission_state == MissionState.HOVER:

            elapsed = (
                time.time() -
                self.hover_start_time
            )

            if int(elapsed) % 5 == 0:
                self.get_logger().info(
                    f"Stationnaire : "
                    f"{elapsed:.0f}/60 s"
                )

            if elapsed >= HOVER_TIME:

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

            self.future = self.set_mode_client.call_async(
                request
            )

            self.mission_state = (
                MissionState.WAIT_LANDING
            )

        #
        # Attente confirmation LAND
        #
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
        # Fin mission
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