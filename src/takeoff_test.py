#!/usr/bin/env python3

"""
INT-03 : Test de décollage GUIDED via MAVROS.

Étapes :
1. Attendre la connexion à la FCU (ArduPilot).
2. Passer en mode GUIDED.
3. Armer le drone.
4. Demander un décollage à 1.5 m.
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from mavros_msgs.msg import State
from mavros_msgs.srv import (
    SetMode,
    CommandBool,
    CommandTOL
)

ALTITUDE = 1.5


class TakeoffTest(Node):

    def __init__(self):
        super().__init__("takeoff_test")

        # QoS nécessaire pour recevoir /mavros/state
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.state = State()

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

        self.landoff_client = self.create_client(
            CommandTOL,
            "/mavros/cmd/landoff"
        )

    def state_callback(self, msg):
        self.state = msg

    def call_service(self, client, request):
        client.wait_for_service()

        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future
        )

        return future.result()


def main():

    rclpy.init()

    node = TakeoffTest()

    # Attendre la connexion à ArduPilot
    print("Attente connexion FCU...")

    while rclpy.ok() and not node.state.connected:
        rclpy.spin_once(node, timeout_sec=0.5)

    print("FCU connectée")

    # Passage en mode GUIDED
    result = node.call_service(
        node.set_mode_client,
        SetMode.Request(custom_mode="GUIDED")
    )

    print(f"GUIDED envoyé : {result.mode_sent}")

    # Armement
    result = node.call_service(
        node.arm_client,
        CommandBool.Request(value=True)
    )

    print(f"Armement : {result.success}")

    # Décollage
    result = node.call_service(
        node.takeoff_client,
        CommandTOL.Request(altitude=ALTITUDE)
    )

    print(f"Décollage à {ALTITUDE} m : {result.success}")

    # Stationnaire 60 s
    print("Attente 60 secondes...")
    time.sleep(60)

    # Atterrissage
    result = node.call_service(
        node.set_mode_client,
        SetMode.Request(custom_mode="LAND")
    )

    print(f"Passage en mode LAND : {result.mode_sent}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
