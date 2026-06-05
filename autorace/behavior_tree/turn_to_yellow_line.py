"""
TurnToYellowLine
================
Stoppt den Roboter nach Erkennung des Links-Schildes, dreht ihn dann
nach links bis die gelbe Linie in der linken Bildschirmhälfte sichtbar ist,
und gibt SUCCESS zurück damit der LineFollower übernimmt.

Ablauf:
  Phase 1 – Stopp:
    Für STOP_TICKS Ticks wird v=0 / ω=0 gepublisht (vollständiger Stillstand)

  Phase 2 – Drehung:
    Dreht mit fester Winkelgeschwindigkeit nach links.
    Sobald yellow_x != -1 UND yellow_x < IMAGE_WIDTH // 2:
    → gelbe Linie ist in der linken Bildhälfte → SUCCESS

  Ist is_turning_left == False: sofort SUCCESS (kein Eingriff)

@author: Jonas Ehrich
@date: 03.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import py_trees
from geometry_msgs.msg import Twist, Vector3
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from std_msgs.msg import Int64MultiArray


# Anzahl Ticks die der Roboter anhält bevor er zu drehen beginnt
# Bei 100ms Tick-Rate: 10 Ticks = 1 Sekunde
STOP_TICKS = 15

# Drehgeschwindigkeit beim Suchen der gelben Linie
TURN_ANGULAR_SPEED = 0.05

# Leichte Vorwärtsbewegung für sauberen Bogen (0.0 = reine Drehung auf der Stelle)
TURN_LINEAR_SPEED = 0.0

# Breite des Kamerabildes – gelbe Linie muss links davon sein
IMAGE_WIDTH = 320


class TurnToYellowLine(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "TurnToYellowLine"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.publisher = None
        self._yellow_x: int = -1
        self._stop_counter: int = 0

    def setup(self, **kwargs):
        try:
            self.node = kwargs["node"]
        except KeyError as e:
            raise KeyError(
                "didn't find 'node' in setup's kwargs [{}]".format(self.qualified_name)
            ) from e

        self.publisher = self.node.create_publisher(Twist, "/cmd_vel", 10)

        self.node.create_subscription(
            Int64MultiArray,
            "/infra_line_detection",
            self._line_callback,
            10,
        )

    def initialise(self):
        """Wird aufgerufen wenn der Knoten neu betreten wird."""
        self._stop_counter = 0

    def update(self) -> Status:
        # Kein Abbiegen aktiv → sofort durchlassen
        if not self.blackboard.get("is_turning_left"):
            self._stop_counter = 0
            self.feedback_message = "Kein Abbiegen aktiv"
            return Status.SUCCESS

        # Phase 1: Anhalten
        if self._stop_counter < STOP_TICKS:
            self._stop_counter += 1
            self._publish_stop()
            self.feedback_message = f"Stoppe … ({self._stop_counter}/{STOP_TICKS})"
            return Status.RUNNING

        # Phase 2: Drehen bis gelbe Linie in linker Bildschirmhälfte
        if self._yellow_x != -1 and self._yellow_x < IMAGE_WIDTH // 2:
            self.blackboard.set("is_turning_left", False)
            self._stop_counter = 0
            self.feedback_message = f"Gelbe Linie in linker Hälfte @ x={self._yellow_x}"
            return Status.SUCCESS

        self._publish_turn()
        self.feedback_message = f"Drehe nach links … yellow_x={self._yellow_x}"
        return Status.RUNNING

    def _publish_stop(self) -> None:
        cmd = Twist()
        cmd.linear  = Vector3(x=0.0, y=0.0, z=0.0)
        cmd.angular = Vector3(x=0.0, y=0.0, z=0.0)
        self.publisher.publish(cmd)

    def _publish_turn(self) -> None:
        cmd = Twist()
        cmd.linear  = Vector3(x=TURN_LINEAR_SPEED, y=0.0, z=0.0)
        cmd.angular = Vector3(x=0.0, y=0.0, z=TURN_ANGULAR_SPEED)
        self.publisher.publish(cmd)

    def _line_callback(self, msg: Int64MultiArray) -> None:
        # yellow_x ist das zweite Element der Nachricht
        self._yellow_x = msg.data[1]
