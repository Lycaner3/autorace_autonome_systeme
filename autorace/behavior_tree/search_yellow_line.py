"""
SearchYellowLine
================
Verhindert dass der Roboter bei verlorener gelber Linie auf die weiße
Linie zurückfällt, solange er der gelben Linie folgen soll.

Problem ohne diesen Knoten:
  Der ImageListener setzt follow_line_white=True nach 3 Frames ohne
  gelbe Linie – dieser Knoten überschreibt das solange must_follow_yellow
  aktiv ist.

Verhalten:
  must_follow_yellow == False → SUCCESS (normaler Betrieb)
  must_follow_yellow == True  AND yellow_x != -1 → SUCCESS (LineFollower folgt gelb)
  must_follow_yellow == True  AND yellow_x == -1 → RUNNING
    → setzt follow_line_white zurück auf False (überschreibt ImageListener)
    → dreht langsam nach links bis gelbe Linie wiedergefunden

@author: Jonas Ehrich
@date: 03.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import py_trees
from geometry_msgs.msg import Twist, Vector3
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from std_msgs.msg import Int64MultiArray


SEARCH_ANGULAR_SPEED = 0.2
SEARCH_LINEAR_SPEED  = 0.0


class SearchYellowLine(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "SearchYellowLine"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.publisher = None
        self._yellow_x: int = -1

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

    def update(self) -> Status:
        # Normaler Betrieb – gelbe Linie muss nicht verfolgt werden
        if not self.blackboard.get("must_follow_yellow"):
            self.feedback_message = "Inaktiv"
            return Status.SUCCESS

        # Gelbe Linie sichtbar → LineFollower übernimmt
        if self._yellow_x != -1:
            # Sicherstellen dass follow_line_white korrekt gesetzt ist
            self.blackboard.set("follow_line_white", False)
            self.feedback_message = f"Gelbe Linie sichtbar @ x={self._yellow_x}"
            return Status.SUCCESS

        # Gelbe Linie verloren – ImageListener hat möglicherweise auf weiß umgeschaltet
        # → zurücksetzen und langsam drehen bis Linie wiedergefunden
        self.blackboard.set("follow_line_white", False)
        self._publish_search()
        self.feedback_message = "Gelbe Linie verloren – suche …"
        return Status.RUNNING

    def _publish_search(self) -> None:
        cmd = Twist()
        cmd.linear  = Vector3(x=SEARCH_LINEAR_SPEED, y=0.0, z=0.0)
        cmd.angular = Vector3(x=0.0, y=0.0, z=SEARCH_ANGULAR_SPEED)
        self.publisher.publish(cmd)

    def _line_callback(self, msg: Int64MultiArray) -> None:
        self._yellow_x = msg.data[1]
