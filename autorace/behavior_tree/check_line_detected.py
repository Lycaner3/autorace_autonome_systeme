"""
Diese Klasse stellt einen Sicherheitsknoten in der Control Pipeline. Dieser gibt einen Success zurück, wenn das Notaus deaktiviert, die Linienverfolgung freigegeben und Linien erkannt werden.
Bei mangelnden Daten wird Running und bei Notaus oder deaktivierter Linienverfolgung Failure zurückgegeben.
@author: Jonas Ehrich
@date: 25.05.2026
@change: 25.05.2026
@ide: PyCharm, ROS2, Gazebo
"""

import py_trees
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from std_msgs.msg import Int64MultiArray


class CheckLineDetected(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "CheckLineDetected"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self._line_data_ready = False

    def setup(self, **kwargs):
        try:
            self.node = kwargs["node"]
        except KeyError as e:
            raise KeyError(
                "didn't find 'node' in setup's kwargs [{}]".format(self.qualified_name)
            ) from e

        self.node.create_subscription(
            Int64MultiArray,
            "/infra_line_detection",
            self._callback,
            10,
        )

    def update(self) -> Status:
        # Notaus hat absoluten Vorrang
        if self.blackboard.get("em_stop"):
            self.feedback_message = "Notaus aktiv"
            return Status.FAILURE

        # Globale Freigabe prüfen
        if not self.blackboard.get("follow_line"):
            self.feedback_message = "Linienverfolgung ist ausgeschaltet"
            return Status.FAILURE

        # Noch keine Liniendaten
        if not self._line_data_ready:
            self.feedback_message = "Warte auf die erste Linienerkennung"
            return Status.RUNNING

        self.feedback_message = "Linienerkennung vorhanden"
        return Status.SUCCESS

    def _callback(self, msg: Int64MultiArray) -> None:
        if not self._line_data_ready:
            self._line_data_ready = True
