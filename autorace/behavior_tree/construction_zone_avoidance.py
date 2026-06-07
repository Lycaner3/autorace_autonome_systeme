"""
Knoten für das ausweichen der Hindernisse im Baustellenbereich. Dieser ist nur aktiv, wenn über die Schildererkennung is_construction_zone auf True gesetzt wird.
Dabei wird der Vorderbereich des Bots auf Hindernisse geprüft. Sind hier keine, übernimmt der Linefollower normal, wenn ein Hindernis erkannt wird nach Lidar Daten 
entweder nach Rechts oder Links ausgewichen, ohne die Randlinien zu überschreiten.
@author: Jonas Ehrich
@date: 06.06.2026
@change: 07.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import math

import py_trees
from geometry_msgs.msg import Twist, Vector3
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int64MultiArray

# Abstand in Metern unter dem ein Hindernis als relevant gilt
OBSTACLE_THRESHOLD = 0.35

# Frontalbereich als Winkel in Grad jeweils links und rechts der Front
FRONT_HALF_ANGLE = 20

# Seitlicher Sektor für Messung
SIDE_ANGLE = 60

# Geschwindigkeit während des Ausweichens
AVOIDANCE_LINEAR_SPEED  = 0.03
AVOIDANCE_ANGULAR_SPEED = 0.35

# Mindestabstand zur Spurlinie in Pixeln bevor das Ausweichen gestoppt wird
LANE_BOUNDARY_MARGIN = 20

# Bildbreite für Spurgrenzberechnung
IMAGE_WIDTH = 320


class ConstructionZoneAvoidance(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "ConstructionZoneAvoidance"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.publisher = None

        self._scan_ranges: list = []
        self._scan_count:  int  = 0
        self._white_x:     int  = -1
        self._yellow_x:    int  = -1

    def setup(self, **kwargs):
        try:
            self.node = kwargs["node"]
        except KeyError as e:
            raise KeyError(
                "didn't find 'node' in setup's kwargs [{}]".format(self.qualified_name)
            ) from e

        self.publisher = self.node.create_publisher(Twist, "/cmd_vel", 10)

        self.node.create_subscription(
            LaserScan, "/scan", self._scan_callback, 10
        )
        self.node.create_subscription(
            Int64MultiArray, "/infra_line_detection", self._line_callback, 10
        )

    def update(self) -> Status:
        # Nur im Baustellenbereich aktiv
        if not self.blackboard.get("is_construction_zone"):
            self.feedback_message = "Inaktiv"
            return Status.SUCCESS

        # Check, ob Lidar Daten vorhanden sind
        if not self._scan_ranges:
            self.feedback_message = "Warte auf Lidar …"
            return Status.SUCCESS

        obstacle_left, obstacle_right, obstacle_center = self._check_obstacles()

        if not (obstacle_left or obstacle_right or obstacle_center):
            self.feedback_message = "Kein Hindernis"
            return Status.SUCCESS

        # Ausweichrichtung bestimmen
        direction = self._choose_avoidance_direction(obstacle_left, obstacle_right)

        if direction == 0:
            # Falls kein Ausweichen möglich ist, stoppen
            self._publish_stop()
            self.feedback_message = "Hindernis – Spurgrenze erreicht, stoppe"
            return Status.RUNNING

        angular = direction * AVOIDANCE_ANGULAR_SPEED
        self._publish_avoidance(angular)
        side = "links" if direction > 0 else "rechts"
        self.feedback_message = f"Hindernis – weiche nach {side} aus"
        return Status.RUNNING

    # Hinderniserkennung

    def _get_range(self, angle_deg: int) -> float:
        """Gibt den LiDAR-Messwert für einen bestimmten Winkel zurück."""
        if not self._scan_ranges:
            return float("inf")
        idx = angle_deg % self._scan_count
        val = self._scan_ranges[idx]
        return val if (not math.isnan(val) and not math.isinf(val)) else float("inf")

    def _sector_min(self, start_deg: int, end_deg: int) -> float:
        """Minimale Distanz in einem Winkelsektor."""
        values = []
        for angle in range(start_deg, end_deg):
            d = self._get_range(angle % self._scan_count)
            if d < float("inf"):
                values.append(d)
        return min(values) if values else float("inf")

    def _check_obstacles(self):
        """
        Prüft drei Sektoren:
          Front-links  : 360-FRONT_HALF_ANGLE bis 360
          Front-rechts : 0 bis FRONT_HALF_ANGLE
          Mitte        : beide zusammen
        """
        n = self._scan_count

        front_right_min = self._sector_min(0, FRONT_HALF_ANGLE)
        front_left_min  = self._sector_min(n - FRONT_HALF_ANGLE, n)
        front_min       = min(front_right_min, front_left_min)

        obstacle_right  = front_right_min < OBSTACLE_THRESHOLD
        obstacle_left   = front_left_min  < OBSTACLE_THRESHOLD
        obstacle_center = front_min       < OBSTACLE_THRESHOLD

        return obstacle_left, obstacle_right, obstacle_center

    def _choose_avoidance_direction(self, obstacle_left: bool, obstacle_right: bool) -> int:
        """
        Bestimmt die Ausweichrichtung unter Berücksichtigung der Spurgrenzen.

        Rückgabe:
          +1 = nach links ausweichen
          -1 = nach rechts ausweichen
           0 = kein Ausweichen möglich
        """
        n = self._scan_count

        # Freiraum links und rechts messen
        clearance_left  = self._sector_min(n - SIDE_ANGLE, n - FRONT_HALF_ANGLE)
        clearance_right = self._sector_min(FRONT_HALF_ANGLE, SIDE_ANGLE)

        # Spurgrenze prüfen
        can_go_left  = self._can_steer_left()
        can_go_right = self._can_steer_right()

        if obstacle_left and not obstacle_right:
            # Hindernis links, nach rechts ausweichen wenn möglich
            return -1 if can_go_right else (1 if can_go_left else 0)

        if obstacle_right and not obstacle_left:
            # Hindernis rechts, nach links ausweichen falls möglich
            return 1 if can_go_left else (-1 if can_go_right else 0)

        # Hindernis mittig, prüfen auf welcher seite mehr Platz ist
        if clearance_left >= clearance_right and can_go_left:
            return 1
        if clearance_right > clearance_left and can_go_right:
            return -1

        # Fallback
        if can_go_left:
            return 1
        if can_go_right:
            return -1
        return 0

    def _can_steer_left(self) -> bool:
        """Prüft ob nach links gelenkt werden darf (yellow_x als Grenze)."""
        if self._yellow_x == -1:
            return True  # Linie nicht sichtbar → konservativ erlauben
        # Aktuell geschätzte Position: Mitte zwischen den Linien
        center = self._estimate_center()
        return (center - self._yellow_x) > LANE_BOUNDARY_MARGIN

    def _can_steer_right(self) -> bool:
        """Prüft ob nach rechts gelenkt werden darf (white_x als Grenze)."""
        if self._white_x == -1:
            return True
        center = self._estimate_center()
        return (self._white_x - center) > LANE_BOUNDARY_MARGIN

    def _estimate_center(self) -> int:
        """Schätzt die aktuelle Querposition des Roboters."""
        if self._yellow_x != -1 and self._white_x != -1:
            return (self._yellow_x + self._white_x) // 2
        if self._yellow_x != -1:
            return self._yellow_x + 100
        if self._white_x != -1:
            return self._white_x - 100
        return IMAGE_WIDTH // 2

    def _publish_avoidance(self, angular: float) -> None:
        cmd = Twist()
        cmd.linear  = Vector3(x=AVOIDANCE_LINEAR_SPEED, y=0.0, z=0.0)
        cmd.angular = Vector3(x=0.0, y=0.0, z=angular)
        self.publisher.publish(cmd)

    def _publish_stop(self) -> None:
        cmd = Twist()
        cmd.linear  = Vector3(x=0.0, y=0.0, z=0.0)
        cmd.angular = Vector3(x=0.0, y=0.0, z=0.0)
        self.publisher.publish(cmd)

    def _scan_callback(self, msg: LaserScan) -> None:
        self._scan_ranges = list(msg.ranges)
        self._scan_count  = len(msg.ranges)

    def _line_callback(self, msg: Int64MultiArray) -> None:
        self._white_x  = msg.data[0]
        self._yellow_x = msg.data[1]
