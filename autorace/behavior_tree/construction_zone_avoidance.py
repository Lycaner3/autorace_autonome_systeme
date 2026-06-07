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

# Geschwindigkeit während des Hindernisausweichens
AVOIDANCE_LINEAR_SPEED  = 0.03
AVOIDANCE_ANGULAR_SPEED = 0.35

# Stärkere Korrektur beim Erreichen der Spurgrenze
BOUNDARY_LINEAR_SPEED  = 0.0
BOUNDARY_ANGULAR_SPEED = 0.5

# Schwellwerte, knapp an den Optimum-Positionen des LineFollowers
YELLOW_TOO_CLOSE = 90
WHITE_TOO_CLOSE  = 245


class ConstructionZoneAvoidance(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "ConstructionZoneAvoidance"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.publisher = None

        self._scan_ranges: list = []
        self._scan_count:  int  = 0
        self._white_x:     int  = -1
        self._yellow_x:    int  = -1
        # Einmal gewählte Ausweichrichtung beibehalten bis das Hindernis überwunden ist
        self._committed_direction: int = 0
        self._initial_avoidance_direction: int = 0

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
        obstacle_any = obstacle_left or obstacle_right or obstacle_center

        # Spurgrenze dauerhaft prüfen – Linien als virtuelle Hindernisse
        too_close_yellow = (self._yellow_x != -1 and self._yellow_x >= YELLOW_TOO_CLOSE)
        too_close_white  = (self._white_x  != -1 and self._white_x  <= WHITE_TOO_CLOSE)

        # Debug-Ausgabe
        print(f"[CZA] yellow_x={self._yellow_x} white_x={self._white_x} "
              f"too_close_yellow={too_close_yellow} too_close_white={too_close_white} "
              f"obstacle={obstacle_any}")

        # Alles frei → LineFollower übernimmt
        if not obstacle_any and not too_close_yellow and not too_close_white:
            self._committed_direction = 0
            self._initial_avoidance_direction = 0
            self.feedback_message = "Kein Hindernis"
            return Status.SUCCESS

        # Spurgrenze hat Vorrang vor Hindernisausweichung
        if too_close_yellow and not too_close_white:
            self._committed_direction = -1  # zu nah an gelber → rechts
            self.feedback_message = "Spurgrenze gelb – steuere rechts"
            cmd = Twist()
            cmd.linear  = Vector3(x=BOUNDARY_LINEAR_SPEED, y=0.0, z=0.0)
            cmd.angular = Vector3(x=0.0, y=0.0, z=-BOUNDARY_ANGULAR_SPEED)
            self.publisher.publish(cmd)
            return Status.RUNNING
        elif too_close_white and not too_close_yellow:
            self._committed_direction = 1   # zu nah an weißer → links
            self.feedback_message = "Spurgrenze weiß – steuere links"
            cmd = Twist()
            cmd.linear  = Vector3(x=BOUNDARY_LINEAR_SPEED, y=0.0, z=0.0)
            cmd.angular = Vector3(x=0.0, y=0.0, z=BOUNDARY_ANGULAR_SPEED)
            self.publisher.publish(cmd)
            return Status.RUNNING
        elif obstacle_any:
            # Hindernis → Richtung wählen und beibehalten
            if self._committed_direction == 0:
                self._committed_direction = self._choose_avoidance_direction(
                    obstacle_left, obstacle_right
                )
                if self._committed_direction != 0:
                    self._initial_avoidance_direction = self._committed_direction

            # Committed direction gegen Spurgrenze prüfen
            if self._committed_direction == 1 and too_close_yellow:
                self._committed_direction = -1 if not too_close_white else 0
            elif self._committed_direction == -1 and too_close_white:
                self._committed_direction = 1 if not too_close_yellow else 0

            side = "links" if self._committed_direction > 0 else "rechts"
            self.feedback_message = f"Hindernis – weiche nach {side} aus"

        if self._committed_direction == 0:
            self._publish_stop()
            self.feedback_message = "Keine Ausweichmöglichkeit – stoppe"
            return Status.RUNNING

        self._publish_avoidance(self._committed_direction * AVOIDANCE_ANGULAR_SPEED)
        return Status.RUNNING
        
    # Hinderniserkennung

    def _get_range(self, angle_deg: int) -> float:
        """Gibt den Lidar-Messwert für einen bestimmten Winkel zurück."""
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
        Bestimmt die Ausweichrichtung anhand des Lidar
        Spurgrenzprüfung erfolgt separat in update().
        """
        n = self._scan_count

        clearance_left  = self._sector_min(n - SIDE_ANGLE, n - FRONT_HALF_ANGLE)
        clearance_right = self._sector_min(FRONT_HALF_ANGLE, SIDE_ANGLE)

        if obstacle_left and not obstacle_right:
            return -1   # Hindernis links → rechts ausweichen

        if obstacle_right and not obstacle_left:
            return 1    # Hindernis rechts → links ausweichen

        # Hindernis mittig → Seite mit mehr Platz wählen
        return 1 if clearance_left >= clearance_right else -1

    def _can_steer_left(self) -> bool:
        """Zu nah an gelber Linie wenn yellow_x > YELLOW_TOO_CLOSE.
        Ist yellow nicht sichtbar aber white sichtbar, ist der Bot auf der rechten
        Seite der Spurm folglich ist die gelbe Linie weit links und es sicher nach links zu fahren."""
        if self._yellow_x == -1:
            # Nur erlauben wenn white sichtbar (wir wissen wo wir sind)
            return self._white_x != -1
        return self._yellow_x < YELLOW_TOO_CLOSE

    def _can_steer_right(self) -> bool:
        """Zu nah an weißer Linie wenn white_x < WHITE_TOO_CLOSE.
        Ist white nicht sichtbar aber yellow sichtbar, ist der Bot auf der linken
        Seite der Spur floglich ist weiße Linie weit rechts und es sicher nach rechts zu fahren."""
        if self._white_x == -1:
            # Nur erlauben wenn gelb sichtbar
            return self._yellow_x != -1
        return self._white_x > WHITE_TOO_CLOSE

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
