# VERSION 2025
# Created based on line detection algroithm initialy created by Torsten Wieck for Distlab 2023
# Updated and optimized by Jason Schnurbusch <jason.schnurbusch@hochschule-stralsund.de>, slight changes to update in order to stop at red traffic light
"""
Hier wird der Grundlegende Code für die Linienverfolgung gegeben.
@author: Jonas Ehrich, Jason Schnurbusch, Torsten Wieck
@date: ?
@change:30.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import math
from typing import cast

import py_trees
from geometry_msgs.msg import Twist, Vector3
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import Int64MultiArray, String


class LineFollower(py_trees.behaviour.Behaviour):
    def __init__(self, name="LineFollower"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.max_linear_speed = 0.05
        self.angular_speed = 0.0
        self.max_linear_speed = 0.06
        self.linear_speed = self.max_linear_speed
        self.deviation = 0.0
        self.last_deviations = []
        self.node: Node | None = None
        self.publisher = None
        self.subscription = None
        self.no_input_counter = 0
        self.stop_to_backup = False
        self.is_at_intersection = False
        self.stop_published = False

        self.yellow_x = 0
        self.white_x = 0

    def setup(self, **kwargs):
        try:
            self.node = cast(Node, kwargs["node"])
        except KeyError as e:
            error_message = "didn't find 'node' in setup's kwargs [{}][{}]".format(
                self.qualified_name
            )
            raise KeyError(error_message) from e  # 'direct cause' traceability

        assert isinstance(self.node, Node)
        self.subscription = self.node.create_subscription(
            Int64MultiArray, "/infra_line_detection", self.listener_callback, 10
        )
        self.publisher = self.node.create_publisher(Twist, "/cmd_vel", 10)

        self.traffic_light_subscription = self.node.create_subscription(
            String, "/move_command", self.traffic_light_callback, 10
        )
        self.traffic_sign_subscription = self.node.create_subscription(
            String, "/detected_traffic_sign", self.traffic_sign_callback, 10
        )

        self.line_color_subscription = self.node.create_subscription(
            String, "/line_color", self.line_color_callback, 10
        )

    def initialise(self):
        self.angular_speed = 0.0
        self.linear_speed = self.max_linear_speed
        self.deviation = 0.0
        self.last_deviations = []

    def update(self):

        cmd_vel_data = Twist()

        # check if follow_line is deaktivated or emergency stop is set 
        if not self.blackboard.get("follow_line") or self.blackboard.get("em_stop"):
            cmd_vel_data.linear  = Vector3(x=0.0, y=0.0, z=0.0)
            cmd_vel_data.angular = Vector3(x=0.0, y=0.0, z=0.0)
            self.publisher.publish(cmd_vel_data)
            self.feedback_message = "Gestoppt"
            return Status.RUNNING

        self.blackboard.set("yellow_counter", 0)

        if not self.stop_to_backup:
            # check which line to follow
            self.yellow_counter = self.blackboard.get(
                "yellow_counter"
            )  # number of ticks to ignore white line

            # follow yellow
            if not self.blackboard.get("follow_line_white") or self.yellow_counter > 0:
                if self.yellow_counter > 0:
                    self.yellow_counter -= 1  # count down ticks till left turn to dynamically follow lines again after that
                    self.blackboard.set("yellow_counter", self.yellow_counter)
                yellow_optimum = 25 #gazebo: 57 labor: 25

                if self.yellow_x != -1:
                    self.set_angular_speed(self.yellow_x, yellow_optimum, "yellow")
                    self.linear_speed = self.max_linear_speed
                    self.no_input_counter = 0

            # follow white
            else:
                white_optimum = 295 #gazebo: 285 labor: 295

                if self.white_x != -1:
                    self.set_angular_speed(self.white_x, white_optimum, "white")
                    self.linear_speed = self.max_linear_speed
                    self.no_input_counter = 0

        # assemble message to publish, direction of the robot
        cmd_vel_data.linear = Vector3()
        cmd_vel_data.linear.x = self.linear_speed
        cmd_vel_data.angular = Vector3()
        cmd_vel_data.angular.z = self.angular_speed

        assert isinstance(self.publisher, Publisher)
        self.publisher.publish(cmd_vel_data)

        # This node never stops, always return running
        return Status.RUNNING

    """check if new deviation is valid before setting it"""

    def set_deviation(self, deviation):
        min_same_deviations = 7
        # if difference between current and last value is smaller than 15, everything is fine
        if abs(self.deviation - deviation) <= 15:
            self.deviation = deviation
            self.last_deviations = []
            return

        # if not, fill list to check if there is a constant change
        if len(self.last_deviations) <= min_same_deviations:
            self.last_deviations.append(deviation)
            return

        # if the numbers in list are too different, remove first element and go on
        if abs(max(self.last_deviations) - min(self.last_deviations)) > 30:
            self.last_deviations.pop(0)
            self.last_deviations.append(deviation)
            return

        # if numbers in list are all close, take the new deviation
        self.deviation = deviation
        self.last_deviations = []

    """calculate the new deviation"""

    def set_angular_speed(self, current_position, optimal_position, line_color):
        # calculate the deviation
        deviation = optimal_position - current_position
        if abs(deviation) < 150:
            self.set_deviation(deviation)

        direction_adjustment = 1
        if self.deviation < 0:
            direction_adjustment = -1

        # set max values
        max_deviation = 30

        max_turning_speed = 0.6

        power = 2

        self.angular_speed = direction_adjustment * min(
            1.0,
            (max_turning_speed / math.pow(max_deviation, power))
            * math.pow(self.deviation, power),
        )

    """Diese Funktion nimmt die Rückgabe des Ampel-Detector-Nodes entgegen und weist den Follower-Node entsprechend an,
    stehen zu bleiben oder weiterzufahren.
    data: Die Rückgabe des Subscribers am Detector-Node (Ampel)"""

    def traffic_light_callback(self, data):
        if data.data == "BOT_STOP":
            self.blackboard.set("follow_line", False)
        elif data.data == "BOT_GO":
            self.blackboard.set("follow_line", True)

    """Diese Funktion wertet die erkannten und veröffentlichten Verkehrsschilder aus.
    Um eine Verwechslung mit anderen, nicht kreisverkehrsbezogenen Links- o. Rechtsabbiegen-Schildern auszuschließen, wird hier im Vorfeld die Erkennung
    des Kreuzungs-Schildes abgewartet,"""

    def traffic_sign_callback(self, data):
        if self.is_at_intersection and data.data == "right":
            self.blackboard.set("follow_line_white", True)

        elif self.is_at_intersection and data.data == "left":
            self.blackboard.set("follow_line_white", False)

        if data.data == "intersection" and not self.is_at_intersection:
            self.is_at_intersection = True
            self.max_linear_speed = 0.05
        else:
            self.is_at_intersection = False

    """Diese Funktion wertet die Rückgabewerte des Line-Detector-Nodes aus und passt die Fahrbahn des Roboters entsprechend an. Der Code dieser FUnktion
    wurde zu Beginn des Projektes vorgegeben."""

    def listener_callback(self, data):
        self.white_x = data.data[0]
        self.yellow_x = data.data[1]

    """Einige Knoten/Szenarien sind darauf angewiesen, die Auswahl der zu folgenden Linie spezifisch wählen zu können"""

    def line_color_callback(self, data):
        if not data.data == None:
            if data.data == "yellow":
                self.blackboard.set("follow_line_white", False)
            if data.data == "white":
                self.blackboard.set("follow_line_white", True)
