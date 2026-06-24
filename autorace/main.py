"""
Diese Klasse baut den Behavior Tree für das Verhalten des Roboters. Momenten umfasst dies das erkennen und folgen der Linien in der Umgebung, sowie die Ampelerkennung, die Kreuzung, den Baustellenbereich und die Schranke.
@author: Jonas Ehrich
@date: 25.05.2026
@change: 24.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import sys

import py_trees
import py_trees.console as console
import py_trees_ros.trees
import rclpy
from py_trees.blackboard import Blackboard
from py_trees.composites import Parallel, Sequence

from autorace.line_follower import ImageListener, LineFollower
from autorace.sign_detection import SignDetection, DirectionSignDetection
from autorace.behavior_tree.check_line_detected import CheckLineDetected
from autorace.behavior_tree.turn_to_yellow_line import TurnToYellowLine
from autorace.behavior_tree.search_yellow_line import SearchYellowLine
from autorace.traffic_light import TrafficLightDetection
from autorace.behavior_tree.construction_zone_avoidance import ConstructionZoneAvoidance
from autorace.behavior_tree.barrier_detection import BarrierDetection


"""Belegung des Blackboards mit Startwerten."""
def init_blackboard() -> None:
    bb = Blackboard()
    bb.set("follow_line", True)
    bb.set("follow_line_white", True)
    bb.set("yellow_counter", 0)
    bb.set("em_stop", False)
    bb.set("disable_sign_detection", False)
    bb.set("is_at_intersection", False)
    bb.set("disable_traffic_light_detection", False)
    bb.set("is_turning_left", False)
    bb.set("is_turning_right", False)
    bb.set("must_follow_yellow", False)
    bb.set("is_construction_zone", False)
    bb.set("is_barrier_zone", False)
    bb.set("last_detected_sign", "")

""" Erzeugung des Behavior Trees für den Kurs. """
def create_tree_root() -> py_trees.behaviour.Behaviour:

    init_blackboard()

    perception_pipeline = Parallel(
        name="Perception Pipeline",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            ImageListener(),
            TrafficLightDetection(),
            SignDetection(),
            DirectionSignDetection(),
        ],
    )

    control_pipeline = Sequence(
        name="Control Pipeline",
        memory=False,
        children=[
            CheckLineDetected(),
            TurnToYellowLine(),
            SearchYellowLine(),
            BarrierDetection(),
            ConstructionZoneAvoidance(),
            LineFollower(),
        ],
    )

    base_nodes = Parallel(
        name="Base Nodes",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            perception_pipeline,
            control_pipeline,
        ],
    )

    root = Parallel(
        name="root",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[base_nodes],
    )

    return root

def post_tick_handler(tree: py_trees.trees.BehaviourTree) -> None:
    print(tree.root.status)
    if tree.root.status == py_trees.common.Status.SUCCESS:
        console.loginfo("Behavior Tree erfolgreich abgeschlossen.")
        tree.shutdown()
        rclpy.try_shutdown()
        sys.exit(0)

def main() -> None:
    rclpy.init(args=None)

    root = create_tree_root()

    tree = py_trees_ros.trees.BehaviourTree(
        root=root,
        unicode_tree_debug=True,
    )
    tree.add_post_tick_handler(post_tick_handler)

    try:
        tree.setup(node_name="autorace_line_follower", timeout=15.0)
    except py_trees_ros.exceptions.TimedOutError as e:
        console.logerror(f"Setup Timeout: {e}")
        tree.shutdown()
        rclpy.try_shutdown()
        sys.exit(1)
    except KeyboardInterrupt:
        tree.shutdown()
        rclpy.try_shutdown()
        sys.exit(1)

    try:
        tree.tick_tock(period_ms=100.0)
        rclpy.spin(tree.node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        tree.shutdown()
        rclpy.shutdown()
