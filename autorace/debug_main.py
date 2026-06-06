"""
Beehavior Tree für den Debug. Dieser umfasst momentan Kamera, Ampelerkennung, Schilderkennung und Richtungsschilderkennung, greift jedoch nicht auf die Bewegungssteuerung zu.
@author: Jonas Ehrich
@date: 28.05.2026
@change: 04.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import sys

import py_trees
import py_trees.console as console
import py_trees_ros.trees
import rclpy
from py_trees.blackboard import Blackboard
from py_trees.composites import Parallel

from autorace.line_follower import ImageListener
from autorace.traffic_light import TrafficLightDetection
from autorace.sign_detection import SignDetection, DirectionSignDetection


def init_blackboard() -> None:
    bb = Blackboard()
    bb.set("disable_sign_detection", False)
    bb.set("is_at_intersection", False)
    bb.set("disable_traffic_light_detection", False)
    bb.set("last_detected_sign", "")


def create_tree_root() -> py_trees.behaviour.Behaviour:
    init_blackboard()
    root = Parallel(
        name="root",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            ImageListener(),
            TrafficLightDetection(),
            SignDetection(),
            DirectionSignDetection(),
        ],
    )
    return root


def main() -> None:
    rclpy.init(args=None)

    root = create_tree_root()
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=True)

    try:
        tree.setup(node_name="autorace_debug", timeout=15.0)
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
