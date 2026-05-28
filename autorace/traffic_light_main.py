"""
Diese Klasse baut einen zweiten kleinen Behavior Tree für das Debugging der Ampelerkennug. Dies unterstützt
beim gezielten Testen der traffic_light_detection und erspart das vollständige Ausführen des main Behavior Trees
und entsprechendes Neustarten der Gazebo Installation nach jedem Test.
@author: Jonas Ehrich
@date: 28.05.2026
@change: 28.05.2026
@ide: PyCharm, ROS2, Gazebo
"""

import sys

import py_trees
import py_trees.console as console
import py_trees_ros.trees
import rclpy
from py_trees.composites import Parallel

from autorace.line_follower import ImageListener
from autorace.traffic_light import TrafficLightDetection


def create_tree_root() -> py_trees.behaviour.Behaviour:
    root = Parallel(
        name="root",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            ImageListener(),
            TrafficLightDetection(),
        ],
    )
    return root


def main() -> None:
    rclpy.init(args=None)

    root = create_tree_root()
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=True)

    try:
        tree.setup(node_name="traffic_light_debug", timeout=15.0)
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
