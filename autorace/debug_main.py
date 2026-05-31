"""
Diese Klasse baut einen zweiten kleinen Behavior Tree für das Debugging. Dies umfasst momentan die
 Ampelerkennug und die Schildererkennung für die Kreuzung. Dies unterstützt
beim gezielten Testen der Module und erspart das vollständige Ausführen des main Behavior Trees
und entsprechendes Neustarten der Gazebo Installation nach jedem Test.
@author: Jonas Ehrich
@date: 28.05.2026
@change: 30.05.2026
@ide: PyCharm, ROS2, Gazebo
"""

import sys

import py_trees
import py_trees.console as console
import py_trees_ros.trees
import rclpy
from py_trees.composites import Parallel
from py_trees.blackboard import Blackboard

from autorace.line_follower import ImageListener
from autorace.traffic_light import TrafficLightDetection
from autorace.sign_detection import SignDetection


def init_blackboard() -> None:
    bb = Blackboard()
    bb.set("disable_sign_detection", False)
    bb.set("is_at_intersection", False)


def create_tree_root() -> py_trees.behaviour.Behaviour:
    init_blackboard()
    root = Parallel(
        name="root",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            ImageListener(),
            TrafficLightDetection(),
            SignDetection(),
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
