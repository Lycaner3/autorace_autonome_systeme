import sys

import py_trees
import py_trees.console as console
import py_trees_ros.trees
import rclpy
from py_trees.blackboard import Blackboard
from py_trees.composites import Parallel

from autorace.line_follower import ImageListener, LineFollower
from autorace.sign_detection import SignDetection


# Create root tree
def create_tree_root():
    root = Parallel(
        name="root",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(False),
    )
    # create base nodes
    baseChildren = [ImageListener(), LineFollower(), SignDetection()]
    # add base nodes to parallel composite
    baseNodes = Parallel(
        name="Base Nodes",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(False),
        children=baseChildren,
    )
    # init blackboard
    init_blackboard()

    # add parallel to root
    root.add_child(baseNodes)
    return root


def init_blackboard():
    blackboard = Blackboard()
    blackboard.set("follow_line", True)
    blackboard.set("yellow_counter", 0)
    blackboard.set("follow_line_white", True)
    blackboard.set("em_stop", False)
    blackboard.set("disable_sign_detection", False)


def post_tick_handler(tree: py_trees.trees.BehaviourTree) -> None:
    print(tree.root.status)
    if tree.root.status == py_trees.common.Status.SUCCESS:
        console.loginfo("tree succesfully finished")
        tree.shutdown()
        rclpy.try_shutdown()
        sys.exit(1)


def main():
    rclpy.init(args=None)
    root = create_tree_root()
    tree = py_trees_ros.trees.BehaviourTree(
        root=root,
        unicode_tree_debug=True,
    )

    tree.add_post_tick_handler(post_tick_handler)

    try:
        tree.setup(node_name="autorace_template", timeout=15.0)
    except py_trees_ros.exceptions.TimedOutError as e:
        print(e)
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
        tree.shutdown()
        rclpy.shutdown()
    finally:
        tree.shutdown()
        rclpy.shutdown()
