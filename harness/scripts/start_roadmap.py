#!/usr/bin/env python3
"""Start a roadmap-explorer session: wait for its Explore action server, send one goal
(NEW_EXPLORATION_SESSION), then stay alive until shut down, logging the result.

roadmap_exploration_server does not explore until it receives this goal (the package's RViz
plugin normally sends it). Started by harness/launch/roadmap.launch.py.
"""
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def main():
    from roadmap_explorer_msgs.action import Explore
    rclpy.init(args=sys.argv)
    node = Node("roadmap_explore_starter")
    client = ActionClient(node, Explore, "roadmap_explorer")
    log = node.get_logger()
    log.info("waiting for the roadmap_explorer action server")
    while rclpy.ok() and not client.wait_for_server(timeout_sec=2.0):
        log.info("still waiting for roadmap_explorer")
    goal = Explore.Goal()
    goal.exploration_bringup_mode = Explore.Goal.NEW_EXPLORATION_SESSION
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if handle is None or not handle.accepted:
        log.error("Explore goal rejected")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    log.info("Explore goal accepted: exploration started")
    result = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result)
        if result.done():
            log.info(f"Explore finished with status {result.result().status}")
        # Keep the process up after the result, like the other planners: the orchestrator
        # decides the run outcome from coverage and planning cycles, not from this process.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
