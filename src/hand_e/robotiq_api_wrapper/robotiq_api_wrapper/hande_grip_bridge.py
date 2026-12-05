#!/usr/bin/env python3
"""Expose the lab's gripper_action/GripperAction on /robotiq_grip_action (0=open .. 255=closed)
and forward goals to the AGH-CEAI Hand-E driver's control_msgs/GripperCommand action."""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import GripperCommand
from gripper_action.action import GripperAction

OPEN_M = 0.025  # finger joint position when fully open (grip_pos_max)


def to_m(p):    # 0..255 -> metres (255 = closed = 0.0)
    return OPEN_M * (1.0 - max(0, min(255, p)) / 255.0)


def to_255(m):
    return int(round(255.0 * (1.0 - m / OPEN_M)))


class Bridge(Node):
    def __init__(self):
        super().__init__("hande_grip_bridge")
        self.declare_parameter("driver_action", "/hande/gripper_action_controller/gripper_cmd")
        self.declare_parameter("max_effort", 10.0)
        cbg = ReentrantCallbackGroup()
        self.client = ActionClient(self, GripperCommand, self.get_parameter("driver_action").value,
                                   callback_group=cbg)
        self.server = ActionServer(self, GripperAction, "robotiq_grip_action", self.execute,
                                   callback_group=cbg)
        self.get_logger().info("Bridge ready: /robotiq_grip_action -> "
                               + self.get_parameter("driver_action").value)

    async def execute(self, gh):
        req = gh.request
        res = GripperAction.Result()
        if not (0 <= req.desired_position <= 255) or not (0 < req.desired_speed <= 255) \
                or not (0 < req.desired_force <= 255):
            self.get_logger().warn("position must be 0..255, speed/force 1..255")
            gh.abort()
            return res
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Hand-E driver action server not available")
            gh.abort()
            return res
        goal = GripperCommand.Goal()
        goal.command.position = to_m(req.desired_position)
        goal.command.max_effort = float(self.get_parameter("max_effort").value)
        self.get_logger().info(f"Gripper goal {req.desired_position}/255 -> {goal.command.position:.4f} m")
        h = await self.client.send_goal_async(goal)
        if not h.accepted:
            gh.abort()
            return res
        out = (await h.get_result_async()).result
        res.position_error = req.desired_position - to_255(out.position)
        fb = GripperAction.Feedback()
        fb.current_position = to_255(out.position)
        gh.publish_feedback(fb)
        # Closing on an object stalls the fingers before the target: that is a successful grasp.
        self.get_logger().info(f"Done: pos {out.position:.4f} m, reached={out.reached_goal}, "
                               f"stalled={out.stalled}")
        gh.succeed()
        return res


def main():
    rclpy.init()
    node = Bridge()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    ex.spin()


if __name__ == "__main__":
    main()
