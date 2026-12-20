#!/usr/bin/env python3
"""Repeated end-to-end mission test for the tunnel stack.

The tester sends NavigateToPose goals to the mission manager, alternating
between the two sides of the RMUL south tunnel. Every mission should produce:

  Nav2 -> TunnelTraverse -> Nav2

Usage:
  python3 tools/test_tunnel_mission.py --cycles 3
  python3 tools/test_tunnel_mission.py --cycles 1 --east 11.8,0.8 --west 2.0,1.5
"""

from __future__ import annotations

import argparse
import json
import math
import time
from typing import List, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class MissionTester(Node):
    def __init__(self, action_name: str) -> None:
        super().__init__("tunnel_mission_tester")
        self.client = ActionClient(self, NavigateToPose, action_name)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            String, "/tunnel_nav/mission_status", self.on_status, 10
        )
        self.last_status = ""
        self.feedback_count = 0

    def on_status(self, msg: String) -> None:
        self.last_status = msg.data
        try:
            data = json.loads(msg.data)
            phase = data.get("phase", "?")
            elapsed = data.get("elapsed", 0.0)
            extra = {
                k: v
                for k, v in data.items()
                if k not in ("phase", "elapsed")
            }
            print(f"  [mission {elapsed:6.1f}s] {phase} {extra}", flush=True)
        except Exception:
            print(f"  [mission] {msg.data}", flush=True)

    def on_feedback(self, feedback_msg) -> None:
        self.feedback_count += 1
        if self.feedback_count % 50 == 0:
            fb = feedback_msg.feedback
            p = fb.current_pose.pose.position
            print(
                "  feedback: pos=(%.2f, %.2f) remaining=%.2f m"
                % (p.x, p.y, fb.distance_remaining),
                flush=True,
            )

    def current_x(self) -> float:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                tf = self.tf_buffer.lookup_transform("map", "chassis", Time())
                return float(tf.transform.translation.x)
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        return 0.0

    def make_goal(self, x: float, y: float, yaw: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        q = yaw_to_quat(yaw)
        goal.pose.pose.orientation.z = q[2]
        goal.pose.pose.orientation.w = q[3]
        return goal

    def send(self, goal: NavigateToPose.Goal, timeout: float) -> Tuple[int, str, float]:
        if not self.client.wait_for_server(timeout_sec=10.0):
            return (GoalStatus.STATUS_ABORTED, "no /tunnel_nav/navigate server", 0.0)
        self.feedback_count = 0
        t0 = time.monotonic()
        send_future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done():
            return (GoalStatus.STATUS_ABORTED, "goal send timeout", 0.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return (GoalStatus.STATUS_ABORTED, "goal rejected", 0.0)
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done():
            goal_handle.cancel_goal_async()
            return (
                GoalStatus.STATUS_CANCELED,
                "mission timeout",
                time.monotonic() - t0,
            )
        wrapped = result_future.result()
        if wrapped is None:
            return (GoalStatus.STATUS_ABORTED, "no result", time.monotonic() - t0)
        msg = wrapped.result.error_msg if wrapped.result is not None else ""
        return (wrapped.status, msg, time.monotonic() - t0)


def parse_xy(text: str) -> Tuple[float, float]:
    a, b = text.split(",")
    return (float(a), float(b))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--cycles", type=int, default=3)
    parser.add_argument("--one-way", action="store_true", help="send only the first goal")
    parser.add_argument("--action", default="/tunnel_nav/navigate")
    parser.add_argument("--east", default="10.8,0.8")
    parser.add_argument("--west", default="2.0,1.5")
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--continue-on-failure", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = MissionTester(args.action)
    east_x, east_y = parse_xy(args.east)
    west_x, west_y = parse_xy(args.west)

    x = node.current_x()
    # Start by driving across the tunnel towards the far side.
    first_east = x < (east_x + west_x) * 0.5
    seq: List[Tuple[float, float, float]] = []
    for _ in range(max(1, args.cycles)):
        seq.append((east_x, east_y, 0.0) if first_east else (west_x, west_y, math.pi))
        seq.append((west_x, west_y, math.pi) if first_east else (east_x, east_y, 0.0))
    if args.one_way:
        seq = seq[:1]

    print(
        "mission tester: %d goals, first=%s, action=%s"
        % (len(seq), "east" if first_east else "west", args.action),
        flush=True,
    )
    ok = 0
    times: List[float] = []
    for i, (gx, gy, gyaw) in enumerate(seq):
        print(
            "\n=== mission %d/%d -> (%.2f, %.2f, yaw %.2f) ==="
            % (i + 1, len(seq), gx, gy, gyaw),
            flush=True,
        )
        status, msg, elapsed = node.send(node.make_goal(gx, gy, gyaw), args.timeout)
        success = status == GoalStatus.STATUS_SUCCEEDED
        print(
            "result: %s  wall=%.1fs  msg=%s"
            % ("SUCCESS" if success else f"FAIL({status})", elapsed, msg),
            flush=True,
        )
        if success:
            ok += 1
            times.append(elapsed)
        else:
            print(f"  last mission status: {node.last_status}", flush=True)
            if not args.continue_on_failure:
                break
        time.sleep(1.0)

    print("\n==== summary ====")
    print(f"success {ok}/{len(seq)}")
    if times:
        print(
            "mission wall time: avg %.1fs, min %.1fs, max %.1fs"
            % (sum(times) / len(times), min(times), max(times))
        )
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok == len(seq) else 1)


if __name__ == "__main__":
    main()
