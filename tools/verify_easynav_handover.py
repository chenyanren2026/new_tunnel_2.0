#!/usr/bin/env python3
"""Exercise the RMUC EasyNav launch with a kinematic robot and injected terrain."""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Bool, Float64, Header
from tf2_ros import TransformBroadcaster
from tunnel_nav_msgs.msg import TunnelStatus


def moving(cmd):
    return max(abs(cmd.linear.x), abs(cmd.linear.y), abs(cmd.angular.z)) > 0.015


class Fixture(Node):
    def __init__(self):
        super().__init__("easynav_test_fixture")
        self.x, self.y, self.yaw = 9.3, 1.075, 0.0
        self.cmd = Twist()
        self.fold = 0.0
        self.obstacle = False
        self.detour = False
        self.obstacle_clearance = math.inf
        self.path_samples = 0
        self.nav_samples = 0
        self.locked = False
        self.locked_since = 0.0
        self.phase = "IDLE"
        self.phases = []
        self.transit_samples = 0
        self.transit_injected = False
        self.handover_error = None
        self.resume = False
        self.transforms = TransformBroadcaster(self)
        self.cloud_fields = [
            PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
            for index, name in enumerate(("x", "y", "z", "intensity"))
        ]
        self.terrain = self.create_publisher(PointCloud2, "terrain_map", 10)
        self.terrain_ext = self.create_publisher(PointCloud2, "terrain_map_ext", 10)
        self.fold_feedback = self.create_publisher(Float64, "gimbal_fold/state", 10)
        self.challenge = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_command, 10)
        self.create_subscription(Twist, "cmd_vel_nav", self.on_nav_command, 10)
        self.create_subscription(TunnelStatus, "tunnel_nav/status", self.on_status, 10)
        self.create_subscription(Bool, "tunnel_lock", self.on_lock, 10)
        self.create_subscription(Float64, "gimbal_fold/cmd_pos", self.on_fold, 10)
        self.create_subscription(Path, "planner_node/costmap/path", self.on_path, 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.mission = ActionClient(self, NavigateToPose, "tunnel_nav/navigate")
        self.create_timer(0.02, self.tick)

    def on_fold(self, msg):
        self.fold = msg.data

    def on_lock(self, msg):
        if msg.data and not self.locked:
            self.locked_since = time.monotonic()
        self.locked = msg.data

    def on_status(self, msg):
        self.phase = msg.state
        if not self.phases or self.phases[-1] != msg.state:
            self.phases.append(msg.state)

    def on_nav_command(self, msg):
        self.nav_samples += int(moving(msg))

    def on_path(self, msg):
        self.path_samples += int(bool(msg.poses))
        if self.obstacle and any(
            abs(p.pose.position.x - 10.3) < 0.08 and abs(p.pose.position.y - 1.075) > 0.36
            for p in msg.poses
        ):
            self.detour = True

    def on_command(self, msg):
        self.cmd = msg
        if self.phase == "TRANSIT" and self.locked and moving(msg):
            self.transit_samples += 1
            if abs(msg.linear.x) > 3.0 or abs(msg.linear.y) > 3.0:
                self.handover_error = "competing EasyNav command reached the bottom driver"
        if self.locked and time.monotonic() - self.locked_since > 0.10:
            if moving(msg) and self.phase in ("FOLDING", "GATE"):
                self.handover_error = "bottom driver moved during fold or gate"
        if "EXIT" in self.phases and self.phase == "IDLE" and not self.locked and moving(msg):
            self.resume = True

    def tick(self):
        dt = 0.02
        # The driver's frame is 90 degrees CCW from chassis.
        x_body, y_body = -self.cmd.linear.y, self.cmd.linear.x
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * x_body - s * y_body) * dt
        self.y += (s * x_body + c * y_body) * dt
        self.yaw += self.cmd.angular.z * dt
        stamp = self.get_clock().now().to_msg()

        def transform(parent, child, x=0.0, y=0.0, yaw=0.0):
            result = TransformStamped()
            result.header = Header(stamp=stamp, frame_id=parent)
            result.child_frame_id = child
            result.transform.translation.x = x
            result.transform.translation.y = y
            result.transform.rotation.z = math.sin(yaw / 2)
            result.transform.rotation.w = math.cos(yaw / 2)
            return result

        self.transforms.sendTransform([
            transform("map", "odom"),
            transform("odom", "chassis", self.x, self.y, self.yaw),
            transform("chassis", "gimbal_yaw", yaw=math.pi / 2),
        ])
        self.fold_feedback.publish(Float64(data=self.fold))
        points = [(4.0, 5.0, 0.20, 0.20)]
        if self.obstacle:
            points.extend((10.3, 1.075 + i * 0.04, 0.20, 0.20) for i in range(-5, 6))
            distance = min(math.hypot(self.x - x, self.y - y) for x, y, _, _ in points)
            self.obstacle_clearance = min(self.obstacle_clearance, distance)
        cloud = create_cloud(Header(stamp=stamp, frame_id="map"), self.cloud_fields, points)
        self.terrain.publish(cloud)
        self.terrain_ext.publish(cloud)
        if self.phase == "TRANSIT" and self.locked:
            # Deliberate nonphysical value, used only against the isolated fixture.
            command = Twist()
            command.linear.x = -7.0
            self.challenge.publish(command)
            self.transit_injected = True

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError(
            f"{label} timed out at ({self.x:.2f}, {self.y:.2f}), {self.phases}, "
            f"{self.path_samples} paths, {self.nav_samples} EasyNav motion commands"
        )

    def goal(self, client, x):
        goal = NavigateToPose.Goal()
        goal.pose.header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = 1.075
        goal.pose.pose.orientation.w = 1.0
        future = client.send_goal_async(goal)
        self.wait(future.done, 6, "goal response")
        handle = future.result()
        assert handle.accepted
        return handle

    def run(self):
        self.wait(lambda: self.nav.server_is_ready() and self.mission.server_is_ready(), 12, "action servers")
        ready = time.monotonic() + 1.5
        self.wait(lambda: time.monotonic() >= ready, 2, "TF and perception warmup")
        initial = self.goal(self.nav, 11.4)
        result = initial.get_result_async()
        self.wait(lambda: self.x > 9.48 and moving(self.cmd), 7, "initial motion")
        self.obstacle = True
        self.wait(lambda: self.detour, 8, "replanning around a new obstacle")
        self.wait(result.done, 25, "detour goal")
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert abs(self.x - 11.4) < 0.13, self.x
        self.obstacle = False
        assert self.obstacle_clearance > 0.33, self.obstacle_clearance
        print(f"PASS dynamic obstacle: reached goal with minimum point distance {self.obstacle_clearance:.2f} m", flush=True)

        cancel_goal = self.goal(self.nav, 9.3)
        self.wait(lambda: moving(self.cmd), 8, "motion before cancellation")
        self.wait(cancel_goal.cancel_goal_async().done, 6, "cancel acknowledgement")
        canceled_result = cancel_goal.get_result_async()
        self.wait(canceled_result.done, 6, "cancel result")
        assert canceled_result.result().status == GoalStatus.STATUS_CANCELED
        self.wait(lambda: not moving(self.cmd), 2, "stop after cancel")
        start = (self.x, self.y)
        end = time.monotonic() + 0.6
        self.wait(lambda: time.monotonic() >= end, 1.0, "stopped hold")
        assert math.hypot(self.x - start[0], self.y - start[1]) < 0.03
        print("PASS cancellation: bottom driver reached zero and held position", flush=True)

        mission = self.goal(self.mission, 19.0).get_result_async()
        self.wait(mission.done, 45, "tunnel mission")
        assert mission.result().status == GoalStatus.STATUS_SUCCEEDED, (
            mission.result().result.error_msg, self.phases
        )
        expected = ["APPROACH", "FOLDING", "GATE", "TRANSIT", "EXIT", "IDLE"]
        self.phases = self.phases[self.phases.index("APPROACH"):]
        assert self.phases == expected, self.phases
        assert self.transit_samples and self.transit_injected and self.resume and not self.handover_error, (
            self.transit_samples, self.transit_injected, self.resume, self.handover_error
        )
        print(f"PASS handover: {self.transit_samples} transit command samples, EasyNav resumed after EXIT", flush=True)


def main():
    rclpy.init()
    fixture = Fixture()
    try:
        fixture.run()
    finally:
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
