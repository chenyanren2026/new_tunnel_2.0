#!/usr/bin/env python3
"""Measure EasyNav missions on a fresh RMUL MuJoCo raised-plate launch."""

import argparse
import json
import math
import time
from bisect import bisect_left

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def state(msg):
    p = msg.pose.pose.position
    return stamp(msg), p.x, p.y, yaw(msg.pose.pose.orientation)


def at_time(samples, t):
    i = bisect_left(samples, t, key=lambda sample: sample[0])
    if i == 0 or i == len(samples):
        return None
    before, after = samples[i-1], samples[i]
    dt = after[0] - before[0]
    if not 0.0 < dt <= 0.05:
        return None
    part = (t - before[0]) / dt
    heading_delta = math.remainder(after[3] - before[3], math.tau)
    return (before[1] + part * (after[1] - before[1]),
            before[2] + part * (after[2] - before[2]),
            before[3] + part * heading_delta)


def crosses_roof(points):
    """Require a contiguous crossing of both roof edges in the south lane."""
    lane = []
    for x, y in points:
        if 0.68 < y < 0.99:
            lane.append(x)
            if min(lane) < 8.55 and max(lane) > 9.05:
                return True
        else:
            lane.clear()
    return False


def distance_to_path(x, y, path):
    distance = math.inf
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_squared = dx * dx + dy * dy
        if length_squared == 0.0:
            continue
        ratio = ((x - a[0]) * dx + (y - a[1]) * dy) / length_squared
        ratio = min(1.0, max(0.0, ratio))
        distance = min(distance, math.hypot(x - a[0] - ratio * dx, y - a[1] - ratio * dy))
    return distance


class Verification(Node):
    def __init__(self):
        super().__init__("verify_rmul_mujoco")
        self.truth = []
        self.estimate = []
        self.headings = []
        self.paths = []
        self.joints = {}
        self.fold_violations = 0
        self.drive_samples = 0
        self.spinning_samples = 0
        self.action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.topic_goal = self.create_publisher(PoseStamped, "/goal_pose", 1)
        self.create_subscription(Odometry, "/odom",
                                 lambda msg: self.truth.append(state(msg)),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/filtered",
                                 lambda msg: self.estimate.append(state(msg)),
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, "/mujoco/chassis_heading",
                                 lambda msg: self.headings.append((stamp(msg), yaw(msg.orientation))),
                                 qos_profile_sensor_data)
        self.create_subscription(Path, "/planner_node/costmap/path",
                                 self.receive_path, qos_profile_sensor_data)
        for joint in ("yaw", "fold", "pitch"):
            self.create_subscription(
                Float64, f"/gimbal_{joint}/state",
                lambda msg, name=joint: self.joints.update({name: (msg.data, time.monotonic())}),
                qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.check_fold, qos_profile_sensor_data)

    def receive_path(self, msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(points) > 1:
            self.paths.append((len(self.truth), points))

    def check_fold(self, msg):
        if math.hypot(msg.linear.x, msg.linear.y, msg.angular.z) < 0.005:
            return
        self.drive_samples += 1
        if math.hypot(msg.linear.x, msg.linear.y) > 0.15 and msg.angular.z > 1.2:
            self.spinning_samples += 1
        for joint, wanted in (("yaw", 0.0), ("fold", -1.45), ("pitch", -1.45)):
            value, received = self.joints.get(joint, (math.inf, -math.inf))
            if abs(value - wanted) > 0.07 or time.monotonic() - received > 0.25:
                self.fold_violations += 1
                break

    def wait(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def mission(self, x, y, expect_tunnel, heading=0.0, check_open_spin=False):
        self.paths.clear()
        first = len(self.truth)
        start = self.truth[-1][0]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(heading / 2)
        goal.pose.pose.orientation.w = math.cos(heading / 2)
        sent = self.action.send_goal_async(goal)
        if not self.wait(sent.done, 5) or not sent.result().accepted:
            raise RuntimeError("Goal was not accepted")
        handle = sent.result()
        result = handle.get_result_async()
        if not self.wait(result.done, 50):
            cancel = handle.cancel_goal_async()
            self.wait(cancel.done, 3)
            raise RuntimeError(f"Goal {(x, y)} timed out at {self.truth[-1][1:3]}")
        trajectory = self.truth[first:]
        executed = crosses_roof((px, py) for _, px, py, _ in trajectory)
        planned = any(crosses_roof(path) for _, path in self.paths)
        t, px, py, measured_heading = self.truth[-1]
        final_error = math.hypot(px - x, py - y)
        heading_error = abs(math.remainder(measured_heading - heading, 2 * math.pi))
        roof_times = [time_stamp for time_stamp, tx, ty, _ in self.truth[first:]
                      if 8.55 <= tx <= 9.05 and 0.68 < ty < 0.99]
        self.wait(lambda: self.estimate[-1][0] >= t, 1.0)
        estimate = at_time(self.estimate, t)
        if estimate is None:
            raise RuntimeError(f"Missing timestamp-aligned estimate at goal {(x, y)}")
        ex, ey, _ = estimate
        print(json.dumps(dict(goal=[x, y], status=result.result().status,
                              truth_yaw_error_rad=round(heading_error, 4),
                              odom_error_m=round(math.hypot(ex - px, ey - py), 4),
                              roof_seconds=round(roof_times[-1] - roof_times[0], 3)
                              if executed and roof_times else None,
                              seconds=round(t-start, 3), truth_error_m=round(final_error, 4),
                              planned_roof_crossing=planned, executed_roof_crossing=executed)),
              flush=True)
        tracks_while_spinning = True
        if check_open_spin:
            path_ends = [index for index, _ in self.paths[1:]] + [len(self.truth)]
            path_error = max((distance_to_path(tx, ty, path)
                              for (start_index, path), end_index in zip(self.paths, path_ends)
                              for _, tx, ty, _ in self.truth[start_index:end_index]),
                             default=math.inf)
            turn = sum(math.remainder(b[3] - a[3], math.tau)
                       for a, b in zip(trajectory, trajectory[1:]))
            print(json.dumps(dict(max_open_path_error_m=round(path_error, 4),
                                  open_route_yaw_change_rad=round(turn, 4),
                                  translating_and_spinning_samples=self.spinning_samples)),
                  flush=True)
            tracks_while_spinning = path_error < 0.25 and turn > 1.0 and self.spinning_samples >= 10
        return (result.result().status == GoalStatus.STATUS_SUCCEEDED and final_error <= 0.16
                and tracks_while_spinning
                and (not expect_tunnel or (planned and executed)))

    def published_goal(self, x, y):
        if not self.wait(lambda: self.topic_goal.get_subscription_count() > 0, 5):
            raise RuntimeError("EasyNav has no /goal_pose subscriber")
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.w = 1.0
        start = self.truth[-1][0]
        self.topic_goal.publish(pose)

        def at_goal():
            _, px, py, _ = self.truth[-1]
            return math.hypot(x - px, y - py) < 0.16

        arrived = self.wait(at_goal, 20)
        print(json.dumps(dict(topic="/goal_pose", goal=[x, y], arrived=arrived,
                              seconds=round(self.truth[-1][0] - start, 3))), flush=True)
        return arrived

    def stationary(self, seconds):
        start = self.estimate[-1]
        first = len(self.truth) - 1
        if not self.wait(lambda: self.estimate[-1][0] >= start[0] + seconds, seconds * 3):
            raise RuntimeError("No filtered odometry during stationary measurement")
        end = self.estimate[-1]
        distance = math.hypot(end[1] - start[1], end[2] - start[2])
        initial_truth = at_time(self.truth, start[0])
        final_truth = at_time(self.truth, end[0])
        if final_truth is None and self.wait(lambda: self.truth[-1][0] > end[0], 1):
            final_truth = at_time(self.truth, end[0])
        if initial_truth is None or final_truth is None:
            raise RuntimeError("Missing timestamp-aligned MuJoCo truth for idle measurement")
        headings = [initial_truth[2], *(sample[3] for sample in self.truth[first:]
                                       if start[0] < sample[0] < end[0]), final_truth[2]]
        yaw_rate = sum(math.remainder(b - a, math.tau)
                       for a, b in zip(headings, headings[1:])) / (end[0] - start[0])
        drift = math.hypot((end[1] - start[1]) - (final_truth[0] - initial_truth[0]),
                           (end[2] - start[2]) - (final_truth[1] - initial_truth[1]))
        print(json.dumps(dict(idle_seconds=seconds, idle_position_change_m=round(distance, 6),
                              idle_truth_yaw_rate_rad_s=round(yaw_rate, 6),
                              idle_position_drift_vs_truth_m=round(drift, 6),
                              fold_violations=self.fold_violations,
                              drive_samples=self.drive_samples)), flush=True)
        return (distance < 0.05 and drift < 0.02 and 1.4 < yaw_rate < 1.8
                and not self.fold_violations and self.drive_samples)

    def localization_accuracy(self):
        position_errors = []
        heading_errors = []
        imu_errors = []
        for t, x, y, heading in self.estimate:
            reference = at_time(self.truth, t)
            if reference is not None:
                tx, ty, th = reference
                position_errors.append(math.hypot(x-tx, y-ty))
                heading_errors.append(abs(math.remainder(heading-th, math.tau)))
        for t, heading in self.headings:
            reference = at_time(self.truth, t)
            if reference is not None:
                imu_errors.append(abs(math.remainder(heading-reference[2], math.tau)))
        if min(len(position_errors), len(imu_errors)) < 100:
            raise RuntimeError("Insufficient timestamp-aligned odometry or IMU samples")
        print(json.dumps(dict(odom_samples=len(position_errors), imu_samples=len(imu_errors),
                              max_position_error_m=round(max(position_errors), 6),
                              max_filtered_yaw_error_rad=round(max(heading_errors), 6),
                              max_imu_yaw_error_rad=round(max(imu_errors), 6))), flush=True)
        return (max(position_errors) < 0.03 and max(heading_errors) < 0.06
                and max(imu_errors) < 0.03)

    def check_recovery(self):
        from mujoco_ros2_control_msgs.msg import FreeJointState
        from mujoco_ros2_control_msgs.srv import ResetWorld, SetFreeJointState

        sim = "/mujoco_ros2_control_node"
        reposition = self.create_client(SetFreeJointState, f"{sim}/set_free_joint_state")
        reset = self.create_client(ResetWorld, f"{sim}/reset_world")
        if not reposition.wait_for_service(timeout_sec=5) or not reset.wait_for_service(
                timeout_sec=5):
            raise RuntimeError("MuJoCo reposition and reset services are required")

        chassis = FreeJointState(name="chassis")
        chassis.pose.pose.position.x = 4.2
        chassis.pose.pose.position.y = 3.1
        chassis.pose.pose.position.z = 0.10
        chassis.pose.pose.orientation.w = math.cos(0.6)
        chassis.pose.pose.orientation.z = math.sin(0.6)
        moved = reposition.call_async(SetFreeJointState.Request(free_joints=[chassis]))
        if not self.wait(moved.done, 5) or not moved.result().success:
            raise RuntimeError("MuJoCo chassis reposition failed")
        moved_at = self.truth[-1][0]
        if not self.wait(lambda: self.truth[-1][0] > moved_at + 1, 5):
            raise RuntimeError("No MuJoCo samples after repositioning the chassis")
        if not self.check_recovered_pose(4.2, 3.1, "reposition"):
            return False

        reset_done = reset.call_async(ResetWorld.Request())
        if not self.wait(reset_done.done, 5) or not reset_done.result().success:
            raise RuntimeError("MuJoCo world reset failed")
        return self.check_recovered_pose(2.0, 1.5, "reset") and self.mission(3.4, 2.0, False)

    def check_recovered_pose(self, x, y, operation):
        def recovered():
            _, px, py, th = self.truth[-1]
            t, ex, ey, eh = self.estimate[-1]
            return (abs(t - self.truth[-1][0]) < 0.05 and math.hypot(px-x, py-y) < 0.10
                    and math.hypot(ex-px, ey-py) < 0.02
                    and abs(math.remainder(eh-th, math.tau)) < 0.03)

        passed = self.wait(recovered, 5)
        _, px, py, th = self.truth[-1]
        _, ex, ey, eh = self.estimate[-1]
        print(json.dumps(dict(recovery=operation, passed=passed,
                              position_error_m=round(math.hypot(ex-px, ey-py), 6),
                              yaw_error_rad=round(abs(math.remainder(eh-th, math.tau)), 6))),
              flush=True)
        return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--idle-seconds", type=float, default=12.0)
    parser.add_argument("--check-recovery", action="store_true",
                        help="reposition and reset the simulator, then verify navigation again")
    args = parser.parse_args()
    if not math.isfinite(args.idle_seconds) or args.idle_seconds <= 0:
        parser.error("--idle-seconds must be positive and finite")
    rclpy.init()
    node = Verification()
    try:
        if not node.action.wait_for_server(timeout_sec=10) or not node.wait(
                lambda: node.truth and node.estimate and node.headings and len(node.joints) == 3, 15):
            raise RuntimeError("Start the RMUL physics and EasyNav launches first")
        t = node.truth[-1][0]
        if not node.wait(lambda: node.truth[-1][0] >= t + 2.0, 6.0):
            raise RuntimeError("MuJoCo did not advance before the first goal")
        results = [node.stationary(2.0), node.mission(6.3, 2.2, False, check_open_spin=True)]
        results.extend(node.mission(x, y, cross) for x, y, cross in (
            (10.6, 0.83, True), (6.7, 0.84, True), (6.2, 4.3, False)))
        results.append(node.mission(5.4, 5.4, False, math.pi / 2))
        results.append(node.published_goal(6.1, 5.2))
        t = node.truth[-1][0]
        node.wait(lambda: node.truth[-1][0] >= t + 2.0, 6.0)
        results.append(node.stationary(args.idle_seconds))
        results.append(node.localization_accuracy())
        if args.check_recovery:
            results.append(node.check_recovery())
        raise SystemExit(0 if all(results) else 1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
