#!/usr/bin/env python3
"""Hold the stowed transport pose and gate the only chassis command stream."""

import math  # 导入math供本模块使用
import time  # 导入time供本模块使用

import rclpy  # 导入rclpy供本模块使用
from geometry_msgs.msg import Twist  # 导入Twist供本模块使用
from nav_msgs.msg import Odometry  # 导入Odometry供本模块使用
from rclpy.clock import Clock, ClockType  # 导入Clock, ClockType供本模块使用
from rclpy.executors import ExternalShutdownException  # 导入ExternalShutdownException供本模块使用
from rclpy.node import Node  # 导入Node供本模块使用
from rclpy.time import Time  # 导入Time供本模块使用
from sensor_msgs.msg import Imu  # 导入Imu供本模块使用
from std_msgs.msg import Float64  # 导入Float64供本模块使用


class FoldVelocityGuard(Node):  # 定义FoldVelocityGuard，用于建立仿真速度接口
    def __init__(self):  # 定义函数，用于建立仿真速度接口
        super().__init__("fold_velocity_guard")  # 调用super完成建立仿真速度接口中的当前步骤
        self.targets = {"yaw": 0.0, "fold": -1.45, "pitch": -1.45}  # 建立仿真速度接口，设置self.targets
        self.feedback = {}  # 建立仿真速度接口，设置self.feedback
        self.localization = {}  # 建立仿真速度接口，设置self.localization
        self.command = None  # 将command设为None，用于建立仿真速度接口
        self.output = self.create_publisher(Twist, "cmd_vel", 1)  # 创建发布端，用于建立仿真速度接口
        self.joints = {}  # 建立仿真速度接口，设置self.joints
        for joint in self.targets:  # 依次处理joint，用于建立仿真速度接口
            self.joints[joint] = self.create_publisher(Float64, f"gimbal_{joint}/cmd_pos", 1)  # 创建发布端，用于建立仿真速度接口
            self.create_subscription(  # 注册订阅回调，用于建立仿真速度接口
                Float64, f"gimbal_{joint}/state",  # 补充建立仿真速度接口所需的参数或表达式
                lambda msg, name=joint: self.receive_joint(name, msg), 1)  # 建立仿真速度接口，设置名称
        self.create_subscription(Twist, "cmd_vel_nav", self.receive_command, 1)  # 注册订阅回调，用于建立仿真速度接口
        self.create_subscription(  # 注册订阅回调，用于建立仿真速度接口
            Odometry, "mujoco/planar_odometry",  # 补充建立仿真速度接口所需的参数或表达式
            lambda msg: self.receive_localization("odometry", msg), 1)  # 补充建立仿真速度接口所需的参数或表达式
        self.create_subscription(  # 注册订阅回调，用于建立仿真速度接口
            Imu, "mujoco/chassis_heading",  # 补充建立仿真速度接口所需的参数或表达式
            lambda msg: self.receive_localization("IMU heading", msg), 1)  # 补充建立仿真速度接口所需的参数或表达式
        self.create_timer(0.1, self.hold_fold)  # 注册周期回调，用于建立仿真速度接口
        self.create_timer(0.02, self.update_velocity, clock=Clock(clock_type=ClockType.STEADY_TIME))  # 注册周期回调，用于建立仿真速度接口

    def receive_joint(self, name, msg):  # 定义函数，用于缓存反馈及接收时间
        self.feedback[name] = (msg.data, time.monotonic())  # 读取当前时刻，用于缓存反馈及接收时间

    def receive_command(self, msg):  # 定义函数，用于缓存反馈及接收时间
        self.command = (msg, time.monotonic())  # 读取当前时刻，用于缓存反馈及接收时间

    def receive_localization(self, name, msg):  # 定义函数，用于缓存反馈及接收时间
        self.localization[name] = (Time.from_msg(msg.header.stamp), time.monotonic())  # 读取当前时刻，用于缓存反馈及接收时间

    def hold_fold(self):  # 定义函数，用于维护仿真运输姿态
        for name, angle in self.targets.items():  # 依次处理name, angle，用于维护仿真运输姿态
            self.joints[name].publish(Float64(data=angle))  # 发布当前消息，用于维护仿真运输姿态

    def update_velocity(self):  # 定义函数，用于检查仿真状态并选择输出
        now = time.monotonic()  # 读取当前时刻，用于检查仿真状态并选择输出
        for name, target in self.targets.items():  # 依次处理name, target，用于检查仿真状态并选择输出
            angle, stamp = self.feedback.get(name, (math.nan, -math.inf))  # 同时取得angle, stamp，用于检查仿真状态并选择输出
            if now - stamp > 0.25 or not abs(angle - target) <= 0.07:  # 综合检查仿真状态并选择输出所依赖的条件
                self.command = None  # 将command设为None，用于检查仿真状态并选择输出
                self.output.publish(Twist())  # 发布零速度，停止平移与旋转
                return  # 结束本次调用（检查仿真状态并选择输出）
        sim_now = self.get_clock().now()  # 读取当前时刻，用于检查仿真状态并选择输出
        for name in ("odometry", "IMU heading"):  # 依次处理name，用于检查仿真状态并选择输出
            sample = self.localization.get(name)  # 检查仿真状态并选择输出，设置sample
            if (sample is None or now - sample[1] > 0.25  # 检查仿真状态并选择输出，检查对象是否可用
                    or not -20_000_000 <= (sim_now - sample[0]).nanoseconds <= 250_000_000):  # 合并检查仿真状态并选择输出的判定条件
                if self.command is not None:  # 检查仿真状态并选择输出，检查对象是否可用
                    self.get_logger().warning(  # 输出诊断信息，记录检查仿真状态并选择输出的情况
                        f"Holding chassis because {name} is missing or stale",  # 提供检查仿真状态并选择输出所需的文本内容
                        throttle_duration_sec=2.0)  # 检查仿真状态并选择输出，设置throttle_duration_sec
                self.command = None  # 将command设为None，用于检查仿真状态并选择输出
                self.output.publish(Twist())  # 发布零速度，停止平移与旋转
                return  # 结束本次调用（检查仿真状态并选择输出）
        if self.command is not None and now - self.command[1] <= 0.20:  # 检查仿真状态并选择输出，检查对象是否可用
            self.output.publish(self.command[0])  # 发布当前消息，用于检查仿真状态并选择输出
        else:  # 检查仿真状态并选择输出，处理其余情况
            self.output.publish(Twist())  # 发布零速度，停止平移与旋转


def main():  # 定义函数，用于管理节点生命周期
    rclpy.init()  # 初始化ROS通信上下文，用于管理节点生命周期
    node = FoldVelocityGuard()  # 管理节点生命周期，设置node
    try:  # 为管理节点生命周期设置异常处理范围
        rclpy.spin(node)  # 持续分派ROS回调，用于管理节点生命周期
    except (KeyboardInterrupt, ExternalShutdownException):  # 捕获异常，处理管理节点生命周期过程中出现的问题
        pass  # 该分支无需额外处理（管理节点生命周期）
    finally:  # 无论正常结束还是发生异常都执行清理
        node.destroy_node()  # 释放节点资源，用于管理节点生命周期
        rclpy.try_shutdown()  # 调用rclpy.try_shutdown完成管理节点生命周期中的当前步骤


if __name__ == "__main__":  # 仅在直接运行脚本时进入主函数
    main()  # 调用main完成管理节点生命周期中的当前步骤
