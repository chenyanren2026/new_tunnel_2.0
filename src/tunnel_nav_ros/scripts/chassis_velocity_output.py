#!/usr/bin/env python3
"""Forward the arbitrated chassis command in the bottom driver's frame."""

import math  # 导入math供本模块使用
import time  # 导入time供本模块使用

import rclpy  # 导入rclpy供本模块使用
from geometry_msgs.msg import Twist  # 导入Twist供本模块使用
from rclpy.clock import Clock, ClockType  # 导入Clock, ClockType供本模块使用
from rclpy.node import Node  # 导入Node供本模块使用
from rclpy.time import Time  # 导入Time供本模块使用
from tf2_ros import Buffer, TransformException, TransformListener  # 导入Buffer, TransformException, TransformListener供本模块使用


class ChassisVelocityOutput(Node):  # 定义ChassisVelocityOutput，用于连接仲裁输出
    def __init__(self):  # 定义函数，用于连接仲裁输出
        super().__init__("chassis_velocity_output")  # 调用super完成连接仲裁输出中的当前步骤
        self.driver_frame = self.declare_parameter("driver_frame", "chassis").value  # 声明并配置驱动接收速度的坐标系
        self.last_command = None  # 将last_command设为None，用于连接仲裁输出
        self.publisher = self.create_publisher(Twist, "cmd_vel", 10)  # 创建发布端，用于连接仲裁输出
        self.buffer = Buffer(node=self)  # 连接仲裁输出，设置self.buffer
        self.listener = TransformListener(self.buffer, self)  # 连接仲裁输出，设置self.listener
        self.create_subscription(Twist, "cmd_vel_selected", self.forward, 10)  # 注册订阅回调，用于连接仲裁输出
        self.create_timer(0.05, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))  # 注册周期回调，用于连接仲裁输出

    def forward(self, command):  # 定义函数，用于检查平面速度
        self.last_command = time.monotonic()  # 读取当前时刻，用于检查平面速度
        x, y, wz = command.linear.x, command.linear.y, command.angular.z  # 同时取得x, y, wz，用于检查平面速度
        if not all(math.isfinite(v) for v in (x, y, wz)):  # 检查平面速度，检查数值是否有限
            self.publisher.publish(Twist())  # 发布零速度，停止平移与旋转
            return  # 结束本次调用（检查平面速度）
        if self.driver_frame != "chassis" and (x or y):  # 综合检查查询驱动坐标系所依赖的条件
            try:  # 为查询驱动坐标系设置异常处理范围
                q = self.buffer.lookup_transform(  # 查询坐标系变换，用于查询驱动坐标系
                    self.driver_frame, "chassis", Time()  # 补充查询驱动坐标系所需的参数或表达式
                ).transform.rotation  # 补充查询驱动坐标系所需的参数或表达式
            except TransformException as error:  # 捕获异常，处理查询驱动坐标系过程中出现的问题
                self.get_logger().warning(str(error), throttle_duration_sec=2.0)  # 输出诊断信息，记录查询驱动坐标系的情况
                self.publisher.publish(Twist())  # 发布零速度，停止平移与旋转
                return  # 结束本次调用（查询驱动坐标系）
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))  # 旋转平移分量，计算平面航向角
            if not math.isfinite(yaw):  # 旋转平移分量，检查数值是否有限
                self.publisher.publish(Twist())  # 发布零速度，停止平移与旋转
                return  # 结束本次调用（旋转平移分量）
            c, s = math.cos(yaw), math.sin(yaw)  # 同时取得c, s，用于旋转平移分量
            x, y = c * x - s * y, s * x + c * y  # 旋转平移向量，角速度保持原符号
        # The driver accepts exactly three planar components, including signed yaw rate.
        output = Twist()  # 发布驱动速度，设置output
        output.linear.x, output.linear.y, output.angular.z = x, y, wz  # 同时取得output.linear.x, output.linear.y, output.angular.z，用于发布驱动速度
        self.publisher.publish(output)  # 发布当前消息，用于发布驱动速度

    def watchdog(self):  # 定义函数，用于检查命令超时
        if self.last_command is None or time.monotonic() - self.last_command > 0.25:  # 检查命令超时，检查对象是否可用
            self.publisher.publish(Twist())  # 发布零速度，停止平移与旋转


def main():  # 定义函数，用于管理节点生命周期
    rclpy.init()  # 初始化ROS通信上下文，用于管理节点生命周期
    node = ChassisVelocityOutput()  # 管理节点生命周期，设置node
    try:  # 为管理节点生命周期设置异常处理范围
        rclpy.spin(node)  # 持续分派ROS回调，用于管理节点生命周期
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):  # 捕获异常，处理管理节点生命周期过程中出现的问题
        pass  # 该分支无需额外处理（管理节点生命周期）
    finally:  # 无论正常结束还是发生异常都执行清理
        node.destroy_node()  # 释放节点资源，用于管理节点生命周期
        if rclpy.ok():  # 管理节点生命周期，检查rclpy.ok是否成立
            rclpy.shutdown()  # 关闭ROS通信上下文，用于管理节点生命周期


if __name__ == "__main__":  # 仅在直接运行脚本时进入主函数
    main()  # 调用main完成管理节点生命周期中的当前步骤
