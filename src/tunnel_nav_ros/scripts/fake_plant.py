#!/usr/bin/env python3
# Copyright 2026 tunnel_nav authors. Apache-2.0.
"""Desk-test plant: a kinematic stand-in for the robot.

It integrates whatever arrives on the tunnel command topic and publishes
``/odom`` plus the ``map -> odom -> chassis`` transforms, so the whole state
machine (folding -> gate -> commit -> transit -> exit) can be exercised on a
laptop with no simulator, no field and no hardware.

    ros2 run tunnel_nav_ros fake_plant.py --ros-args \
        -p initial_x:=9.725 -p initial_y:=1.075 -p initial_yaw:=0.0

The south bore of rmuc_2027 has its gate at (9.725, 1.075) with yaw 0, which is
exactly where the node has to be for an immediate commit, so those are the
defaults. ``-p noise:=0.02`` adds proportional odometry drift.
"""
import math  # 导入math供本模块使用

import rclpy  # 导入rclpy供本模块使用
from geometry_msgs.msg import TransformStamped, Twist  # 导入TransformStamped, Twist供本模块使用
from nav_msgs.msg import Odometry  # 导入Odometry供本模块使用
from rclpy.node import Node  # 导入Node供本模块使用
from tf2_ros import TransformBroadcaster  # 导入TransformBroadcaster供本模块使用


class FakePlant(Node):  # 定义FakePlant，用于创建简化运动模型
    def __init__(self) -> None:  # 定义函数，用于创建简化运动模型
        super().__init__("fake_plant")  # 调用super完成创建简化运动模型中的当前步骤
        self.x = float(self.declare_parameter("initial_x", 9.725).value)  # 声明并配置initial_x
        self.y = float(self.declare_parameter("initial_y", 1.075).value)  # 声明并配置initial_y
        self.yaw = float(self.declare_parameter("initial_yaw", 0.0).value)  # 声明并配置initial_yaw
        self.noise = float(self.declare_parameter("noise", 0.0).value)  # 声明并配置noise
        self.map_frame = str(self.declare_parameter("map_frame", "map").value)  # 声明并配置地图坐标系
        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)  # 声明并配置odom_frame
        self.base_frame = str(self.declare_parameter("base_frame", "chassis").value)  # 声明并配置车体坐标系
        rate = float(self.declare_parameter("rate", 50.0).value)  # 声明并配置rate
        cmd_topic = str(self.declare_parameter("cmd_topic", "cmd_vel_tunnel").value)  # 声明并配置cmd_topic

        self.vx = 0.0  # 将速度的X分量设为0.0，用于创建简化运动模型
        self.vy = 0.0  # 将速度的Y分量设为0.0，用于创建简化运动模型
        self.wz = 0.0  # 将绕竖轴的角速度设为0.0，用于创建简化运动模型
        self.odom_pub = self.create_publisher(Odometry, "odom", 20)  # 创建发布端，用于创建简化运动模型
        self.tf = TransformBroadcaster(self)  # 创建简化运动模型，设置self.tf
        self.create_subscription(Twist, cmd_topic, self.on_cmd, 10)  # 注册订阅回调，用于创建简化运动模型
        self.dt = 1.0 / max(rate, 1.0)  # 创建简化运动模型，计算时间间隔
        self.create_timer(self.dt, self.step)  # 注册周期回调，用于创建简化运动模型
        self.get_logger().info(  # 输出诊断信息，记录创建简化运动模型的情况
            "fake plant at (%.3f, %.3f, %.3f), listening on %s" % (self.x, self.y, self.yaw, cmd_topic)  # 提供创建简化运动模型所需的文本内容
        )  # 结束创建简化运动模型的当前参数或元素列表

    def on_cmd(self, msg: Twist) -> None:  # 定义函数，用于接收速度命令
        self.vx = msg.linear.x  # 接收速度命令，设置速度的X分量
        self.vy = msg.linear.y  # 接收速度命令，设置速度的Y分量
        self.wz = msg.angular.z  # 接收速度命令，设置绕竖轴的角速度

    def step(self) -> None:  # 定义函数，用于积分平面运动并更新反馈
        c, s = math.cos(self.yaw), math.sin(self.yaw)  # 同时取得c, s，用于积分平面运动并更新反馈
        self.x += (c * self.vx - s * self.vy) * self.dt  # 积分平面运动并更新反馈，累加self.x
        self.y += (s * self.vx + c * self.vy) * self.dt  # 积分平面运动并更新反馈，累加self.y
        self.yaw += self.wz * self.dt  # 积分平面运动并更新反馈，累加平面航向角
        if self.noise > 0.0:  # 积分平面运动并更新反馈，检查self.noise大于0.0是否成立
            # bounded drift, enough to see the tracker correct without losing the bore
            self.x += self.noise * self.dt * math.sin(self.x * 3.1)  # 积分平面运动并更新反馈，累加self.x
            self.y += self.noise * self.dt * math.cos(self.y * 2.7)  # 积分平面运动并更新反馈，累加self.y

        now = self.get_clock().now().to_msg()  # 读取当前时刻，用于积分平面运动并更新反馈
        tf_map = TransformStamped()  # 积分平面运动并更新反馈，设置tf_map
        tf_map.header.stamp = now  # 积分平面运动并更新反馈，设置消息时间戳
        tf_map.header.frame_id = self.map_frame  # 积分平面运动并更新反馈，设置参考坐标系
        tf_map.child_frame_id = self.odom_frame  # 积分平面运动并更新反馈，设置子坐标系
        tf_map.transform.rotation.w = 1.0  # 将w设为1.0，用于积分平面运动并更新反馈
        tf_base = TransformStamped()  # 积分平面运动并更新反馈，设置tf_base
        tf_base.header.stamp = now  # 积分平面运动并更新反馈，设置消息时间戳
        tf_base.header.frame_id = self.odom_frame  # 积分平面运动并更新反馈，设置参考坐标系
        tf_base.child_frame_id = self.base_frame  # 积分平面运动并更新反馈，设置子坐标系
        tf_base.transform.translation.x = self.x  # 积分平面运动并更新反馈，设置tf_base.transform.translation.x
        tf_base.transform.translation.y = self.y  # 积分平面运动并更新反馈，设置tf_base.transform.translation.y
        tf_base.transform.rotation.z = math.sin(self.yaw * 0.5)  # 积分平面运动并更新反馈，计算tf_base.transform.rotation.z
        tf_base.transform.rotation.w = math.cos(self.yaw * 0.5)  # 积分平面运动并更新反馈，计算tf_base.transform.rotation.w
        self.tf.sendTransform([tf_map, tf_base])  # 调用self.tf.sendTransform完成积分平面运动并更新反馈中的当前步骤

        odom = Odometry()  # 积分平面运动并更新反馈，设置里程计数据
        odom.header.stamp = now  # 积分平面运动并更新反馈，设置消息时间戳
        odom.header.frame_id = self.odom_frame  # 积分平面运动并更新反馈，设置参考坐标系
        odom.child_frame_id = self.base_frame  # 积分平面运动并更新反馈，设置子坐标系
        odom.pose.pose.position.x = self.x  # 积分平面运动并更新反馈，设置odom.pose.pose.position.x
        odom.pose.pose.position.y = self.y  # 积分平面运动并更新反馈，设置odom.pose.pose.position.y
        odom.pose.pose.orientation = tf_base.transform.rotation  # 积分平面运动并更新反馈，设置odom.pose.pose.orientation
        odom.twist.twist.linear.x = self.vx  # 积分平面运动并更新反馈，设置odom.twist.twist.linear.x
        odom.twist.twist.linear.y = self.vy  # 积分平面运动并更新反馈，设置odom.twist.twist.linear.y
        odom.twist.twist.angular.z = self.wz  # 积分平面运动并更新反馈，设置odom.twist.twist.angular.z
        self.odom_pub.publish(odom)  # 发布当前消息，用于积分平面运动并更新反馈


def main() -> None:  # 定义函数，用于管理节点生命周期
    rclpy.init()  # 初始化ROS通信上下文，用于管理节点生命周期
    node = FakePlant()  # 管理节点生命周期，设置node
    try:  # 为管理节点生命周期设置异常处理范围
        rclpy.spin(node)  # 持续分派ROS回调，用于管理节点生命周期
    except KeyboardInterrupt:  # 捕获异常，处理管理节点生命周期过程中出现的问题
        pass  # 该分支无需额外处理（管理节点生命周期）
    finally:  # 无论正常结束还是发生异常都执行清理
        node.destroy_node()  # 释放节点资源，用于管理节点生命周期
        rclpy.shutdown()  # 关闭ROS通信上下文，用于管理节点生命周期


if __name__ == "__main__":  # 仅在直接运行脚本时进入主函数
    main()  # 调用main完成管理节点生命周期中的当前步骤
