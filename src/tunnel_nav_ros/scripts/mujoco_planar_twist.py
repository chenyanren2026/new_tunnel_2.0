#!/usr/bin/env python3
"""Prepare planar odometry and chassis heading for the RMUL simulation EKF."""

import math  # 导入math供本模块使用
from collections import deque  # 导入deque供本模块使用

import rclpy  # 导入rclpy供本模块使用
from nav_msgs.msg import Odometry  # 导入Odometry供本模块使用
from rclpy.executors import ExternalShutdownException  # 导入ExternalShutdownException供本模块使用
from rclpy.node import Node  # 导入Node供本模块使用
from rclpy.qos import qos_profile_sensor_data  # 导入qos_profile_sensor_data供本模块使用
from rclpy.time import Time  # 导入Time供本模块使用
from sensor_msgs.msg import Imu  # 导入Imu供本模块使用
from tf2_ros import Buffer, TransformException, TransformListener  # 导入Buffer, TransformException, TransformListener供本模块使用
from tf_transformations import quaternion_inverse, quaternion_multiply  # 导入quaternion_inverse, quaternion_multiply供本模块使用


def quaternion(msg):  # 定义函数，用于提取平面航向
    return msg.x, msg.y, msg.z, msg.w  # 提取平面航向，返回表达式的计算结果


def yaw(q):  # 定义函数，用于提取平面航向
    x, y, z, w = q  # 同时取得x, y, z, w，用于提取平面航向
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))  # 提取平面航向，返回由向量方向求得的航向角


class MujocoPlanarTwist(Node):  # 定义MujocoPlanarTwist，用于连接仿真传感器
    def __init__(self):  # 定义函数，用于连接仿真传感器
        super().__init__("mujoco_planar_twist")  # 调用super完成连接仿真传感器中的当前步骤
        self.output = self.create_publisher(Odometry, "mujoco/planar_odometry", 10)  # 创建发布端，用于连接仿真传感器
        self.heading = self.create_publisher(Imu, "mujoco/chassis_heading", 10)  # 创建发布端，用于连接仿真传感器
        self.tf_buffer = Buffer(node=self)  # 连接仿真传感器，设置self.tf_buffer
        self.tf_listener = TransformListener(self.tf_buffer, self)  # 连接仿真传感器，设置self.tf_listener
        self.imu_samples = deque(maxlen=30)  # 连接仿真传感器，设置self.imu_samples
        self.create_subscription(Odometry, "odom", self.convert, qos_profile_sensor_data)  # 注册订阅回调，用于连接仿真传感器
        self.create_subscription(Imu, "sensors/mid360/imu", self.receive_imu, qos_profile_sensor_data)  # 注册订阅回调，用于连接仿真传感器
        self.create_timer(0.01, self.publish_heading)  # 注册周期回调，用于连接仿真传感器

    def convert(self, source):  # 定义函数，用于验证里程计
        pose = source.pose.pose  # 验证里程计，设置pose
        world = source.twist.twist  # 验证里程计，设置world
        q = quaternion(pose.orientation)  # 验证里程计，设置q
        if (source.header.frame_id != "odom" or source.child_frame_id != "chassis"  # 验证里程计，判断是否进入该分支
                or not all(map(math.isfinite, (*q, pose.position.x, pose.position.y,  # 定义函数，用于验证里程计
                                               world.linear.x, world.linear.y, world.angular.z)))  # 补充验证里程计所需的参数或表达式
                or abs(math.hypot(*q) - 1.0) > 0.01):  # 声明abs，用于验证里程计
            self.get_logger().warning("Invalid RMUL odometry sample", throttle_duration_sec=2.0)  # 输出诊断信息，记录验证里程计的情况
            return  # 结束本次调用（验证里程计）
        heading = yaw(q)  # 将世界系速度旋至车体，设置heading
        cos_yaw, sin_yaw = math.cos(heading), math.sin(heading)  # 同时取得cos_yaw, sin_yaw，用于将世界系速度旋至车体
        msg = Odometry(header=source.header, child_frame_id=source.child_frame_id)  # 将世界系速度旋至车体，设置msg
        msg.pose.pose.position.x = pose.position.x  # 将世界系速度旋至车体，设置msg.pose.pose.position.x
        msg.pose.pose.position.y = pose.position.y  # 将世界系速度旋至车体，设置msg.pose.pose.position.y
        msg.pose.pose.orientation.w = 1.0  # 将w设为1.0，用于将世界系速度旋至车体
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.000025  # 将世界系速度旋至车体，设置msg.pose.covariance
        msg.twist.twist.linear.x = cos_yaw * world.linear.x + sin_yaw * world.linear.y  # 地图平面速度在车头方向的投影
        msg.twist.twist.linear.y = -sin_yaw * world.linear.x + cos_yaw * world.linear.y  # 地图平面速度在车体左侧方向的投影
        msg.twist.twist.angular.z = world.angular.z  # 将世界系速度旋至车体，设置msg.twist.twist.angular.z
        for index in (0, 7, 35):  # 依次处理index，用于将世界系速度旋至车体
            msg.twist.covariance[index] = 0.0001  # 将世界系速度旋至车体，设置msg.twist.covariance
        self.output.publish(msg)  # 发布当前消息，用于将世界系速度旋至车体

    def receive_imu(self, source):  # 定义函数，用于按时间缓存惯导数据
        if self.imu_samples and Time.from_msg(source.header.stamp) < Time.from_msg(  # 按时间缓存惯导数据，判断是否进入该分支
                self.imu_samples[-1].header.stamp):  # 补充按时间缓存惯导数据所需的参数或表达式
            self.imu_samples.clear()  # 调用self.imu_samples.clear完成按时间缓存惯导数据中的当前步骤
        self.imu_samples.append(source)  # 将新项加入列表，用于按时间缓存惯导数据

    def publish_heading(self):  # 定义函数，用于检查惯导样本时效
        now = self.get_clock().now()  # 读取当前时刻，用于检查惯导样本时效
        while self.imu_samples:  # 检查惯导样本时效，条件成立时继续迭代
            source = self.imu_samples[0]  # 检查惯导样本时效，设置source
            stamp = Time.from_msg(source.header.stamp)  # 检查惯导样本时效，设置消息时间戳
            age = (now - stamp).nanoseconds  # 检查惯导样本时效，计算age
            sensor_q = quaternion(source.orientation)  # 检查惯导样本时效，设置sensor_q
            if (not stamp.nanoseconds or abs(age) > 150_000_000  # 检查惯导样本时效，判断是否进入该分支
                    or source.orientation_covariance[0] < 0.0  # 合并检查惯导样本时效的判定条件
                    or not all(map(math.isfinite, sensor_q))  # 声明all，用于检查惯导样本时效
                    or abs(math.hypot(*sensor_q) - 1.0) > 0.01):  # 声明abs，用于检查惯导样本时效
                self.imu_samples.popleft()  # 调用self.imu_samples.popleft完成检查惯导样本时效中的当前步骤
                continue  # 跳到下一次迭代（检查惯导样本时效）
            if age < 0:  # 检查惯导样本时效，检查age小于0是否成立
                return  # 结束本次调用（检查惯导样本时效）
            try:  # 为补偿传感器安装姿态设置异常处理范围
                mount = self.tf_buffer.lookup_transform("chassis", source.header.frame_id, stamp)  # 查询坐标系变换，用于补偿传感器安装姿态
            except TransformException:  # 捕获异常，处理补偿传感器安装姿态过程中出现的问题
                # Joint TF can arrive after the IMU for the same simulation step.
                return  # 结束本次调用（补偿传感器安装姿态）

            self.imu_samples.popleft()  # 调用self.imu_samples.popleft完成补偿传感器安装姿态中的当前步骤
            heading = yaw(quaternion_multiply(  # 补偿传感器安装姿态，设置heading
                sensor_q, quaternion_inverse(quaternion(mount.transform.rotation))))  # 声明quaternion_inverse，用于补偿传感器安装姿态
            msg = Imu()  # 补偿传感器安装姿态，设置msg
            msg.header.stamp = source.header.stamp  # 补偿传感器安装姿态，设置消息时间戳
            msg.header.frame_id = "chassis"  # 补偿传感器安装姿态，设置参考坐标系
            msg.orientation.z = math.sin(heading / 2)  # 补偿传感器安装姿态，计算msg.orientation.z
            msg.orientation.w = math.cos(heading / 2)  # 补偿传感器安装姿态，计算msg.orientation.w
            msg.orientation_covariance[0] = msg.orientation_covariance[4] = 0.0001  # 补偿传感器安装姿态，设置msg.orientation_covariance
            msg.orientation_covariance[8] = 0.0001  # 补偿传感器安装姿态，设置msg.orientation_covariance
            # The gimbal's angular motion is included in the sensor gyro.
            msg.angular_velocity_covariance[0] = -1.0  # 补偿传感器安装姿态，设置msg.angular_velocity_covariance
            msg.linear_acceleration_covariance[0] = -1.0  # 补偿传感器安装姿态，设置msg.linear_acceleration_covariance
            self.heading.publish(msg)  # 发布当前消息，用于补偿传感器安装姿态


def main():  # 定义函数，用于管理节点生命周期
    rclpy.init()  # 初始化ROS通信上下文，用于管理节点生命周期
    node = MujocoPlanarTwist()  # 管理节点生命周期，设置node
    try:  # 为管理节点生命周期设置异常处理范围
        rclpy.spin(node)  # 持续分派ROS回调，用于管理节点生命周期
    except (KeyboardInterrupt, ExternalShutdownException):  # 捕获异常，处理管理节点生命周期过程中出现的问题
        pass  # 该分支无需额外处理（管理节点生命周期）
    finally:  # 无论正常结束还是发生异常都执行清理
        node.destroy_node()  # 释放节点资源，用于管理节点生命周期
        rclpy.try_shutdown()  # 调用rclpy.try_shutdown完成管理节点生命周期中的当前步骤


if __name__ == "__main__":  # 仅在直接运行脚本时进入主函数
    main()  # 调用main完成管理节点生命周期中的当前步骤
