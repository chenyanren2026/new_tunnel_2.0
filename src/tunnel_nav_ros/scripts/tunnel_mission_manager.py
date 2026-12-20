#!/usr/bin/env python3
# Copyright 2026 tunnel_nav authors. Apache-2.0.
"""Mission layer for "Nav2 outside, tunnel_nav inside" navigation.

One final ``NavigateToPose`` goal is accepted on ``/tunnel_nav/navigate``.
The manager inspects the current pose and the goal, finds the first tunnel
crossing, calls ``/tunnel_nav/traverse_tunnel`` for it, then repeats (so a
route crossing several bores works) and finally hands the last leg to Nav2.

The tunnel node still owns the approach/gate/transit/exit sequence. This node
only decides *when* the tunnel action must run and *which direction* it must
take. A plain Nav2 goal never triggers the tunnel node by itself.
"""

from __future__ import annotations  # 导入annotations供本模块使用

import json  # 导入json供本模块使用
import math  # 导入math供本模块使用
import os  # 导入os供本模块使用
import threading  # 导入threading供本模块使用
import time  # 导入time供本模块使用
from dataclasses import dataclass  # 导入dataclass供本模块使用
from typing import List, Optional, Tuple  # 导入List, Optional, Tuple供本模块使用

import rclpy  # 导入rclpy供本模块使用
import yaml  # 导入yaml供本模块使用
from action_msgs.msg import GoalStatus  # 导入GoalStatus供本模块使用
from ament_index_python.packages import get_package_share_directory  # 导入get_package_share_directory供本模块使用
from builtin_interfaces.msg import Duration  # 导入Duration供本模块使用
from geometry_msgs.msg import PoseStamped  # 导入PoseStamped供本模块使用
from nav2_msgs.action import NavigateToPose  # 导入NavigateToPose供本模块使用
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse  # 导入ActionClient, ActionServer, CancelResponse, GoalResponse供本模块使用
from rclpy.callback_groups import ReentrantCallbackGroup  # 导入ReentrantCallbackGroup供本模块使用
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # 导入MultiThreadedExecutor, SingleThreadedExecutor供本模块使用
from rclpy.node import Node  # 导入Node供本模块使用
from rclpy.parameter import Parameter  # 导入Parameter供本模块使用
from rclpy.time import Time  # 导入Time供本模块使用
from std_msgs.msg import String  # 导入String供本模块使用
from tf2_ros import Buffer, TransformListener  # 导入Buffer, TransformListener供本模块使用
from tunnel_nav_msgs.action import TunnelTraverse  # 导入TunnelTraverse供本模块使用


@dataclass  # 为后续定义应用dataclass装饰器
class TunnelSpec:  # 定义TunnelSpec，用于描述通道
    tunnel_id: str  # 声明str，用于描述通道
    x0: float  # 声明float，用于描述通道
    y0: float  # 声明float，用于描述通道
    x1: float  # 声明float，用于描述通道
    y1: float  # 声明float，用于描述通道
    width: float = 0.75  # 描述通道，设置float
    clearance: float = 99.0  # 描述通道，设置float
    speed_limit: float = 2.5  # 描述通道，设置float
    bidirectional: bool = True  # 将bool置为真（描述通道）

    @property  # 为后续定义应用property装饰器
    def p0(self) -> Tuple[float, float]:  # 定义函数，用于描述通道
        return (self.x0, self.y0)  # 描述通道，返回(self.x0, self.y0)

    @property  # 为后续定义应用property装饰器
    def p1(self) -> Tuple[float, float]:  # 定义函数，用于描述通道
        return (self.x1, self.y1)  # 描述通道，返回(self.x1, self.y1)

    @property  # 为后续定义应用property装饰器
    def length(self) -> float:  # 定义函数，用于描述通道
        return math.hypot(self.x1 - self.x0, self.y1 - self.y0)  # 描述通道，返回表达式的计算结果


@dataclass  # 为后续定义应用dataclass装饰器
class CallResult:  # 定义CallResult，用于封装动作结果
    status: int  # 声明int，用于封装动作结果
    success: bool  # 声明bool，用于封装动作结果
    message: str  # 声明str，用于封装动作结果


def _sub(a: Tuple[float, float], b: Tuple[float, float]) -> Tuple[float, float]:  # 定义函数，用于平面几何
    return (a[0] - b[0], a[1] - b[1])  # 平面几何，返回表达式的计算结果


def _dot(a: Tuple[float, float], b: Tuple[float, float]) -> float:  # 定义函数，用于平面几何
    return a[0] * b[0] + a[1] * b[1]  # 平面几何，返回表达式的计算结果


def _cross(a: Tuple[float, float], b: Tuple[float, float]) -> float:  # 定义函数，用于平面几何
    return a[0] * b[1] - a[1] * b[0]  # 平面几何，返回表达式的计算结果


def segment_intersection(  # 定义函数，用于判断两线段相交
    p: Tuple[float, float],  # 补充判断两线段相交所需的参数或表达式
    q: Tuple[float, float],  # 补充判断两线段相交所需的参数或表达式
    a: Tuple[float, float],  # 补充判断两线段相交所需的参数或表达式
    b: Tuple[float, float],  # 补充判断两线段相交所需的参数或表达式
) -> Optional[Tuple[float, float]]:  # 补充判断两线段相交所需的参数或表达式
    """Return (t along p->q, u along a->b) or None."""
    r = _sub(q, p)  # 判断两线段相交，设置r
    s = _sub(b, a)  # 判断两线段相交，设置s
    denom = _cross(r, s)  # 判断两线段相交，设置denom
    if abs(denom) < 1e-9:  # 判断两线段相交，无法得到有效结果时返回空值
        return None  # 判断两线段相交，返回空结果
    ap = _sub(a, p)  # 判断两线段相交，设置ap
    t = _cross(ap, s) / denom  # 判断两线段相交，计算t
    u = _cross(ap, r) / denom  # 判断两线段相交，计算u
    if -1e-6 <= t <= 1.0 + 1e-6 and -1e-6 <= u <= 1.0 + 1e-6:  # 综合检查判断两线段相交所依赖的条件
        return (max(0.0, min(1.0, t)), max(0.0, min(1.0, u)))  # 判断两线段相交，返回表达式的计算结果
    return None  # 判断两线段相交，返回空结果


def load_tunnels(path: str) -> List[TunnelSpec]:  # 定义函数，用于载入通道清单
    with open(path, "r", encoding="utf-8") as f:  # 载入通道清单，设置encoding
        data = yaml.safe_load(f)  # 载入通道清单，设置data
    raw = (data or {}).get("tunnels", [])  # 定义局部回调，用于载入通道清单
    tunnels: List[TunnelSpec] = []  # 定义局部回调，用于载入通道清单
    for e in raw:  # 依次处理e，用于载入通道清单
        tunnels.append(  # 将新项加入列表，用于载入通道清单
            TunnelSpec(  # 调用TunnelSpec完成载入通道清单中的当前步骤
                tunnel_id=str(e["id"]),  # 载入通道清单，设置隧道标识
                x0=float(e["x0"]),  # 载入通道清单，设置x0
                y0=float(e["y0"]),  # 载入通道清单，设置y0
                x1=float(e["x1"]),  # 载入通道清单，设置x1
                y1=float(e["y1"]),  # 载入通道清单，设置y1
                width=float(e.get("width", 0.75)),  # 载入通道清单，设置通道净宽（米）
                clearance=float(e.get("clearance", 99.0)),  # 载入通道清单，设置顶部净空（米）
                speed_limit=float(e.get("speed_limit", 2.5)),  # 载入通道清单，设置速度上限
                bidirectional=bool(e.get("bidirectional", True)),  # 载入通道清单，设置是否允许双向通过
            )  # 结束载入通道清单的当前参数或元素列表
        )  # 结束载入通道清单的当前参数或元素列表
    return tunnels  # 载入通道清单，返回tunnels


class MissionClientNode(Node):  # 定义MissionClientNode，用于创建独立动作客户端
    """Action clients + TF in a private executor so the mission can block."""

    _counter = 0  # 将_counter设为0，用于创建独立动作客户端

    def __init__(self, parent: "TunnelMissionManager") -> None:  # 定义函数，用于创建独立动作客户端
        MissionClientNode._counter += 1  # 创建独立动作客户端，累加MissionClientNode._counter
        super().__init__(  # 调用super完成创建独立动作客户端中的当前步骤
            f"tunnel_mission_client_{MissionClientNode._counter}",  # 提供创建独立动作客户端所需的文本内容
            # The launch action adds a process-wide `__node` remap. Do not let
            # it rename this helper node to the manager name: two nodes with
            # the same name collide on parameters/services and break shutdown.
            use_global_arguments=False,  # 创建独立动作客户端，设置use_global_arguments
            namespace=parent.get_namespace(),  # 限制辅助实现仅在当前编译单元可见
            parameter_overrides=[  # 创建独立动作客户端，设置parameter_overrides
                Parameter(  # 调用Parameter完成创建独立动作客户端中的当前步骤
                    "use_sim_time",  # 提供创建独立动作客户端所需的文本内容
                    Parameter.Type.BOOL,  # 补充创建独立动作客户端所需的参数或表达式
                    bool(parent.get_parameter("use_sim_time").value),  # 读取运行参数，用于创建独立动作客户端
                )  # 结束创建独立动作客户端的当前参数或元素列表
            ],  # 结束创建独立动作客户端的当前参数或元素列表
        )  # 结束创建独立动作客户端的当前参数或元素列表
        self.nav2_action = str(parent.get_parameter("nav2_action").value)  # 读取运行参数，用于创建独立动作客户端
        self.tunnel_action = str(parent.get_parameter("tunnel_action").value)  # 读取运行参数，用于创建独立动作客户端
        self.map_frame = str(parent.get_parameter("map_frame").value)  # 读取运行参数，用于创建独立动作客户端
        self.base_frame = str(parent.get_parameter("base_frame").value)  # 读取运行参数，用于创建独立动作客户端

        self.nav_client = ActionClient(self, NavigateToPose, self.nav2_action)  # 创建独立动作客户端，设置self.nav_client
        self.tunnel_client = ActionClient(self, TunnelTraverse, self.tunnel_action)  # 创建独立动作客户端，设置self.tunnel_client
        self.tf_buffer = parent.tf_buffer  # 创建独立动作客户端，设置self.tf_buffer

        # Do not assign to Node.executor: rclpy owns that attribute. Keep our
        # private executor separate from the node's parent executor.
        self._mission_executor = SingleThreadedExecutor()  # 创建独立动作客户端，设置self._mission_executor
        self._mission_executor.add_node(self)  # 调用self._mission_executor.add_node完成创建独立动作客户端中的当前步骤
        self._spin_thread = threading.Thread(  # 创建独立动作客户端，设置self._spin_thread
            target=self._mission_executor.spin, daemon=True  # 创建独立动作客户端，设置target
        )  # 结束创建独立动作客户端的当前参数或元素列表
        self._spin_thread.start()  # 调用self._spin_thread.start完成创建独立动作客户端中的当前步骤

    def shutdown(self) -> None:  # 定义函数，用于释放客户端资源
        self._mission_executor.shutdown()  # 调用self._mission_executor.shutdown完成释放客户端资源中的当前步骤
        if self._spin_thread.is_alive():  # 释放客户端资源，检查self._spin_thread.is_alive是否成立
            self._spin_thread.join(timeout=3.0)  # 释放客户端资源，设置timeout
        # Destroying the node while its executor thread is still unwinding
        # raises rclpy InvalidHandle ("destruction was requested") and can
        # leave the process spinning. Only destroy after the thread is gone.
        if not self._spin_thread.is_alive():  # 释放客户端资源，检查not self._spin_thread.is_alive是否成立
            self.destroy_node()  # 释放节点资源，用于释放客户端资源

    def wait_future(self, future, timeout: Optional[float], cancel_check) -> bool:  # 定义函数，用于等待异步结果或取消
        start = time.monotonic()  # 读取当前时刻，用于等待异步结果或取消
        while not future.done():  # 等待异步结果或取消，条件成立时继续迭代
            if cancel_check():  # 等待异步结果或取消，检查cancel_check是否成立
                return False  # 等待异步结果或取消，返回False
            if timeout is not None and time.monotonic() - start > timeout:  # 等待异步结果或取消，检查对象是否可用
                return False  # 等待异步结果或取消，返回False
            time.sleep(0.02)  # 调用time.sleep完成等待异步结果或取消中的当前步骤
        return True  # 等待异步结果或取消，返回True

    def current_pose(self) -> Optional[PoseStamped]:  # 定义函数，用于获取当前位姿
        try:  # 为获取当前位姿设置异常处理范围
            tf = self.tf_buffer.lookup_transform(  # 查询坐标系变换，用于获取当前位姿
                self.map_frame, self.base_frame, Time()  # 补充获取当前位姿所需的参数或表达式
            )  # 结束获取当前位姿的当前参数或元素列表
        except Exception:  # 捕获异常，处理获取当前位姿过程中出现的问题
            return None  # 获取当前位姿，返回空结果
        ps = PoseStamped()  # 获取当前位姿，设置ps
        ps.header.frame_id = self.map_frame  # 获取当前位姿，设置参考坐标系
        ps.header.stamp = tf.header.stamp  # 获取当前位姿，设置消息时间戳
        ps.pose.position.x = float(tf.transform.translation.x)  # 获取当前位姿，设置ps.pose.position.x
        ps.pose.position.y = float(tf.transform.translation.y)  # 获取当前位姿，设置ps.pose.position.y
        ps.pose.position.z = float(tf.transform.translation.z)  # 获取当前位姿，设置ps.pose.position.z
        ps.pose.orientation = tf.transform.rotation  # 获取当前位姿，设置ps.pose.orientation
        return ps  # 获取当前位姿，返回ps

    def wait_for_pose(self, timeout: float = 8.0) -> Optional[PoseStamped]:  # 定义函数，用于获取当前位姿
        start = time.monotonic()  # 读取当前时刻，用于获取当前位姿
        while time.monotonic() - start < timeout:  # 获取当前位姿，条件成立时继续迭代
            pose = self.current_pose()  # 获取当前位姿，设置pose
            if pose is not None:  # 获取当前位姿，检查对象是否可用
                return pose  # 获取当前位姿，返回pose
            time.sleep(0.05)  # 调用time.sleep完成获取当前位姿中的当前步骤
        return None  # 获取当前位姿，返回空结果

    def call_nav2(  # 定义函数，用于调用普通导航
        self,  # 补充调用普通导航所需的参数或表达式
        goal_pose: PoseStamped,  # 补充调用普通导航所需的参数或表达式
        feedback_cb,  # 补充调用普通导航所需的参数或表达式
        cancel_check,  # 补充调用普通导航所需的参数或表达式
    ) -> CallResult:  # 补充调用普通导航所需的参数或表达式
        if not self.nav_client.wait_for_server(timeout_sec=8.0):  # 综合检查调用普通导航所依赖的条件
            return CallResult(GoalStatus.STATUS_ABORTED, False, "no Nav2 action server")  # 调用普通导航，返回表达式的计算结果
        goal = NavigateToPose.Goal()  # 调用普通导航，设置目标
        goal.pose = goal_pose  # 调用普通导航，设置goal.pose
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=feedback_cb)  # 调用普通导航，设置send_future
        if not self.wait_future(send_future, 8.0, cancel_check):  # 综合检查调用普通导航所依赖的条件
            return CallResult(GoalStatus.STATUS_CANCELED, False, "Nav2 goal send timeout/cancel")  # 调用普通导航，返回表达式的计算结果
        goal_handle = send_future.result()  # 调用普通导航，设置goal_handle
        if goal_handle is None or not goal_handle.accepted:  # 调用普通导航，检查对象是否可用
            return CallResult(GoalStatus.STATUS_ABORTED, False, "Nav2 goal rejected")  # 调用普通导航，返回表达式的计算结果
        result_future = goal_handle.get_result_async()  # 调用普通导航，设置result_future
        if not self.wait_future(result_future, None, cancel_check):  # 调用普通导航，检查对象是否可用
            goal_handle.cancel_goal_async()  # 调用goal_handle.cancel_goal_async完成调用普通导航中的当前步骤
            return CallResult(GoalStatus.STATUS_CANCELED, False, "Nav2 goal canceled")  # 调用普通导航，返回表达式的计算结果
        wrapped = result_future.result()  # 调用普通导航，设置wrapped
        if wrapped is None:  # 调用普通导航，检查对象是否可用
            return CallResult(GoalStatus.STATUS_ABORTED, False, "no Nav2 result")  # 调用普通导航，返回表达式的计算结果
        ok = wrapped.status == GoalStatus.STATUS_SUCCEEDED  # 调用普通导航，设置ok
        msg = "Nav2 succeeded" if ok else f"Nav2 status {wrapped.status}"  # 调用普通导航，设置msg
        if wrapped.result is not None and wrapped.result.error_msg:  # 调用普通导航，检查对象是否可用
            msg = wrapped.result.error_msg  # 调用普通导航，设置msg
        return CallResult(wrapped.status, ok, msg)  # 调用普通导航，返回表达式的计算结果

    def call_tunnel(  # 定义函数，用于调用穿洞动作
        self,  # 补充调用穿洞动作所需的参数或表达式
        tunnel: TunnelSpec,  # 补充调用穿洞动作所需的参数或表达式
        reverse: bool,  # 补充调用穿洞动作所需的参数或表达式
        speed_scale: float,  # 补充调用穿洞动作所需的参数或表达式
        lateral_tolerance: float,  # 补充调用穿洞动作所需的参数或表达式
        feedback_cb,  # 补充调用穿洞动作所需的参数或表达式
        cancel_check,  # 补充调用穿洞动作所需的参数或表达式
    ) -> CallResult:  # 补充调用穿洞动作所需的参数或表达式
        if not self.tunnel_client.wait_for_server(timeout_sec=8.0):  # 综合检查调用穿洞动作所依赖的条件
            return CallResult(GoalStatus.STATUS_ABORTED, False, "no tunnel action server")  # 调用穿洞动作，返回表达式的计算结果
        goal = TunnelTraverse.Goal()  # 调用穿洞动作，设置目标
        goal.tunnel_id = tunnel.tunnel_id  # 调用穿洞动作，设置隧道标识
        goal.reverse = reverse  # 调用穿洞动作，设置是否交换两端通行方向
        goal.speed_scale = float(speed_scale)  # 调用穿洞动作，设置参考速度比例
        goal.lateral_tolerance = float(lateral_tolerance)  # 调用穿洞动作，设置允许横偏（米）
        send_future = self.tunnel_client.send_goal_async(goal, feedback_callback=feedback_cb)  # 调用穿洞动作，设置send_future
        if not self.wait_future(send_future, 8.0, cancel_check):  # 综合检查调用穿洞动作所依赖的条件
            return CallResult(GoalStatus.STATUS_CANCELED, False, "tunnel goal send timeout/cancel")  # 调用穿洞动作，返回表达式的计算结果
        goal_handle = send_future.result()  # 调用穿洞动作，设置goal_handle
        if goal_handle is None or not goal_handle.accepted:  # 调用穿洞动作，检查对象是否可用
            return CallResult(GoalStatus.STATUS_ABORTED, False, "tunnel goal rejected")  # 调用穿洞动作，返回表达式的计算结果
        result_future = goal_handle.get_result_async()  # 调用穿洞动作，设置result_future
        if not self.wait_future(result_future, None, cancel_check):  # 调用穿洞动作，检查对象是否可用
            goal_handle.cancel_goal_async()  # 调用goal_handle.cancel_goal_async完成调用穿洞动作中的当前步骤
            return CallResult(GoalStatus.STATUS_CANCELED, False, "tunnel goal canceled")  # 调用穿洞动作，返回表达式的计算结果
        wrapped = result_future.result()  # 调用穿洞动作，设置wrapped
        if wrapped is None:  # 调用穿洞动作，检查对象是否可用
            return CallResult(GoalStatus.STATUS_ABORTED, False, "no tunnel result")  # 调用穿洞动作，返回表达式的计算结果
        ok = (  # 调用穿洞动作，设置ok
            wrapped.status == GoalStatus.STATUS_SUCCEEDED  # 补充调用穿洞动作所需的参数或表达式
            and wrapped.result is not None  # 合并调用穿洞动作的判定条件
            and wrapped.result.success  # 合并调用穿洞动作的判定条件
        )  # 结束调用穿洞动作的当前参数或元素列表
        msg = wrapped.result.message if wrapped.result is not None else "no result message"  # 调用穿洞动作，设置msg
        return CallResult(wrapped.status, ok, msg)  # 调用穿洞动作，返回表达式的计算结果


class MissionWorker:  # 定义MissionWorker，用于准备任务上下文
    def __init__(  # 定义函数，用于准备任务上下文
        self,  # 补充准备任务上下文所需的参数或表达式
        manager: "TunnelMissionManager",  # 补充准备任务上下文所需的参数或表达式
        goal_handle,  # 补充准备任务上下文所需的参数或表达式
        goal_pose: PoseStamped,  # 补充准备任务上下文所需的参数或表达式
        client: MissionClientNode,  # 补充准备任务上下文所需的参数或表达式
    ) -> None:  # 补充准备任务上下文所需的参数或表达式
        self.manager = manager  # 准备任务上下文，设置self.manager
        self.goal_handle = goal_handle  # 准备任务上下文，设置self.goal_handle
        self.goal_pose = goal_pose  # 准备任务上下文，设置self.goal_pose
        self.client = client  # 准备任务上下文，设置self.client
        self.cancel_requested = False  # 将self.cancel_requested置为假（准备任务上下文）
        self.canceled = False  # 将任务取消标记置为假（准备任务上下文）
        self.started = time.monotonic()  # 读取当前时刻，用于准备任务上下文
        self.tunnel_times: List[str] = []  # 定义局部回调，用于准备任务上下文
        self.last_status = ""  # 准备任务上下文，设置self.last_status

    def elapsed(self) -> float:  # 定义函数，用于汇报任务状态
        return time.monotonic() - self.started  # 汇报任务状态，返回表达式的计算结果

    def publish_status(self, phase: str, **fields) -> None:  # 定义函数，用于汇报任务状态
        payload = {"phase": phase, "elapsed": round(self.elapsed(), 3)}  # 汇报任务状态，设置payload
        payload.update(fields)  # 调用payload.update完成汇报任务状态中的当前步骤
        self.last_status = json.dumps(payload, ensure_ascii=False)  # 汇报任务状态，设置self.last_status
        msg = String()  # 汇报任务状态，设置msg
        msg.data = self.last_status  # 汇报任务状态，设置msg.data
        self.manager.status_pub.publish(msg)  # 发布当前消息，用于汇报任务状态
        self.manager.get_logger().info(self.last_status)  # 输出诊断信息，记录汇报任务状态的情况

    def publish_feedback(self, pose: Optional[PoseStamped], distance: float) -> None:  # 定义函数，用于汇报任务状态
        if not self.goal_handle.is_active:  # 汇报任务状态，检查not self.goal_handle.is_active是否成立
            return  # 结束本次调用（汇报任务状态）
        fb = NavigateToPose.Feedback()  # 汇报任务状态，设置fb
        if pose is not None:  # 汇报任务状态，检查对象是否可用
            fb.current_pose = pose  # 汇报任务状态，设置fb.current_pose
        t = self.elapsed()  # 汇报任务状态，设置t
        fb.navigation_time = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))  # 汇报任务状态，计算fb.navigation_time
        fb.estimated_time_remaining = Duration(sec=0, nanosec=0)  # 汇报任务状态，设置fb.estimated_time_remaining
        fb.number_of_recoveries = 0  # 将number_of_recoveries设为0，用于汇报任务状态
        fb.distance_remaining = float(max(0.0, distance))  # 汇报任务状态，设置fb.distance_remaining
        try:  # 为汇报任务状态设置异常处理范围
            self.goal_handle.publish_feedback(fb)  # 调用self.goal_handle.publish_feedback完成汇报任务状态中的当前步骤
        except Exception:  # 捕获异常，处理汇报任务状态过程中出现的问题
            pass  # 该分支无需额外处理（汇报任务状态）

    def find_crossing(  # 在直线任务段上选择最先穿越的通道和方向
        self, start: Tuple[float, float], goal: Tuple[float, float]  # 补充按指定通道查找穿越方向所需的参数或表达式
    ) -> Optional[Tuple[TunnelSpec, bool]]:  # 补充按指定通道查找穿越方向所需的参数或表达式
        forced = str(self.manager.get_parameter("force_tunnel_id").value).strip()  # 读取运行参数，用于按指定通道查找穿越方向
        if forced:  # 按指定通道查找穿越方向，检查forced是否成立
            # Test/debug mode: force one bore even when the straight start->goal
            # line does not intersect it. Only force when the robot and the goal
            # are on opposite sides, so the post-tunnel Nav2 leg does not call
            # the same tunnel forever.
            tunnel = next(  # 按指定通道查找穿越方向，设置tunnel
                (t for t in self.manager.tunnels if t.tunnel_id == forced), None  # 补充按指定通道查找穿越方向所需的参数或表达式
            )  # 结束按指定通道查找穿越方向的当前参数或元素列表
            if tunnel is None:  # 按指定通道查找穿越方向，检查对象是否可用
                self.manager.get_logger().error(  # 输出诊断信息，记录按指定通道查找穿越方向的情况
                    f"force_tunnel_id '{forced}' is not in the tunnel table"  # 提供按指定通道查找穿越方向所需的文本内容
                )  # 结束按指定通道查找穿越方向的当前参数或元素列表
                return None  # 按指定通道查找穿越方向，返回空结果
            axis = (  # 按指定通道查找穿越方向，设置通道轴向
                (tunnel.x1 - tunnel.x0) / max(1e-9, tunnel.length),  # 补充按指定通道查找穿越方向所需的参数或表达式
                (tunnel.y1 - tunnel.y0) / max(1e-9, tunnel.length),  # 补充按指定通道查找穿越方向所需的参数或表达式
            )  # 结束按指定通道查找穿越方向的当前参数或元素列表
            t_start = _dot(_sub(start, tunnel.p0), axis)  # 按指定通道查找穿越方向，设置t_start
            t_goal = _dot(_sub(goal, tunnel.p0), axis)  # 按指定通道查找穿越方向，设置t_goal
            half = tunnel.length * 0.5  # 按指定通道查找穿越方向，计算half
            if t_start > half and t_goal < half:  # 按指定通道查找穿越方向，检查t_start大于half and t_goal小于half是否成立
                return (tunnel, True)  # 按指定通道查找穿越方向，返回(tunnel, True)
            if t_start < half and t_goal > half:  # 按指定通道查找穿越方向，检查t_start小于half and t_goal大于half是否成立
                return (tunnel, False)  # 按指定通道查找穿越方向，返回(tunnel, False)
            self.manager.get_logger().info(  # 输出诊断信息，记录按指定通道查找穿越方向的情况
                f"force_tunnel_id={forced}: start/goal are on the same side "  # 按指定通道查找穿越方向，设置指定的通道标识
                f"(t_start={t_start:.2f}, t_goal={t_goal:.2f}); not forcing"  # 按指定通道查找穿越方向，设置t_start
            )  # 结束按指定通道查找穿越方向的当前参数或元素列表
            return None  # 按指定通道查找穿越方向，返回空结果

        best: Optional[Tuple[float, TunnelSpec, bool]] = None  # 将bool]]设为None，用于检测两端开口交点
        for tunnel in self.manager.tunnels:  # 依次处理tunnel，用于检测两端开口交点
            axis = (  # 检测两端开口交点，设置通道轴向
                (tunnel.x1 - tunnel.x0) / max(1e-9, tunnel.length),  # 补充检测两端开口交点所需的参数或表达式
                (tunnel.y1 - tunnel.y0) / max(1e-9, tunnel.length),  # 补充检测两端开口交点所需的参数或表达式
            )  # 结束检测两端开口交点的当前参数或元素列表
            # Crossing the centreline misses parallel traversals. The route
            # must intersect both openings across the physical bore width.
            half_width = tunnel.width * 0.5  # 检测两端开口交点，计算横向半宽
            nx, ny = -axis[1] * half_width, axis[0] * half_width  # 同时取得nx, ny，用于检测两端开口交点
            entry = segment_intersection(  # 检测两端开口交点，设置入口
                start, goal, (tunnel.x0 - nx, tunnel.y0 - ny), (tunnel.x0 + nx, tunnel.y0 + ny)  # 补充检测两端开口交点所需的参数或表达式
            )  # 结束检测两端开口交点的当前参数或元素列表
            exit_ = segment_intersection(  # 检测两端开口交点，设置出口
                start, goal, (tunnel.x1 - nx, tunnel.y1 - ny), (tunnel.x1 + nx, tunnel.y1 + ny)  # 补充检测两端开口交点所需的参数或表达式
            )  # 结束检测两端开口交点的当前参数或元素列表
            if entry is None or exit_ is None:  # 两个开口都相交才算穿过通道
                continue  # 跳到下一次迭代（检测两端开口交点）
            t_along = min(entry[0], exit_[0])  # 以先碰到的开口作为该通道在路线上的排序依据
            reverse = exit_[0] < entry[0]  # 先遇到第二个开口表示反向穿越
            if not tunnel.bidirectional and reverse:  # 反向穿越单向通道会记警告，此处未剔除该候选
                self.manager.get_logger().warn(  # 输出诊断信息，记录检测两端开口交点的情况
                    f"tunnel {tunnel.tunnel_id} is one-way and the route asks for reverse"  # 提供检测两端开口交点所需的文本内容
                )  # 结束检测两端开口交点的当前参数或元素列表
            if best is None or t_along < best[0]:  # 检测两端开口交点，检查对象是否可用
                best = (t_along, tunnel, reverse)  # 检测两端开口交点，设置best
        if best is None:  # 检测两端开口交点，无法得到有效结果时返回空值
            return None  # 检测两端开口交点，返回空结果
        return (best[1], best[2])  # 检测两端开口交点，返回(best[1], best[2])

    def run(self) -> NavigateToPose.Result:  # 依次执行穿洞子任务和最后一段普通导航
        result = NavigateToPose.Result()  # 等待起始定位，设置result
        self.publish_status("WAITING_FOR_TF")  # 调用self.publish_status完成等待起始定位中的当前步骤
        current = self.client.wait_for_pose(10.0)  # 等待起始定位，设置current
        if current is None:  # 等待起始定位，检查对象是否可用
            result.error_code = 1  # 将结果码设为1，用于等待起始定位
            result.error_msg = "no map->base transform"  # 等待起始定位，设置任务结果说明
            self.publish_status("ABORTED", reason=result.error_msg)  # 等待起始定位，设置原因说明
            return result  # 等待起始定位，返回处理结果

        goal_xy = (  # 等待起始定位，设置goal_xy
            float(self.goal_pose.pose.position.x),  # 调用float完成等待起始定位中的当前步骤
            float(self.goal_pose.pose.position.y),  # 调用float完成等待起始定位中的当前步骤
        )  # 结束等待起始定位的当前参数或元素列表
        max_segments = int(self.manager.get_parameter("max_tunnel_segments").value)  # 读取运行参数，用于等待起始定位
        speed_scale = float(self.manager.get_parameter("speed_scale").value)  # 读取运行参数，用于等待起始定位
        lateral_tolerance = float(self.manager.get_parameter("lateral_tolerance").value)  # 读取运行参数，用于等待起始定位

        def tunnel_feedback(fb_msg) -> None:  # 定义函数，用于转发子任务反馈
            fb = fb_msg.feedback  # 转发子任务反馈，设置fb
            pose = self.client.current_pose()  # 转发子任务反馈，设置pose
            dist = math.hypot(goal_xy[0] - (pose.pose.position.x if pose else 0.0),  # 转发子任务反馈，计算dist
                              goal_xy[1] - (pose.pose.position.y if pose else 0.0))  # 补充转发子任务反馈所需的参数或表达式
            self.publish_feedback(pose, dist)  # 调用self.publish_feedback完成转发子任务反馈中的当前步骤

        def nav_feedback(fb_msg) -> None:  # 定义函数，用于转发子任务反馈
            fb = fb_msg.feedback  # 转发子任务反馈，设置fb
            self.publish_feedback(fb.current_pose, fb.distance_remaining)  # 调用self.publish_feedback完成转发子任务反馈中的当前步骤

        for _ in range(max(1, max_segments)):  # 依次处理_，用于转发子任务反馈
            if self.cancel_requested:  # 转发子任务反馈，检查self.cancel_requested是否成立
                self.canceled = True  # 将任务取消标记置为真（转发子任务反馈）
                result.error_code = 1  # 将结果码设为1，用于转发子任务反馈
                result.error_msg = "mission canceled"  # 转发子任务反馈，设置任务结果说明
                self.publish_status("CANCELED")  # 调用self.publish_status完成转发子任务反馈中的当前步骤
                return result  # 转发子任务反馈，返回处理结果

            start = (current.pose.position.x, current.pose.position.y)  # 逐段执行穿洞动作，设置起点
            crossing = self.find_crossing(start, goal_xy)  # 从更新后的实际位置重新判定下一条通道
            if crossing is None:  # 逐段执行穿洞动作，达到结束条件时退出循环
                break  # 退出当前循环或分支（逐段执行穿洞动作）
            tunnel, reverse = crossing  # 同时取得tunnel, reverse，用于逐段执行穿洞动作
            self.publish_status(  # 调用self.publish_status完成逐段执行穿洞动作中的当前步骤
                "TUNNEL",  # 提供逐段执行穿洞动作所需的文本内容
                tunnel=tunnel.tunnel_id,  # 逐段执行穿洞动作，设置tunnel
                reverse=bool(reverse),  # 逐段执行穿洞动作，设置是否交换两端通行方向
                start=[round(start[0], 3), round(start[1], 3)],  # 逐段执行穿洞动作，设置起点
                goal=[round(goal_xy[0], 3), round(goal_xy[1], 3)],  # 逐段执行穿洞动作，设置目标
            )  # 结束逐段执行穿洞动作的当前参数或元素列表
            tunnel_started = self.elapsed()  # 保存本段开始时刻以便统计穿洞耗时
            call = self.client.call_tunnel(  # 调用独立穿洞动作，等待执行结果
                tunnel,  # 补充逐段执行穿洞动作所需的参数或表达式
                reverse,  # 补充逐段执行穿洞动作所需的参数或表达式
                speed_scale,  # 补充逐段执行穿洞动作所需的参数或表达式
                lateral_tolerance,  # 补充逐段执行穿洞动作所需的参数或表达式
                tunnel_feedback,  # 补充逐段执行穿洞动作所需的参数或表达式
                lambda: self.cancel_requested,  # 补充逐段执行穿洞动作所需的参数或表达式
            )  # 结束逐段执行穿洞动作的当前参数或元素列表
            if self.cancel_requested:  # 逐段执行穿洞动作，检查self.cancel_requested是否成立
                self.canceled = True  # 将任务取消标记置为真（逐段执行穿洞动作）
                result.error_code = 1  # 将结果码设为1，用于逐段执行穿洞动作
                result.error_msg = "mission canceled"  # 逐段执行穿洞动作，设置任务结果说明
                self.publish_status("CANCELED")  # 调用self.publish_status完成逐段执行穿洞动作中的当前步骤
                return result  # 逐段执行穿洞动作，返回处理结果
            if not call.success:  # 逐段执行穿洞动作，检查not call.是否成功
                result.error_code = 1  # 将结果码设为1，用于逐段执行穿洞动作
                result.error_msg = (  # 逐段执行穿洞动作，设置任务结果说明
                    f"tunnel {tunnel.tunnel_id} failed: {call.message}"  # 提供逐段执行穿洞动作所需的文本内容
                )  # 结束逐段执行穿洞动作的当前参数或元素列表
                self.publish_status("ABORTED", reason=result.error_msg)  # 逐段执行穿洞动作，设置原因说明
                return result  # 刷新出洞后位置，返回处理结果
            self.tunnel_times.append(  # 将新项加入列表，用于刷新出洞后位置
                f"{tunnel.tunnel_id} {self.elapsed() - tunnel_started:.1f}s"  # 提供刷新出洞后位置所需的文本内容
            )  # 结束刷新出洞后位置的当前参数或元素列表
            current = self.client.wait_for_pose(8.0)  # 刷新出洞后位置，设置current
            if current is None:  # 刷新出洞后位置，检查对象是否可用
                result.error_code = 1  # 将结果码设为1，用于刷新出洞后位置
                result.error_msg = "lost map->base after tunnel"  # 刷新出洞后位置，设置任务结果说明
                self.publish_status("ABORTED", reason=result.error_msg)  # 刷新出洞后位置，设置原因说明
                return result  # 刷新出洞后位置，返回处理结果
            self.publish_status("TUNNEL_DONE", tunnel=tunnel.tunnel_id)  # 刷新出洞后位置，设置tunnel

        if self.cancel_requested:  # 刷新出洞后位置，检查self.cancel_requested是否成立
            self.canceled = True  # 将任务取消标记置为真（刷新出洞后位置）
            result.error_code = 1  # 将结果码设为1，用于刷新出洞后位置
            result.error_msg = "mission canceled"  # 刷新出洞后位置，设置任务结果说明
            self.publish_status("CANCELED")  # 调用self.publish_status完成执行最后一段导航中的当前步骤
            return result  # 执行最后一段导航，返回处理结果

        self.publish_status("NAV2_TO_GOAL")  # 调用self.publish_status完成执行最后一段导航中的当前步骤
        call = self.client.call_nav2(  # 执行最后一段导航，设置call
            self.goal_pose, nav_feedback, lambda: self.cancel_requested  # 补充执行最后一段导航所需的参数或表达式
        )  # 结束执行最后一段导航的当前参数或元素列表
        if self.cancel_requested:  # 执行最后一段导航，检查self.cancel_requested是否成立
            self.canceled = True  # 将任务取消标记置为真（执行最后一段导航）
            result.error_code = 1  # 将结果码设为1，用于执行最后一段导航
            result.error_msg = "mission canceled"  # 执行最后一段导航，设置任务结果说明
            self.publish_status("CANCELED")  # 调用self.publish_status完成执行最后一段导航中的当前步骤
            return result  # 执行最后一段导航，返回处理结果
        if not call.success:  # 执行最后一段导航，检查not call.是否成功
            result.error_code = 1  # 将结果码设为1，用于执行最后一段导航
            result.error_msg = f"Nav2 final leg failed: {call.message}"  # 执行最后一段导航，设置任务结果说明
            self.publish_status("ABORTED", reason=result.error_msg)  # 执行最后一段导航，设置原因说明
            return result  # 执行最后一段导航，返回处理结果

        result.error_code = 0  # 将结果码设为0，用于执行最后一段导航
        seq = "; ".join(self.tunnel_times) if self.tunnel_times else "no tunnel"  # 执行最后一段导航，设置seq
        result.error_msg = f"ok ({seq}, total {self.elapsed():.1f}s)"  # 执行最后一段导航，设置任务结果说明
        self.publish_status("SUCCEEDED", tunnels=len(self.tunnel_times))  # 执行最后一段导航，设置tunnels
        return result  # 执行最后一段导航，返回处理结果


class TunnelMissionManager(Node):  # 定义TunnelMissionManager，用于注册任务服务器
    def __init__(self) -> None:  # 定义函数，用于注册任务服务器
        super().__init__("tunnel_nav_mission")  # 调用super完成注册任务服务器中的当前步骤
        default_tunnels = os.path.join(  # 注册任务服务器，设置default_tunnels
            get_package_share_directory("tunnel_nav_ros"), "config", "tunnels.yaml"  # 调用get_package_share_directory完成注册任务服务器中的当前步骤
        )  # 结束注册任务服务器的当前参数或元素列表
        self.declare_parameter("tunnels_yaml", default_tunnels)  # 声明并配置隧道表路径
        self.declare_parameter("map_frame", "map")  # 声明并配置地图坐标系
        self.declare_parameter("base_frame", "chassis")  # 声明并配置车体坐标系
        self.declare_parameter("nav2_action", "/navigate_to_pose")  # 声明并配置nav2_action
        self.declare_parameter("tunnel_action", "/tunnel_nav/traverse_tunnel")  # 声明并配置tunnel_action
        self.declare_parameter("speed_scale", 1.0)  # 声明并配置参考速度比例
        self.declare_parameter("lateral_tolerance", 0.0)  # 声明并配置允许横偏（米）
        self.declare_parameter("force_tunnel_id", "")  # 声明并配置指定的通道标识
        self.declare_parameter("max_tunnel_segments", 6)  # 声明并配置max_tunnel_segments

        tunnels_path = str(self.get_parameter("tunnels_yaml").value)  # 读取运行参数，用于注册任务服务器
        self.tunnels = load_tunnels(tunnels_path)  # 注册任务服务器，设置self.tunnels
        self.get_logger().info(  # 输出诊断信息，记录注册任务服务器的情况
            "mission manager loaded %d tunnels from %s"  # 提供注册任务服务器所需的文本内容
            % (len(self.tunnels), tunnels_path)  # 补充注册任务服务器所需的参数或表达式
        )  # 结束注册任务服务器的当前参数或元素列表
        for t in self.tunnels:  # 依次处理t，用于注册任务服务器
            self.get_logger().info(  # 输出诊断信息，记录注册任务服务器的情况
                "  %s: (%.2f,%.2f)->(%.2f,%.2f) width %.2f"  # 提供注册任务服务器所需的文本内容
                % (t.tunnel_id, t.x0, t.y0, t.x1, t.y1, t.width)  # 补充注册任务服务器所需的参数或表达式
            )  # 结束注册任务服务器的当前参数或元素列表

        self.tf_buffer = Buffer(node=self)  # 注册任务服务器，设置self.tf_buffer
        self.tf_listener = TransformListener(self.tf_buffer, self)  # 注册任务服务器，设置self.tf_listener
        self.status_pub = self.create_publisher(String, "tunnel_nav/mission_status", 10)  # 创建发布端，用于注册任务服务器
        self.active_worker: Optional[MissionWorker] = None  # 将Optional[MissionWorker]设为None，用于注册任务服务器
        self.action_server = ActionServer(  # 用标准导航动作类型暴露上层任务入口
            self,  # 补充注册任务服务器所需的参数或表达式
            NavigateToPose,  # 补充注册任务服务器所需的参数或表达式
            "tunnel_nav/navigate",  # 提供注册任务服务器所需的文本内容
            execute_callback=self.execute_callback,  # 注册任务服务器，设置execute_callback
            goal_callback=self.goal_callback,  # 注册任务服务器，设置goal_callback
            cancel_callback=self.cancel_callback,  # 注册任务服务器，设置cancel_callback
            callback_group=ReentrantCallbackGroup(),  # 注册任务服务器，设置callback_group
        )  # 结束注册任务服务器的当前参数或元素列表
        self.get_logger().info(  # 输出诊断信息，记录注册任务服务器的情况
            "mission action server ready on /tunnel_nav/navigate "  # 提供注册任务服务器所需的文本内容
            f"({self.get_parameter('nav2_action').value} + "  # 读取运行参数，用于注册任务服务器
            f"{self.get_parameter('tunnel_action').value})"  # 读取运行参数，用于注册任务服务器
        )  # 结束注册任务服务器的当前参数或元素列表

    def goal_callback(self, goal_request) -> GoalResponse:  # 定义函数，用于处理接收与取消
        if self.active_worker is not None:  # 处理接收与取消，检查对象是否可用
            self.get_logger().warn("rejecting mission: another mission is active")  # 输出诊断信息，记录处理接收与取消的情况
            return GoalResponse.REJECT  # 处理接收与取消，返回GoalResponse.REJECT
        return GoalResponse.ACCEPT  # 处理接收与取消，返回GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:  # 定义函数，用于处理接收与取消
        if self.active_worker is None:  # 处理接收与取消，检查对象是否可用
            return CancelResponse.REJECT  # 处理接收与取消，返回CancelResponse.REJECT
        self.active_worker.cancel_requested = True  # 将self.active_worker.cancel_requested置为真（处理接收与取消）
        self.get_logger().warn("mission cancel requested")  # 输出诊断信息，记录处理接收与取消的情况
        return CancelResponse.ACCEPT  # 处理接收与取消，返回CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):  # 定义函数，用于执行任务并结束动作
        request = goal_handle.request  # 执行任务并结束动作，设置request
        pose = PoseStamped()  # 执行任务并结束动作，设置pose
        pose.header = request.pose.header  # 执行任务并结束动作，设置pose.header
        pose.pose = request.pose.pose  # 执行任务并结束动作，设置pose.pose
        if not pose.header.frame_id:  # 执行任务并结束动作，检查not pose.header.参考坐标系是否成立
            pose.header.frame_id = str(self.get_parameter("map_frame").value)  # 读取运行参数，用于执行任务并结束动作
        if pose.header.stamp.sec == 0 and pose.header.stamp.nanosec == 0:  # 综合检查执行任务并结束动作所依赖的条件
            pose.header.stamp = self.get_clock().now().to_msg()  # 读取当前时刻，用于执行任务并结束动作

        client = MissionClientNode(self)  # 执行任务并结束动作，设置client
        worker = MissionWorker(self, goal_handle, pose, client)  # 执行任务并结束动作，设置worker
        self.active_worker = worker  # 执行任务并结束动作，设置self.active_worker
        result = NavigateToPose.Result()  # 执行任务并结束动作，设置result
        try:  # 为执行任务并结束动作设置异常处理范围
            result = worker.run()  # 执行任务并结束动作，设置result
        except Exception as exc:  # noqa: BLE001 - report the failure to the caller  # 捕获异常，处理执行任务并结束动作过程中出现的问题
            result.error_code = 1  # 将结果码设为1，用于执行任务并结束动作
            result.error_msg = f"mission exception: {exc}"  # 执行任务并结束动作，设置任务结果说明
            self.get_logger().error(result.error_msg)  # 输出诊断信息，记录执行任务并结束动作的情况
            try:  # 为执行任务并结束动作设置异常处理范围
                msg = String()  # 执行任务并结束动作，设置msg
                msg.data = json.dumps({"phase": "EXCEPTION", "reason": str(exc)})  # 执行任务并结束动作，设置msg.data
                self.status_pub.publish(msg)  # 发布当前消息，用于执行任务并结束动作
            except Exception:  # 捕获异常，处理执行任务并结束动作过程中出现的问题
                pass  # 该分支无需额外处理（执行任务并结束动作）
        finally:  # 无论正常结束还是发生异常都执行清理
            self.active_worker = None  # 将active_worker设为None，用于执行任务并结束动作
            client.shutdown()  # 调用client.shutdown完成执行任务并结束动作中的当前步骤

        if worker.canceled:  # 执行任务并结束动作，检查worker.任务取消标记是否成立
            goal_handle.canceled()  # 调用goal_handle.canceled完成执行任务并结束动作中的当前步骤
        elif result.error_code == 0:  # 执行任务并结束动作，前一分支未命中时继续判断
            goal_handle.succeed()  # 调用goal_handle.succeed完成执行任务并结束动作中的当前步骤
        else:  # 执行任务并结束动作，处理其余情况
            goal_handle.abort()  # 调用goal_handle.abort完成执行任务并结束动作中的当前步骤
        return result  # 执行任务并结束动作，返回处理结果


def main() -> None:  # 定义函数，用于管理ROS执行器
    rclpy.init()  # 初始化ROS通信上下文，用于管理ROS执行器
    node = TunnelMissionManager()  # 管理ROS执行器，设置node
    executor = MultiThreadedExecutor(num_threads=4)  # 管理ROS执行器，设置executor
    executor.add_node(node)  # 调用executor.add_node完成管理ROS执行器中的当前步骤
    try:  # 为管理ROS执行器设置异常处理范围
        executor.spin()  # 调用executor.spin完成管理ROS执行器中的当前步骤
    except KeyboardInterrupt:  # 捕获异常，处理管理ROS执行器过程中出现的问题
        pass  # 该分支无需额外处理（管理ROS执行器）
    finally:  # 无论正常结束还是发生异常都执行清理
        node.destroy_node()  # 释放节点资源，用于管理ROS执行器
        if rclpy.ok():  # 管理ROS执行器，检查rclpy.ok是否成立
            rclpy.shutdown()  # 关闭ROS通信上下文，用于管理ROS执行器


if __name__ == "__main__":  # 仅在直接运行脚本时进入主函数
    main()  # 调用main完成管理ROS执行器中的当前步骤
