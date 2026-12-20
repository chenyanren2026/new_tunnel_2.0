"""EasyNav, EKF and fold interlock for the RMUL MuJoCo raised-plate fixture."""

from pathlib import Path  # 导入Path供本模块使用
from time import monotonic, sleep  # 导入monotonic, sleep供本模块使用
from xml.etree import ElementTree  # 导入ElementTree供本模块使用

import rclpy  # 导入rclpy供本模块使用
from ament_index_python.packages import get_package_share_directory  # 导入get_package_share_directory供本模块使用
from launch import LaunchDescription  # 导入LaunchDescription供本模块使用
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown  # 导入DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown供本模块使用
from launch.conditions import IfCondition  # 导入IfCondition供本模块使用
from launch.launch_description_sources import PythonLaunchDescriptionSource  # 导入PythonLaunchDescriptionSource供本模块使用
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution  # 导入LaunchConfiguration, PathJoinSubstitution供本模块使用
from launch_ros.actions import Node  # 导入Node供本模块使用
from launch_ros.substitutions import FindPackageShare  # 导入FindPackageShare供本模块使用
from rclpy.context import Context  # 导入Context供本模块使用
from rclpy.signals import SignalHandlerOptions  # 导入SignalHandlerOptions供本模块使用


def require_free_simulation_domain():  # 定义函数，用于检查仿真域占用
    context = Context()  # 检查仿真域占用，设置context
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)  # 初始化ROS通信上下文，用于检查仿真域占用
    try:  # 为检查仿真域占用设置异常处理范围
        probe = rclpy.create_node("rmul_sim_startup_check", context=context,  # 检查仿真域占用，设置probe
                                  enable_rosout=False, start_parameter_services=False)  # 检查仿真域占用，设置enable_rosout
        try:  # 为检查仿真域占用设置异常处理范围
            # Allow DDS to discover participants before starting another clock or manager.
            deadline = monotonic() + 2.0  # 检查仿真域占用，计算deadline
            while True:  # 检查仿真域占用，条件成立时继续迭代
                clock_in_use = probe.count_publishers("/clock") > 0  # 检查仿真域占用，设置clock_in_use
                manager_in_use = any(  # 检查仿真域占用，设置manager_in_use
                    name == "/controller_manager/list_controllers"  # 补充检查仿真域占用所需的参数或表达式
                    for name, _ in probe.get_service_names_and_types()  # 依次处理name, _，用于检查仿真域占用
                )  # 结束检查仿真域占用的当前参数或元素列表
                if clock_in_use or manager_in_use:  # 检查仿真域占用，检查clock_in_use or manager_in_use是否成立
                    endpoint = "/clock" if clock_in_use else "/controller_manager/list_controllers"  # 检查仿真域占用，设置endpoint
                    raise RuntimeError(  # 检查仿真域占用，抛出异常并附带原因
                        f"RMUL simulation cannot start: {endpoint} already exists in this ROS domain. "  # 提供检查仿真域占用所需的文本内容
                        "Wait for the previous simulation to stop or use a separate ROS_DOMAIN_ID."  # 提供检查仿真域占用所需的文本内容
                    )  # 结束检查仿真域占用的当前参数或元素列表
                remaining = deadline - monotonic()  # 检查仿真域占用，计算剩余路程（米）
                if remaining <= 0:  # 检查仿真域占用，检查剩余路程（米）不大于0是否成立
                    return  # 结束本次调用（检查仿真域占用）
                sleep(min(remaining, 0.1))  # 调用sleep完成检查仿真域占用中的当前步骤
        finally:  # 无论正常结束还是发生异常都执行清理
            probe.destroy_node()  # 释放节点资源，用于检查仿真域占用
    finally:  # 无论正常结束还是发生异常都执行清理
        context.try_shutdown()  # 调用context.try_shutdown完成检查仿真域占用中的当前步骤


def fixture(context):  # 定义函数，用于检查仿真域占用
    sim = Path(get_package_share_directory("tunnel_infantry_mujoco"))  # 核对仿真场景几何，设置sim
    tree = ElementTree.parse(sim / "mjcf" / "arena_rmul_collision.xml")  # 核对仿真场景几何，计算tree
    for name, expected_bounds in (  # 依次处理name, expected_bounds，用于核对仿真场景几何
        ("rmul_box_14", (8.55, 9.05, 0.32)),  # 补充核对仿真场景几何所需的参数或表达式
        ("rmul_box_15", (3.55, 4.05, 0.32)),  # 补充核对仿真场景几何所需的参数或表达式
    ):  # 结束核对仿真场景几何的当前参数或元素列表
        roof = tree.find(f".//geom[@name='{name}']")  # 核对仿真场景几何，设置roof
        if roof is None or roof.get("type") != "box":  # 核对仿真场景几何，检查对象是否可用
            raise RuntimeError(f"RMUL raised roof {name} is missing.")  # 核对仿真场景几何，抛出异常并附带原因
        centre = tuple(map(float, roof.attrib["pos"].split()))  # 核对仿真场景几何，设置centre
        half = tuple(map(float, roof.attrib["size"].split()))  # 核对仿真场景几何，设置half
        bounds = (centre[0] - half[0], centre[0] + half[0], centre[2] - half[2])  # 核对仿真场景几何，计算bounds
        if any(abs(value - expected) > 0.001  # 核对仿真场景几何，判断是否进入该分支
               for value, expected in zip(bounds, expected_bounds)):  # 依次处理value, expected，用于核对仿真场景几何
            raise RuntimeError(f"RMUL roof {name} does not match the raised fixture: {bounds}")  # 核对仿真场景几何，抛出异常并附带原因
    require_free_simulation_domain()  # 调用require_free_simulation_domain完成核对仿真场景几何中的当前步骤
    return [  # 核对仿真场景几何，返回[
        IncludeLaunchDescription(  # 调用IncludeLaunchDescription完成包含物理仿真中的当前步骤
            PythonLaunchDescriptionSource(str(  # 调用PythonLaunchDescriptionSource完成包含物理仿真中的当前步骤
                sim / "launch" / "tunnel_infantry_mujoco_launch.py")),  # 补充包含物理仿真所需的参数或表达式
            launch_arguments={  # 包含物理仿真，设置launch_arguments
                "world": "rmul",  # 提供包含物理仿真所需的文本内容
                "physics_only": "true",  # 提供包含物理仿真所需的文本内容
                "headless": LaunchConfiguration("headless"),  # 引用运行时启动参数，用于包含物理仿真
                "use_foxglove": LaunchConfiguration("use_foxglove"),  # 引用运行时启动参数，用于包含物理仿真
            }.items(),  # 补充包含物理仿真所需的参数或表达式
        )  # 结束包含物理仿真的当前参数或元素列表
    ]  # 结束包含物理仿真的当前参数或元素列表


def generate_launch_description():  # 定义函数，用于包含物理仿真
    share = FindPackageShare("tunnel_nav_ros")  # 包含物理仿真，设置share
    ekf = PathJoinSubstitution([share, "config", "rmul_ekf.yaml"])  # 拼接安装目录中的资源路径，用于组装定位与导航节点
    navigation = PathJoinSubstitution([share, "config", "easynav_rmul.yaml"])  # 拼接安装目录中的资源路径，用于组装定位与导航节点
    return LaunchDescription([  # 组装定位与导航节点，返回LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),  # 声明并配置headless
        DeclareLaunchArgument("use_foxglove", default_value="false"),  # 声明并配置use_foxglove
        OpaqueFunction(function=fixture),  # 组装定位与导航节点，设置function
        Node(package="tunnel_nav_ros", executable="mujoco_planar_twist.py",  # 组装定位与导航节点，设置package
             parameters=[{"use_sim_time": True}], output="screen", on_exit=Shutdown()),  # 组装定位与导航节点，设置parameters
        Node(package="robot_localization", executable="ekf_node",  # 组装定位与导航节点，设置package
             name="ekf_filter_node", parameters=[ekf], output="screen", on_exit=Shutdown()),  # 组装定位与导航节点，设置名称
        Node(package="tf2_ros", executable="static_transform_publisher",  # 组装定位与导航节点，设置package
             arguments=["--frame-id", "map", "--child-frame-id", "odom"]),  # 组装定位与导航节点，设置arguments
        Node(package="tunnel_nav_ros", executable="fold_velocity_guard.py",  # 组装定位与导航节点，设置package
             parameters=[{"use_sim_time": True}], output="screen", on_exit=Shutdown()),  # 组装定位与导航节点，设置parameters
        Node(package="easynav_system", executable="system_main",  # 组装定位与导航节点，设置package
             remappings=[("cmd_vel", "cmd_vel_nav")],  # 组装定位与导航节点，设置remappings
             parameters=[navigation], output="screen", on_exit=Shutdown()),  # 组装定位与导航节点，设置parameters
        Node(package="topic_tools", executable="relay", name="foxglove_map_relay",  # 组装定位与导航节点，设置package
             arguments=["/maps_manager_node/costmap/map", "/map"],  # 组装定位与导航节点，设置arguments
             condition=IfCondition(LaunchConfiguration("use_foxglove"))),  # 引用运行时启动参数，用于组装定位与导航节点
        Node(package="easynav_nav2_bridge", executable="nav2_bridge_main",  # 组装定位与导航节点，设置package
             parameters=[{"use_sim_time": True}], output="screen"),  # 组装定位与导航节点，设置parameters
    ])  # 结束组装定位与导航节点的当前参数或元素列表
