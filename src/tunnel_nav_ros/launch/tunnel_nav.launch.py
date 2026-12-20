# Copyright 2026 tunnel_nav authors. Apache-2.0.
#
# Starts the tunnel navigation node plus an optional twist_mux that arbitrates its
# commands against the Nav2 chain. A Nav2 stack has to be running already for the
# approach segment (see docs/INTEGRATION.md) -- this launch does not start one.
#
#   ros2 launch tunnel_nav_ros tunnel_nav.launch.py
#   ros2 launch tunnel_nav_ros tunnel_nav.launch.py use_sim_time:=true use_twist_mux:=false
from launch import LaunchDescription  # 导入LaunchDescription供本模块使用
from launch.actions import DeclareLaunchArgument  # 导入DeclareLaunchArgument供本模块使用
from launch.conditions import IfCondition  # 导入IfCondition供本模块使用
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression  # 导入LaunchConfiguration, PathJoinSubstitution, PythonExpression供本模块使用
from launch_ros.actions import Node  # 导入Node供本模块使用
from launch_ros.substitutions import FindPackageShare  # 导入FindPackageShare供本模块使用


def generate_launch_description():  # 定义函数，用于配置穿洞节点
    pkg = FindPackageShare("tunnel_nav_ros")  # 配置穿洞节点，设置pkg

    map_yaml = LaunchConfiguration("map_yaml")  # 引用运行时启动参数，用于配置穿洞节点
    tunnels_yaml = LaunchConfiguration("tunnels_yaml")  # 引用运行时启动参数，用于配置穿洞节点
    params_file = LaunchConfiguration("params_file")  # 引用运行时启动参数，用于配置穿洞节点
    use_sim_time = LaunchConfiguration("use_sim_time")  # 引用运行时启动参数，用于配置穿洞节点
    namespace = LaunchConfiguration("namespace")  # 限定符号作用域
    use_twist_mux = LaunchConfiguration("use_twist_mux")  # 引用运行时启动参数，用于配置穿洞节点
    use_mission_manager = LaunchConfiguration("use_mission_manager")  # 引用运行时启动参数，用于配置穿洞节点
    force_tunnel_id = LaunchConfiguration("force_tunnel_id")  # 引用运行时启动参数，用于配置穿洞节点

    tunnel_nav = Node(  # 配置穿洞节点，设置tunnel_nav
        package="tunnel_nav_ros",  # 配置穿洞节点，设置package
        executable="tunnel_nav_node",  # 配置穿洞节点，设置executable
        name="tunnel_nav",  # 配置穿洞节点，设置名称
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 配置穿洞节点，设置output
        parameters=[  # 配置穿洞节点，设置parameters
            params_file,  # 补充配置穿洞节点所需的参数或表达式
            {  # 开始配置穿洞节点
                "map_yaml": map_yaml,  # 提供配置穿洞节点所需的文本内容
                "tunnels_yaml": tunnels_yaml,  # 提供配置穿洞节点所需的文本内容
                "use_sim_time": use_sim_time,  # 提供配置穿洞节点所需的文本内容
            },  # 结束配置穿洞节点的当前作用域
        ],  # 结束配置穿洞节点的当前参数或元素列表
    )  # 结束配置穿洞节点的当前参数或元素列表

    # Priority arbitration: the tunnel node always wins over Nav2 while it is
    # publishing (0.5 s timeout), so the two chains never interleave on the wire.
    twist_mux = Node(  # 配置穿洞节点，设置twist_mux
        package="twist_mux",  # 配置穿洞节点，设置package
        executable="twist_mux",  # 配置穿洞节点，设置executable
        name="twist_mux",  # 配置穿洞节点，设置名称
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 配置穿洞节点，设置output
        condition=IfCondition(use_twist_mux),  # 配置穿洞节点，设置condition
        # Jazzy's twist_mux always publishes on cmd_vel_out; remap it to the
        # single cmd_vel that Nav2 and the base driver expect.
        remappings=[("cmd_vel_out", "cmd_vel")],  # 配置仲裁与任务节点，设置remappings
        parameters=[  # 配置仲裁与任务节点，设置parameters
            PathJoinSubstitution([pkg, "config", "twist_mux.yaml"]),  # 拼接安装目录中的资源路径，用于配置仲裁与任务节点
            {"use_sim_time": use_sim_time},  # 补充配置仲裁与任务节点所需的参数或表达式
        ],  # 结束配置仲裁与任务节点的当前参数或元素列表
    )  # 结束配置仲裁与任务节点的当前参数或元素列表

    # One final NavigateToPose goal -> find tunnel crossings -> call
    # TunnelTraverse for each -> hand the last leg back to Nav2.
    mission_manager = Node(  # 配置仲裁与任务节点，设置mission_manager
        package="tunnel_nav_ros",  # 配置仲裁与任务节点，设置package
        executable="tunnel_mission_manager.py",  # 配置仲裁与任务节点，设置executable
        name="tunnel_nav_mission",  # 配置仲裁与任务节点，设置名称
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 配置仲裁与任务节点，设置output
        condition=IfCondition(use_mission_manager),  # 配置仲裁与任务节点，设置condition
        parameters=[  # 配置仲裁与任务节点，设置parameters
            {  # 开始配置仲裁与任务节点
                "tunnels_yaml": tunnels_yaml,  # 提供配置仲裁与任务节点所需的文本内容
                "map_frame": "map",  # 提供配置仲裁与任务节点所需的文本内容
                "base_frame": "chassis",  # 提供配置仲裁与任务节点所需的文本内容
                "nav2_action": "navigate_to_pose",  # 提供配置仲裁与任务节点所需的文本内容
                "tunnel_action": "tunnel_nav/traverse_tunnel",  # 提供配置仲裁与任务节点所需的文本内容
                "speed_scale": 1.0,  # 提供配置仲裁与任务节点所需的文本内容
                "lateral_tolerance": 0.0,  # 提供声明子启动参数所需的文本内容
                "force_tunnel_id": force_tunnel_id,  # 提供声明子启动参数所需的文本内容
                "use_sim_time": use_sim_time,  # 提供声明子启动参数所需的文本内容
            }  # 结束声明子启动参数的当前作用域
        ],  # 结束声明子启动参数的当前参数或元素列表
    )  # 结束声明子启动参数的当前参数或元素列表

    return LaunchDescription(  # 声明子启动参数，返回LaunchDescription(
        [  # 补充声明子启动参数所需的参数或表达式
            DeclareLaunchArgument(  # 声明并配置声明子启动参数所需参数
                "map_yaml",  # 提供声明子启动参数所需的文本内容
                default_value=PathJoinSubstitution([pkg, "maps", "rmuc_2027.yaml"]),  # 拼接安装目录中的资源路径，用于声明子启动参数
                description="occupancy map of the field (map_server yaml)",  # 声明子启动参数，设置description
            ),  # 结束声明子启动参数的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置声明子启动参数所需参数
                "tunnels_yaml",  # 提供声明子启动参数所需的文本内容
                default_value=PathJoinSubstitution([pkg, "config", "tunnels.yaml"]),  # 拼接安装目录中的资源路径，用于声明子启动参数
                description="bore table measured on that map",  # 声明子启动参数，设置description
            ),  # 结束声明子启动参数的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置声明子启动参数所需参数
                "params_file",  # 提供声明子启动参数所需的文本内容
                default_value=PathJoinSubstitution([pkg, "config", "tunnel_nav.param.yaml"]),  # 拼接安装目录中的资源路径，用于声明子启动参数
                description="node parameters",  # 声明子启动参数，设置description
            ),  # 结束声明子启动参数的当前参数或元素列表
            DeclareLaunchArgument("use_sim_time", default_value="false"),  # 声明并配置仿真时钟开关
            DeclareLaunchArgument("namespace", default_value=""),  # 声明并配置节点命名空间
            DeclareLaunchArgument(  # 声明并配置声明子启动参数所需参数
                "use_twist_mux",  # 提供声明子启动参数所需的文本内容
                default_value="true",  # 声明子启动参数，设置default_value
                description="start twist_mux (cmd_vel_tunnel + cmd_vel_nav -> cmd_vel); "  # 声明子启动参数，计算description
                "set false if the robot already multiplexes cmd_vel itself",  # 提供声明子启动参数所需的文本内容
            ),  # 结束声明子启动参数的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置声明子启动参数所需参数
                "use_mission_manager",  # 提供声明子启动参数所需的文本内容
                default_value="true",  # 声明子启动参数，设置default_value
                description="start the /tunnel_nav/navigate mission manager",  # 声明子启动参数，设置description
            ),  # 结束声明子启动参数的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置声明子启动参数所需参数
                "force_tunnel_id",  # 提供声明子启动参数所需的文本内容
                default_value="",  # 声明子启动参数，设置default_value
                description="debug/test: always sequence this tunnel id, even if "  # 声明子启动参数，设置description
                "the straight start->goal line misses it",  # 提供声明子启动参数所需的文本内容
            ),  # 结束声明子启动参数的当前参数或元素列表
            tunnel_nav,  # 补充声明子启动参数所需的参数或表达式
            twist_mux,  # 补充声明子启动参数所需的参数或表达式
            mission_manager,  # 补充声明子启动参数所需的参数或表达式
        ]  # 结束声明子启动参数的当前参数或元素列表
    )  # 结束声明子启动参数的当前参数或元素列表
