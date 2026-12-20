# Copyright 2026 tunnel_nav authors. Apache-2.0.
#
# Bring-up for the EasyNav replacement of Nav2 (RMUC 2027 tunnel infantry).
#
#   ros2 launch tunnel_nav_ros easynav_tunnel.launch.py
#   ros2 launch tunnel_nav_ros easynav_tunnel.launch.py use_sim_time:=true
#   ros2 launch tunnel_nav_ros easynav_tunnel.launch.py use_tunnel_nav:=false
#
# What it starts, and why the split looks like this:
#
#   system_main (easynav_system)   one process == the whole navigator:
#                                  system / maps_manager / localizer /
#                                  sensors / planner / controller nodes.
#                                  Its single params file is
#                                  config/easynav_stack.yaml.
#                                  cmd_vel is remapped to cmd_vel_nav so that
#                                  twist_mux arbitrates it against the tunnel
#                                  node exactly as it did against Nav2's
#                                  velocity_smoother.
#
#   nav2_bridge_main               nav2_msgs/action/NavigateToPose server in
#                                  front of EasyNav. Tunnel_nav_node and
#                                  tunnel_mission_manager are unchanged: they
#                                  still call /navigate_to_pose, they just no
#                                  longer reach Nav2 through it.
#
#   twist_mux                      unchanged from the Nav2 setup.
#
#   tunnel_nav_node + mission      the TDT stack (tunnel_nav.launch.py),
#   manager (included)             included with use_twist_mux:=false because
#                                  this file already starts the mux.
#
# Preconditions on the machine: EasyNav installed (apt easynav >= 0.5.0) and
# `ulimit -r` >= 80 for the real-time threads, otherwise the stack runs at
# best-effort priority with a warning (see docs/EASYNAV_MIGRATION.md).
from launch import LaunchDescription  # 导入LaunchDescription供本模块使用
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # 导入DeclareLaunchArgument, IncludeLaunchDescription供本模块使用
from launch.conditions import IfCondition, LaunchConfigurationNotEquals  # 导入IfCondition, LaunchConfigurationNotEquals供本模块使用
from launch.launch_description_sources import PythonLaunchDescriptionSource  # 导入PythonLaunchDescriptionSource供本模块使用
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression  # 导入LaunchConfiguration, PathJoinSubstitution, PythonExpression供本模块使用
from launch_ros.actions import Node  # 导入Node供本模块使用
from launch_ros.substitutions import FindPackageShare  # 导入FindPackageShare供本模块使用


def generate_launch_description():  # 定义函数，用于声明综合启动参数
    pkg = FindPackageShare("tunnel_nav_ros")  # 声明综合启动参数，设置pkg
    tunnel_launch = PathJoinSubstitution([pkg, "launch", "tunnel_nav.launch.py"])  # 拼接安装目录中的资源路径，用于声明综合启动参数

    stack_params = LaunchConfiguration("stack_params")  # 引用运行时启动参数，用于声明综合启动参数
    map_yaml = LaunchConfiguration("map_yaml")  # 引用运行时启动参数，用于声明综合启动参数
    tunnels_yaml = LaunchConfiguration("tunnels_yaml")  # 引用运行时启动参数，用于声明综合启动参数
    params_file = LaunchConfiguration("params_file")  # 引用运行时启动参数，用于声明综合启动参数
    use_sim_time = LaunchConfiguration("use_sim_time")  # 引用运行时启动参数，用于声明综合启动参数
    namespace = LaunchConfiguration("namespace")  # 限定符号作用域
    use_twist_mux = LaunchConfiguration("use_twist_mux")  # 引用运行时启动参数，用于声明综合启动参数
    use_tunnel_nav = LaunchConfiguration("use_tunnel_nav")  # 引用运行时启动参数，用于声明综合启动参数
    use_mission_manager = LaunchConfiguration("use_mission_manager")  # 引用运行时启动参数，用于声明综合启动参数
    force_tunnel_id = LaunchConfiguration("force_tunnel_id")  # 引用运行时启动参数，用于声明综合启动参数
    feedback_rate = LaunchConfiguration("feedback_rate")  # 引用运行时启动参数，用于声明综合启动参数
    driver_frame = LaunchConfiguration("driver_frame")  # 引用运行时启动参数，用于声明综合启动参数
    mux_output = PythonExpression([  # 声明综合启动参数，设置mux_output
        "'cmd_vel_selected' if '", driver_frame, "' else 'cmd_vel'"  # 提供声明综合启动参数所需的文本内容
    ])  # 结束声明综合启动参数的当前参数或元素列表

    # NOTE: no name= argument. The node names created inside system_main are
    # hard-coded ("system_node", "controller_node", ...) and the parameter file
    # is keyed by them; renaming the node here would drop every parameter in
    # the corresponding section without any error.
    easynav = Node(  # 声明综合启动参数，设置easynav
        package="easynav_system",  # 声明综合启动参数，设置package
        executable="system_main",  # 声明综合启动参数，设置executable
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 启动EasyNav并重映射速度，设置output
        remappings=[  # 启动EasyNav并重映射速度，设置remappings
            # The controller publishes plain Twist (use_cmd_vel_stamped: false)
            # on cmd_vel; twist_mux owns cmd_vel and expects Nav2's name.
            ("cmd_vel", "cmd_vel_nav"),  # 补充启动EasyNav并重映射速度所需的参数或表达式
        ],  # 结束启动EasyNav并重映射速度的当前参数或元素列表
        parameters=[  # 启动EasyNav并重映射速度，设置parameters
            stack_params,  # 补充启动EasyNav并重映射速度所需的参数或表达式
            {"use_sim_time": use_sim_time},  # 补充启动EasyNav并重映射速度所需的参数或表达式
        ],  # 结束启动EasyNav并重映射速度的当前参数或元素列表
    )  # 结束启动EasyNav并重映射速度的当前参数或元素列表

    # NavigateToPose -> GoalManagerClient -> /easynav_control. The action name
    # is "navigate_to_pose" (relative), which is what tunnel_nav_node's action
    # client already asks for.
    nav2_bridge = Node(  # 启动EasyNav并重映射速度，设置nav2_bridge
        package="easynav_nav2_bridge",  # 启动EasyNav并重映射速度，设置package
        executable="nav2_bridge_main",  # 启动EasyNav并重映射速度，设置executable
        name="nav2_bridge",  # 提供兼容动作入口，设置名称
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 提供兼容动作入口，设置output
        parameters=[  # 提供兼容动作入口，设置parameters
            {"feedback_rate": feedback_rate, "use_sim_time": use_sim_time},  # 补充提供兼容动作入口所需的参数或表达式
        ],  # 结束提供兼容动作入口的当前参数或元素列表
    )  # 结束提供兼容动作入口的当前参数或元素列表

    twist_mux = Node(  # 提供兼容动作入口，设置twist_mux
        package="twist_mux",  # 提供兼容动作入口，设置package
        executable="twist_mux",  # 提供兼容动作入口，设置executable
        name="twist_mux",  # 提供兼容动作入口，设置名称
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 仲裁普通与专用速度，设置output
        condition=IfCondition(use_twist_mux),  # 仲裁普通与专用速度，设置condition
        # Jazzy's twist_mux always publishes on cmd_vel_out.
        remappings=[("cmd_vel_out", mux_output)],  # 仲裁普通与专用速度，设置remappings
        parameters=[  # 仲裁普通与专用速度，设置parameters
            PathJoinSubstitution([pkg, "config", "twist_mux.yaml"]),  # 拼接安装目录中的资源路径，用于仲裁普通与专用速度
            {"use_sim_time": use_sim_time},  # 补充仲裁普通与专用速度所需的参数或表达式
        ],  # 结束仲裁普通与专用速度的当前参数或元素列表
    )  # 结束仲裁普通与专用速度的当前参数或元素列表

    chassis_output = Node(  # 仲裁普通与专用速度，设置chassis_output
        package="tunnel_nav_ros",  # 仲裁普通与专用速度，设置package
        executable="chassis_velocity_output.py",  # 仲裁普通与专用速度，设置executable
        namespace=namespace,  # 限制辅助实现仅在当前编译单元可见
        output="screen",  # 仲裁普通与专用速度，设置output
        condition=LaunchConfigurationNotEquals("driver_frame", ""),  # 配置可选坐标变换，设置condition
        parameters=[{"driver_frame": driver_frame, "use_sim_time": use_sim_time}],  # 配置可选坐标变换，设置parameters
    )  # 结束配置可选坐标变换的当前参数或元素列表

    # The TDT stack: /tunnel_nav/traverse_tunnel, the mission manager, and (if
    # use_twist_mux is true above) nothing else on the cmd_vel wire.
    tunnel_stack = IncludeLaunchDescription(  # 配置可选坐标变换，设置tunnel_stack
        PythonLaunchDescriptionSource(tunnel_launch),  # 调用PythonLaunchDescriptionSource完成配置可选坐标变换中的当前步骤
        condition=IfCondition(use_tunnel_nav),  # 配置可选坐标变换，设置condition
        launch_arguments={  # 包含穿洞子启动文件，设置launch_arguments
            "map_yaml": map_yaml,  # 提供包含穿洞子启动文件所需的文本内容
            "tunnels_yaml": tunnels_yaml,  # 提供包含穿洞子启动文件所需的文本内容
            "params_file": params_file,  # 提供包含穿洞子启动文件所需的文本内容
            "use_sim_time": use_sim_time,  # 提供包含穿洞子启动文件所需的文本内容
            "namespace": namespace,  # 提供包含穿洞子启动文件所需的文本内容
            # This file starts the one and only mux.
            "use_twist_mux": "false",  # 提供包含穿洞子启动文件所需的文本内容
            "use_mission_manager": use_mission_manager,  # 提供包含穿洞子启动文件所需的文本内容
            "force_tunnel_id": force_tunnel_id,  # 提供包含穿洞子启动文件所需的文本内容
        }.items(),  # 补充包含穿洞子启动文件所需的参数或表达式
    )  # 结束包含穿洞子启动文件的当前参数或元素列表

    return LaunchDescription(  # 包含穿洞子启动文件，返回LaunchDescription(
        [  # 补充包含穿洞子启动文件所需的参数或表达式
            DeclareLaunchArgument(  # 声明并配置包含穿洞子启动文件所需参数
                "stack_params",  # 提供包含穿洞子启动文件所需的文本内容
                default_value=PathJoinSubstitution([pkg, "config", "easynav_stack.yaml"]),  # 拼接安装目录中的资源路径，用于包含穿洞子启动文件
                description="EasyNav stack parameters (one file, seven node sections)",  # 包含穿洞子启动文件，设置description
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "map_yaml",  # 提供设置启动默认值所需的文本内容
                default_value=PathJoinSubstitution([pkg, "maps", "rmuc_2027.yaml"]),  # 拼接安装目录中的资源路径，用于设置启动默认值
                description="occupancy map of the field; passed to the TDT stack only "  # 设置启动默认值，设置description
                "(EasyNav reads its own copy from easynav_stack.yaml)",  # 提供设置启动默认值所需的文本内容
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "tunnels_yaml",  # 提供设置启动默认值所需的文本内容
                default_value=PathJoinSubstitution([pkg, "config", "tunnels.yaml"]),  # 拼接安装目录中的资源路径，用于设置启动默认值
                description="bore table; the tunnel costmap filter resolves the same "  # 设置启动默认值，设置description
                "file through its own 'package'/'tunnels_file' parameters",  # 提供设置启动默认值所需的文本内容
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "params_file",  # 提供设置启动默认值所需的文本内容
                default_value=PathJoinSubstitution([pkg, "config", "tunnel_nav.param.yaml"]),  # 拼接安装目录中的资源路径，用于设置启动默认值
                description="tunnel_nav_node parameters",  # 设置启动默认值，设置description
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument("use_sim_time", default_value="false"),  # 声明并配置仿真时钟开关
            DeclareLaunchArgument("namespace", default_value=""),  # 声明并配置节点命名空间
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "driver_frame", default_value="",  # 设置启动默认值，设置default_value
                description="Rotate mux output from chassis into this frame and stop on timeout",  # 设置启动默认值，设置description
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "use_twist_mux",  # 提供设置启动默认值所需的文本内容
                default_value="true",  # 设置启动默认值，设置default_value
                description="start twist_mux (cmd_vel_tunnel + cmd_vel_nav -> cmd_vel)",  # 设置启动默认值，计算description
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "use_tunnel_nav",  # 提供设置启动默认值所需的文本内容
                default_value="true",  # 设置启动默认值，设置default_value
                description="also start the TDT stack (tunnel_nav_node + mission manager); "  # 设置启动默认值，计算description
                "set false to exercise EasyNav alone",  # 提供设置启动默认值所需的文本内容
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "use_mission_manager",  # 提供设置启动默认值所需的文本内容
                default_value="true",  # 设置启动默认值，设置default_value
                description="start the /tunnel_nav/navigate mission manager",  # 设置启动默认值，设置description
            ),  # 结束设置启动默认值的当前参数或元素列表
            DeclareLaunchArgument("force_tunnel_id", default_value=""),  # 声明并配置指定的通道标识
            DeclareLaunchArgument(  # 声明并配置设置启动默认值所需参数
                "feedback_rate",  # 提供设置启动默认值所需的文本内容
                default_value="10.0",  # 设置启动默认值，设置default_value
                description="NavigateToPose feedback rate published by the bridge",  # 设置启动默认值，设置description
            ),  # 结束设置启动默认值的当前参数或元素列表
            easynav,  # 补充设置启动默认值所需的参数或表达式
            nav2_bridge,  # 补充设置启动默认值所需的参数或表达式
            twist_mux,  # 补充设置启动默认值所需的参数或表达式
            chassis_output,  # 补充设置启动默认值所需的参数或表达式
            tunnel_stack,  # 补充设置启动默认值所需的参数或表达式
        ]  # 结束设置启动默认值的当前参数或元素列表
    )  # 结束设置启动默认值的当前参数或元素列表
