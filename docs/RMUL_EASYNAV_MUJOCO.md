# RMUL 2027 EasyNav 与 MuJoCo 验收

## STEP 与仿真几何

用 Open CASCADE 导入 `UTF-8__RMUL2027_3V3_V1.0.0.stp`。在南侧顶板中心附近沿 STEP 的 Y 轴取截面。以 STEP 坐标 `X=2500 mm, Z=-3450 mm` 为例，顶板的两个交点在 `Y=-270 / -250 mm`，行驶地面在 `Y=-0.5 mm`，原图净高约 **249.5 mm**。横向相邻截面得到相同高度。

`A隧道步兵.STEP` 可导入。闭环验证复用按该装配拆分的现有 MJCF 网格和折叠机构。该模型含一个与摆臂耦合的 0.12 m 收仓滑动副，实际机构的折叠终点需要另行实测。MuJoCo 在折叠、车体水平时测得外廓最高约 **302.3 mm**，最高处是 yaw 底座。顶板与车体中心重叠时，320 mm 顶板未产生顶板接触。将同一个碰撞盒的下沿按 STEP 设为 249.5 mm，`mj_forward` 在 yaw 底座报告 **52.8 mm** 侵入。保持这套外廓时，原尺寸 RMUL 顶板无法通过。

下文的闭环结果来自当前 **320 mm 下沿、保留顶板实体** 的南通道测试场景。原尺寸测试验证的是几何干涉。

## 运行配置

- 代价地图将南、北通道中心设在地图 `y=0.84 m` 和 `y=7.76 m`。从当前位置到目标的直线全部经过无代价栅格时，EasyNav 直接规划直线。沿途有障碍或膨胀代价时，由 A* 选路。
- 接近通道时，控制器一边推进一边调整朝向和横向位置，可按折叠外廓选择前进、倒行或侧向通过。进洞限速根据当前横偏、转向过程的最大投影宽度和离洞口的距离实时计算。外廓满足净空时以最多 1.25 m/s 沿中心线通行，车身出洞后恢复自旋。
- 速度门控持续锁定模拟云台的 yaw、fold 和 pitch，目标为 `0, -1.45, -1.45 rad`。三个关节反馈进入 ±0.07 rad，且平面里程计与底盘 IMU 航向均有新鲜样本时，才转发底盘速度。仿真启动后处于折叠待命状态。
- 仿真速度适配器将 MuJoCo 的世界系速度旋转到车体系。二维 EKF 融合仿真底盘速度代理与 IMU 航向、角速度。仿真姿态用于速度坐标变换，MuJoCo 真值位置用于验收比较，滤波器只接收速度和 IMU。
- 本配置用已知静态场地图规划。动态障碍、真实轮速编码器、长时间里程计漂移和实车通过性尚未验收。

## 复现

运行需要 ROS 2 Jazzy、EasyNav 0.5.1 及 Nav2 兼容桥 0.5.0，以及本机 `~/workspace_tunnel/navATRM` 的 MuJoCo 包。该 MuJoCo 启动文件已加 `physics_only` 参数，供联合启动使用。EasyNav 的桥只提供兼容 action 入口。规划器与控制器均运行在 EasyNav 内。

安装 EasyNav 依赖的命令如下。仿真与本仓库建议分别构建，ROS 接口包的构建路径使用 ASCII。

```bash
sudo apt install ros-jazzy-easynav-system ros-jazzy-easynav-costmap-maps-manager \
  ros-jazzy-easynav-costmap-planner ros-jazzy-easynav-nav2-bridge \
  ros-jazzy-robot-localization
source /opt/ros/jazzy/setup.bash
source ~/workspace_tunnel/navATRM/install/local_setup.bash

mkdir -p ~/xin_rmul_ws/src
cp -a "$HOME/桌面/xin_tunnel/src/." ~/xin_rmul_ws/src/
cd ~/xin_rmul_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
export ROS_DOMAIN_ID=96
ros2 launch tunnel_nav_ros rmul_easynav_sim.launch.py
```

每套并行仿真使用各自的 `ROS_DOMAIN_ID`。重新启动同一套仿真时，先等旧进程完全退出。联合启动会检查当前 domain 是否已有 `/clock` 发布者或 `/controller_manager` 服务，避免时钟和控制器请求串到另一套仿真。

如 MuJoCo 包重新构建后使用了无顶板地图，在 `~/workspace_tunnel/navATRM/src/tunnel_infantry_mujoco` 运行 `python3 scripts/build_rmul_arena.py` 恢复带顶板测试场景，再重新构建 `tunnel_infantry_mujoco` 和 `tunnel_infantry_sim`。联合启动会检查已安装模型的南、北顶板碰撞盒位置和高度。需要 GUI 时添加 `headless:=false`，需要 Foxglove 时添加 `use_foxglove:=true`。

在另一个已加载上述环境的终端，设置相同的 `ROS_DOMAIN_ID` 后从本仓库运行验收。测试从默认出生点 `(2.0, 1.5)` 开始。

```bash
export ROS_DOMAIN_ID=96
python3 tools/verify_rmul_mujoco.py
```

手工向 EasyNav 发布一个目标点可用下面的命令。目标位置使用 `map` 坐标。验收脚本还会采样 `/planner_node/costmap/path`、`/odom`、`/odometry/filtered` 和折叠反馈。

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 10.6, y: 0.83}, orientation: {w: 1.0}}}'
```

RMUL 仿真默认启用 `controller_node.omni.continuous_spin`。在开阔区，底盘空闲、跟踪路径和到点后都以 `omni.spin_rate` 指定的角速度自旋，默认 1.6 rad/s。发布目标仍需填写合法四元数，当前配置下导航按位置判定到点。窄道及洞口附近暂停自旋。进洞净空估算使用 `omni.folded_half_length` 和 `omni.folded_half_width`，当前值来自仿真车身碰撞盒。折叠、定位和指令超时检查继续生效。

在 `easynav_rmul.yaml` 中可调整 `omni.spin_rate`，负值反向。恢复原先的到点朝向控制时，把 `omni.continuous_spin` 设为 `false`，并把 `system_node.angle_tolerance` 改回 `0.15` rad。

## 实测结果

以下为启用持续自旋前的基线。ROS 2 Jazzy，MuJoCo 3.12.0，无界面，默认出生点，连续发送目标。计时使用仿真时钟。

| 目标 (m) | 任务耗时 (s) | 真值到点误差 (cm) | 规划并执行穿过南侧顶板 | 车体中心经过顶板的耗时 (s) |
| --- | ---: | ---: | --- | ---: |
| (6.30, 2.20) | 4.95 | 9.0 | — | — |
| (10.60, 0.83) | 6.90 | 5.6 | 西向东 | 0.62 |
| (6.70, 0.84) | 4.70 | 9.5 | 东向西 | 0.39 |
| (6.20, 4.30) | 5.20 | 10.1 | — | — |
| (5.40, 5.40)，航向 90° | 3.20 | 8.9 | — | — |

五个 action 均返回 `SUCCEEDED`，通过 `/goal_pose` 发布的第六个目标 `(6.10, 5.20)` 在 1.87 s 内进入验收容差。两次穿越的 EasyNav 路径和 MuJoCo 真值轨迹都经过顶板的两条边界。采样到 1325 帧非零底盘命令，未发现折叠反馈越界。前五个任务结束时滤波位置与真值的差为 5.3–11.3 mm。静止 12 s 内滤波位置变化 7.1 mm，航向变化 0.000045 rad。
