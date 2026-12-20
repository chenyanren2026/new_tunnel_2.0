# MuJoCo 仿真 T4 记录（已跑通 south）

> 2026-12-07。T1–T3 已复现通过；T4 改用 `~/workspace_tunnel/navATRM` 的
> `tunnel_infantry_mujoco`，不再使用 Gazebo。
>
> 结论：**MuJoCo 南洞完整穿越已跑通**，`speed_scale=0.4` 和 `1.0` 都成功。
> 关键不是继续调跟踪器，而是先修了 MuJoCo 场地的碰撞几何（洞宽被墙盒挤成
> 0.65 m，比车还窄）以及底盘牵引/偏航限制。

## 1. 复现 T1–T3

```bash
cd <仓库>
rsync -a --delete src/ ~/tunnel_ws/src/
cd ~/tunnel_ws
rm -rf build install log
source /opt/ros/jazzy/setup.bash
colcon build --packages-select tunnel_nav_core tunnel_nav_msgs tunnel_nav_ros \
             --cmake-args -DCMAKE_BUILD_TYPE=Release

cd src/tunnel_nav_core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/tunnel_nav_selftest    # ALL PASS
./build/tunnel_nav_bench       # committed 0/200 failures
```

桌面闭环仍用 `fake_plant.py` + `tunnel_nav_node` + south action，
结果 `success: true`、7.68 m、transit 3.6 s、横向误差 ≈0。

## 2. 找到的三个 MuJoCo 根因

### 2.1 场地碰撞盒把洞挤窄了（首要原因）

MuJoCo 的 `arena_collision.xml` 从 2D 地图生成时把墙加厚到 **0.15 m**。
南洞原始两条墙盒：

```text
map_box_807  pos y=0.675  half=0.075  -> 内壁 y=0.750
map_box_800  pos y=1.475  half=0.075  -> 内壁 y=1.400
实际净宽 = 0.650 m
车宽      = 0.660 m
```

**物理上根本进不去**，所以车在 x≈12.4 m 的洞口撞停、被墙拧出 0.3+ rad 的
航向误差；之前看到的 `heading error` abort 只是结果，不是跟踪器本身的问题。

修复（`mjcf/arena_collision.xml`）：

```text
map_box_807  pos y=0.650  half=0.025  -> 内壁 y=0.675
map_box_800  pos y=1.450  half=0.025  -> 内壁 y=1.425
实际净宽 = 0.750 m
```

墙厚从 0.15 m 改回与地图一致的 0.05 m。修完后 MuJoCo 的洞宽才与
`tunnels.yaml` 的 0.75 m、跟踪器的 `lateral_budget=0.045 m` 一致。

### 2.2 牵引/偏航响应太慢

`config/mujoco_plugins.yaml` 原值：

```yaml
max_linear_velocity: 1.5   # 隧道规划是 2.5 m/s
max_yaw_rate: 2.5
max_torque: 15.0
linear_time_constant: 0.10
yaw_time_constant: 0.12
```

实测：1 s 的 0.5 rad/s 自转指令只转了 0.12 rad，跟踪器来不及在 2.9 m 内
修正航向。改为：

```yaml
max_linear_velocity: 2.5
max_yaw_rate: 3.0
max_force: 60.0            # 不变
max_torque: 60.0           # 15 -> 60
linear_time_constant: 0.05 # 0.10 -> 0.05
yaw_time_constant: 0.03    # 0.12 -> 0.03
```

之后 0.5 rad/s 指令 1 s 能转到约 0.42 rad，闭环纠偏才来得及。

### 2.3 规划器的小门线偏差 bug（内核）

MuJoCo 里车被传送到门线时实际位姿是 `(9.724, 1.038, yaw≈0)`，比门线低
3.7 cm。旧规划器把“起点→门线”的短向量方向当成进洞方向，生成了一个
90° 急转的轨迹：路径 7.83 m、min_cl 0.03 m。跟踪器看到的参考航向在洞口
附近急变，于是 abort。

修复（`tunnel_nav_core/src/planner.cpp`）：

- 起点在门线 0.6 m 内时，轨迹直接从门线开始，不把起点→门线的短段拼进去；
- 门线处进洞航向固定用洞口轴线 `axis_yaw`，不再用最后一段接近向量的方向。

自测新增：

```text
plan(gate+3.7cm) success=1 traj=7.680m min_cl=0.070
```

即 3.7 cm 门线偏差只作为跟踪器横向误差，不再制造绕行/急转。

## 3. 实车安全逻辑同步修复

`require_fold_feedback=true` 原实现折叠超时后只警告、仍继续进洞。现在改为硬
abort：

```text
fold did not converge in 3.0 s (commanded -1.45, measured 0.00);
refusing to enter the bore
```

假车验证：`require_fold_feedback=true` 且无反馈时 action 直接 ABORTED；
`false` 仅台架使用。

## 4. MuJoCo 测试方法

```bash
cd /home/chenyanren/workspace_tunnel
./start_mujoco_sim.sh --headless --no-foxglove --restart --detach nav
```

注意：仿真里的 Nav2 `collision_monitor` 和 `docking_server` 也会发布
`/cmd_vel`，会和隧道节点抢总线。T4 测试时先停掉这两个 Nav2 输出（或按生产
链路加 twist_mux），只保留隧道节点发 `/cmd_vel`。

测试用的隧道节点参数（**仅仿真**）：

```bash
-p use_sim_time:=true -p cmd_vel_topic:=cmd_vel \
-p require_fold_feedback:=false -p use_nav2_for_approach:=false \
-p fold_timeout:=0.25 -p fold_settle:=0.1 \
-p kp_lat:=12.0 -p kd_lat:=3.0 -p max_lat_cmd:=2.0 -p kp_yaw:=10.0
```

`fold_timeout=0.25` 是仿真专用：MuJoCo 低摩擦地形会让车在 0.8 s 折叠窗口里
从门线滑 3–4 cm；缩到 0.25 s 后提交位姿更接近门线。真实车仍用参数文件的
3.0 s 和 `require_fold_feedback=true`。

把机器人放到南门线：

```bash
ros2 service call /mujoco_ros2_control_node/set_free_joint_state \
  mujoco_ros2_control_msgs/srv/SetFreeJointState \
  "{free_joints: [{name: chassis, pose: {header: {frame_id: ''}, \
   pose: {position: {x: 9.725, y: 1.075, z: 0.40}, \
   orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, \
   twist: {twist: {linear: {x: 0.0, y: 0.0, z: 0.0}, \
   angular: {x: 0.0, y: 0.0, z: 0.0}}}}]}"
```

然后发 action：

```bash
ros2 action send_goal /tunnel_nav/traverse_tunnel \
  tunnel_nav_msgs/action/TunnelTraverse \
  "{tunnel_id: south, reverse: false, speed_scale: 1.0}" --feedback
```

## 5. 结果

`speed_scale=0.4`：

```text
plan ok: 7.68 m, 3.50 s, 0.2 ms, min clearance 0.07 m
committed: 7.68 m, 3.50 s, lateral budget 0.045 m
transit done: 7.66 m in 9.3 s
success: true, distance 7.68, elapsed 10.52
lateral_error ≈ 0.006 m, heading_error ≈ 0.003 rad
```

`speed_scale=1.0`：

```text
plan ok: 7.68 m, 3.50 s, 0.5 ms, min clearance 0.07 m
committed: 7.68 m, 3.50 s, lateral budget 0.045 m
transit done: 7.67 m in 5.8 s
success: true, distance 7.68, elapsed 7.27
lateral_error ≈ 0.0007 m, heading_error ≈ 0.005 rad
```

MuJoCo 的实际速度约 1.5 m/s（牵引力/接触限制），所以 1.0 档 transit 是 5.8 s，
而规划是 3.5 s；跟踪器是空间参数化的，时间差不影响通过。

## 6. 改动位置

MuJoCo 工作区（`~/workspace_tunnel/navATRM/src/tunnel_infantry_mujoco`）：

| 文件 | 改动 |
| --- | --- |
| `config/mujoco_plugins.yaml` | max_linear_velocity 2.5、max_yaw_rate 3.0、max_torque 60、linear/yaw time constant 0.05/0.03 |
| `mjcf/arena_collision.xml` | 南洞两条墙盒 0.15 m -> 0.05 m 厚，净宽 0.65 -> 0.75 m |

本仓库：

| 文件 | 改动 |
| --- | --- |
| `src/tunnel_nav_core/src/planner.cpp` | 门线附近从门线起步、进洞航向用洞口轴线 |
| `src/tunnel_nav_core/test/test_core.cpp` | 新增 3.7 cm 门线偏差回归断言 |
| `src/tunnel_nav_ros/src/tunnel_nav_node.cpp` | `require_fold_feedback=true` 超时硬 abort；提交前打印实际起点位姿 |

## 7. 仍要注意

1. MuJoCo 的南洞墙盒只修了两条；北洞/东/西洞如果也用同一份 2D 地图生成器，
   很可能同样被加厚，使用前要检查 `arena_collision.xml` 的对应墙盒。
2. 0.75 m 洞 + 0.66 m 车仍是 **每侧 4.5 cm** 的实测余量；MuJoCo 能过不代表
   实车能过。实车仍必须按 `FIELD_CHECKLIST.md` 量折叠高度和洞宽。
3. 仿真用的 `kp_lat=12 / kp_yaw=10 / fold_timeout=0.25` **不是生产默认值**；
   生产参数仍是 `tunnel_nav.param.yaml` 的 6/2、3.0 s，实车按 T5 流程重新标定。
4. MuJoCo 的 Nav2 长距离 `NavigateToPose` 仍然没有完整跑通；本次 T4 是用
   `set_free_joint_state` 放到门线验证隧道段，普通导航请继续用 navATRM。

## 8. 2026-12-07 机器人模型重建（覆盖 2.2 的滑块近似）

第 2.2 节的“导轨滑块 + 0.10 m 行程”是早期为了让折叠高度接近 0.30 m 做的
近似。按 `A隧道步兵.STEP` 的装配几何重新检查后，真实折叠机构是 **Pitch1
四连杆摆臂 + 气弹簧**，不是直线导轨：

- 下铰点（Pitch1）：chassis `(0.0574, 0.0576, 0.1161)`，轴 `+Y`；
- 上铰点（Pitch2）：chassis `(0.0786, 0.10265, 0.3210)`，轴 `-Y`；
- 两只 `Yaw2` 长连杆、`02-Pitch1曲柄`、连杆、气弹簧筒/杆都属于摆臂，
  之前它们留在 yaw 网格里，折叠时头部下滑而连杆不动，视觉上会“散架”。

新模型（`~/workspace_tunnel/navATRM/src/tunnel_infantry_mujoco`）：

| 文件 | 改动 |
| --- | --- |
| `mjcf/robot.xml` | `gimbal_fold_joint` 改为 CAD 下铰点的转动副（0 ~ -1.45 rad，轴 +Y）；`gimbal_pitch_joint` 移到 CAD 上铰点；新增 yaw/摆臂/头部碰撞盒；机器人内部接触用 `<exclude>` 关闭，避免粗碰撞盒互推 |
| `mjcf/meshes/gimbal_{yaw,arm,head}_{body,metal}.stl` | 由 STEP 重新拆分；摆臂包含 Yaw2 连杆/曲柄/气弹簧，yaw 只保留底座/弹舱/电机/雷达板 |
| `scripts/gimbal_relay.py` | 去掉 rad→m 换算；fold 指令直接进转动副；收到 fold 时同步 `pitch = fold`，复现四连杆保持发射头水平；发布 `/gimbal_{yaw,fold,pitch}/state` |
| `urdf/...urdf.xacro` | fold 改回 revolute，更新上下铰点与 mesh 路径 |
| `tools/cad_to_mesh/rebuild_mujoco_gimbal.py` | 可复现的 CAD→STL 分组脚本（替代旧的 `remesh_mujoco_gimbal.py`） |

完全折叠还增加了 `gimbal_drop_joint`（`0 ~ -0.12 m` 被动竖直收仓）。MJCF 用
`<equality>` 把它与 fold 耦合，URDF 用 mimic；`fold=-1.45` 时摆臂/头部整体
下降 0.12 m，Yaw2 连杆、Pitch1 曲柄/侧板和 Pitch2 头部全部收进 yaw 环内。
俯视图里顶部只剩 yaw/底盘圆盘，不再露出折叠头或摆臂。

实测视觉最高点（MuJoCo 网格顶点，含被动收仓）：fold `0` 为 0.441 m，
`-0.6` 为 0.367 m，`-0.9` 为 0.305 m，`-1.0` 为 0.302 m，`-1.45` 为 0.302 m。
`-1.45` 时最高点已经是 yaw 底座，不再是发射头，与 `FIELD_CHECKLIST.md`
“yaw 环顶封顶”的结论一致；实车仍需按 `FIELD_CHECKLIST.md` 实测。

![MuJoCo robot rebuild](mujoco_robot_rebuild.png)

预览图由 `~/workspace_tunnel/navATRM/src/tunnel_infantry_mujoco/mjcf/scene.xml`
的同一套网格离屏渲染：左为 CAD 原始姿态（fold 0），中为完全折叠（fold -1.45），
右为完全折叠的俯视图（头部/摆臂收仓，顶部为圆盘）。

## 9. 静止时机器人自己慢慢移动（2026-12-07 修复）

现象：不发 `/cmd_vel` 时机器人在 MuJoCo 里仍以约 5 mm/s 向场地低处漂，10 s
约 5 cm，里程计和真实位姿一致（不是 odom 漂移）。

原因：场地地面是带坡度的 heightfield，轮/地摩擦被故意设成 `0.001`（让
`TractionDrivePlugin` 独占平面牵引）；插件原来是纯 P 速度控制，
`F = m(v_des-v)/tau`，在 `v=0` 时输出 0，常值坡度力必然留下
`v_ss = F_slope * tau / m` 的稳态速度。

修复（`src/traction_drive_plugin.cpp`）：没有**非零** `/cmd_vel` 时（Nav2 /
collision_monitor 的零指令也按空闲处理），用有上限的弹簧锁住停下来的
`(x,y,yaw)`：

```yaml
hold_gain: 150.0       # N/m
hold_yaw_gain: 40.0    # Nm/rad
hold_radius: 0.75      # m，超过则视为传送并重新锚定
```

有新的非零指令立即释放；`set_free_joint_state` 传送超过 0.75 m 时自动跟随。
实测静止 12 s 漂移 < 0.1 mm，`/cmd_vel` 驱动不受影响。
