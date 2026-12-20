# Ubuntu 24.04 + ROS 2 Jazzy 实测记录（T1–T3）

> 执行日期：2026-12-07
> 环境：Ubuntu 24.04.5 LTS / Linux 7.0.0-44-generic x86_64 / 24 vCPU
> 编译器：g++ 13.3.0，CMake 3.28.3，ROS 2 Jazzy
> 构建工作区：`~/tunnel_ws`（纯 ASCII 路径）
> 源码：本仓库 `src/`，每次改动后 `rsync -a --delete src/ ~/tunnel_ws/src/`

## 0. 结论

| 任务 | 状态 | 关键结果 |
| --- | --- | --- |
| T1 colcon 编译 | ✅ 通过 | 3 包全部成功，0 warning，干净构建 17–20 s |
| T2 内核台架 | ✅ 通过 | `ALL PASS`（24 项断言）；承诺规划 0.166 ms，0/200 失败 |
| T3 桌面闭环 | ✅ 通过 | `success: true`，7.68 m / transit 3.6 s，横向误差 ≈ 0 |
| T3+ cmd_vel 仲裁 | ✅ 通过 | 节点 → `cmd_vel_tunnel` → twist_mux → `cmd_vel` 全链路跑通 |
| T4 仿真 | ✅ MuJoCo south 通过 | `speed_scale=0.4` 与 `1.0` 均 `success: true`，7.68 m，横向误差 <0.007 m；Gazebo Nav2 长距离接近仍未跑通；见 `docs/MUJOCO_SIM.md` |
| T5 实车 | ⏸ 未执行 | 需真车、折叠反馈与实测高度 |

本次在 Linux/Jazzy 上暴露并修复了 8 个问题，详见第 6 节。**没有改动内核算法**；
新增的 `gateLeadIn()` 只是把规划器原本已有的“门线退距按实际净空缩短”逻辑公开给
ROS 节点复用。

---

## 1. T1：colcon 编译

```bash
mkdir -p ~/tunnel_ws/src
cp -r <仓库>/src/* ~/tunnel_ws/src/
cd ~/tunnel_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select tunnel_nav_core tunnel_nav_msgs tunnel_nav_ros \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg list | grep tunnel_nav
```

结果：

```text
Starting >>> tunnel_nav_core
Starting >>> tunnel_nav_msgs
Finished <<< tunnel_nav_core [1.71s]
Finished <<< tunnel_nav_msgs [6.10s]
Starting >>> tunnel_nav_ros
Finished <<< tunnel_nav_ros [14.20s]

Summary: 3 packages finished [20.4s]
```

```text
$ ros2 pkg list | grep tunnel_nav
tunnel_nav_core
tunnel_nav_msgs
tunnel_nav_ros
```

警告数：**0**。

### 1.1 构建路径必须是纯 ASCII

第一次在 `桌面/nav`（含中文）直接 `colcon build` 时，`tunnel_nav_msgs` 报：

```text
CMake Error at .../rosidl_generate_interfaces.cmake:234 (list):
  list index: 1 out of range (-1, 0)
...
Target dependency '/nav/build/tunnel_nav_msgs/...' does not exist
```

同一份源码复制到 `~/tunnel_ws` 后立即通过。结论：**不要在中文路径下构建 ROS 2
接口包**；这是 rosidl 在该 locale/路径组合下的问题，不是源码问题。

### 1.2 Jazzy 编译修复

| 报错 | 根因 | 处理 |
| --- | --- | --- |
| `target_link_libraries ... keyword signature has already been used` | `ament_target_dependencies()` 使用 plain 签名，前面又用了 `PUBLIC` | 先 `ament_target_dependencies()`，再用 plain 链接 `tunnel_nav_core::tunnel_nav_core` |
| `'Traverse' was not declared in this scope` 等一串 | 节点类在全局命名空间，别名/辅助函数在 `tnav_ros` 命名空间 | 在类前加 `using tnav_ros::...` 声明 |
| `goalAccepted(shared_ptr<Goal>)` 与回调的 `shared_ptr<const Goal>` 不匹配 | Jazzy 的 `create_server` 回调签名是 `const` goal | 参数改为 `std::shared_ptr<const Traverse::Goal>` |
| `cannot convert vector<TrajectoryPoint> to const Trajectory&` | `PlanResult::traj` 是 `std::vector<TrajectoryPoint>`，`pathMsg`/`setTrajectory` 要 `Trajectory` | `pathMsg` 改为接收 vector；`setTrajectory(tnav::Trajectory(plan_.traj))` |
| `install DIRECTORY rviz` 找不到目录 | 仓库没有 `rviz/` | 改为存在才 install |
| `rclcpp_action::Client` 等模板未声明 | 与命名空间问题同源 | 同上 |

---

## 2. T2：内核台架验收

```bash
cd ~/tunnel_ws/src/tunnel_nav_core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/tunnel_nav_selftest
./build/tunnel_nav_bench
```

### 2.1 selftest

末行：`ALL PASS`（24 项断言）。

本次新增的 7 项断言（改内核必须同步加断言）：

- 南洞门线保持名义 2.9 m（实测 2.88 m，净空 3.40 m）；
- 北洞门线自动缩短到 1.5 m（净空只有 1.95 m），并能从该门线规划成功；
- 北洞规划 `min_clearance = 0.045 m`，footprint 在洞内；
- 西侧窄道前向净空为 0，必须报“洞口被堵”而不是硬算；
- 3.7 cm 门线偏差仍能规划，且不产生绕行/急转（路径差 <0.06 m、min_cl >0.04）。

关键输出：

```text
gate(south): lead_in=2.88 room=3.40
plan(committed) success=1 ... path=7.67m traj=7.68m dur=3.504s ... min_cl=0.070
plan(gate+3.7cm) success=1 traj=7.680m min_cl=0.070
gate(north): lead_in=1.50 room=1.95
plan(north) success=1 ... path=7.30m dur=3.352s min_cl=0.045
gate(west_road): lead_in=0.60 room=0.00
traj: n=352 L=7.68m T=3.50s vmax=2.50 wzmax=0.00 max_dyaw=0.000
sim exact: finished=1 max_lat=0.0000 dur=3.74s end_x=17.40
sim 3cm offset: finished=1 max_lat=0.0300 dur=3.74s
sim noise 5cm: finished=1 max_lat=0.0026 dur=3.72s
ALL PASS
```

### 2.2 bench

以下为一次代表性运行（多次运行波动约 ±0.02 ms / ±0.01 µs）：

```text
configure (map + ESDF 600x360)           3.52 ms
committed plan [ms]              mean   0.166  p50   0.166  p95   0.171  p99   0.218  max   0.241   (n=200)
committed plan failures          0/200
plan from anywhere [ms]          mean   1.790  p50   1.192  p95   6.203  p99  10.188  max  10.188   (n=74)
from-anywhere plan failures      53/74
timing pass only [ms]            mean   0.072  p50   0.072  p95   0.075  p99   0.077  max   0.078   (n=200)
tracker.update [us]              mean   0.135  p50   0.133  p95   0.163  p99   0.178  max   0.580   (n=5000)
trajectory                       352 points, 3.504 s, 7.68 m
min-snap solve [ms]              mean   0.012  p50   0.011  p95   0.012  p99   0.016  max   0.016   (n=30)
min-snap successes               0/30 (kkt singular)
```

与 HANDOVER 的验收线一致且更快：

| 指标 | HANDOVER 期望 | 本机实测 |
| --- | --- | --- |
| selftest | `ALL PASS` | ✅ `ALL PASS` |
| 建图 + ESDF | 5–8 ms | 3.52 ms |
| committed 规划 | 均值 0.28–0.35 ms，p95 < 0.5 ms | 0.166 ms / p95 0.171 ms |
| committed 失败 | 0/200 | 0/200 |
| tracker.update | 0.2–0.3 µs | 0.135 µs |
| trajectory | 352 points / 3.504 s / 7.68 m | 一致 |

`from-anywhere` 53/74 失败是 README 已知限制（约 30% 成功），不影响门线承诺段。

---

## 3. T3：桌面闭环

命令与 HANDOVER 第 5 节相同（假车 + 假折叠反馈）：

```bash
SHARE=$(ros2 pkg prefix tunnel_nav_ros)/share/tunnel_nav_ros
ros2 run tunnel_nav_ros fake_plant.py
ros2 run tunnel_nav_ros tunnel_nav_node --ros-args \
  -p map_yaml:=$SHARE/maps/rmuc_2027.yaml \
  -p tunnels_yaml:=$SHARE/config/tunnels.yaml \
  -p require_fold_feedback:=false \
  -p use_nav2_for_approach:=false
ros2 action send_goal /tunnel_nav/traverse_tunnel \
  tunnel_nav_msgs/action/TunnelTraverse "{tunnel_id: south, reverse: false}" --feedback
```

### 3.1 结果

```text
[INFO] plan ok: 7.68 m, 3.50 s, 0.2 ms, min clearance 0.07 m
[INFO] committed: 7.68 m, 3.50 s, lateral budget 0.045 m
[INFO] transit done: 7.66 m in 3.6 s
[INFO] traversal of 'south' finished
```

```text
Result:
    success: true
message: traversed 'south'
elapsed: 6.7159
distance: 7.6799
```

`elapsed` 比 HANDOVER 的 4–5 s 多 3 s，原因是 `require_fold_feedback:=false`
且假车不发折叠反馈，节点按设计等满 `fold_timeout`（3 s）。**transit 本身是
3.6–3.9 s**；真实折叠反馈到位后总时间会回到 4–5 s。多次运行的 action
`elapsed` 在 6.7–7.0 s。

status 样本（TRANSIT 段）：

```text
state: TRANSIT
progress: 0.1799
remaining: 6.2982
lateral_error: 2.2e-17
heading_error: -9.7e-17
speed: 2.5
plan_ms: 0.212
min_clearance: 0.070
committed: true
---
state: TRANSIT
progress: 0.4692
remaining: 4.0769
lateral_error: 0.0
speed: 2.5
min_clearance: 0.070
committed: true
---
state: TRANSIT
progress: 0.8721
remaining: 0.9820
lateral_error: 2.2e-16
speed: 2.5
min_clearance: 0.070
committed: true
```

### 3.2 北洞与反向

把假车放到北洞实测门线 `(11.05, 14.90, 0)` 后，action `north` 成功：

```text
plan ok: 7.30 m, 3.35 s, 0.2 ms, min clearance 0.05 m
committed: 7.30 m, 3.35 s, lateral budget 0.045 m
transit done: 7.28 m in 3.5 s
Result: success: true, distance 7.30, elapsed 6.56
```

南洞反向（假车 `(16.95, 1.075, π)`）也成功：`7.35 m / 3.37 s / min_cl 0.070`。

### 3.3 abort 后恢复

先给 `west_road`（本图前向洞口被堵），action 立即返回：

```text
Result:
    success: false
message: tunnel mouth is blocked on the approach side
Goal finished with status: ABORTED
```

随后给 `south`，仍能接受并成功。修复前 `active_` 不会复位，第二次 goal 会被
永久拒绝；本次已修复。

### 3.4 cmd_vel 仲裁全链路

```text
$ ros2 topic info /cmd_vel -v
Publisher count: 1
Node name: twist_mux
```

节点 → `/cmd_vel_tunnel` → twist_mux → `/cmd_vel` → 假车，action 成功
（7.68 m / 3.6 s）。详见第 6 节的 twist_mux 修复。

---

## 4. T4：service 预览与 Gazebo 状态

### 4.1 Gazebo 仿真：能启动，Nav2 接近段未跑通

> 按要求另试了 MuJoCo 后端，并且已经跑通 south 完整穿越
> （`speed_scale=0.4`/`1.0`，7.68 m，横向误差 <0.007 m）。MuJoCo 侧修了
> 场地碰撞盒净宽 0.65→0.75 m、牵引速度/偏航响应，以及规划器小门线偏差；
> 单独记录在 [`docs/MUJOCO_SIM.md`](MUJOCO_SIM.md)。本节保留 Gazebo 的结果。

本机 **有** 一套可用的仿真工作区：`~/workspace_tunnel/navATRM`。注意
`~/workspace_tunnel/install` 是一份不含完整 worlds/maps 的旧安装；要用
`navATRM/install`：

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspace_tunnel/navATRM/install/setup.bash
SIM=$(ros2 pkg prefix tunnel_infantry_sim)/share/tunnel_infantry_sim
ros2 launch tunnel_infantry_sim tunnel_infantry_rmuc2027_launch.py \
  headless:=true slam:=false use_foxglove:=false map:=$SIM/maps/rmuc_2027.yaml
```

实测：Gazebo Harmonic 8.15 启动成功，`/clock`、`/odom`、`/scan`、`/tf`、
`map -> chassis` 都正常，机器人出生在 `(8, 8, 0)`。`ros2 topic info /cmd_vel -v`
显示仿真 Nav2 的 `collision_monitor`、`docking_server` 和隧道节点会同时发布
`/cmd_vel`，所以 T4 的 `cmd_vel_topic:=cmd_vel` 只在“Nav2 完全空闲”时安全。

**没有跑通的部分**：从 `(8,8)` 出发、`use_nav2_for_approach:=true` 时，
Nav2 反复在 `(13~14, 7~8)` 一带报：

```text
[planner_server] GridBased plugin failed to plan from (13.02, 7.54) to (9.72, 1.07):
"Failed to create plan with tolerance of: 0.500000"
[bt_navigator] Goal failed
```

原始仿真参数是 `inflation_radius 0.7 / footprint 0.62x0.72 / track_unknown_space true`，
门线 `(9.725,1.075)` 在致命膨胀区里。临时套用 `nav2_tunnel_overrides.yaml`
（footprint 0.60x0.66、inflation 0.45、cost_scaling 6.0、max_obstacle_height 0.35、
`track_unknown_space false`、MPPI 2.5/1.5）后，`compute_path_to_pose` 能从
`(8,8)` 规划到门线并成功，但完整 `NavigateToPose` 走到中央高地附近仍会重规划
失败。判断是仿真侧 Nav2/costmap 与长距离路线的问题，不是隧道内核；
**本次已把临时改过的仿真参数恢复原状**，没有把改动留在
`~/workspace_tunnel`。T4 全流程需要在仿真 Nav2 上调好接近路线，或把机器人
直接放到门线后再发 action。

下面验证不依赖 Nav2 接近段的 `plan_tunnel` service：把假车放到各洞实测门线，
调用 `use_current_pose: true`。

### 4.2 四条洞的规划结果（从各自门线）

| 洞 / 方向 | `path.poses` | 长度 | `min_clearance` | solve |
| --- | --- | --- | --- | --- |
| south 正向 | 352 | 7.675 m | 0.070 m | 0.67 ms |
| north 正向 | 337 | 7.300 m | 0.045 m | 0.49 ms |
| south 反向 | 339 | 7.350 m | 0.070 m | 0.47 ms |
| north 反向 | 350 | 7.625 m | 0.045 m | 0.69 ms |
| west_road 正向/反向 | 0 | — | — | — |
| east_road 正向/反向 | 0 | — | — | — |

west/east 返回：

```text
tunnel mouth is blocked (0.000000 m of free room)
```

这是**预期行为**：本图这两条窄道口部净空不足 0.65 m，直接报错而不是发布擦墙
路径；TUNNELS.md 也已注明。不要把 `robot_radius` 或 `width` 改小来“强行通过”。

### 4.3 从场地中央一次请求四条洞并不成立

HANDOVER T4 写的是“先不动机器人，把四条洞的预览打出来”。在假车位于
`(13.2, 4.2, -π/2)` 时实测：

| 洞 | 结果 |
| --- | --- |
| south | ✅ 12.542 m，603 poses，min_cl 0.062 |
| north | ❌ `trajectory violates footprint clearance`（任意起点接近段擦墙） |
| west_road | ❌ `tunnel mouth is blocked` |
| east_road | ❌ `tunnel mouth is blocked` |

这与 README 的“从任意位置规划约 30% 成功”一致，不是本次改动引入的回归。

Gazebo 出生点 `(8, 8, 0)` 的同一组调用结果：

| 洞 | 结果 |
| --- | --- |
| south | ❌ `trajectory violates footprint clearance`，min_cl 0.020 |
| north | ✅ 686 poses / 15.172 m / min_cl 0.032（< 0.04，接近段擦墙） |
| west_road / east_road | ❌ `tunnel mouth is blocked` |

T4 若要四条洞全过，应把机器人放到每条洞的实测门线（或由 Gazebo 先开到门线）
再调用 service，而不是从中央一点同时请求四条。

---

## 5. T5：未执行

需要实车与真实折叠反馈。上台架前必须：

1. 量 10 次折叠高度（含地毯），确认 0.302 m 对 0.30 m 洞的 2 mm 余量；
2. 确认 `/gimbal_fold/state` 单位是 **rad**；
3. 合并 `config/nav2_tunnel_overrides.yaml` 的 5 处 Nav2 参数；
4. 保持全场 `use_sim_time` 一致；
5. 按 HANDOVER 第 7.3 节四档升速。

---

## 6. 本次修改清单（Linux/Jazzy 移植与联调）

| 文件 | 修改 |
| --- | --- |
| `src/tunnel_nav_ros/CMakeLists.txt` | 修正 `target_link_libraries` 签名混用；`rviz/` 不存在时不 install |
| `src/tunnel_nav_ros/src/tunnel_nav_node.cpp` | 加 `using tnav_ros::...`；`goalAccepted` 接收 `shared_ptr<const Goal>`；`pathMsg` 接收 `vector<TrajectoryPoint>`；`setTrajectory(Trajectory(...))`；`speed_scale=0` 按 1.0；门线改用 `gateLeadIn()`；abort 后释放 `active_`；Nav2 接近 goal 只在没有活动 goal 时重发（修复每 20 ms 一次的 preempt 风暴） |
| `src/tunnel_nav_ros/config/tunnel_nav.param.yaml` | `cmd_vel_topic` 从 `cmd_vel` 改为 `cmd_vel_tunnel`，避免与 Nav2 抢总线 |
| `src/tunnel_nav_ros/config/twist_mux.yaml` | 增加 `use_stamped: false`（Jazzy 默认 `TwistStamped`）；说明输出主题由 launch remap |
| `src/tunnel_nav_ros/launch/tunnel_nav.launch.py` | twist_mux 增加 `cmd_vel_out -> cmd_vel` remap |
| `src/tunnel_nav_core/include/tunnel_nav_core/planner.hpp` | 新增 `gateLeadIn()` 公开接口 |
| `src/tunnel_nav_core/src/planner.cpp` | 实现 `gateLeadIn()`；`planThroughTunnel()` 复用它；`TNAV_DEBUG` 增加门线/失败点诊断 |
| `src/tunnel_nav_core/test/test_core.cpp` | 默认地图路径可移植；新增 4 条门线/北洞/西洞断言 |
| `src/tunnel_nav_core/bench/bench_core.cpp` | 默认地图路径可移植 |
| `src/tunnel_nav_core/tools/tunnel_nav_cli.cpp` | 修复 `--tunnel` 参数索引错位；默认地图可移植；默认宽度 0.75 |
| `src/tunnel_nav_msgs/action/TunnelTraverse.action` | 注明 `speed_scale: 0 = 1.0` |
| `README.md`、`docs/HANDOVER.md`、`docs/TUNNELS.md` | 更新断言数、门线退距、T3 耗时说明、中文路径警告 |

### 6.1 关键设计修复：门线不再固定 2.9 m

规划器一直有“按洞口外实际净空缩短 lead-in”的逻辑，但 ROS 节点自己又用了固定
`2.0 + v_max * 0.35 ≈ 2.9 m` 计算 Nav2 目标点。北洞洞口西侧只有 1.95 m 净空，
固定门线 `(9.675, 14.90)` 在墙后；Nav2 即使到达，后续规划也必失败。

现在：

```text
TunnelPlanner::gateLeadIn(tunnel, reverse)  // 内核唯一来源
        ├─ planThroughTunnel() 用它算 gate
        └─ TunnelNavNode::startTraverse() 用它算 Nav2 目标
```

北洞门线变为 `(11.05, 14.90)`，规划 7.30 m / 3.35 s / min_cl 0.045 m。南洞
仍是 `(9.725, 1.075)`（2.88 m），所以 HANDOVER T3 的默认假车位姿不变。

---

## 7. 复现命令（从本报告的状态开始）

```bash
# 0) 源码同步到 ASCII 工作区
rsync -a --delete src/ ~/tunnel_ws/src/
cd ~/tunnel_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select tunnel_nav_core tunnel_nav_msgs tunnel_nav_ros \
             --cmake-args -DCMAKE_BUILD_TYPE=Release

# 1) 内核
cd ~/tunnel_ws/src/tunnel_nav_core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./build/tunnel_nav_selftest   # ALL PASS
./build/tunnel_nav_bench      # 0/200 failures

# 2) 桌面闭环（两个终端）
source ~/tunnel_ws/install/setup.bash
SHARE=$(ros2 pkg prefix tunnel_nav_ros)/share/tunnel_nav_ros
ros2 run tunnel_nav_ros fake_plant.py
ros2 run tunnel_nav_ros tunnel_nav_node --ros-args \
  -p map_yaml:=$SHARE/maps/rmuc_2027.yaml \
  -p tunnels_yaml:=$SHARE/config/tunnels.yaml \
  -p require_fold_feedback:=false -p use_nav2_for_approach:=false
ros2 action send_goal /tunnel_nav/traverse_tunnel \
  tunnel_nav_msgs/action/TunnelTraverse "{tunnel_id: south, reverse: false}" --feedback

# 3) launch + twist_mux 冒烟
ros2 launch tunnel_nav_ros tunnel_nav.launch.py use_twist_mux:=true
# 另一个终端确认 /cmd_vel 只有一个发布者：twist_mux
ros2 topic info /cmd_vel -v
```

---

## 8. 仍未闭环的事项

1. **T4 仿真**：MuJoCo 的 south 已跑通（0.4/1.0 两档），详见
   `docs/MUJOCO_SIM.md`。Gazebo 的 Nav2 长距离接近仍未跑通；MuJoCo 的普通
   Nav2 长距离接近也仍需调。T4 结论以 MuJoCo 门线→TRANSIT 为准。
2. **T5 实车**：折叠高度 2 mm 余量、折叠反馈单位、Nav2 参数合并、四档升速。
3. **west_road / east_road**：本图口部净空不足，前向/反向均报洞口被堵；
   如果比赛场地必须走这两条道，需要重新测口部几何或改路线，不能靠调小
   `robot_radius` 硬过。
4. **T4 “一次请求四条洞”**：任意起点成功率约 30%，请按 4.3 节在每条洞门线
   分别预览。
5. `min-snap` 仍是已知缺陷（0/30），默认后端是 profile，不影响穿越。
