# 集成指南

## 0. 三种接法，选一种

| 方式 | 适合 | 代价 |
| --- | --- | --- |
| **A. action 直调**（推荐） | 决策层/操作手直接说"过南洞" | 需要 Nav2 在跑（只为接近段） |
| B. service 取路径 + Nav2 FollowPath | 想在 Nav2 的 BT 里串起来 | 洞内由 Nav2 跟踪，会失去承诺语义，**不推荐跑洞**，只适合预览/绕行 |
| C. 直接把 `tunnel_nav_core` 链进你自己的节点 | 已有自己的状态机 | 只依赖 C++17，无 ROS |

> **2026-12 起：接近段的后端可以是 EasyNav 而不是 Nav2。** 对外接口不变（仍是
> `nav2_msgs/NavigateToPose`，由官方 `easynav_nav2_bridge` 提供服务），所以方式 A/B 的代码与
> 本文其余章节继续有效，只是把 Nav2 bringup 换成
> `ros2 launch tunnel_nav_ros easynav_tunnel.launch.py`。迁移动机、参数对照与验收见
> `docs/EASYNAV_MIGRATION.md`。

方式 A 的一次完整调用：

```bash
ros2 action send_goal /tunnel_nav/traverse_tunnel tunnel_nav_msgs/action/TunnelTraverse \
  "{tunnel_id: south, reverse: false, speed_scale: 0.6, lateral_tolerance: 0.0}" --feedback
```

`speed_scale` 建议第一次上场地用 0.4–0.6；`lateral_tolerance: 0` 表示用参数文件里的 0.13 m。

## 1. 必须满足的前提

1. **TF**：`map -> chassis` 连续可用（≥ 50 Hz 更新）。若用 `point_lio`，链路是
   `map -> odom (point_lio/small_gicp) -> chassis (fake_vel_transform/URDF)`。
2. **定位在洞里不能跳**。`point_lio` 在 2.9 m 直洞里退化风险低，但如果进场后出现 relocalization
   跳变，`--` 承诺段会直接 abort（这是设计：宁可停也不撞）。上场地时观察 `/tunnel_nav/status` 的
   `lateral_error` 是否出现阶跃。
3. **`cmd_vel` 没有人抢**。Nav2 的 `controller_server` 与本节点会同时发 `cmd_vel`：
   进入 TRANSIT 前必须让 Nav2 停发（取消 NavigateToPose goal 即可，本节点到门线后会 cancel）。
4. **折叠接口存在**：`/gimbal_fold/cmd_pos`（Float64）与 `/gimbal_fold/state`（Float64）。
   没有这个接口就把 `fold_timeout` 设 0 并让 `clearance` 大于车高（跳过折叠）。

## 2. 改 navATRM（或任何 pb2025 系 bringup）的参数

只改 5 处，逐条理由见 `src/tunnel_nav_ros/config/nav2_tunnel_overrides.yaml`：

| 文件/节点 | 键 | 原值 | 新值 | 理由 |
| --- | --- | --- | --- | --- |
| costmap（local+global） | `robot_radius` | 0.45 | **0.33** | 折叠后外廓半宽；0.45 会让 0.75 m 洞无解 |
| `inflation_layer` | `cost_scaling_factor` / `inflation_radius` | 3.0 / 0.7 | **6.0 / 0.45** | 让 253 的致命区退到 0.10 m 内 |
| `controller_server.FollowPath` | `motion_model` / `vy_max` / `vx_max` | DiffDrive / 0.0 / 0.5 | **Omni / 1.5 / 2.5** | 全向底盘；0.5 m/s 过洞要 6 s，没有意义 |
| `velocity_smoother` | `max_velocity` | [0.5, 0.0, 2.0] | **[2.5, 2.5, 3.0]** | 同上，且 `y=0` 把横向修正钉死 |
| `pointcloud_to_laserscan` / `collision_monitor.scan` | `min/max_height` | 0.15 / 2.0 | **0.05 / 0.30** | chassis 离地 0.09，切到 0.30 才不会把洞顶当墙 |

另外：`global_costmap.track_unknown_space: false`（地图 17% 是 unknown，别让规划器穿进去）；
`terrain_analysis.vehicleHeight` 若开了就用折叠后高度，否则地形分析会把洞顶当地形障碍。

## 3. 话题/服务/动作

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| action server | `/tunnel_nav/traverse_tunnel` | 一次穿越（含接近、折叠、洞内、展开） |
| service | `/tunnel_nav/plan_tunnel` | 只规划，返回 `nav_msgs/Path` + 统计 |
| sub | `odom`（可配） | 只用于横向阻尼的 `e_dot`，缺了也能跑（速度当 0） |
| sub | `/gimbal_fold/state` | 折叠反馈 |
| pub | `cmd_vel`（可配） | 只在 FOLDING/GATE/TRANSIT/EXIT 发；IDLE 发零 |
| pub | `/tunnel_nav/status` | 状态/进度/误差/规划耗时/最小间隙 |
| pub | `/tunnel_nav/trajectory` | 承诺轨迹（Path，RViz 可看） |
| pub | `/tunnel_nav/corridor` | 走廊盒（MarkerArray，CUBE） |
| pub | `/gimbal_fold/cmd_pos` | 折叠指令 |
| action client | `navigate_to_pose` | 只在 APPROACH 用 |

## 4. 交接契约（很重要）

- **进洞前**：本节点把 Nav2 的 goal cancel 掉，然后自己发 `cmd_vel`。Nav2 的 `controller_server`
  在同一时刻如果还在跑，两个发布者会打架——所以 `APPROACH` 结束必须是"Nav2 已经 SUCCEEDED 或被 cancel"。
- **出洞后**：机器人停在洞外 `exit_lead`（默认 3.0 m）处、速度 1.2 m/s 左右、朝向洞轴。
  调用方应当立刻发新的 Nav2 goal（否则它会一直往前滑到 `exit_lead` 再停）。
- **失败时**：`abort` 会把车停住、把云台回折、在 result 里给出原因；不会自动重试。
  重试策略留给决策层（建议：连续 2 次失败就绕行）。

## 5. 仿真里先跑

- Gazebo/MuJoCo 的 `rmuc_2027` 场地模型**没有洞顶**（只有两面侧墙），所以 `clearance` 在
  `tunnels.yaml` 里按 STL 实测填 0.30，并用 `speed_scale` 控制速度即可；不要指望仿真验证折叠高度。
- 仿真时钟：`use_sim_time: true`，并确认 `/clock` 在跑，否则 `fold_timeout`/`plan_age` 全部失真。
- 建议先用 `plan_tunnel` 服务把 4 条洞的路径都打出来看一遍（RViz 里看 `/tunnel_nav/trajectory`），
  确认没有跨墙、没有绕过怪弯，再上 action。

## 6. 与 TDT 的关系（如果一定要复用它的代码）

TDT 的 `yastar + sfcSquare` 可以替换本仓库的 `AStar + buildCorridor`（接口类似），但必须先修三处：
`isOutside` 的坐标符号、`maxRangeInt/2` 的走廊半径、OSQP 每次重建求解器。修完它的收益是
"更贴合非直洞"；代价是重新引入毫秒级尾延迟。在 2027 场地的直洞里，本仓库的 profile 后端更稳。

## 7. cmd_vel 仲裁（实车必须做，否则车会一顿一顿）

Nav2 的 `velocity_smoother` 是**定频发布**的（默认 20 Hz），Nav2 空闲时它继续发 0；
`collision_monitor` 又把输入原样转发。所以"隧道节点直接发 `/cmd_vel`"会和它抢总线，
表现为指令交替、车一顿一顿。正确接法：

```
tunnel_nav_node ──cmd_vel_tunnel──┐
                                  ├─ twist_mux ──cmd_vel──► 底盘驱动
velocity_smoother ─► collision_monitor ──cmd_vel_nav──┘
```

1. `nav2_params.yaml`：`collision_monitor.cmd_vel_out: cmd_vel_nav`（原来是 `cmd_vel`）。
2. `ros2 launch tunnel_nav_ros tunnel_nav.launch.py` 默认会起 `twist_mux`
   （`config/twist_mux.yaml`：隧道优先级 100 / Nav2 优先级 10 / 超时 0.5 s / `e_stop` 锁）。
3. 如果你车上已经有别的仲裁器，用 `use_twist_mux:=false`，把节点的 `cmd_vel_topic` 指到对应输入口。

验证：`ros2 topic hz /cmd_vel` 应稳定（不是两路交替），`ros2 topic info /cmd_vel -v` 里发布者应只有 mux 一个。
