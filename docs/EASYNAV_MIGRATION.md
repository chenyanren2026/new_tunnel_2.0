# Nav2 → EasyNav 迁移指南

> 现状：隧道步兵的 navATRM 栈 = Nav2（代价地图 + planner + controller + BT）+ 本仓库 `tunnel_nav_ros`（TDT 洞内承诺轨迹）。
> 目标：把"洞外导航"从 Nav2 换成 EasyNav（https://github.com/EasyNavigation/EasyNavigation），TDT 一行不改，
> 并让 EasyNav 的代价地图**主动**认为洞可通行——而不是靠把 Nav2 参数调到"刚好不撞 253"。

---


## navATRM 的 RMUC 仿真入口

构建并加载 navATRM 与本仓库的 ROS 2 Jazzy overlay 后，从 navATRM 启动 RMUC 2027 的 EasyNav 配置。此开关使用本仓库的 RMUC 2027 地图和隧道表。上层 bringup 使用的定位地图也需要和它一致。其他场地仍走原配置。

```bash
ros2 launch pb2025_nav_bringup navigation_launch.py use_easynav:=true
```

`navigation_launch.py` 只启动导航和原有感知适配流程。实车组合入口经 `bringup_launch.py` 保留原定位和建图启动，启用 EasyNav 时将 decision maker 的目标转到 `tunnel_nav/navigate`。单段洞外目标仍可发给 `navigate_to_pose`。启动参数 `use_easynav:=false` 选择 Nav2。

在没有真车或其他仿真节点的独立 ROS 域中，用两个终端运行下面的验收。两个终端需要加载相同的 overlay 和环境。测试使用合成 TF、地形点云和折叠反馈，验证完整 ROS 导航闭环。

```bash
# 终端一
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch pb2025_nav_bringup navigation_launch.py use_easynav:=true

# 终端二，从本仓库运行
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/verify_easynav_handover.py
```

验收覆盖障碍出现后重规划并到点、取消后底盘零速、折叠时停车、TRANSIT 期间拒绝竞争的洞外命令、EXIT 后由 EasyNav 继续到点。该仿真入口继续将 `chassis` 转到 `gimbal_yaw`，验收终点为 `cmd_vel`。实车入口另有 [底盘转发核查与复现步骤](CHASSIS_FORWARDING.md)。实车配置的离线检查已到全向轮控制器输入，UDP 实传与实车运动仍待验证。

## 0. 三十秒摘要

| 问题 | Nav2 现在的表现 | 迁移后的表现 |
| --- | --- | --- |
| 0.75 m 宽的洞 | `robot_radius 0.45` + `inflation_radius 0.7` ⇒ 洞内没有一格可行；调成 0.33/0.45 后勉强可走，但那是巧合，不是语义 | 自写 `TunnelCostmapFilter` 在每周期膨胀之后把洞按折叠外廓重画成 40/140 的"隧道成本带"，A* 一定进得去 |
| 洞顶 0.30 m 净高 | voxel `max_obstacle_height` / `collision_monitor` 把洞顶打成致命格 | 同上，`clear_obstacles` 清掉洞内所有 ≥253 的栅格 |
| 全向底盘 | FollowPath Omni（MPPI）能用，但和 Nav2 的 BT/恢复行为缠在一起 | 自写 `OmniPursuitController`（EasyNav 官方只有差速控制器），限速全部走 `robot_limits` |
| 对外接口 | `nav2_msgs/NavigateToPose` | **不变**：官方 `easynav_nav2_bridge` 把 action 转成 EasyNav 内部 GoalManager 请求，`tunnel_nav_node` 与 mission manager 零改动 |

三句话：

1. 洞**外**交给 EasyNav（单进程 7 节点栈），洞**内**仍然由 TDT 的承诺轨迹执行；
2. 洞不再靠"不膨胀"来通过，而是靠一个显式的成本带（可被 planner 看到、可被调试）；
3. 桥接层让 Nav2 时代的所有接口与脚本继续可用。

---

## 1. 为什么必须换（诊断，不是审美）

### 1.1 根因一：代价地图把"细长通道"和"贴墙"混为一谈

南洞实测：两壁 `y=0.65` / `y=1.45`，净宽 0.75 m，洞长 2.90 m；5 cm 栅格 ⇒ 洞里只有 15 格宽。
Nav2 的语义是：`cell_distance < inscribed_radius` ⇒ 253（内切障碍），`< inflation_radius` ⇒ 按
`exp(-cost_scaling * (d - inscribed))` 衰减。`robot_radius 0.45` 时洞轴线到墙 0.375 m < 0.45 m，
整条洞被判 253；`inflation_radius 0.7` 让两侧墙的衰减在轴线上叠加，即使把 radius 改到 0.33 也只剩一条
比车宽不了多少的 252 走廊。**这不是参数没调好，是"洞"在这个模型里没有身份。**

### 1.2 根因二：commit 语义被拆散在四层里

洞内唯一正确的策略是"不避障"：车宽 0.66 m、洞宽 0.75 m，任何避障都会擦墙。Nav2 里要让"这段不要避障"
必须穿过 control 层的 FollowPath、controller server 的 goal checker、BT 的节点树，三层各自有频率、各自可能
重新规划，1–2 s 内无法保证"锁住的轨迹不被改写"。TDT 的核心正是**锁定一条轨迹并前馈执行**，这两件事天然冲突。
（这也是当初不写 Nav2 插件、而是让 `tunnel_nav_node` 直接接管 `cmd_vel_tunnel` 的原因，
见 `docs/INTEGRATION.md` 第 4 节。）

### 1.3 根因三：恢复行为与碰撞监控对"头顶 0.30 m"没有概念

`collision_monitor` 的 FootprintApproach、`pointcloud_to_laserscan` 的 `min/max_height`、voxel layer 的
`max_obstacle_height` 是三个独立的过滤器，都要单独调；漏一个，洞顶就变成致命栅格。我们已经调过
（`nav2_tunnel_overrides.yaml`），但每换一台车/一个 bringup 就要再调一次。

### 1.4 EasyNav 为什么更合适

* **单进程、单一事实**：`system_main` 一个可执行里同时跑 system / maps_manager / localizer / sensors /
  planner / controller / recovery 七个 lifecycle 节点，通信走类型安全的 `NavState` 黑板，而不是 20 个 topic；
* **插件契约极窄**：一个 `update(NavState&)`（maps/planner）或 `update_rt(NavState&)`（controller），
  没有 behavior tree、没有 recovery server 之外的动作服务器，我们能精确控制"什么时候写 `cmd_vel`"；
* **成本图过滤器可插拔**：`CostmapFilter` 让我们把"隧道"这个概念作为一等公民写进地图，而不是藏在参数里；
* **实时优先**：`rt_freq` + SCHED_FIFO，200 Hz 的 system 循环，洞外高速跟踪不掉帧。

代价（诚实）：EasyNav 0.5.0 没有全向控制器、没有 action 接口、不转发 `initialpose`，这三件事我们分别用
自写插件、官方 bridge、参数 seed 解决（见 §7、§8、§11）。

---

## 2. EasyNav 最小必要知识

| 概念 | 要点 | 与本仓库的关系 |
| --- | --- | --- |
| 进程 | `ros2 run easynav_system system_main`；内部节点名**硬编码**为 `system_node` / `planner_node` / `controller_node` / `localizer_node` / `maps_manager_node` / `sensors_node` / `recovery_node` | 这就是 `easynav_stack.yaml` 的七个顶层键，拼错一节等于静默丢弃该节全部参数 |
| 参数 | 每节点一个 `ros__parameters` 块；插件别名（`controller_types: [omni]` 里的 `omni`）就是它参数的前缀 | 过滤器的参数前缀是 `costmap.<alias>.`，例如 `costmap.tunnel.tunnels_file` |
| NavState | 类型安全黑板：`set` / `get_safe` / `get_ptr`；键有 `robot_pose`、`path`、`goals`、`cmd_vel`、`map`、`map.base`、`map_time`、`points`、`goal_tolerance.*` | 过滤器只允许改 `map`，不能改 `map.base` |
| 频率 | `freq` / `rt_freq`，`isTime2Run` / `isTime2RunRT` 由 `MethodBase` 统一管理 | 我们的 controller 用 `rt_freq: 50`，maps manager `freq: 5`，planner `freq: 1` |
| 指令 | **没有 action**：`/easynav_control`（`easynav_interfaces/msg/NavigationControl`，REQUEST/ACCEPT/FEEDBACK/FINISHED/FAILED/CANCEL…）+ `/goal_pose` | 我们不直接用，走 bridge（§8） |
| 插件基类 | `MapsManagerBase` / `PlannerMethodBase` / `ControllerMethodBase` / `CostmapFilter` | 我们实现后两个 |

---

## 3. 迁移后的架构

```
                        ┌──────────────────────────────────────────┐
  mission manager ─────►│ /navigate_to_pose  (nav2_msgs action)     │
  tunnel_nav_node       │      easynav_nav2_bridge                 │
                        └───────────────┬──────────────────────────┘
                                        │ GoalManagerClient
                                        ▼
  ┌───────────────────────────────────────────────────────────────────┐
  │ system_main  (one process)                                        │
  │                                                                   │
  │  localizer_node ──► NavState["robot_pose"]                        │
  │  maps_manager_node ─► NavState["map"]  (base + obstacles +        │
  │                        inflation + TUNNEL filter)                 │
  │  planner_node (A*) ─► NavState["path"]                            │
  │  controller_node (OmniPursuit) ─► cmd_vel  (Twist)                │
  └──────────────────────────────┬────────────────────────────────────┘
                                 │ remapped to /cmd_vel_nav
                                 ▼
                          twist_mux (prio 10) ──┐
  tunnel_nav_node (TDT) ──► /cmd_vel_tunnel ────┤ (prio 100)
                                                ▼
                                             /cmd_vel
```

* 洞外：EasyNav 全权（定位、全局规划、跟踪、减速）。
* 洞内：mission manager 判定"起点→终点直线穿过某条 bore"后直接调 `/tunnel_nav/traverse_tunnel`，
  `tunnel_nav_node` 折叠云台、锁定 TDT 承诺轨迹、流 `cmd_vel_tunnel`；twist_mux 的 100 > 10 优先级
  保证 EasyNav 的车道指令在这一秒内出不了门。
* 交还：出洞后停在洞外 3.0 m（`exit_lead`）、约 1.2 m/s（`v_exit`）、朝向洞轴，mission manager 立刻
  取新位姿、发下一个 `/navigate_to_pose`。

职责边界（不要越界）：

| 事项 | 归属 |
| --- | --- |
| 洞是否可通行、洞在哪 | `config/tunnels.yaml`（唯一真源，过滤器与 TDT 都读它） |
| 洞内速度/横向误差/abort | `tunnel_nav_core`（TDT，零依赖，有 24 条断言与台架） |
| 洞外全局路径 | EasyNav `CostmapPlanner`（A*） |
| 洞外跟踪 | `OmniPursuitController`（我们写） |
| 洞内守护 | 承诺轨迹本身；不启用 `collision_monitor`、不启用 EasyNav recovery 的避险 |
| cmd_vel 唯一发布者 | 指定 `driver_frame` 时为 `chassis_velocity_output`，此时 `twist_mux` 只发 `cmd_vel_selected`。未指定时由 mux 直发 |

---

## 4. 文件清单

新增（全部为本次迁移内容）：

| 文件 | 作用 |
| --- | --- |
| `src/easynav_tunnel/package.xml` / `CMakeLists.txt` | 包；同时向 `easynav_core` 与 `easynav_costmap_maps_manager` 导出插件描述 |
| `src/easynav_tunnel/include/easynav_tunnel/bore_mask.hpp` + `src/bore_mask.cpp` | **零依赖**：解析 `tunnels.yaml`、把每条洞栅格化成 `(mx,my,lateral,s)` 列表；Windows 上可直接编译测试 |
| `src/easynav_tunnel/src/tunnel_costmap_filter.cpp` | `easynav::TunnelCostmapFilter : easynav::CostmapFilter` |
| `src/easynav_tunnel/src/omni_pursuit_controller.cpp` | `easynav::OmniPursuitController : easynav::ControllerMethodBase` |
| `src/easynav_tunnel/test/test_bore_mask.cpp` | 无 gtest 的 `main()` 自检（YAML 解析、栅格化、真实 tunnels.yaml 四条洞） |
| `src/tunnel_nav_ros/config/easynav_stack.yaml` | EasyNav 全套参数（七个节点节） |
| `src/tunnel_nav_ros/launch/easynav_tunnel.launch.py` | system_main + bridge + twist_mux + 可选 TDT |
| `tools/check_easynav_stack.py` | 离线一致性检查（无需 ROS，47 条断言） |
| `docs/EASYNAV_MIGRATION.md` | 本文 |

未改动：`tunnel_nav_core`（TDT 算法）、`tunnel_nav_msgs`、`src/tunnel_nav_ros/src/tunnel_nav_node.cpp`、
`scripts/tunnel_mission_manager.py`、`config/tunnels.yaml`、`config/tunnel_nav.param.yaml`、
`config/twist_mux.yaml`。**"保留 TDT"是按代码级别保留，不是重写。**

---

## 5. 参数对照表（Nav2 → EasyNav）

| Nav2（`nav2_tunnel_overrides.yaml`） | EasyNav（`easynav_stack.yaml`） | 为什么 |
| --- | --- | --- |
| `robot_radius: 0.33` | `system_node.robot_geometry.inscribed_radius: 0.30`（`radius: 0.33`） | 只有 `inscribed_radius` 进膨胀；`radius` 仅作信息（SystemNode 只在没给 inscribed 时才用它） |
| `inflation_radius: 0.45` / `cost_scaling_factor: 6.0` | 同名参数，同一组值 | 洞外安全距离不因迁移而变 |
| costmap `update_frequency: 5.0` | `maps_manager_node.costmap.freq: 5.0` | 洞外 5 Hz 足够，洞内由 TDT 50 Hz 闭环，不依赖代价地图 |
| `controller_frequency: 50.0` | `controller_node.omni.freq/rt_freq: 50.0` | 与 twist_mux 的 0.5 s 超时、TDT 的 50 Hz 控制率对齐 |
| `planner_frequency: 1.0` | `planner_node.costmap.freq: 1.0` + `continuous_replan: true` | 单条 goal 内每秒重规划；洞内不规划 |
| FollowPath `vx_max 2.5 / vy_max 1.5 / wz_max 3.0` | `robot_limits.max_linear_vel: 2.5` / `omni.max_lateral_vel: 1.5` / `max_angular_vel: 3.0` | EasyNav 的 `VelocitySmoother` 用 `robot_limits` 夹**所有**轴（含 `linear.y`），所以上限必须写在 `robot_limits` 里 |
| `ax/ay 3.5`，`az 5.0`，decel −4.5/−6.0` | `robot_limits.max_linear_acc 3.5` / `max_linear_decel 4.5` / `max_angular_acc 5.0` / `max_angular_decel 6.0` / `omni.max_lateral_acc 3.5` | 横向加速度是插件自己的参数，其余归 `robot_limits` |
| `velocity_smoother` 节点 | EasyNav 内建 `VelocitySmoother`（不可关） | 少一个进程；副作用是 vy 上限被 `max_linear_vel` 夹住，见上一行 |
| `collision_monitor`（scan `min/max_height 0.05/0.30`） | **不迁移** | 洞内由 TDT 承诺轨迹守护；洞外由 controller 的限速 + 可选 recovery 负责。少一层"看一眼就刹车"的逻辑，高速穿越才不会被误刹 |
| `pointcloud_to_laserscan` 0.02/0.32 | `costmap.obstacles.min_height: 0.02` | **ObstacleFilter 没有 `max_height`**，只有下界；洞顶仍会被打成致命格，必须靠隧道过滤器清 |
| `track_unknown_space: false` | 无需对应 | EasyNav 的 A* 把 255（未知）直接当障碍 |
| AMCL 节点 | `localizer_node.amcl`（`AMCLLocalizer`） | 粒子数 500、噪声按 5 cm 量级 |
| behavior tree | **没有** | bridge 忽略 `behavior_tree` 字段；洞内/洞外的序列化由 mission manager 负责（它本来就这么做） |

---

## 6. 隧道过滤器：把"洞"变成地图上的一等公民

### 6.1 契约与运行时机

`easynav::CostmapFilter` 的接口只有两个虚函数：`on_initialize()` 与 `update(NavState&)`。
`CostmapMapsManager::update()` 每周期做：

```
dynamic_map_ = map_base_                  // 1. 全图重建
nav_state.set("map", dynamic_map_)        // 2. 放到黑板上
for (auto & filter : costmap_filters_)     // 3. 按 YAML 顺序
  filter->update(nav_state)
*dynamic_map_ = nav_state.get<Costmap2D>("map")   // 4. 收回
```

所以过滤器**不累积**：每周期都从干净的 base 图重来。这也意味着**顺序是语义**：

```
filters: [obstacles, inflation, tunnel]   # ✅ tunnel 必须最后
filters: [tunnel, obstacles, inflation]   # ❌ 膨胀会把洞重新填成 253
```

### 6.2 为什么是 253 这条线

`easynav_costmap_planner/CostmapPlanner` 的 A* 邻居循环只跳过 `cell_cost >= 253`
（`INSCRIBED_INFLATED_OBSTACLE`），路径平滑的 `segmentFree` 也用同一判据。因此：

* 只要洞里有任何一格 ≥ 253，A* 就不会进洞（这和 Nav2 时代是同一个数字，只是换了个实现）；
* 只要所有格都 < 253，洞就是可通行的，代价高低只影响"走不走"。

### 6.3 代价数学（为什么是 40/140）

```
per-cell cost = 1 + (cost_factor + inflation_penalty) * (cell_cost / 253)
```

取 `cost_factor: 4.0`、`inflation_penalty` 默认 5.0：

| 位置 | cell_cost | 每格代价 | 2.85 m（57 格）合计 | 等效自由空间 |
| --- | --- | --- | --- | --- |
| 洞轴 `|lateral| < 0.16 m` | 40 | ≈ 2.42 | ≈ 138 | 6.9 m |
| 洞壁附近 | 140 | ≈ 5.98 | ≈ 341 | 17 m |
| 洞外自由空间 | 0 | 1.00 | 57 | 2.85 m |

含义：沿洞**穿过去**比绕 6.9 m 划算，比绕 17 m 更划算；A* 会沿轴线走而不是贴墙（贴墙 341），
于是**交接点（洞口）自然落在洞中心附近**——这正好是 TDT 的 `gate_tolerance: 0.30` 能接住的区域。
如果哪天改了 `cost_factor`，请重跑 `tools/check_easynav_stack.py` 与内核台架。

### 6.4 几何与清障

* 走廊半宽 = `0.5 * width * paint.width_scale - paint.margin` = `0.5*0.75*1.0 - 0.02 = 0.355 m`
  ⇒ 比折叠车半宽 0.33 m 多 2.5 cm，墙线（±0.375 m）仍然保持致命 ⇒ **它仍然是"有墙的走廊"**，不是"任意可走"；
* `lead_in` / `lead_out` 0.35 m：把洞口外侧也刷成隧道成本，避免"洞口那 7 格是 252、再往外是 253"造成的
  规划抖动与交接收敛问题；
* `clear_obstacles: true`：洞内原本 ≥253 的栅格（洞顶点云、龙门架、静态图的墙线误差）一律覆盖，
  这是"洞顶被判成障碍"的直接解药；
* `paint.axis_band: 0.16`：轴线附近才给 40，确保"便宜的地方在中间"。

### 6.5 参数表

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `package` / `tunnels_file` | `tunnel_nav_ros` / `config/tunnels.yaml` | 通过 ament index 解析成 `<share>/tunnel_nav_ros/config/tunnels.yaml`，与 TDT 同一份 |
| `enabled` | `true` | 关掉即回到"洞不可通行"的旧行为（做对照实验用） |
| `paint.width_scale` / `margin` | 1.0 / 0.02 | 走廊半宽 |
| `paint.lead_in` / `lead_out` | 0.35 / 0.35 | 洞外延伸 |
| `paint.axis_band` | 0.16 | 便宜带半宽 |
| `cost.axis` / `cost.edge` | 40 / 140 | 两个都 **必须 < 253** |
| `clear_obstacles` | `true` | 清洞内 ≥253 栅格 |

失败模式：`tunnels_file` 解析不到时插件打 `RCLCPP_ERROR` 并把自己置为 `enabled: false`（洞被关死但不崩）；
`cost.axis` 若被配成 ≥253，`rebuildMask` 会 ERROR 提醒"最便宜的格子仍是障碍"。

---

## 7. 全向控制器：官方没有，所以我们写一个

### 7.1 为什么不能用官方插件

* `RobotLimits` 只有 7 个字段（`max_linear_vel / min_linear_vel / max_angular_vel / max_linear_acc /
  max_linear_decel / max_angular_acc / max_angular_decel`），**没有横向速度**；
* 官方控制器（RPP / MPPI / MPC / SERest / VFF / PID）全部按差速模型写，`VffController` 直接写
  `linear.y = 0`；
* 官方 omni playground 的做法是"用 RPP 跑三轮全向底盘"，限速 0.6 m/s / 0.5 rad/s
  （https://easynavigation.github.io/0.5.0/playgrounds/omni.html），那不是我们要的 2.5 m/s 直线穿越能力。

### 7.2 它做什么

```
找最近点 → 从最近点 +1 做 lookahead（dist 或 velocity 缩放，夹 [0.30, 0.90]）
机体系误差: lx =  cos*dx + sin*dy        ly = -sin*dx + cos*dy
速度:       vx = clamp(lx/L, ...) * v_cap * scale
            vy = clamp(k_lateral * ly * scale, ±min(v_cap, max_lateral_vel))
方向:       w  = clamp(k_heading * wrap(target_yaw - yaw), ±max_angular_vel)
            heading_mode = path  → 跟踪路径切线（洞轴对齐、不甩头）
                         = goal  → 朝终点
                         = free  → 不主动转（纯侧移，用于演示）
全部结果按 robot_limits / max_lateral_acc / max_angular_acc 做斜坡限幅
```

关键点：

* **限速统一来自 `robot_limits`**，因为 EasyNav 的 `VelocitySmoother` 在控制器之后还会再夹一次
  （`linear.y` 也被 `max_linear_vel` 夹），插件里再声明一套只会造成"两套上限打架"；
* 目标容差取 `min(插件参数, NavState["goal_tolerance"])`：控制器永远比 GoalManager 更早认为"到了"，
  否则 goal 永不完成（这是 EasyNav 上手最常见的坑）；
* 每周期写新的 `header.stamp`：`ControllerNode` 用 `command_guard_.is_new(cmd)` 判"是否新指令"，
  stamp 不变等于没说话。

参数：`lookahead_dist/min/max`、`lookahead_time`、`use_velocity_scaled_lookahead_dist`、
`max_lateral_vel`、`max_lateral_acc`、`k_lateral`、`k_heading`、`slow_radius`、
`min_speed_scale`、`lateral_deadband`、`xy_goal_tolerance`、`yaw_goal_tolerance`、`heading_mode`。

调参直觉：横向甩头 ⇒ 降 `k_lateral` 或加 `lateral_deadband`；切弯太宽 ⇒ 加大 `k_lateral`、缩短
`lookahead_dist`；末段抖动 ⇒ 加 `slow_radius` 或降 `min_speed_scale`。

---

## 8. 指令接口与语义

| 项 | 内容 |
| --- | --- |
| 我们调用的 | `nav2_msgs/action/NavigateToPose`，服务端由 `easynav_nav2_bridge/nav2_bridge_main` 提供 |
| 内部转发 | `GoalManagerClient` → `/easynav_control`（`NavigationControl`：REQUEST / ACCEPT / FEEDBACK / FINISHED / FAILED / CANCEL / CANCELLED`） |
| 反馈 | bridge 以 `feedback_rate`（默认 10 Hz）发 feedback；`behavior_tree` 字段被忽略 |
| 抢占 | **新 goal 会抢占旧 goal**，旧的返回 ABORTED（"Goal preempted by a new navigation request"）；被其他 EasyNav 客户端抢占同样 ABORTED |
| 取消 | 转发 CANCEL，成功后报 CANCELED |
| 成功 | FINISHED → SUCCEEDED（无结果字段） |
| 与 mission manager 的关系 | mission manager 只在上一段（tunnel 或 nav2）结束后才发下一个 goal，所以抢占语义不会误伤；但**手写脚本时不要连发两个 goal** |
| 初始位姿 | bridge **不转发** `initialpose`；AMCL 的初值来自 `easynav_stack.yaml` 的 `initial_pose`（见 §11 风险 2） |

---

## 9. 上车步骤

### 9.1 安装

```
# A) APT（0.5.0 起有包）
sudo apt install ros-$ROS_DISTRO-easynav

# B) 或源码（推荐先 A，只有要改 EasyNav 本身才 B）
cd ~/tunnel_ws/src
git clone -b jazzy https://github.com/EasyNavigation/EasyNavigation.git
git clone -b jazzy https://github.com/EasyNavigation/easynav_plugins.git
git clone -b jazzy https://github.com/EasyNavigation/NavMap.git
git clone -b jazzy https://github.com/EasyNavigation/easynav_nav2_bridge.git
```

### 9.2 实时权限（不做只降级，不报错）

```
ulimit -r 80        # SCHED_FIFO 需要；写进 ~/.bashrc 或 systemd unit
ulimit -l unlimited # 内存锁定（可选）
```

### 9.3 编译

```
cd ~/tunnel_ws
colcon build --packages-select tunnel_nav_core tunnel_nav_msgs easynav_tunnel tunnel_nav_ros
```

工作区路径必须是纯 ASCII（Jazzy 的 rosidl 在含中文的路径下会在 msgs 包报
`list index out of range`，见 README）。

### 9.4 启动

```
# 只起 EasyNav + bridge（先用 action 手测）
ros2 launch tunnel_nav_ros easynav_tunnel.launch.py use_tunnel_nav:=false

# 全套（EasyNav + bridge + twist_mux + TDT + mission manager）
ros2 launch tunnel_nav_ros easynav_tunnel.launch.py
```

### 9.5 验收命令（按顺序，每步都有明确期望）

```
ros2 node list            # 期望：system_node, controller_node, ..., nav2_bridge, tunnel_nav
ros2 topic list | grep -E 'easynav|cmd_vel'   # 期望含 /cmd_vel_nav、/cmd_vel_tunnel
ros2 topic hz /map        # 期望 ~5 Hz（maps_manager 的 dynamic_map）
ros2 topic echo /cmd_vel_nav --once           # 有 goal 后应有非零
ros2 action list          # 期望 /navigate_to_pose、/tunnel_nav/traverse_tunnel
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
  "{pose: {header: {frame_id: map}, pose: {position: {x: 5.0, y: 5.0}}}}" --feedback
```

洞内验收与台架验收见 `docs/HANDOVER.md`（T3 桌面闭环、T4 仿真、T5 实车）。

---

## 10. 离线自检（不需要 ROS、不需要车）

```
python tools/check_easynav_stack.py
```

它把 YAML 之间的**跨文件不变量**重新推导一遍（47 条断言），包括：节点节名是否齐全、`tunnel` 是否在
`filters` 最后、走廊半宽是否大于折叠车半宽、`cost.*` 是否 < 253、`robot_limits` 是否覆盖 TDT 的
`v_max/a_long_max/a_decel_max/yaw_rate_max`、`use_cmd_vel_stamped` 与 twist_mux 的 `use_stamped`
是否一致、帧名是否与 TF 树一致、控制器容差是否严于 GoalManager 容差、引用的地图与隧道表是否存在。

负例（故意配错时必须报错，已验证）：

```
filters: [tunnel, obstacles, inflation]   → FAIL: 'tunnel' is not the LAST filter
cost.axis: 253                            → FAIL: A* treats it as an obstacle
```

C++ 侧自检（Windows 也能跑，无需 ROS）：

```
.\\build_native.ps1
build_native\\tunnel_nav_selftest.exe        # TDT 内核 24 条断言
build_native\\easynav_tunnel_selftest.exe    # bore_mask：解析 + 栅格化 + 真实 tunnels.yaml
```

---

## 11. 风险与待验证清单（诚实）

| # | 风险 | 影响 | 怎么验证 / 缓解 |
| --- | --- | --- | --- |
| 1 | **本机没有 ROS 2**，`easynav_tunnel` 的 ROS 侧代码只按 jazzy 源码对齐过签名，未编译 | 首次 `colcon build` 可能报 include/签名错误 | 所有用到的 API 都逐条核对过（CostmapFilter/ControllerMethodBase/RobotLimits/Costmap2D/PLUGINLIB 宏）；预计只需补 include |
| 2 | AMCL 初值只能靠 `initial_pose` 参数；bridge 不转发 `initialpose` | 开局位姿错 ⇒ 全局都错 | 上车前把车摆在已知点，改 `easynav_stack.yaml` 的 `initial_pose`；或先用 `/goal_pose` + RViz 手动定位（EasyNav 侧的 GUI 也可以） |
| 3 | `ObstacleFilter` 只有 `min_height`、没有 `max_height` | 洞顶/龙门架在洞外也会变致命格（例如从上方经过的横梁） | 已设 0.02；洞内由隧道过滤器覆盖。**洞外**若发现"头顶结构挡路"，只能抬 `min_height` 或改用 3D 感知 |
| 4 | `clear_obstacles: true` 会覆盖真实障碍物（若有人站在洞里） | 洞里有人时不刹车 | 洞内本来就"不避障"（TDT 的唯一正确策略）；比赛场地洞内不可能有人。比赛外的演示请把 `enabled: false` |
| 5 | 恢复行为默认**关闭** | 卡住时无人救 | 确认 `easynav_diagnostic_recovery` 已安装后，放开 `easynav_stack.yaml` 末尾注释块；洞内不启用 |
| 6 | `use_real_time: true` 依赖 `ulimit -r >= 80` | 无权限时仅 WARN，200 Hz 会抖 | `ros2 run ... --ros-args -p use_real_time:=false` 做对照；上车前写进 systemd |
| 7 | `costmap.freq: 5.0` 与 `planner.freq: 1.0` 的相位差 | 规划器可能用最多 0.2 s 前的地图 | 洞外 2.5 m/s 时 0.5 m，可接受；若要更快，把 costmap 提到 10 Hz |
| 8 | 255（未知）被 A* 当障碍 | 地图外/地图边缘不可达 | `maps/rmuc_2027.yaml` 的 `mode: trinary` 已把未知标成未知；需要时把未知区域补成 free（`tools/analyze_map.py` 可分析） |
| 9 | 隧道过滤器每周期重画 4 条走廊（≈2800 格） | 理论 < 0.1 ms/周期 | 5 Hz 下可忽略；若 `freq` 提到 50 Hz 再实测 |
| 10 | 仿真/真车都还没跑 | 参数是"按数值推"的，不是"按实测调"的 | 按 HANDOVER 的 T3→T4→T5 顺序，四档升速 |

---

## 12. 回滚到 Nav2

迁移没有删任何 Nav2 相关文件：

1. 停 `easynav_tunnel.launch.py`（或 `use_tunnel_nav:=false` 先只关 TDT）；
2. 起原来的 Nav2 bringup + `nav2_tunnel_overrides.yaml`；
3. 起 `tunnel_nav.launch.py`（`use_twist_mux:=true`）。

`tunnel_nav_node`、mission manager、`tunnels.yaml`、`tunnel_nav.param.yaml` 都不需要改：
它们只认识 `/navigate_to_pose` 这个 action 名字，不关心背后是 Nav2 还是 bridge。
（参数名 `use_nav2_for_approach` 是历史包袱，语义是"用外部导航后端做接近段"。）

---

## 13. 参考

* EasyNavigation：https://github.com/EasyNavigation/EasyNavigation
* 插件集：https://github.com/EasyNavigation/easynav_plugins
* Nav2 桥：https://github.com/EasyNavigation/easynav_nav2_bridge
* 文档（0.5.0）：https://easynavigation.github.io/0.5.0/ （Migration Guide / Plugins / Commanding / Recovery / Safety / Real-time）
* 官方参数范例（全向底盘 + RPP）：`easynav_playgrounds` → `playground_omni/easynav_playground_omni/params/easynav_costmap_rpp.params.yaml`
* 本仓库相关：`docs/ARCHITECTURE.md`（TDT 内核）、`docs/INTEGRATION.md`（Nav2 时代接法）、
  `docs/TUNNELS.md`（洞的实测几何）、`docs/PERFORMANCE.md`（内核实测数字）
