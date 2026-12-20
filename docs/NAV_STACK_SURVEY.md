# 高速导航开源项目调研（GitHub）

> 调研日期：2026-12-07  
> 目的：为 RMUC 全向步兵寻找比 Nav2 更适合高速场导航的开源方案，并判断哪些仓库值得读/移植。  
> 方法：GitHub REST API 搜索仓库 + 读 README / `package.xml` / `nav2_params.yaml` / `LICENSE`。  
> 声明：**没有实车或仿真复现**；性能数字来自作者 README/配置，stars 是调研日数据，会变。

---

## 0. 结论（TL;DR）

1. **GitHub 上不存在“装上就能替代 Nav2 的高速通用导航栈”**。  
   `high-speed navigation robot` 搜出来 15 个仓库，绝大多数是循迹小车；`aggressive navigation` 只有 10 个，也没有成熟的全栈。真正能跑的高速方案集中在两类：
   - **RM 强队栈**：保留 Nav2 的骨架，换掉全局规划器和控制器；
   - **完全自研栈**：自己写 A* / 走廊 / 轨迹优化 / MPC / 状态机。

2. **最值得先读的 3 个仓库**：
   - [`Polyacetone/HWSentryNav26`](https://github.com/Polyacetone/HWSentryNav26) ★158，**MIT**，ROS 2 **Jazzy**。浙大 Hello World 2026 轮腿哨兵。  
     规划链：**2D A\* → 走廊 → Kino A\* → MINCO → 弧长速度剖面 → LPV/FDDP MPC**；动态障碍做聚类、卡尔曼跟踪和 2 s 预测；**不用 Nav2 行为树**，扁平 FSM。  
     这是“高速导航架构”最完整的开源参考。
   - [`LiuJinbo1027/HERO_2026_Sentry_NAV`](https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV) ★81，包级 **Apache-2.0 / MIT**，ROS 2 Humble。哈工大（威海）HERO。  
     Nav2 + **SmacPlannerHybrid** + **MINCO smoother** + **ACADOS 全向 MPC 插件（100 Hz）**，`max_velocity 2.2 m/s`，预测时域 2 s；README 称可在 **10 cm 裕度**下过隧道。  
     这是**最容易嫁接进现有 Nav2**的高速方案。
   - [`SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav`](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav) ★474，**Apache-2.0**，ROS 2 Humble。  
     你们 navATRM 的上游。Nav2 + **ThetaStar 10 Hz** + [`pb_omni_pid_pursuit_controller`](https://github.com/SMBU-PolarBear-Robotics-Team/pb_omni_pid_pursuit_controller)（全向，支持 `linear.y`，`v_linear_max 2.5`，20 Hz）。  
     这是**最低成本的第一次提速实验**：先把“全向底盘被 DiffDrive MPPI 锁死”这个问题解决掉。

3. **你们的 `tunnel_nav_core` 已经具备高速场导航的骨架**：A* + ESDF + 走廊 + 曲率限速 + 前馈跟踪，承诺段规划 0.3 ms。  
   缺的不是“再找一个框架”，而是三件事：**任意起点成功率、动态障碍预测、高速 MPC**。把这三件补上，比整体换栈更稳。

4. **不要直接抄的仓库**：
   - NUDT RM27（GitCode）README 明确写“**内部项目，未公开授权**”；
   - SCURM、HERO、IRobot、KDRobot 等没有顶层 `LICENSE` 的仓库，默认“保留所有权利”，商用/比赛分发前要问作者；
   - TUP、NeuPAN、EGO-Planner、Fast-Planner 是 **GPL-3.0**，注意传染性。

---

## 1. 为什么 Nav2 在高速下不够用

不是“Nav2 一无是处”，而是它的默认配置是为“低速、静态、保守”设计的。具体瓶颈：

| 瓶颈 | 默认值/现象 | 高速下的后果 |
|---|---|---|
| 控制频率 | `controller_server` 默认 20 Hz；pb2025 也是 20 Hz | 4 m/s 时每拍走 **20 cm**；100 Hz 才是 4 cm |
| 全局规划频率 | Navfn 默认 1 Hz；ThetaStar 在 pb2025 是 10 Hz | 动态障碍/新目标出现后，路径可能已经过期 100 ms～1 s |
| 代价地图 | 5 cm 分辨率 + `inflation_radius 0.7` + `robot_radius 0.2` | 0.75 m 洞内没有可通行栅格；窄门/窄道直接无解 |
| 控制器模型 | MPPI 默认 DiffDrive，`vy_max = 0` | 全向底盘被锁死，只能“先转再走”，损失横向速度 |
| 行为树/恢复 | BT + recovery 是秒级动作 | 高速需要 10～20 ms 级的“停/绕”决策，不是 10 s 后倒车 |
| 路径接口 | `FollowPath` 消费 `nav_msgs::Path`，BT 串行 | 高速时路径和命令的端到端延迟不可控 |

RM 强队的共同做法不是“把 Nav2 参数调快”，而是：

- **保留** Nav2 的 lifecycle、map_server、costmap、RViz、action 接口；
- **替换** `GlobalPlanner`（Smac Hybrid / ThetaStar / 自研 A*）；
- **替换** `Controller`（全向 PID pursuit / ACADOS MPC / MINCO + MPC）；
- **缩短**代价地图窗口（3～5 m），把全局地图和局部障碍层分开；
- **绕过** BT，在高速段用扁平 FSM，BT 只做任务决策。

---

## 2. GitHub 搜索结果概览

按 stars 排序，取每组前 8 个。`total` 是 GitHub 返回的仓库总数。

| 查询 | total | 最相关结果 |
|---|---:|---|
| `robomaster navigation` | 48 | pb2025 ★474、NEXTE ★412、IRobot ★66、laohao78 ★49 |
| `sentry navigation robot` | 16 | NEXTE ★412、NEXTE_3D ★45 |
| `robomaster nav` | 33 | pb2025 ★474、HWSentryNav26 ★158、IRobot ★66 |
| `sentry nav` | 86 | pb2025 ★474、NEXTE ★412、SCURM ★395 |
| `autonomous racing ROS2` | 73 | f1tenth_ws ★508、Racing-LMPC-ROS2 ★165 |
| `mpc local planner` | 34 | mpc_local_planner ★667 |
| `omnidirectional navigation` | 55 | NEXTE ★412、mpc_casadi ★50 |
| `nav2 controller` | 155 | vector_pursuit ★106、DWPP ★71 |
| `high-speed navigation robot` | 15 | 基本都是循迹小车，无成熟全栈 |
| `aggressive navigation` | 10 | 无成熟全栈 |
| `RM2026 sentry` | 4 | 均为小仓库，尚无强队 2026 完整栈 |

**判断**：RM 导航的开源生态在 2024～2026 明显从“move_base + DWA”转向“Nav2 + 自研插件”或“自研 FSM + MPC”。2026 赛季最新的两个高质量仓库是 **HWSentryNav26** 和 **HERO_2026_Sentry_NAV**。

---

## 3. RM 专用导航栈

### 3.1 HWSentryNav26 — 最完整的“非 Nav2”高速架构

- 仓库：<https://github.com/Polyacetone/HWSentryNav26>
- Stars：158（2026-12-07）
- License：**MIT**
- 环境：Ubuntu 24.04 + **ROS 2 Jazzy**
- 平台：轮腿哨兵（可跨台阶/斜坡/飞坡）
- 依赖：GLIM/small_glim、GTSAM、PCL、OpenCV、Eigen；**不依赖 Nav2**

**规划链**（来自 `DESIGN.md`）：

```
2D A*（拓扑：从哪边绕、穿哪个地形通道）
  → LOS 平滑 + 测地距离引导场 + 固定宽度走廊
  → 走廊内 Kino A*（曲率档 × 弧长档的运动基元，状态含 heading/speed）
  → MINCO 连续优化（分段五次多项式，min-jerk + 障碍 + 曲率 + 方向约束）
  → 台阶标注（执行契约）
  → 弧长域速度剖面（v²(s)，速度/角速度/切向加速度硬约束，侧向加速度软约束）
  → AnnotatedPath
```

**执行层**：

- 20 Hz，由底盘 `ChassisStatus` 触发（不是独立定时器）；
- 进度跟踪 `RouteTracker`：多假设 + 速度方向，避免最近点投影在回绕路径上跳变；
- FSM：`FOLLOW / STEPPING / FIXED / SPIN / STUCK_REVERSE / HAZARD_RECOVERY`；
- MPC：**LPV 隐状态模型 + FDDP**，预测 2 s（40 步 × 50 ms），控制量是速度/角速度指令的变化率；
- 动态障碍：点云差分 → 形态学闭运算 → 连通域聚类 → 匈牙利匹配 → 卡尔曼恒速滤波 → 未来 20 帧（0.1 s/帧）代价图，按 stage 时间对齐进入 MPC；
- 安全：MPC rollout 在硬成本层上检查，命中即停；连续命中才触发全局重规划。

**速度能力**（`capability_profiles.yaml`）：

| 档位 | 线速度上限 | 角速度上限 | 横向加速度上限 |
|---|---:|---:|---:|
| low | 1.5 m/s | ±4.0 rad/s | 1.2 m/s² |
| medium | 2.2 m/s | ±6.0 rad/s | 2.0 m/s² |
| high | **2.8 m/s** | ±6.0 rad/s | 2.0 m/s² |
| bidirectional | ±1.2 m/s | ±6.0 rad/s | 2.0 m/s² |

**对你们的价值**：

- 它和你们的 `tunnel_nav` 思路同源：**先算一条可执行路径，再在执行层用模型控制**；不是“边走边局部规划”。
- 它的 A* + 走廊 + MINCO + 速度剖面，可以直接替换你们现在“A* + 贝塞尔 + profile”的预览段，解决“从任意位置规划 30% 成功率”的问题。
- 它的动态障碍预测、rollout 安全检查、多假设进度跟踪，是你们目前没有的。
- **MIT**，可以合法移植。

**移植代价**：

- 轮腿专属：地形标签、台阶生命周期、LPV 纵向模型、腿模式互锁。标准全向步兵不需要这些，删掉即可。
- MPC 要换成全向 6 状态模型（`[x,y,θ,vx,vy,ω]` + `[ax,ay,α]`），比它的 LPV 模型简单。
- 它没有 Nav2 接口，接入你们的 action/FSM 要自己写一层。
- 工程量大，建议**只移植规划链和动态障碍层**，执行层用你们自己的 FSM + 新 MPC。

### 3.2 HERO_2026_Sentry_NAV — 最容易嫁接的 Nav2 + 全向 MPC

- 仓库：<https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV>
- Stars：81
- License：`hero_mpc_controller`、`hero2025_nav_bringup`、`pb_nav2_plugins` 为 **Apache-2.0**；`pb_minco_smoother` 为 **MIT**；部分 perception 包是 `TODO`，需逐包确认
- 环境：ROS 2 Humble（移植到 Jazzy 需要小改）
- 平台：麦轮/全向哨兵
- 关键包：`planning/hero_mpc_controller`、`planning/pb_minco_smoother`、`planning/fast_layer`、`planning/dog_map`

**它怎么把 Nav2 跑快**：

```yaml
controller_server:
  controller_frequency: 100.0
  FollowPath:
    plugin: "hero_mpc_controller::HeroMpcController"
    max_velocity: 2.2
    max_omega: 1.5
    max_acceleration: 3.0
    max_alpha: 1.0
    enable_yaw_tracking: false
    weight_q: [800, 800, 20, 100, 100, 5]
    weight_r: [1.0, 1.0, 0.5]
    carrot_point_index: 8
```

- 全局规划：`nav2_smac_planner/SmacPlannerHybrid`；
- 路径平滑：`pb_minco/MincoSmoother`（MINCO，MIT）；
- 局部控制：**ACADOS 生成 C 代码**，全向 6 状态双积分器模型，40 步 × 0.05 s = 2 s 时域，100 Hz；
- 局部代价地图：5 m × 5 m，**2.5 cm**，`robot_radius 0.17`，`inflation_radius 0.40`；
- 全局代价地图：2.5 cm，10 Hz 更新；
- 自定义 `fast_layer` / `dog_map` 从点云生成障碍层；
- README 称可在 **10 cm 裕度**下过隧道。

**对你们的价值**：

- 这是“**保留 Nav2、只换控制器和平滑器**”的最直接样例；你们的 `nav2_tunnel_overrides.yaml` 可以照着加一个 `FollowPath` 插件。
- 全向模型、100 Hz、2 s 时域，正好覆盖 2.5～3.0 m/s 的场导航。
- Apache/MIT，许可友好。
- 它的 `pb_minco_smoother` 可以独立使用，把 Nav2 的折线路径变成曲率连续轨迹，减少高速跟踪抖动。

**风险**：

- Humble → Jazzy：Nav2 controller API、costmap 2D API、pluginlib 声明需要检查；工作量预计 1～3 天。
- 依赖 ACADOS + CasADi 生成代码；工控机上要装 ACADOS，交叉编译/部署要提前做。
- `fast_layer` / `dog_map` 与它的 ROG-Map 绑定；你们可以先用 `terrain_analysis` + Nav2 `ObstacleLayer` 替代。
- `enable_yaw_tracking: false` 适合“云台独立旋转”的哨兵；步兵如果希望车体跟路径朝向，要改成 true 或把 reference yaw 接到路径切向。

### 3.3 pb2025_sentry_nav + pb_omni_pid_pursuit_controller — 最低成本的第一次提速

- 仓库：<https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav>
- 控制器：<https://github.com/SMBU-PolarBear-Robotics-Team/pb_omni_pid_pursuit_controller>
- Stars：474 / 20
- License：**Apache-2.0**
- 环境：ROS 2 Humble
- 平台：全向哨兵

**现状参数**（`config/reality/nav2_params.yaml`）：

| 项 | 值 |
|---|---|
| `controller_frequency` | 20 Hz |
| 控制器 | `pb_omni_pid_pursuit_controller::OmniPidPursuitController` |
| `v_linear_max` | 2.5 m/s |
| 全局规划 | `nav2_theta_star_planner/ThetaStarPlanner`，10 Hz |
| 局部代价地图 | 5 cm，`robot_radius 0.2`，`inflation_radius 0.7` |
| 全局代价地图 | 5 cm，`inflation_radius 0.7` |

**`pb_omni` 的关键点**：

- 输出 `cmd_vel.linear.y`，全向底盘可以横移；
- 速度自适应 lookahead、曲率限速、接近目标减速；
- 默认 `v_linear_max 3.0`，示例配置 2.5；
- 仍是几何跟踪器，不是 MPC；没有动态障碍预测。

**为什么先试它**：

- 你们 README 已经指出“DiffDrive MPPI 的 `vy_max 0` 把全向底盘锁死”。换成 `pb_omni` 是**一行插件名 + 一组参数**的事。
- 它和你们现有 Nav2/navATRM 的接口完全兼容，风险最低。
- 如果换完后 2.5～3.0 m/s 能跑稳，说明瓶颈主要在控制器和代价地图，而不是“Nav2 框架本身”；后面再上 MPC 就有基线。

**注意**：

- `inflation_radius 0.7` 对 0.75 m 隧道仍然无解；场导航和隧道必须分开，隧道继续用 `tunnel_nav`。
- 20 Hz 对 3 m/s 仍然偏慢；先把它提到 50 Hz 再评估。
- Humble → Jazzy 需要重新编译，Nav2 插件 API 基本兼容。

### 3.4 其他 RM 仓库（按可用性排序）

| 仓库 | Stars | License | 环境 | 评价 |
|---|---:|---|---|---|
| [`PolarisXQ/SCURM_SentryNavigation`](https://github.com/PolarisXQ/SCURM_SentryNavigation) | 395 | **无顶层 LICENSE** | Humble | Nav2 + FAST-LIO2 重定位 + terrain_analysis + 自定义 costmap 层 + 改进倒车恢复。工程完整，适合读定位/恢复；**复用前问作者** |
| [`66Lau/NEXTE_Sentry_Nav`](https://github.com/66Lau/NEXTE_Sentry_Nav) | 412 | **MIT** | **Noetic (ROS1)** | 全向轮 + FAST-LIO + move_base/DWA，实车验证充分；速度不高，适合读 TF/全向集成 |
| [`66Lau/NEXTE_Sentry_Nav_3D`](https://github.com/66Lau/NEXTE_Sentry_Nav_3D) | 45 | **MIT** | Noetic | 3D 场景导航/探索；可读动态障碍与 3D 规划 |
| [`IRobot-Algorithm/sentry_navigation`](https://github.com/IRobot-Algorithm/sentry_navigation) | 66 | **无顶层 LICENSE** | Humble | 西电 IRobot 2024 哨兵；Nav2 体系，适合对照 |
| [`BJHYZJ/sentry_navigation`](https://github.com/BJHYZJ/sentry_navigation) | 79 | **MIT** | ROS1/ROS2 | Agilex Ranger 3 + MID360 + FAST-LIO2 + move_base；传感器链路可参考 |
| [`laohao78/ROS2_RM_Navigation`](https://github.com/laohao78/ROS2_RM_Navigation) | 49 | **MIT** | Humble | Nav2 + TEB + Gazebo，仿真/实车完整；TEB 不适合高速 |
| [`qza36/COD_NAV`](https://github.com/qza36/COD_NAV) | 31 | **BSD-3** | Humble | Nav2 + MPPI + `pb_omni` + small_gicp；可作为 pb_omni 的第二个样例 |
| [`tup-robomaster/TUP2023-Sentry-Nav`](https://github.com/tup-robomaster/TUP2023-Sentry-Nav) | 49 | **GPL-3.0** | ROS1 | 2023 老栈；GPL 传染，注意 |
| [`LemperorD/guganav`](https://github.com/LemperorD/guganav) | 9 | **Apache-2.0** | ROS2 | 北航 Transistor 2027 赛季；很新，值得关注 |
| [`Wangben1019/KDRobot_RM2023Sentry_Navigation`](https://github.com/Wangben1019/KDRobot_RM2023Sentry_Navigation) | 95 | **无顶层 LICENSE** | ROS1 | 2023 哨兵；年代较早 |

**GitCode 上的 NUDT 栈（不在 GitHub）**：

- `RM26_NUDT_navigation`：ROS 2 Humble，麦轮，FAST-LIO + Nav2 + TEB + 行为树；自研部分 Apache-2.0。
- `RM27_NUDT_navigation`：Nav2 + **TDT 全局规划 + MPPI**；README 明确“**内部项目，未公开授权**”，只能读思路，不能抄代码。

---

## 4. 通用高速 / racing 栈

这些不是 RM 专用，但它们的控制器和 MPC 思路值得借用。

| 仓库 | Stars | License | 平台 | 关键点 | 对你们的价值 |
|---|---:|---|---|---|---|
| [`CL2-UWaterloo/f1tenth_ws`](https://github.com/CL2-UWaterloo/f1tenth_ws) | 508 | MIT | F1TENTH 1:10，Ackermann | ROS 2 高速竞速栈，含 MPC/纯跟踪/感知 | 高速路径跟踪与实验方法；底盘不同，不能直接套 |
| [`alexliniger/MPCC`](https://github.com/alexliniger/MPCC) | 1890 | Apache-2.0 | 竞速车 | MPC Contouring Control，C++/MATLAB | 高速 MPC 的经典参考；可借“轮廓误差 + 速度”代价设计 |
| [`AutoRally/autorally`](https://github.com/AutoRally/autorally) | 794 | 见仓库 | 1:5 越野车 | ROS1，MPC + 高速状态估计 | 高速 MPC 工程化参考；代码老 |
| [`prl-mushr/mushr`](https://github.com/prl-mushr/mushr) | 191 | BSD-3 | 1:10 竞速车 | ROS1，低成本竞速平台 | 学习高速控制/仿真；不适用于全向 |
| [`MPC-Berkeley/Racing-LMPC-ROS2`](https://github.com/MPC-Berkeley/Racing-LMPC-ROS2) | 165 | LGPL-2.1 | 竞速车 | Learning MPC，ROS 2 | 进阶；学习型 MPC 的参考 |
| [`TUMFTM/global_racetrajectory_optimization`](https://github.com/TUMFTM/global_racetrajectory_optimization) | 637 | LGPL-3.0 | 竞速 | 离线全局赛车线（最小曲率） | 全局路径优化的数学参考；RM 场地不适用赛车线 |
| [`blackcoffeerobotics/vector_pursuit_controller`](https://github.com/blackcoffeerobotics/vector_pursuit_controller) | 106 | Apache-2.0 | 差速 | Nav2 插件，Vector Pursuit，最高 4.5 m/s | 高速几何跟踪的参考；**差速，不输出 vy** |
| [`rst-tu-dortmund/mpc_local_planner`](https://github.com/rst-tu-dortmund/mpc_local_planner) | 667 | GPL-3.0 | 差速/车式 | ROS1 `move_base` 插件，MPC | 经典但老；ROS2/全向支持不足 |
| [`rst-tu-dortmund/teb_local_planner`](https://github.com/rst-tu-dortmund/teb_local_planner) | 1370 | BSD-3 | 差速/车式 | TEB 轨迹优化 | 成熟但重；高速易振荡，不推荐 4 m/s 以上 |
| [`Zhefan-Xu/NavRL`](https://github.com/Zhefan-Xu/NavRL) | 1690 | MIT | 无人机/通用 | 强化学习 + Isaac Sim + ROS1/2，动态障碍 | 研究价值高；训练/Sim2Real 风险大 |
| [`hanruihua/neupan`](https://github.com/hanruihua/neupan) | 1156 | **GPL-3.0** | 差速/阿克曼/全向 | 直接点云端到端模型导航，参考速度 4 m/s | 动态障碍强；CPU 10～15 Hz，GPL |
| [`automatika-robotics/kompass`](https://github.com/automatika-robotics/kompass) | 39 | MIT | 差速/阿克曼/全向/腿 | 事件驱动，GPU 加速，ROS 2 Jazzy | Nav2 的轻量替代思路；新，控制器不是高速竞速级 |
| [`caochao39/tare_planner`](https://github.com/caochao39/tare_planner) | 759 | 见仓库 | 地面车 | 自主探索规划 | 探索场景；不是点到点高速导航 |

---

## 5. 算法组件（自研时用）

| 组件 | 仓库 | Stars | License | 用途 |
|---|---|---:|---|---|
| 实时 MPC 求解器 | [`acados/acados`](https://github.com/acados/acados) | 1544 | 见 LICENSE（BSD 风格） | HERO 的 100 Hz MPC 后端；生成 C 代码，适合嵌入式部署 |
| 最优控制库 | [`loco-3d/crocoddyl`](https://github.com/loco-3d/crocoddyl) | 1342 | BSD-3 | 接触/腿式 MPC；全向车可用但偏重 |
| 最优控制库 | [`leggedrobotics/ocs2`](https://github.com/leggedrobotics/ocs2) | 1550 | BSD-3 | 切换系统 MPC；进阶 |
| 轨迹优化 | [`ZJU-FAST-Lab/GCOPTER`](https://github.com/ZJU-FAST-Lab/GCOPTER) | 1345 | MIT | MINCO 参数化；HWSentry/HERO 都用它的思想 |
| 3D 轨迹规划 | [`ZJU-FAST-Lab/ego-planner`](https://github.com/ZJU-FAST-Lab/ego-planner) | 2774 | GPL-3.0 | 无人机局部规划；可借 ESDF/梯度优化 |
| 3D 轨迹规划 | [`HKUST-Aerial-Robotics/Fast-Planner`](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) | 3462 | GPL-3.0 | 无人机；可借 kinodynamic A* + B-spline |
| 全向 MPC 示例 | [`duynamrcv/mpc_casadi`](https://github.com/duynamrcv/mpc_casadi) | 50 | 见仓库 | CasADi 全向 NMPC；10 Hz，1 m/s，适合入门 |
| 全向 MPC 示例 | [`duynamrcv/nmpc_casadi_python`](https://github.com/duynamrcv/nmpc_casadi_python) | 33 | 见仓库 | 运动学/动力学全向模型 |
| 高程/地形 | [`ANYbotics/elevation_mapping`](https://github.com/ANYbotics/elevation_mapping) | — | BSD-3 | 崎岖地形高程图；平坦 RM 场地不需要 |
| 地形可通行性 | [`ANYbotics/traversability_estimation`](https://github.com/ANYbotics/traversability_estimation) | — | BSD-3 | 地形可通行性；轮腿才需要 |

---

## 6. 对比矩阵

评分：5 = 最匹配，1 = 不匹配。  
“高速上限”取作者配置/README 的公开数字，不代表实测。

| 方案 | 全向 | ROS 2 Jazzy | 控制频率 | 公开速度上限 | 动态障碍 | 接入成本 | 许可 | 综合 |
|---|---|---|---:|---:|---|---|---|---|
| HWSentryNav26 | 轮腿（可改全向） | ✅ 原生 | 20 Hz（底盘反馈） | 2.8 m/s | ✅ 跟踪+预测 | 高 | MIT | ★★★★☆ |
| HERO_2026 | ✅ | ⚠️ Humble | **100 Hz** | 2.2 m/s | ⚠️ 代价地图 | 中 | Apache/MIT | ★★★★★ |
| pb2025 + pb_omni | ✅ | ⚠️ Humble | 20 Hz（可提） | 2.5 m/s | ❌ | **低** | Apache-2.0 | ★★★★☆ |
| SCURM | ✅ | ⚠️ Humble | 20 Hz | 未公开 | ❌ | 中 | 无顶层 | ★★★☆☆ |
| NEXTE | ✅ | ❌ Noetic | ~10–20 Hz | 低 | ❌ | 中 | MIT | ★★☆☆☆ |
| COD_NAV | ✅ | ⚠️ Humble | 20 Hz | 未公开 | ❌ | 低 | BSD-3 | ★★★☆☆ |
| F1TENTH | ❌ Ackermann | ✅ | 高 | 竞速级 | ⚠️ | 高 | MIT | ★★★☆☆（参考） |
| MPCC | ❌ 车式 | ❌ | 高 | 竞速级 | ⚠️ | 高 | Apache | ★★★☆☆（参考） |
| Vector Pursuit | ❌ 差速 | ✅ | 20 Hz+ | 4.5 m/s | ❌ | 低 | Apache | ★★★☆☆（参考） |
| NeuPAN | ✅ | ✅（ROS wrapper） | 10–15 Hz | 4 m/s（参考） | ✅ | 中 | GPL-3.0 | ★★☆☆☆ |
| NavRL | 通用 | ✅ | 学习策略 | — | ✅ | 高 | MIT | ★★☆☆☆（研究） |

---

## 7. 建议路线

### 路线 A：1～3 天，先验证“是不是 Nav2 本身的问题”

目标：用最低成本把全向底盘的速度释放出来。

1. 在现有 Nav2 里增加第二个 controller 插件：`pb_omni_pid_pursuit_controller`；
2. `controller_frequency` 提到 **50 Hz**；
3. 场导航局部代价地图改成 **3 m × 3 m / 2.5 cm / inflation 0.35**，用 polygon footprint，不用 `robot_radius 0.45`；
4. `v_linear_max` 从 2.5 开始，逐步 2.8、3.0；
5. 保留 `tunnel_nav` 和 `twist_mux`，隧道优先级仍然最高。

验收：

- 直线 10 m 能到 2.5 m/s，横向误差 < 0.10 m；
- 90° 弯道不减速到 0；
- 3 个静态障碍的绕行不触发 recovery；
- 最小 clearance > 0.10 m（场地区域）。

如果这一步就能到 2.5～3.0 m/s，说明**不需要换框架**，只需要换插件和代价地图。

### 路线 B：2～4 周，Nav2 + 全向 MPC（推荐）

目标：3.0 m/s 级别，保留 Nav2 生态。

1. 移植 `hero_mpc_controller` 到 Jazzy；
2. 用 ACADOS 的 6 状态全向模型（`[x,y,θ,vx,vy,ω]`，控制 `[ax,ay,α]`），时域 2 s / 40 步；
3. 用 `pb_minco_smoother` 或你们的走廊轨迹作为 MPC 参考；
4. 用 `terrain_analysis` + Nav2 `ObstacleLayer`/`VoxelLayer` 生成局部障碍；
5. 保留 `tunnel_nav`；在场导航入口/出口做 supervisor 切换；
6. 用 `pb_omni` 作为 fallback：MPC 求解失败/超时就切回几何跟踪。

验收：

- 3.0 m/s 直线、弯道、绕障；
- MPC 求解 p99 < 20 ms（100 Hz 的 2 倍余量）；
- 动态障碍横穿时能减速/绕行，不触发急停；
- 隧道段仍然 100% 由 `tunnel_nav` 接管。

### 路线 C：1～2 月，自研高速栈（长期）

目标：3.5～4.0 m/s，完全掌控。

1. 把 `tunnel_nav_core` 从“门线承诺规划”扩展成“任意起点场规划”：
   - A* + ESDF clearance + LOS 平滑；
   - 走廊 + 曲率限速 + 速度剖面；
   - 加 repair loop，解决 30% 成功率；
2. 加动态障碍层：点云差分 → 聚类 → 卡尔曼 → 预测代价图（照 HWSentry 的做法）；
3. 加全向 MPC：ACADOS 或自研 FDDP，100 Hz；
4. 用扁平 FSM 替代 Nav2 BT：`FIELD_FOLLOW / AVOID / RECOVERY / TUNNEL_APPROACH / TUNNEL_TRANSIT`；
5. Nav2 只保留 map_server / 可视化 / 调试，不再参与高速控制。

这条路线的工作量最大，但和你们现有的 `tunnel_nav_core` 最契合，长期维护成本最低。

**我的建议**：先做 A（1～3 天），用数据判断瓶颈；如果 3.0 m/s 不够，再做 B。C 只在“必须 4 m/s 且 B 的 MPC 仍不够”时才启动。

---

## 8. 基准测试协议

同一张 `rmuc_2027` 地图、同一段 rosbag、同一组目标点，对比：

| 指标 | 采集方式 | 目标 |
|---|---|---|
| 成功率 | 每个场景 10 次 | ≥ 9/10 |
| 平均/最大速度 | `/odom` | 按路线目标 |
| 最小 clearance | ESDF 查询 | 场地 ≥ 0.10 m；隧道 ≥ 0.04 m |
| 横向误差 RMS / max | 路径投影 | < 0.10 m / < 0.20 m |
| 命令延迟 p50/p99 | 目标时间戳 vs `/cmd_vel` | p99 < 20 ms |
| 规划延迟 p50/p99 | 服务/插件内部计时 | p99 < 50 ms（场） |
| Recovery 次数 | `/tunnel_nav/status` + Nav2 日志 | 0（正常场景） |
| 急停距离 | 4 m/s 触发障碍 | < 0.5 m |

场景：

1. 直线 10 m；
2. 90° 弯；
3. 3 个静态障碍的蛇形；
4. 1.0 m 窄门；
5. 动态障碍横穿（1.5 m/s）；
6. 隧道入口 → `tunnel_nav` 接管 → 出口交回。

录包：

```bash
ros2 bag record /tf /tf_static /odom /cmd_vel /cmd_vel_nav /cmd_vel_tunnel \
  /plan /local_plan /tunnel_nav/status /terrain_map
```

---

## 9. 许可证与风险

| 仓库 | License | 能不能直接用于比赛/分发 |
|---|---|---|
| HWSentryNav26 | MIT | ✅ 可以，保留版权声明 |
| HERO_2026 | Apache-2.0 / MIT（逐包） | ✅ 可以；perception 的 `TODO` 包要确认 |
| pb2025 / pb_omni | Apache-2.0 | ✅ 可以 |
| NEXTE / NEXTE_3D | MIT | ✅ 可以 |
| COD_NAV | BSD-3 | ✅ 可以 |
| laohao78 / BJHYZJ / RCS / rm_nav | MIT | ✅ 可以 |
| guganav | Apache-2.0 | ✅ 可以 |
| SCURM / IRobot / KDRobot / Zhuorui | **无顶层 LICENSE** | ⚠️ 默认保留所有权利；先问作者 |
| TUP2023 | GPL-3.0 | ⚠️ 分发/衍生要开源 |
| NeuPAN / EGO / Fast-Planner | GPL-3.0 | ⚠️ 同上 |
| mpc_local_planner | GPL-3.0 | ⚠️ 同上 |
| TUMFTM / Racing-LMPC | LGPL | ⚠️ 动态链接可，修改要开源 |
| NUDT RM27 | 内部，未授权 | ❌ 不能抄 |
| acados | 见 LICENSE（BSD 风格） | ✅ 需保留声明 |

**比赛场景特别注意**：

- 规则通常要求“开源代码可以使用，但要遵守许可证”；GPL 代码如果链接进闭源发布，可能要求开源整个衍生作品。保险起见，**高速控制链路优先选 MIT/Apache/BSD**。
- 没有 LICENSE 的仓库，即使公开可读，也**不是开源**；联系作者拿书面许可。

---

## 10. 附录

### 10.1 直接链接

**RM 专用**

- <https://github.com/Polyacetone/HWSentryNav26>
- <https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV>
- <https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav>
- <https://github.com/SMBU-PolarBear-Robotics-Team/pb_omni_pid_pursuit_controller>
- <https://github.com/PolarisXQ/SCURM_SentryNavigation>
- <https://github.com/66Lau/NEXTE_Sentry_Nav>
- <https://github.com/66Lau/NEXTE_Sentry_Nav_3D>
- <https://github.com/IRobot-Algorithm/sentry_navigation>
- <https://github.com/BJHYZJ/sentry_navigation>
- <https://github.com/laohao78/ROS2_RM_Navigation>
- <https://github.com/qza36/COD_NAV>
- <https://github.com/tup-robomaster/TUP2023-Sentry-Nav>
- <https://github.com/LemperorD/guganav>

**通用 / 算法**

- <https://github.com/CL2-UWaterloo/f1tenth_ws>
- <https://github.com/alexliniger/MPCC>
- <https://github.com/AutoRally/autorally>
- <https://github.com/prl-mushr/mushr>
- <https://github.com/MPC-Berkeley/Racing-LMPC-ROS2>
- <https://github.com/TUMFTM/global_racetrajectory_optimization>
- <https://github.com/blackcoffeerobotics/vector_pursuit_controller>
- <https://github.com/rst-tu-dortmund/mpc_local_planner>
- <https://github.com/rst-tu-dortmund/teb_local_planner>
- <https://github.com/Zhefan-Xu/NavRL>
- <https://github.com/hanruihua/neupan>
- <https://github.com/acados/acados>
- <https://github.com/loco-3d/crocoddyl>
- <https://github.com/leggedrobotics/ocs2>
- <https://github.com/ZJU-FAST-Lab/GCOPTER>
- <https://github.com/ZJU-FAST-Lab/ego-planner>
- <https://github.com/HKUST-Aerial-Robotics/Fast-Planner>
- <https://github.com/automatika-robotics/kompass>

### 10.2 网络受限时的 GitCode 镜像

- NEXTE：<https://gitcode.com/gh_mirrors/ne/NEXTE_Sentry_Nav>
- Nav2：<https://gitcode.com/gh_mirrors/na/navigation2>
- NUDT RM26：<https://gitcode.com/gcw_GtTHzau8/RM26_NUDT_navigation>
- NUDT RM27：<https://gitcode.com/gcw_GtTHzau8/RM27_NUDT_navigation>
- rm_sentry_nav：<https://gitcode.com/gcw_GtTHzau8/rm-sentry-nav>

### 10.3 复现本调研的搜索词

```
robomaster navigation
robomaster nav
sentry navigation robot
sentry nav
autonomous racing ROS2
mpc local planner
omnidirectional navigation
nav2 controller
high-speed navigation robot
aggressive navigation
RM2026 sentry
```

GitHub 搜索 API 未认证时限制 10 次/分钟；stars 和 total 会随时间变化。
