# Ubuntu 侧交接文档

> 写给接手的人（或接手的 AI）：这份文档假设你**没看过**这个项目。
> 读完第 0–2 节（约 10 分钟）就能判断现状；第 3–7 节是你要做的事，**按顺序做，每节末尾有"产出"**，产出不回传就不要往下走。
>
> **2026-12-07 Ubuntu 24.04 + Jazzy 实测更新**：T1–T3 已通过；T4 改用 MuJoCo
> 后 south 已跑通（`speed_scale=0.4`/`1.0`，7.68 m，横向误差 <0.007 m），
> 详见 [`docs/MUJOCO_SIM.md`](MUJOCO_SIM.md)；T5 需实车。实测总记录见
> [`docs/UBUNTU_VALIDATION.md`](UBUNTU_VALIDATION.md)。构建工作区必须是纯 ASCII
> 路径（本文的 `~/tunnel_ws`）；放在含中文的目录（如 `桌面/nav`）会让 `rosidl`
> 在 msgs 包报 `list index out of range`。

---

## 0. 三十秒摘要

- **这是什么**：给一台会折叠云台的隧道步兵做的导航栈。洞外继续用 Nav2（你们的 navATRM），洞内换成"承诺式"穿越控制器：进洞前锁一条轨迹，进洞后只做前馈 + 横向纠偏，永不重规划。
- **代码在哪**：`新建文件夹/` 整个仓库（`src/` 三个 ROS 2 包 + `docs/` + `tools/`）。Windows 上已开发完并**通过全部自测与基准**。
- **现在最大的未知**：**ROS 层一行都没在 Linux 上编译过**（Windows 没有 ROS 2）。所以你接手的第一件事不是调参，是让 `colcon build` 过。
- **你的任务顺序**：编译 → 内核台架验收 → 桌面闭环 → Gazebo 仿真 → 实车四档升速。前四步都不碰真车。
- **唯一红线**：折叠到 −1.45 rad 时整车高 **0.302 m**，洞净高 **≈0.30 m**，只差 **2 mm**。上台架第一件事是量这个，量完再谈速度。

---

## 1. 你要接手的东西

### 1.1 目录与职责

| 路径（Ubuntu 上：`~/tunnel_ws/src/…`） | 作用 | 你要不要改 |
| --- | --- | --- |
| `tunnel_nav_core/` | **零依赖 C++17 内核**：占据图 + ESDF、带间隙代价的 A*、走廊生成、曲率限速时间分配、跟踪器。不依赖 ROS，可单独编译 | 一般**不改**；要改先看完 `docs/ARCHITECTURE.md` 与 `test/test_core.cpp`（24 项断言） |
| `tunnel_nav_core/test/test_core.cpp` | 自测：地图/ESDF、走廊、规划、闭环仿真 | 改内核必须同步加断言 |
| `tunnel_nav_core/bench/bench_core.cpp` | 延迟基准（输出 6 行表） | 验收用，不改 |
| `tunnel_nav_core/tools/tunnel_nav_cli.cpp` | 命令行单次规划，打印轨迹/耗时/最小间隙 | 排障用 |
| `tunnel_nav_ros/` | **一个节点**（FSM + 折叠联动 + Nav2 交接）、配置、launch、地图 | 大概率要改：话题名、参数默认值 |
| `tunnel_nav_ros/config/tunnels.yaml` | **四条洞的实测表**（洞口坐标/宽/净高/折叠角/限速） | **必须改**：换成你实测的值 |
| `tunnel_nav_ros/config/tunnel_nav.param.yaml` | 节点参数（车身尺寸、速度、门线、跟踪增益） | 要改：按你们车与场地 |
| `tunnel_nav_ros/config/nav2_tunnel_overrides.yaml` | Nav2 侧 5 处必改参数（逐条注释） | 要合并进你们的 `nav2_params.yaml` |
| `tunnel_nav_ros/config/twist_mux.yaml` | cmd_vel 仲裁（隧道 100 / Nav2 10） | 要对上你们现有链路 |
| `tunnel_nav_ros/scripts/fake_plant.py` | **桌面假车**：积分指令、发 odom + TF，用来无仿真验收 | 不改，第 5 节用它 |
| `tunnel_nav_msgs/` | action/service/msg 定义 | 不改 |
| `tools/analyze_map.py`、`tools/extract_tunnels.py` | 从 PGM 重新提取隧道几何 | 换地图时用 |
| `build_native.ps1` | Windows 下的 g++ 直编脚本 | Ubuntu 上**不用**，用 CMake |

### 1.2 数据流

```
游戏逻辑/操作手
   │  action: /tunnel_nav/traverse_tunnel {tunnel_id, reverse, speed_scale}
   ▼
tunnel_nav_node (50 Hz)
   ├─ APPROACH ──► Nav2 NavigateToPose 到门线（名义洞口前 2.9 m；北洞实测只能退 1.5 m）
   ├─ FOLDING  ──► /gimbal_fold/cmd_pos 折云台；等 /gimbal_fold/state 到位
   ├─ GATE     ──► 循环重算"承诺轨迹"，四条件满足才提交
   ├─ TRANSIT  ──► 锁轨迹 → 只发 cmd_vel_tunnel（前馈 + 横向纠偏）
   └─ EXIT     ──► 展开云台、停车、交回决策层
```

外部依赖只有三样：**TF `map→chassis`**、**`/odom`**、**`/gimbal_fold/{cmd_pos,state}`**。

### 1.3 三个必须理解的概念

1. **承诺式（commit）**：进洞前把整条穿越轨迹算完并锁死；洞内不再规划，因此"规划失败"这个失败模式被彻底移出洞内。代价是进洞前必须站对位置（门线 ±0.3 m、±0.25 rad）。
2. **走廊（corridor）**：沿路径生成一串带朝向的盒子，盒子的半高取窗口内 ESDF 最小值。它既是轨迹的边界，也直接给出 `lateral_budget`（洞宽一半 − 车半宽），跟踪器的横向纠偏上限就取它。
3. **profile 后端**：默认不用 TDT 的 min-snap（五次多项式 + OSQP），改用"曲率限速 + 加加速度平滑"的 bang-bang 时间分配。原因：2.9 m 直洞里多项式收益接近 0，而 OSQP 的尾延迟（TDT 实测 126 ms）不可接受。`min_snap` 代码仍在核心里，接口齐全，但当前 **KKT 秩亏、0/30 成功**，规划器遇它会自动回退。

---

## 2. 已验证 / 未验证（诚实清单）

| 项目 | 状态 | 证据 |
| --- | --- | --- |
| 内核算法（地图/ESDF/A*/走廊/时间分配/跟踪器） | ✅ 已验证 | `tunnel_nav_selftest` → `ALL PASS`（24 项断言） |
| 规划延迟（从门线） | ✅ 已实测 | 200 次 **0 失败**；Windows 均值 0.285 ms / p95 0.36 ms，Ubuntu/Jazzy 0.166 / 0.171 ms（见 `docs/bench_native_output.txt`） |
| 闭环跟踪（仿真） | ✅ 已实测 | 7.68 m 洞段 3.50 s，横向误差 0；3 cm 入洞偏差可恢复；5 cm 里程计噪声稳定 |
| 隧道几何 | ✅ 从模型量出 | 南/北洞净宽 0.75 m、长 2.9 m、净高 ≈0.30 m（`docs/TUNNELS.md`） |
| **ROS 2 节点编译** | ❌ **未验证** | Windows 无 ROS 2，一行都没编过 |
| **与 navATRM 的联调** | ❌ 未验证 | 话题/TF/时钟/QoS 都没对过 |
| **实车任何速度** | ❌ 未验证 | 见 `docs/FIELD_CHECKLIST.md` |
| min-snap 后端 | ⚠️ 已知缺陷 | KKT 秩亏，不用它 |
| "从任意位置规划" | ⚠️ ~30% 成功 | 故意保留的安全网；FSM 只从门线规划，那里 200/200 |

---

## 3. T1（第一天上午）：编译通过

### 3.1 环境

- Ubuntu **22.04 + ROS 2 Humble** 或 **24.04 + Jazzy**（两者都行；本文命令用 `$ROS_DISTRO`）
- 已有：`nav2_bringup`、`nav2_msgs`、`tf2_ros`
- 新增：`sudo apt install ros-$ROS_DISTRO-twist-mux`

### 3.2 命令

```bash
mkdir -p ~/tunnel_ws/src
cp -r <仓库>/src/* ~/tunnel_ws/src/
cd ~/tunnel_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select tunnel_nav_core tunnel_nav_msgs tunnel_nav_ros \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3.3 可能的编译错误（按概率排序）

| 报错 | 原因 | 处理 |
| --- | --- | --- |
| `Could not find a package configuration file provided by "tunnel_nav_core"` | 三个包没一起编，或 core 的 ament 导出没生效 | 用上面那条**一条** colcon 命令；仍失败看 `install/tunnel_nav_core/share/tunnel_nav_core/cmake/` 是否有文件 |
| `undefined reference to ...__rosidl_typesupport_cpp` | 先 cmake 后 source | `rm -rf build install log`，先 `source /opt/ros/$ROS_DISTRO/setup.bash` 再 build |
| `rclcpp_action::Server` 模板参数不匹配 / `GoalUUID` 未定义 | 接口在 Humble/Jazzy 间有差异 | 把报错原文贴回；节点第 160 行附近是 action 创建处 |
| `twist_mux` 找不到（运行期才报） | 没装 | `sudo apt install ros-$ROS_DISTRO-twist-mux`，或 launch 加 `use_twist_mux:=false` |

### 3.4 产出（回传给我）

```bash
ros2 pkg list | grep tunnel_nav
colcon build ... 2>&1 | tail -20
```

---

## 4. T2（第一天上午后半）：内核台架验收

```bash
cd ~/tunnel_ws/src/tunnel_nav_core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./build/tunnel_nav_selftest
./build/tunnel_nav_bench
```

**验收线**（Windows 实测值，Ubuntu 只应更快）：

| 指标 | 期望 |
| --- | --- |
| selftest 末行 | `ALL PASS` |
| 建图 + ESDF | 5–8 ms |
| committed 规划 | 均值 0.28–0.35 ms，p95 < 0.5 ms，**failures 0/200** |
| tracker.update | 0.2–0.3 µs |
| trajectory | 352 points / 3.504 s / 7.68 m |

偏差超过 3 倍 → 停下来，先把 `tunnel_nav_bench` 全文贴回（大概率是编译器/浮点/CPU 降频，不是算法）。

**产出**：`selftest` 末 5 行 + `bench` 全部 8 行。

---

## 5. T3（第一天下午）：桌面闭环 —— 最该先做的一步

不需要 Gazebo、不需要车。`fake_plant.py` 会积分 `/cmd_vel_tunnel` 并发布 `/odom` + `map→odom→chassis`，
默认就停在**南洞门线** (9.725, 1.075, yaw 0)，所以节点一启动就该"已经在门口"。

```bash
source ~/tunnel_ws/install/setup.bash
SHARE=$(ros2 pkg prefix tunnel_nav_ros)/share/tunnel_nav_ros

# 终端 1
ros2 run tunnel_nav_ros fake_plant.py

# 终端 2
ros2 run tunnel_nav_ros tunnel_nav_node --ros-args \
  -p map_yaml:=$SHARE/maps/rmuc_2027.yaml \
  -p tunnels_yaml:=$SHARE/config/tunnels.yaml \
  -p require_fold_feedback:=false \
  -p use_nav2_for_approach:=false

# 终端 3
ros2 action send_goal /tunnel_nav/traverse_tunnel \
  tunnel_nav_msgs/action/TunnelTraverse "{tunnel_id: south, reverse: false}" --feedback

# 终端 4（看状态与横向误差）
ros2 topic echo /tunnel_nav/status
```

**期望日志顺序**：

```
folding gimbal to -1.45 rad for a 0.30 m bore
fold settled at -1.45 rad, checking the gate
plan ok: 7.68 m, 3.50 s, 0.3 ms, min clearance 0.06 m
committed: 7.68 m, 3.50 s, lateral budget 0.045 m
transit done: 7.68 m in 3.6 s
traversal of 'south' finished
```

action 返回 `success: true`、`distance ≈ 7.68 m`（轨迹长）、`lateral_error` 全程 < 0.02 m。
`elapsed` 在台架上约 **6.7 s**：`require_fold_feedback:=false` 时节点会等满
`fold_timeout` 3 s；真实折叠反馈到位时这段会缩到约 0.3 s，总时间回到 4–5 s。
`transit done` 本身应是 **3.6 s**。

**失败怎么查**（按出现频率）：

| 现象 | 先看什么 |
| --- | --- |
| 一直停在 APPROACH | `ros2 run tf2_ros tf2_echo map chassis` 有没有输出；`use_nav2_for_approach` 是不是 false |
| `plan failed: tunnel mouth is blocked` | 门线落到墙里了：检查 `tunnels.yaml` 的 `mouth_a` 和地图是否同一份 |
| `plan failed: ... footprint clearance` | 该洞实测比 `width` 窄；把 width 改成实测 |
| status 在跑但车不动 | `ros2 topic hz /cmd_vel_tunnel` 有没有 50 Hz |
| action 没反应 | `ros2 action list` 里有没有 `/tunnel_nav/traverse_tunnel` |

**产出**：终端 2 的完整日志 + `ros2 topic echo /tunnel_nav/status` 的 3 条样本。

---

## 6. T4（第二天上午）：Gazebo / MuJoCo 仿真

> MuJoCo 实测已完成 south：`0.4` 与 `1.0` 两档均成功，7.68 m，横向误差
> <0.007 m。关键修复是 MuJoCo 场地南洞墙碰撞盒原为 0.15 m 厚（实际净宽只有
> 0.65 m，比车还窄），改成与地图一致的 0.05 m 后净宽 0.75 m；同时把牵引
> `max_linear_velocity` 提到 2.5、偏航力矩/时间常数调快。详见
> [`docs/MUJOCO_SIM.md`](MUJOCO_SIM.md)。

```bash
# 终端 1：你们自己的仿真（场地 + 车 + Nav2）
ros2 launch tunnel_infantry_sim tunnel_infantry_rmuc2027_launch.py

# 终端 2：只起隧道节点，直接接管 /cmd_vel（仿真里最省事）
SHARE=$(ros2 pkg prefix tunnel_nav_ros)/share/tunnel_nav_ros
ros2 run tunnel_nav_ros tunnel_nav_node --ros-args \
  -p use_sim_time:=true -p cmd_vel_topic:=cmd_vel \
  -p require_fold_feedback:=false \
  -p map_yaml:=$SHARE/maps/rmuc_2027.yaml -p tunnels_yaml:=$SHARE/config/tunnels.yaml
```

先**不动机器人**，把四条洞的预览打出来（RViz 看 `/tunnel_nav/trajectory`、`/tunnel_nav/corridor`）：

```bash
for t in south north west_road east_road; do
  ros2 service call /tunnel_nav/plan_tunnel tunnel_nav_msgs/srv/PlanTunnel \
    "{tunnel_id: $t, use_current_pose: true, exit_lead: 3.0}"
done
```

**验收**：路径贴通道中心、`min_clearance > 0.04 m`、不跨墙、不绕怪弯。然后发 action 跑 south 一次。

> 注意：仿真场地模型**没有洞顶**，所以这里只验几何和状态机，**不能验折叠高度**。
>
> Ubuntu/Jazzy 实测补充：从场地中央一次请求四条洞并不可靠（任意起点预览约
> 30% 成功）。请把机器人放到每条洞的实测门线再预览；北洞门线是
> `(11.05, 14.90)`，不是 `(9.675, 14.90)`。详见 `docs/UBUNTU_VALIDATION.md` 第 4 节。

**产出**：四条洞的 `path.poses.size()` 与 `min_clearance`，加一段 RViz 截图（可选）。

---

## 7. T5（第二天下午 / 第三天）：实车

### 7.1 先做三步接线（缺一个都会卡住）

1. **cmd_vel 仲裁**：节点发 `cmd_vel_tunnel`；把 nav2 的 `collision_monitor.cmd_vel_out` 从 `cmd_vel` 改成 `cmd_vel_nav`；`twist_mux` 输出 `cmd_vel`（launch 默认已带，优先级 100 vs 10）。
   验证：`ros2 topic info /cmd_vel -v` 发布者**只有一个**（mux）。
2. **折叠反馈**：确认 `/gimbal_fold/state` 存在且单位是 **rad**（很多电控发角度制，差 57 倍）。
   没有就先 `-p require_fold_feedback:=false`，但只允许在台架上这么用。
3. **里程计**：`-p odom_topic:=<真实话题>`，且 `odom→chassis` 由它提供；`map→odom` 由 AMCL 提供。

### 7.2 五处 Nav2 参数（`config/nav2_tunnel_overrides.yaml` 有逐条注释）

| 参数 | 原值 → 新值 |
| --- | --- |
| `robot_radius`（全局+局部） | 0.45 → **0.33**（折叠后外廓半宽） |
| `inflation_radius` / `cost_scaling_factor` | 0.7 / 3.0 → **0.45 / 6.0** |
| voxel `max_obstacle_height` | 2.0 → **0.35**（洞顶不再当墙） |
| MPPI `motion_model` | DiffDrive → **Omni**（`vx 2.5 / vy 1.5`） |
| `velocity_smoother` | `[0.5,0,2.0]` → `[2.5,2.5,3.0]`（隧道段用 action 的 `speed_scale` 压） |

### 7.3 四档升速（每档过验收再升）

```bash
ros2 action send_goal /tunnel_nav/traverse_tunnel tunnel_nav_msgs/action/TunnelTraverse \
  "{tunnel_id: south, reverse: false, speed_scale: 0.4}" --feedback
```

| 档 | target | 通过条件 |
| --- | --- | --- |
| 1 | 0.4–0.6 m/s | 3 次全过，`lateral_error` p95 < 0.03 m |
| 2 | 0.8–1.0 m/s | 5 次全过，p95 < 0.05 m |
| 3 | 1.5 m/s | 5 过 4 |
| 4 | 2.0–2.5 m/s | 场地练熟后；记录每次 `plan ok … ms` |

每档录包：

```bash
ros2 bag record -o tunnel_$(date +%H%M) /cmd_vel_tunnel /cmd_vel /odom \
  /tunnel_nav/status /tunnel_nav/trajectory /tf /tf_static
```

---

## 8. 红线与禁区

**必须**
- 上场地前量 **10 次**折叠高度（含地毯），见 `docs/FIELD_CHECKLIST.md` 第一节。
- 改 `tunnels.yaml` 只用实测值；不要"差不多"。
- 参数只改三个地方：`config/tunnels.yaml`、`config/tunnel_nav.param.yaml`、nav2 的覆盖项。**不要**去内核里散改默认值。

**禁止**
- 禁止把 `robot_radius` 调回 0.45 去"解决"规划失败——那等于关掉整条洞。
- 禁止在洞内开启重规划/局部避障（会跳变）；要加"洞内异常停车"就走 `abort`（停车 + 回折 + 报原因）。
- 禁止在洞里用 `use_twist_mux:=false` 裸发 `/cmd_vel`（会和 velocity_smoother 打架）。
- 禁止混用 `use_sim_time`（一半节点 true 一半 false 会让 `fold_timeout`/`plan_age` 全失真）。

---

## 9. 回传格式（每个任务都要）

| 任务 | 回传内容 |
| --- | --- |
| T1 | `ros2 pkg list` 三行 + colcon 尾部 20 行 |
| T2 | selftest 末 5 行 + bench 8 行 |
| T3 | 节点日志全文 + 3 条 status |
| T4 | 四条洞的 path 点数 / min_clearance |
| T5 | 每档次数、成功率、`lateral_error` p95、`plan ok` 毫秒、一份 bag |

**尤其需要的四组实测数据**（我会据此重新标定参数）：
1. 四条洞的净宽 / 净高 / 洞口中心坐标；
2. 折叠 −1.0 / −1.2 / −1.3 / −1.4 / −1.45 时的车高（各 10 次取最大）；
3. 每档速的横向误差分位与 abort 次数；
4. 一次成功穿越的 bag（含 `/tf`、`/odom`、`/cmd_vel_tunnel`、`/tunnel_nav/status`）。

---

## 10. 文档地图（遇到什么问题读哪篇）

| 你想知道 | 读 |
| --- | --- |
| 整体设计与为什么这么选 | `README.md` |
| 内核数据流、状态机、与 Nav2 的边界 | `docs/ARCHITECTURE.md` |
| 延迟数字怎么来的、与 Nav2 默认参数对比 | `docs/PERFORMANCE.md` |
| 接到 navATRM 上具体改哪几行 | `docs/INTEGRATION.md` |
| 参数物理含义、现象→调参对照 | `docs/TUNING.md` |
| 上场地前后的检查项 | `docs/FIELD_CHECKLIST.md` |
| 四条洞的几何怎么测出来的 | `docs/TUNNELS.md` |
| Ubuntu/Jazzy 上已经验过什么、修了什么 | `docs/UBUNTU_VALIDATION.md` |
| 一条命令一条命令地走 | `docs/UBUNTU_DEPLOY.md`（本文是它的"交接版"） |
| 把洞外导航从 Nav2 换成 EasyNav | `docs/EASYNAV_MIGRATION.md`（含安装、参数对照、上车验收、回滚） |

---

## 11. 术语速查

| 词 | 含义 |
| --- | --- |
| 门线（gate） | 洞口外一段、朝向与洞轴一致的区域；名义 2.9 m，实际由 `gateLeadIn()` 按洞口外可用空间缩短（北洞 1.5 m）；节点在这里提交轨迹 |
| 承诺轨迹 | 进洞前一次性算好、洞内不再改的那条轨迹 |
| 走廊盒（corridor box） | 沿轨迹排列的带朝向矩形，半高取窗口内 ESDF 最小值 |
| `lateral_budget` | 洞半宽 − 车半宽（南洞 ≈ 0.045 m），跟踪器横向纠偏上限由它约束 |
| ESDF | 到最近障碍的欧氏距离场（精确 EDT，5 cm 栅格） |
| profile / min-snap | 两种时间分配后端：曲率限速+加加速度平滑 / 五次多项式（后者当前有缺陷） |
| 折叠角 fold | `/gimbal_fold/cmd_pos` 的 rad 值；−1.45 是过 0.30 m 洞的目标值 |
