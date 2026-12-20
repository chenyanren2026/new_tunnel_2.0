# Ubuntu 落地手册（从 Windows 交付到上场）

这份文档假设你已经在 Ubuntu（推荐 **22.04 + ROS 2 Humble** 或 **24.04 + Jazzy**）上，
拿到的是 `新建文件夹/` 这个仓库。四个台阶，**每个台阶都有验收线，没到线不要往下一阶走**。

```
台阶 0  环境          colcon build 通过
台阶 1  纯内核台架    ./build/tunnel_nav_selftest  ->  ALL PASS
台阶 2  桌面闭环      fake_plant + 节点 + action 跑完一条洞（不用仿真、不用车）
台阶 3  Gazebo 仿真   tunnel_infantry_rmuc2027 里发起一次 south 穿越
台阶 4  实车          navATRM 上 0.4 -> 0.6 -> 0.8 -> 1.0 m/s 四档
```

---

## 台阶 0：环境与编译

```bash
# 依赖（Humble 把 jazzy 换成 humble；nav2 若已装可跳过）
sudo apt install -y ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-nav2-msgs \
                    ros-$ROS_DISTRO-twist-mux ros-$ROS_DISTRO-tf2-ros \
                    python3-colcon-common-extensions

mkdir -p ~/tunnel_ws/src
cp -r /media/$USER/<你的U盘>/新建文件夹/src/* ~/tunnel_ws/src/
cd ~/tunnel_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select tunnel_nav_core tunnel_nav_msgs tunnel_nav_ros \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

**验收**：`ros2 pkg list | grep tunnel_nav` 出现三个包；`ros2 run tunnel_nav_ros tunnel_nav_node --ros-args -h` 不报错。

可能会踩的两个坑：

- `Could not find a package configuration file provided by "tunnel_nav_core"` —— 三个包要在**同一条 colcon 命令**里编（core 必须先于 ros 包被发现）。
- Jazzy 下自定义消息链接报 `undefined reference to ...__rosidl_typesupport_cpp` —— 说明 `source install/setup.bash` 是在 cmake 之前做的；删掉 `build/ install/` 重来。

---

## 台阶 1：纯内核台架（不依赖 ROS，先确认移植没问题）

```bash
cd ~/tunnel_ws/src/tunnel_nav_core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./build/tunnel_nav_selftest
./build/tunnel_nav_bench
./build/tunnel_nav_cli <地图目录> <tunnels.yaml> south     # 打印一条洞的路径/耗时/最小间隙
```

**验收（Windows 上已实测，Ubuntu 只应更快）**：

| 项目 | 期望 |
| --- | --- |
| `tunnel_nav_selftest` | 最后一行 `ALL PASS` |
| 建图 + ESDF（600×360） | 5–8 ms |
| committed 规划 | 均值 **0.28–0.35 ms**，p95 < 0.5 ms，**failures 0/200** |
| tracker.update | 0.2–0.3 µs |
| trajectory | 352 points / 3.504 s / 7.68 m |

如果这里就有偏差（比如 ESDF 变成 20 ms），先别往下走——说明编译器/浮点模型有问题，把 `tunnel_nav_bench` 输出发我。

---

## 台阶 2：桌面闭环（最有性价比的一步）

不需要 Gazebo、不需要车：`fake_plant.py` 会积分 `/cmd_vel_tunnel` 并发布 `/odom` + `map→odom→chassis`，
于是**整条状态机（FOLDING → GATE → TRANSIT → EXIT）可以在笔记本上跑完**。

```bash
source ~/tunnel_ws/install/setup.bash
SHARE=$(ros2 pkg prefix tunnel_nav_ros)/share/tunnel_nav_ros

# 终端 1：假车（默认就摆在南洞门线：9.725, 1.075, yaw 0）
ros2 run tunnel_nav_ros fake_plant.py

# 终端 2：节点（桌面无折叠反馈，关掉反馈等待）
ros2 run tunnel_nav_ros tunnel_nav_node --ros-args \
  -p map_yaml:=$SHARE/maps/rmuc_2027.yaml \
  -p tunnels_yaml:=$SHARE/config/tunnels.yaml \
  -p require_fold_feedback:=false \
  -p use_nav2_for_approach:=false

# 终端 3：发任务
ros2 action send_goal /tunnel_nav/traverse_tunnel \
  tunnel_nav_msgs/action/TunnelTraverse "{tunnel_id: south, reverse: false}" --feedback

# 终端 4：看轨迹盒子（RViz 加载 /tunnel_nav/trajectory 与 /tunnel_nav/corridor）
ros2 topic echo /tunnel_nav/status
```

**验收**：终端 2 依次打印

```
folding gimbal to -1.45 rad for a 0.30 m bore
plan ok: 7.68 m, 3.50 s, 0.3 ms, min clearance 0.06 m
gate locked, committed
transit done ... exit
```

终端 3 的 action 返回 `success: true`，`distance ≈ 7.7 m`，`elapsed ≈ 3.5–4.5 s`。
此时 `echo /tunnel_nav/status` 应看到 `lateral_error` 全程 < 0.02 m。

这一步还顺手验证了三件最容易出问题的事：**TF 树、消息类型、cmd 话题**。

---

## 台阶 3：Gazebo 仿真（验证与 Nav2 的边界）

```bash
# 终端 1：场地 + 车 + Nav2（你们自己的仿真包）
ros2 launch tunnel_infantry_sim tunnel_infantry_rmuc2027_launch.py

# 终端 2：只起隧道节点（仿真时钟）
SHARE=$(ros2 pkg prefix tunnel_nav_ros)/share/tunnel_nav_ros
ros2 run tunnel_nav_ros tunnel_nav_node --ros-args \
  -p use_sim_time:=true \
  -p map_yaml:=$SHARE/maps/rmuc_2027.yaml \
  -p tunnels_yaml:=$SHARE/config/tunnels.yaml \
  -p require_fold_feedback:=false \
  -p cmd_vel_topic:=cmd_vel          # 仿真里最省事：直接接管 /cmd_vel

# 终端 3：先看四条洞的几何对不对（不动机器人）
ros2 service call /tunnel_nav/plan_tunnel tunnel_nav_msgs/srv/PlanTunnel \
  "{tunnel_id: south, use_current_pose: true, exit_lead: 3.0}"
```

**验收**：四条洞（south/north/west_road/east_road）的 `path` 都落在通道中心、`min_clearance > 0.04`、
`max_lat_accel < 4.2`。然后：

```bash
ros2 action send_goal /tunnel_nav/traverse_tunnel \
  tunnel_nav_msgs/action/TunnelTraverse "{tunnel_id: south, reverse: false}" --feedback
```

仿真里 `tunnel_infantry_sim` 的场地模型**没有洞顶**，所以这里验的是几何与状态机，**不能验折叠高度**。

---

## 台阶 4：实车（navATRM 底座）

### 4.1 先做三处接线（缺一个都会卡住）

1. **cmd 仲裁**：本节点发 `cmd_vel_tunnel`，Nav2 侧把 `collision_monitor` 的输出改名成 `cmd_vel_nav`，
   再由 `twist_mux` 二选一输出 `cmd_vel`：

   ```yaml
   # nav2_params.yaml
   collision_monitor:
     ros__parameters:
       cmd_vel_in: cmd_vel_smoothed
       cmd_vel_out: cmd_vel_nav        # 原来是 cmd_vel
   ```

   ```bash
   ros2 launch tunnel_nav_ros tunnel_nav.launch.py     # 默认带 twist_mux（优先级 100 vs 10）
   ```

   **不做这一步的后果**：`velocity_smoother` 以 20 Hz 持续发上一次速度（Nav2 空闲时是 0），
   `collision_monitor` 原样转发 —— 它会和隧道节点的 50 Hz 指令在总线上打架，表现为车一顿一顿。

2. **折叠反馈**：确认 `/gimbal_fold/state` 存在且**单位是 rad**（不少电控发的是角度制，差 57 倍）。
   没有这个 topic 就先 `-p require_fold_feedback:=false`，但那样等于闭眼进洞，只建议在台架上用。

3. **里程计**：`-p odom_topic:=<你们真实的话题>`，并要求 `odom→chassis` 由它提供。
   navATRM 里 `point_lio` 的里程计要接到 `/odom`（帧名 `odom`/`chassis`，与 `nav2_params` 的 `base_frame_id` 一致）。

### 4.2 五处必改参数（见 `src/tunnel_nav_ros/config/nav2_tunnel_overrides.yaml`）

| 参数 | 原值 | 改为 | 原因 |
| --- | --- | --- | --- |
| global/local `robot_radius` | 0.45 | 0.33 | 折叠后外廓半宽；0.45 会让 0.75 m 洞无解 |
| `inflation_radius` / `cost_scaling_factor` | 0.7 / 3.0 | 0.45 / 6.0 | 让贴墙 0.045 m 的区域不至于直接判死 |
| voxel `max_obstacle_height` | 2.0 | 0.35 | 洞顶不再被当成墙 |
| MPPI `motion_model` | DiffDrive | **Omni**，`vx_max 2.5 / vy_max 1.5` | 全向底盘 |
| `velocity_smoother` | `[0.5, 0, 2.0]` | `[2.5, 2.5, 3.0]`（隧道段可再低） | 同上 |

### 4.3 四档升速（每一档都要过验收再升）

```bash
# 档位 N：把 action 的 speed_scale 与 v_max 同步调
ros2 action send_goal /tunnel_nav/traverse_tunnel tunnel_nav_msgs/action/TunnelTraverse \
  "{tunnel_id: south, reverse: false, speed_scale: 0.4}"
```

| 档 | 目标进洞速度 | 通过条件 |
| --- | --- | --- |
| 1 | 0.4–0.6 m/s | 3 次全过、`lateral_error` p95 < 0.03 m、无 abort |
| 2 | 0.8–1.0 m/s | 5 次全过、p95 < 0.05 m |
| 3 | 1.5 m/s | 5 次过 4 次以上 |
| 4 | 2.0–2.5 m/s | 只在场地练熟后；记录每次 `plan ok ... ms` |

**每次都要录包**：

```bash
ros2 bag record -o tunnel_$(date +%H%M) /cmd_vel_tunnel /cmd_vel /odom \
  /tunnel_nav/status /tunnel_nav/trajectory /tf /tf_static
```

---

## 错误速查

| 现象 | 原因 / 处理 |
| --- | --- |
| `map->chassis unavailable` 刷屏 | TF 断链：AMCL 没跑 / 没给初始位姿 / `use_sim_time` 不一致 |
| `Lookup would require extrapolation into the future` | 时钟不一致或 TF 时间戳为 0；先 `ros2 run tf2_ros tf2_echo map chassis` |
| action 被拒 `unknown tunnel id` | `tunnels.yaml` 里的 id 拼写不一致（south/north/west_road/east_road） |
| `tunnel mouth is blocked` | 门线落在墙里：洞口坐标错了，或 lead_in 被压到 < 0.75 |
| `trajectory violates footprint clearance` | 该洞实际比 `width` 窄；先把 `tunnels.yaml` 的 width 改成实测 |
| 车不动但 status 在跑 | 看 `ros2 topic hz /cmd_vel_tunnel` 与 `/cmd_vel`；大概率 mux 没起或 `cmd_vel_out` 没改 |
| 车一顿一顿 | 典型 cmd 打架（见 4.1 第 1 条） |
| `fold did not converge` | `/gimbal_fold/state` 缺失或单位是度；也可能是 3 s 不够（调 `fold_timeout`） |
| 折叠到位仍 abort `lost map->base` | 洞内里程计/定位丢了：确认 `point_lio` 在洞内仍收敛，必要时降速或改用轮式里程计 |
| `colcon` 里 `undefined reference ... rosidl` | 先 source 再 build；或删 build/install 重来 |
| `fake_plant.py` 找不到 | `install(PROGRAMS ...)` 需要重新 `colcon build --packages-select tunnel_nav_ros` |

---

## 需要带回来的四组数据

1. **洞的实测**：净宽、净高（含地毯）、洞口中心坐标（四条洞各一组）→ 回填 `tunnels.yaml`。
2. **折叠高度表**：fold = −1.0/−1.2/−1.3/−1.4/−1.45 时枪口最高点（10 次取最大值）→ 决定最终折叠角。
3. **跟踪质量**：每档速 `lateral_error` 的 p50/p95、abort 次数、`plan ok` 的毫秒数（车机 CPU 与我这台不同）。
4. **一次成功穿越的 bag**：给我，我可以据此把 `kp_lat`/`lat_abort`/`a_lat_max` 再标定一轮。

> 提醒：折叠到 −1.45 时整车高 0.302 m，与洞净高 0.30 m **只差 2 mm**。
> 上台架先量，别直接上场地（`docs/FIELD_CHECKLIST.md` 第一节）。
