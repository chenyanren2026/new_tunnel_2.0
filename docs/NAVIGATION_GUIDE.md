# xin_tunnel 导航源码导读

从“发了一个目标，谁会计算下一帧速度”这个问题读起。工作区 `src/` 下有四个 ROS 2 包。**先看启动文件，再看动作名**，这两项共同决定要跟踪哪段实现。下文的行号对应本次加注释后的源码，话题名按空命名空间书写。

## 1 · 一张表分清三种入口

| 启动文件 | 任务从哪里来 | 谁规划和控制 | 最后一级速度处理 |
| --- | --- | --- | --- |
| [rmul_easynav_sim.launch.py](../src/tunnel_nav_ros/launch/rmul_easynav_sim.launch.py) | `/navigate_to_pose` 经兼容桥进入 EasyNav | EasyNav 内的直连规划器和全向控制器，通道内也由同一控制器处理 | `cmd_vel_nav` 经 `fold_velocity_guard.py` 到 `cmd_vel` |
| [easynav_tunnel.launch.py](../src/tunnel_nav_ros/launch/easynav_tunnel.launch.py) 默认值 | 可直接请求普通导航，也可用 `/tunnel_nav/navigate` 做任务分段 | EasyNav 负责普通路段。分段任务可调用独立穿洞节点，由 C++ 内核接管 | `twist_mux` 在两路速度中选一路，默认发到 `cmd_vel` |
| [tunnel_nav.launch.py](../src/tunnel_nav_ros/launch/tunnel_nav.launch.py) | 单洞动作或任务管理器 | 启动独立穿洞节点，可选任务管理器和仲裁器。普通接近动作的服务端需要外部提供 | 默认也启用 `twist_mux`，被综合启动包含时关闭内层仲裁 |

**例子**　同一个终点，如果在综合启动中直接发给 `/navigate_to_pose`，桥会让 EasyNav 自己规划。发给 `/tunnel_nav/navigate` 时，Python 任务管理器先判断起终点连线是否穿过一个通道的两端开口。后者才会主动发起单洞动作。RMUL 仿真启动没有创建这个任务管理器，也没有启动 `tunnel_nav_node`。因此看不到穿洞状态话题时，应先确认该节点是否属于本次启动。

## 2 · 四个包如何配合

| 功能包 | 负责的数据和行为 | 与其他包的联系 |
| --- | --- | --- |
| [tunnel_nav_msgs](../src/tunnel_nav_msgs/) | 定义两个消息、一个服务、一个动作，构建时由 rosidl 生成不同语言的类型支持 | `tunnel_nav_ros` 的动作客户端、服务端和发布器使用这些类型。本包没有手写 .cpp |
| [tunnel_nav_core](../src/tunnel_nav_core/) | C++17 静态库，输入二维地图、洞口、位姿及约束，输出路径、走廊、定时轨迹和跟踪速度 | `tunnel_nav_node` 直接链接它。它使用自有几何类型，能脱离 ROS 跑测试 |
| [easynav_tunnel](../src/easynav_tunnel/) | 给 EasyNav 提供定位、地图过滤、路径规划和全向控制四类插件 | 运行时由 EasyNav 按插件 XML 和 YAML 装载。插件通过 NavState 传递数据，不调用 `TunnelPlanner` 或 `TunnelTracker` |
| [tunnel_nav_ros](../src/tunnel_nav_ros/) | 提供启动、地图和配置，托管 ROS 动作、服务、定时器、速度仲裁及仿真适配 | 编译时连接内核和接口包，运行时启动外部 EasyNav 进程并选择插件 |

### 两种容易混淆的“连接”

`tunnel_nav_node` 调 `planner_.planThroughTunnel()` 是同一进程里的 C++ 函数调用。`MissionWorker` 调 `call_tunnel()` 则要发 ROS 动作目标，等待接收、反馈和结果。前者看调用栈，后者看动作名、服务端和目标句柄。EasyNav 的 `state.set("path", ...)` 又是进程内共享状态更新，不能仅凭键名断定存在同名 ROS 话题。

```mermaid
flowchart TD
  U["任务目标"] --> M["MissionWorker"]
  M -->|"单洞动作"| N["tunnel_nav_node"]
  M -->|"最后一段"| B["NavigateToPose 兼容桥"]
  N -->|"到达门线"| B
  B --> E["EasyNav 系统与插件"]
  N -->|"调用静态库"| P["TunnelPlanner"]
  P -->|"定时轨迹"| T["TunnelTracker"]
  T -->|"由节点发布 cmd_vel_tunnel"| X["twist_mux"]
  E -->|"cmd_vel_nav"| X
  X -->|"默认输出"| V["cmd_vel"]
```

图示对应综合启动。`tunnel_nav_msgs` 定义图中单洞动作及状态的格式。RMUL 使用下节所述的单路输出，跳过图中的任务管理器、独立穿洞节点和仲裁器。

## 3 · RMUL 路线，按数据顺序读 easynav_tunnel 的 6 个 .cpp

### 3.1 位姿从哪里来

[tf_localizer.cpp](../src/easynav_tunnel/src/tf_localizer.cpp) 的 `on_initialize()` 建立 TF 缓存和监听器。`update_rt()` 读取 `tf_info`，缺省采用 `map` 和 `chassis`，查询最新变换，把平移和四元数复制到 Odometry 的 pose，写入 `robot_pose`。查询失败时本轮不会写入新估计，也不会凭空填入原点。此插件没有积分轮速，消息类型虽然叫 Odometry，代码这里只填写位姿相关字段。

在 RMUL 中，[mujoco_planar_twist.py](../src/tunnel_nav_ros/scripts/mujoco_planar_twist.py) 先把仿真世界系平移速度转为车体系，结合传感器安装变换得到底盘航向。[rmul_ekf.yaml](../src/tunnel_nav_ros/config/rmul_ekf.yaml) 决定 EKF 采用哪些分量。静态 `map → odom` 与估计的 `odom → chassis` 共同提供插件查询的变换。位置字段存在于输入消息中，不代表 EKF 采用了它。

### 3.2 代价地图怎样表示通道

[bore_mask.cpp](../src/easynav_tunnel/src/bore_mask.cpp) 不依赖 ROS。`parseBores()` 从文本读取端点、宽度等字段，核对长度和宽度。`BoreGrid::cellOf()` 把米换成格索引，`centreOf()` 反算格心。`collectBoreCells()` 先算旋转矩形的轴对齐包围盒，再逐格判断。若入口为 A，单位轴向为 d，格心为 P，则点积给出沿轴距离，二维叉积给出带符号横偏。这样斜通道也能沿自己的轴线栅格化。

[tunnel_costmap_filter.cpp](../src/easynav_tunnel/src/tunnel_costmap_filter.cpp) 把上述几何结果写到 EasyNav 的 `map`。`maskMatches()` 比较尺寸、原点与分辨率，几何变化才重建缓存。`costAtLateral()` 将中心带以外的横向距离归一化为 u，使用 `axis + (edge - axis) × u²`。以 RMUL 的 0 和 160 为例，u 为 0.5 时目标代价为 40。`update()` 还会依据配置保留已有高代价格，最后调用 `touch()` 通知地图发生变化。配置的过滤顺序会影响规划器最终读到的值。

[test_bore_mask.cpp](../src/easynav_tunnel/test/test_bore_mask.cpp) 验证解析、错误输入、格心换算、重绘范围和场地尺寸。无参数执行内置样例，附加隧道表路径才进入 `testRepoFile()`。这些断言不覆盖插件被 EasyNav 加载后的实时行为。

### 3.3 路径从哪里来

[straight_costmap_planner.cpp](../src/easynav_tunnel/src/straight_costmap_planner.cpp) 继承 EasyNav 的 `CostmapPlanner`。`update()` 读取 `goals`、`robot_pose`、`map`。满足连续重规划和坐标系等条件时，它尝试连接当前位置与首个目标。

1. `clearSegment()` 每隔至多半个栅格采样，要求沿途为 `FREE_SPACE`。斜跨栅格时还检查两侧相邻格。因此即使没有致命障碍，非零膨胀代价也可能让直连失败。
2. 对同一目标，先求当前位置在旧线段上的垂足。距离不超过 0.30 m 且返回原线与剩余段均可直连时，保持旧起点，避免路径随测量误差摆动。
3. 直连可用时按不超过 0.10 m 的间距生成路径，保留末端目标姿态，写入 `path`。直连条件不满足时 `fallback()` 调用父类。非有限的目标距离会清空路径。此处的父类与本仓库 `astar.cpp` 属于不同实现。

### 3.4 从路径到全向速度

[omni_pursuit_controller.cpp](../src/easynav_tunnel/src/omni_pursuit_controller.cpp) 是 RMUL 跟踪主入口。第一次阅读可直接从第 274 行 `update_rt()` 开始，再回看初始化参数。

| 行段 | 这段代码回答的问题 |
| --- | --- |
| 66–177 | 从插件参数和 `robot_limits` 读出前视、速度、朝向等约束。只有控制器自己配置了隧道表，它才有通道几何可用 |
| 180–272 | `stop()`、`holdPosition()` 处理平移停止与驻留朝向。最近点和前视点函数把整条路径缩成一个局部跟踪目标 |
| 274–353 | 判断任务、位姿、路径和终点容差。持续自旋或加载通道表时还检查位姿时间。驻留时平移为零，角速度取决于模式和位置 |
| 354–419 | 把上次速度转入当前车体系，沿路径选前视点。将车、目标和路径点投影到通道轴，区分从附近经过与实际穿行 |
| 420–495 | 确定穿行方向和参考朝向，估计旋转时的投影宽度与横向停止位置，再将前视点投到中心线 |
| 496–549 | 处理终点减速与通道横向纠偏，把地图系速度旋转到车体系。两轴共用缩放比例，保持平移方向 |
| 550–602 | 选择朝向控制策略，限制每周期平移和旋转变化，将命令写入 `cmd_vel`。启动文件把控制节点输出重映射到 `cmd_vel_nav` |

**坐标例子**　车头朝地图 +Y，即航向 π/2。要向地图 +X 平移 1 m/s，车体系纵向分量为 0，横向分量为 −1 m/s。这里负号表示向车体右侧移动。仅观察 `linear.x` 会误判机器人没有平移。`angular.z` 表示绕竖轴的角速度，单位 rad/s。

RMUL 中 [fold_velocity_guard.py](../src/tunnel_nav_ros/scripts/fold_velocity_guard.py) 接收 `cmd_vel_nav`，结合仿真状态决定输出当前命令还是零速度。可选的 Foxglove relay 只转发地图。`nav2_bridge_main` 负责动作协议转换，规划和控制均由 EasyNav 承担。

## 4 · 综合路线，读 tunnel_nav_ros 的 1 个 .cpp

### 4.1 谁决定穿哪条洞

[tunnel_mission_manager.py](../src/tunnel_nav_ros/scripts/tunnel_mission_manager.py) 的 `TunnelMissionManager` 暴露 `/tunnel_nav/navigate`。`MissionClientNode` 使用独立执行器处理下游动作与 TF，使任务工作线程等待结果时仍能收到回调。`MissionWorker.run()` 获取当前位置，然后执行以下步骤。

1. `find_crossing()` 将每个开口表示为垂直洞轴、长度等于洞宽的线段。起点到目标的直线必须与两个开口都相交。先遇到 B 端表示反向。候选有多个时，取最先相交的通道。指定 `force_tunnel_id` 时另按起终点在轴向中点的两侧判断。
2. `call_tunnel()` 发起一次穿洞，等待结果或取消。成功后重新查位姿，再计算下一段。默认最多检查六段。普通筛选分支遇到单向通道的逆行请求时只记警告，不能把该警告当成已经剔除候选。
3. 没有下一条通道或达到段数上限后，`call_nav2()` 请求最终目标。函数名来自旧架构，实际服务端由启动方式决定。任何一段失败都有相应的结果和状态信息。

**这是一种几何筛选。** 它检查起终点直线，没有先向全局规划器索取绕障路径。因此弯路经过通道但直线不经过时，两者的判断可能不同。

### 4.2 穿洞节点的状态机

[tunnel_nav_node.cpp](../src/tunnel_nav_ros/src/tunnel_nav_node.cpp) 中，构造函数读取配置、加载地图、创建发布器与回调。`goalAccepted()` 拒绝未知通道和重叠任务。`startTraverse()` 根据方向选择入口，调用内核 `gateLeadIn()`，将接管点放在洞口外的轴线延长线上。`tick()` 在墙钟定时器中推进状态，配置默认 50 Hz，约每 20 ms 调用一次。

| 阶段 | 入口函数 | 进入下一阶段的依据 |
| --- | --- | --- |
| IDLE | `goalAccepted`、`startTraverse` | 选定通道并算出接管点 |
| APPROACH | `tickApproach` | 以当前位置到接管点的距离、正向和反向中较小的角差判断是否到达。下游动作报告成功后仍检查实际位姿 |
| FOLDING | `beginFolding`、`tickFolding` | 处理通行姿态和反馈，满足条件后刷新计划。不满足要求时可中止 |
| GATE | `replan`、`tickGate` | 计划需成功且足够新，车速满足条件。位姿偏离过多时退回 APPROACH |
| TRANSIT | `commit`、`tickTransit` | 将轨迹装入跟踪器，每周期更新速度。丢失位姿或误差越限会中止。跟踪结束进入出口阶段 |
| EXIT | `beginUnfold`、`tickExit` | 出口阶段满足结束条件或等待超时后返回结果并复位 |
| ABORTED | `abort` | 取消接近目标、发送停止命令、记录失败原因并处理动作结果 |

`navOptions()` 通过请求代次区分新旧异步应答。`publishStatus()` 报告节点状态，只有在 TRANSIT 且动作活跃时才发送对应的动作反馈。`pathMsg()` 和 `corridorMarkers()` 分别把轨迹和走廊转换为可视化数据。轨迹话题给出空间位姿序列，完整的速度、弧长和时间信息仍保留在内核对象中。

### 4.3 两路速度如何合成一个输出

[twist_mux.yaml](../src/tunnel_nav_ros/config/twist_mux.yaml) 将 `cmd_vel_nav` 的优先级设为 10，`cmd_vel_tunnel` 为 100。`tunnel_lock` 的优先级介于两者之间。独立节点在等待和出口阶段也会持续发布零速度。因此看到一条非零的普通导航命令，仍不能推断最终输出非零。仲裁器选择一条输入，不对两条速度做相加或平均。

综合启动的 `driver_frame` 为空时，仲裁输出直接重映射到 `cmd_vel`。指定该参数后改为 `cmd_vel_selected`，由 [chassis_velocity_output.py](../src/tunnel_nav_ros/scripts/chassis_velocity_output.py) 按 TF 旋转平移向量、保留角速度并发布 `cmd_vel`。[fake_plant.py](../src/tunnel_nav_ros/scripts/fake_plant.py) 供离线调试，用简化运动学积分模拟反馈，不能替代具备接触和惯性的仿真。

## 5 · tunnel_nav_core 的 10 个 .cpp

先区分四个对象。`OccupancyGrid` 回答栅格的占据状态。`Esdf` 回答离障碍多远。`path` 是有顺序的平面点列。`Trajectory` 进一步给各点分配时间、速度、航向和曲率。`TunnelTracker` 消费最后一种对象。

### 5.1 从地图到可走的线

**[occupancy_map.cpp](../src/tunnel_nav_core/src/occupancy_map.cpp)**　`load()` 解析地图 YAML，解析相对图像路径和占据阈值。PGM 图像从上往下存行，栅格从下往上计数，因此读入时需要翻转行序。`distanceTransform2D()` 将二维问题拆成按列和按行的两次一维平方距离变换。`Esdf::build()` 以占据格为零距离种子，开平方后乘分辨率得到米，并截断到指定上限。`atCell()` 查整格，`at()` 在格心之间做双线性插值。这里保存的是非负障碍距离，不能由符号推断障碍内部深度。

**[astar.cpp](../src/tunnel_nav_core/src/astar.cpp)**　`snapToFree()` 先尝试使用原始起终点，否则在局部寻找满足净空的栅格。`astarSearch()` 用优先队列维护候选，`gscore` 存累计代价，`parent` 存前驱，`closed` 标记已扩展格。斜向一步还要检查两侧格，避免切过障碍角。离墙过近直接判不可走，可走格中再对靠墙路线增加代价。到达目标后沿前驱逆向回溯，翻转得到正向路径。调用者可以从 `reason` 区分无有效端点、超出扩展预算和没有路径。

**[path.cpp](../src/tunnel_nav_core/src/path.cpp)**　提供几何工具。`segmentFree()` 沿线段采样，`footprintFree()` 按车身姿态检查矩形四角、四条边中点及中心。`shortcutPath()` 尝试跳过多余折点，`removeSpikes()` 处理折返，`roundCorners()` 生成圆弧。`appendHermite()` 用两端位置和切向连接接近段，`appendStraight()` 沿轴线补点。`buildCorridor()` 沿弧长摆放相互重叠的有向矩形，根据附近距离场收缩半宽。矩形用于描述可用空间，最终仍需检查车体外廓。

### 5.2 谁把这些算法串起来

**[planner.cpp](../src/tunnel_nav_core/src/planner.cpp)**　主线函数 `TunnelPlanner::planThroughTunnel()` 输入起始位姿、通道定义、方向和出口参数，返回 `PlanResult`。按下面五处读，可以定位失败出现在哪一步。

| 行段 | 处理 | 为什么需要 |
| --- | --- | --- |
| 72–110 | 用洞宽一半和洞中点距离场的较小值估计可用半宽，再按入口外的空地计算引入距离 | 标称洞宽与栅格图可能不一致，固定接管点也可能落在墙后 |
| 120–167 | 距门线超过 0.6 m 时尝试不同净空的 A*，邻近门线时直接以门线起步 | 把很小的停车误差留给跟踪器，避免造出突兀的短折线 |
| 169–233 | 拼接入口曲线、洞内直线和出口延伸，清理折点并检查走廊覆盖两端 | 引入段要顺滑，洞内的参考线要稳定 |
| 235–281 | 选择起始航向过渡，调用 `buildTrajectory()` | 全向车的车头方向允许与移动方向不同 |
| 283–330 | 每隔一个采样点做外廓检查，汇总间隙、轨迹和耗时 | 路径中心可通行仍可能发生车身边缘接近障碍的情况 |

**净空例子**　假设洞宽 0.75 m，车体半宽 0.33 m，附加间隙 0.02 m，且中点距离场至少为 0.375 m。几何上每侧余 0.045 m，扣除附加间隙后只剩 0.025 m。代码的 `lateral_budget` 取可用半宽减车体半宽，和扣减后的数值含义不同。这是二维示例，不能推出竖向净空、实车通过性或连续轨迹无碰撞。

### 5.3 从空间路径到每周期命令

**[timing.cpp](../src/tunnel_nav_core/src/timing.cpp)**　`buildTrajectory()` 等距离重采样并估计曲率。利用 `横向加速度 = 速度² × |曲率|` 计算弯道限速，直线段仍受最高速度限制。正向扫描看从上一点能加速到多少，反向扫描看是否来得及减速。三轮窗口平滑后恢复边界和加减速约束。积分各段时间，再按时间插值输出轨迹点。航向使用前视弦方向并展开跨越 ±π 的角差，避免相邻点产生整圈跳变。

**[min_snap.cpp](../src/tunnel_nav_core/src/min_snap.cpp)**　实验性多项式方案。`basis()` 与 `derivBasis()` 给出五次多项式及其导数基。`segmentSnapCost()` 建立位置四阶导数平方的积分代价。`minSnapTrajectory()` 估计段长与时长，把节点位置及内部速度、加速度、三阶导数连续性写入 KKT 方程，对 x 和 y 分别用 `solveDense()` 求解，再定时采样。基准程序会调用它。当前 `planThroughTunnel()` 使用 `profile`，没有在这里切换到最小 snap 后端。

**[tracker.cpp](../src/tunnel_nav_core/src/tracker.cpp)**　`setTrajectory()` 清空上一次执行状态，`reset()` 从实际位姿估计初始弧长。`update()` 在上次进度附近寻找最近采样点，使进度单调不减，按该弧长取得参考点。以路径切向为前、左法向为正，投影位置误差得到横偏。横偏为正时，负比例项把车向右拉回，微分项抑制过快变化。地图系合速度再投影到车头和车体左向。角速度由参考角速度叠加航向负反馈得到。剩余距离低于 0.03 m 时标记完成并清零命令。

**“锁轨迹”锁定的是参考轨迹。** 实际命令仍随测得的位姿变化。`body_vel` 参数在 `update()` 末尾被显式忽略，门线检查仍会读取实测速度，两处用途不同。

### 5.4 用来验证上述代码的三个程序

| 源码 | 看什么 |
| --- | --- |
| [test_core.cpp](../src/tunnel_nav_core/test/test_core.cpp) | `simulate()` 用带滞后的简化底盘模型执行闭环。`main()` 覆盖地图、南北通道、被挡入口、门线偏差、轨迹连续性和噪声场景 |
| [bench_core.cpp](../src/tunnel_nav_core/bench/bench_core.cpp) | 分组测量建图、门线规划、随机起点、时间分配、单步跟踪和实验后端。读耗时时也要看成功样本数量 |
| [tunnel_nav_cli.cpp](../src/tunnel_nav_core/tools/tunnel_nav_cli.cpp) | 解析 `--map`、`--start`、`--tunnel` 等参数，执行单次规划，可做简化仿真并把轨迹写到 CSV。`--tunnel` 后接四个端点坐标 |

## 6 · tunnel_nav_msgs 的四份接口

| 接口文件 | 上游与下游 | 读字段时留意 |
| --- | --- | --- |
| [TunnelInfo.msg](../src/tunnel_nav_msgs/msg/TunnelInfo.msg) | 描述一条通道的几何与属性 | 本节点直接读 YAML 构造内部 `TunnelSpec`，定义了消息不代表一定发布该消息 |
| [TunnelStatus.msg](../src/tunnel_nav_msgs/msg/TunnelStatus.msg) | `publishStatus()` → `/tunnel_nav/status` | `progress` 为归一化进度，`remaining` 单位为米，`speed` 来源于参考速度 |
| [PlanTunnel.srv](../src/tunnel_nav_msgs/srv/PlanTunnel.srv) | `/tunnel_nav/plan_tunnel` → `planService()` | 只返回路径与统计。`use_current_pose=false` 时使用零位姿，请求没有自定义起点字段 |
| [TunnelTraverse.action](../src/tunnel_nav_msgs/action/TunnelTraverse.action) | `/tunnel_nav/traverse_tunnel` → 穿洞状态机 | 依次定义目标、结果、反馈。比例未填时按 1.0 处理，当前实现把正请求限制在 0.3–1.0，原接口旁注写的是 0.5–1.0 |

## 7 · 头文件和配置索引

内核 `include/tunnel_nav_core/` 下的 `types.hpp` 定义向量、位姿、走廊、请求和结果。`trajectory.hpp` 实现按时间或弧长查找、插值和局部投影。`yaml_lite.hpp` 解析有限的 YAML 语法。其余七个头文件与同名算法实现对应。EasyNav 的三个头文件分别声明通道几何、地图过滤器和控制器。直连规划器与 TF 定位器的类定义就在各自 .cpp 中。

| 参数文件 | 定位 | 地图和规划 | 朝向 |
| --- | --- | --- | --- |
| [easynav_stack.yaml](../src/tunnel_nav_ros/config/easynav_stack.yaml) | AMCL | 障碍、膨胀、通道重绘，标准 CostmapPlanner | spin |
| [easynav_navatrm.yaml](../src/tunnel_nav_ros/config/easynav_navatrm.yaml) | 外部 TF | 普通规划封闭有顶通道，标准 CostmapPlanner，配合独立穿洞节点 | path |
| [easynav_rmul.yaml](../src/tunnel_nav_ros/config/easynav_rmul.yaml) | 外部 TF | 从外部包 `tunnel_infantry_sim` 加载 RMUL 地图，膨胀后处理通道，优先直连 | spin，开启持续自旋 |

综合启动的 `map_yaml` 和 `tunnels_yaml` 传给穿洞子系统，EasyNav 的地图和通道文件由 `stack_params` 内的配置单独决定。两端路径需要分别核对。独立节点的参数见 [tunnel_nav.param.yaml](../src/tunnel_nav_ros/config/tunnel_nav.param.yaml)。RMUL 的几何条件见 [仿真验收记录](RMUL_EASYNAV_MUJOCO.md)，其中抬高顶板的仿真结果不能代表原尺寸场地。

## 8 · 读代码时值得核对的细节

- `planner.cpp` 中名为 `max_jerk` 的统计实际取相邻抽样点速度差绝对值除以时间差，量纲为 m/s²。它不能证明加加速度上限得到了验证。
- `s_entry` 计算后以 `(void)s_entry` 结束，当前函数没有用它对入口施加额外限速。`timing.cpp` 采用平滑和加减速扫描，不能由参数名称推断已经施加严格的加加速度约束。
- `TunnelStatus` 与 `TunnelTraverse` 的反馈频率和阶段范围不同。任务管理器另发 `tunnel_nav/mission_status`，其中的阶段名称属于更上层任务。
- `tools/chassis/receiver.cpp` 位于四个功能包以外，是独立的离线接收验证工具，本次功能包清单不将它计入 17 个实现文件。

## 9 · 本次注释与验证范围

本次对四个包内 17 个 .cpp、13 个 .hpp、8 个 Python 文件和 4 个接口定义增加行尾中文说明。保留原行号、原注释、文档字符串和 ROS 接口段分隔符。重复语句按所在算法阶段和语句作用批量注释，关键公式另作解释。原有英文说明与实现不一致时，以实现为准。未修改配置、构建规则、生成代码和包外工具。

已在独立构建目录使用 ROS 2 Jazzy 和工作区自带的 EasyNav 依赖编译四个包。内核 selftest、test_bore_mask 以及附加仓库隧道表的掩膜检查均通过。默认 EasyNav 配置离线检查通过 47 项，提示 recovery_node 未配置。验证未启动 MuJoCo 或实车。
