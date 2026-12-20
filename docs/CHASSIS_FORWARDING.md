# EasyNav 实车底盘命令核查

**验收边界**　2026-12-13 在 ROS 2 Jazzy 下通过启动配置展开、速度输出回调、发送端打包、接收端解包及底盘目标速度的离线检查。测试中没有加载电机硬件。当前环境禁止创建 IPv4 UDP 套接字，ROS 跨进程传输、UDP 实传、实际轮速及里程计反馈尚未验收。

## 从控制器到全向轮

| 位置 | 实车约定与证据 |
| --- | --- |
| EasyNav | `easynav_navatrm.yaml` 的机器人帧与足迹帧均为 `chassis`。全向控制器在车体系算出前向 x、左向 y（m/s）和绕 z 的角速度（rad/s），横移上限 0.8 m/s。普通 `Twist` 从 `cmd_vel` 重映射至 `cmd_vel_nav`。 |
| TDT 和仲裁 | `tunnel_nav.param.yaml` 以 `chassis` 为基座，输出 `cmd_vel_tunnel`。显式指定该文件，避免继承上层 Nav2 的同名 `params_file`。mux 优先级为洞内 100、洞外 10，输出 `cmd_vel_selected`。EasyNav 分支不加载 Nav2 的 `fake_vel_transform`。 |
| 唯一出口 | `chassis_velocity_output.py` 在实车入口使用非空的 `driver_frame=chassis`，保留三轴和 0.25 s 断流停车。仿真入口仍按 TF 将平移旋转至 `gimbal_yaw`。两个入口均保持角速度符号。话题使用相对名称，节点应在同一机器人命名空间。 |
| navATRM | `autopilot_server` 订阅 `cmd_vel`。原逻辑默认 2 rad/s，最近一秒的 decision spin 还会覆盖它。实车 EasyNav 模式关闭该订阅并转发完整三轴，零速是有效停车包。旧模式保留原策略和旧报文。 |
| UDP | `config/reality/nav2_params.yaml` 的命令端口为本机 42331，状态回程为 42330。原发送端只发 3 个 double（24 B），当前 reATRM 按 40 B 接收。新模式按接收端 `fields.hpp` 的本机 ABI 对齐，valid 在 0，三轴在 8/16/24，诊断和导航模式在 32/33。该布局只核对了本机 ABI。状态回程未作端到端验证。 |
| reATRM | `AutoPilotComponent` 将有效输入交给控制线程，输出内部接口 `/autopilot/chassis/velocity`。原 `ChassisController` 在平移速度达到 0.001 m/s 后改用默认自旋。新配置在 AUTO_PILOT 下保持输入角速度，平移按模长等比限幅，角速度独立限幅。无有效输入或接收看门狗到期时三轴归零。 |
| 全向轮 | `OmniWheelController` 将 `/chassis/control_velocity` 与轮速反解所得车体速度直接相减，之后才对误差和力矩旋转。这里需要车体坐标，不应提前把车体平移转到云台系。两个斜杠开头的底盘接口均为 RMCS 内部接口。 |

## 复现

源基线为本机 `~/workspace_tunnel/{navATRM,reATRM}` 当前工作树，含未提交的 EasyNav 集成。外部目录只读，修复保存在 `tools/chassis/{navATRM,reATRM}.patch`。构建脚本先检查补丁，再把源码复制到新目录。默认产物在 `build/chassis`，已有产物可直接执行下面的验证。重新构建时给脚本传入新的空闲路径，并同步替换验证命令中的目录。

```bash
# 从 xin_tunnel 根目录首次构建
source install/easynav/setup.bash
bash tools/chassis/build_overlay.sh build/chassis
```

```bash
# 验证已构建的版本
source install/easynav/setup.bash
# 本机另一个工作区提供 xmacro 依赖 rmoss_gz_resources
source ~/workspace/navATRM/install/local_setup.bash
source build/chassis/install/local_setup.bash
export ROS_LOG_DIR="$PWD/build/chassis/log"
python3 tools/chassis/verify.py build/chassis
```

启动检查展开 `rm_navigation_reality_launch.py use_easynav:=true` 的组合与非组合分支，以及独立 `navigation_launch.py` 的仿真分支。它跳过定位和决策，拦截进程启动。本机基础环境缺少已安装的 `decision_maker`，检查时只解析其源码目录。完整 bringup 仍需配齐依赖、匹配场地地图和实车 TF。默认模型为 `simulation_robot`，默认场地为 `rmul_2024`，不能据此认定与 RMUC 2027 实车标定一致。

离线检查用真实发送端打包函数构造字节，按接收端声明解释后调用真实客户端回调和底盘控制器。测试替换网络传输，模拟 AUTO_PILOT 输入，设置云台偏航 90°，检查纯横移、带负横移的转弯、原地旋转、零速、非有限值、限幅及断流。测试限幅为 1 m/s 和 1 rad/s，仅用于断言。

在允许 UDP 的隔离测试环境中可执行以下附加检查。它使用独立命名空间、ROS 域 183 和本机临时 UDP 端口，启动真实 mux、出口、server 和无硬件的接收测试程序，注入竞争 spin 与洞外命令，检查三轴及停止发送后的目标值。

```bash
python3 tools/chassis/verify.py build/chassis --udp
```

## 部署状态

本次构建覆盖 `autopilot_server`、`pb2025_nav_bringup`、`easynav_tunnel` 和 `tunnel_nav_ros`。reATRM 只编译了测试用接收与控制代码。原 `dual-infantry.yaml` 未加载接收组件，因此按该机型派生了候选配置 `build/chassis/reATRM/src/bringup/config/tunnel-easynav.yaml`，保留原配置。实车机型、组件依赖与端口仍需核对。两端必须配套使用，不能把旧 24 B 发送端与当前 40 B 客户端混用。

实车导航总入口为 navATRM 的 `rm_navigation_reality_launch.py`，由 `use_easynav:=true` 同时选择车体系和新的发送模式。默认 `use_robot_state_pub:=true` 才会连带启动 server。若由其他进程提供 server，需要确保只有一个实例并启用 `easynav_chassis`。单独启动 `navigation_launch.py` 没有启动 server。原工作区和在用配置均未替换。

实车验收仍需在受控台架上对齐记录仲裁出口、UDP 接收值、底盘目标和实际反馈，确认不同云台角度下左右方向、转向符号、取消和断流停车均一致。仅有 ROS 话题或目标值通过不能证明轮速和车辆运动正确。
