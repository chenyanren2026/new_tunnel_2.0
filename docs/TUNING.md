# 调参手册

## 1. 参数的物理含义

| 参数 | 默认 | 什么时候改 |
| --- | --- | --- |
| `footprint_half_width` | 0.33 | 换车/换折叠姿态。**必须 ≤ (洞宽 − 2×余量)/2**，0.75 m 洞即 ≤ 0.355 |
| `footprint_half_length` | 0.30 | 同上（纵向） |
| `safety_margin` | 0.02 | 不建议低于 0.01；这是校验用的硬余量 |
| `v_max` | 2.5 | 提速先改这里，再用 `speed_scale` 做现场降级 |
| `a_lat_max` | 4.0 | 洞内是直线，几乎用不到；弯道多的场地降到 3.0 更稳 |
| `a_decel_max` | 4.5 | 与轮胎/电机能力一致；`lat_abort` 触发的刹停距离 = v²/(2a) |
| `jerk_max` | 25 | 越大越"冲"，越小越平顺但会拉长时长 |
| `corridor_box_max_half` | 0.45 | 洞外走廊的最大半宽；洞内由实测间隙自动压到 0.375 |
| `kp_lat / kd_lat` | 6.0 / 2.0 | 横向收敛。振荡就减 `kp_lat`，拖尾就加 `kd_lat` |
| `kp_yaw` | 2.0 | 航向对齐。洞内希望它小（别为了转头吃横向余量） |
| `lateral_abort` | 0.13 | **安全线**，不要为了"能过"而放大；0.75 m 洞的物理上限是 0.075 |
| `gate_tolerance` / `gate_yaw_tolerance` | 0.30 m / 0.25 rad | 门线判定。松一点更容易进 GATE，但入洞初始误差更大 |
| `plan_refresh` / `max_plan_age` | 0.5 s / 0.6 s | 门线等待时刷新轨迹的节奏；`max_plan_age` 必须 > `plan_refresh` |
| `fold_timeout` | 3.0 s | 折叠机构慢就加；但别超过 4 s，否则车在门线停太久 |
| `exit_lead` | 3.0 m | 出洞后走多远再交回 Nav2；场地窄就减到 1.5 |

## 2. 常见现象 → 调什么

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 一直 `APPROACH` 不进门线 | Nav2 到不了门线 / 门线被占 | 看 `/tunnel_nav/status.message`；把 `gate_tolerance` 放到 0.4 或用 `plan_tunnel` 先看路径 |
| 进 GATE 后立刻 `cannot plan through the bore` | 门线位姿离洞轴太远（>0.3 m） | 收紧 `gate_tolerance`，或让 Nav2 的 goal 就是门线点 |
| 入洞瞬间 `lateral error ... exceeded` | 入洞速度太高或初始横向偏差大 | 降 `speed_scale`、把 `lateral_abort` 之内的 ramp 拉长（`tracker.cpp` 里 `ramp = s/0.6`） |
| `wz` 打到 3 rad/s | 起点航向与洞轴差太多 | 门线航向容差 `gate_yaw_tolerance` 收紧到 0.15 |
| 洞内画龙 | `kp_lat` 过高或 `kd_lat` 过低 | 6.0/2.0 → 4.5/2.5 |
| 出洞后冲太远 | `exit_lead` 太大 | 3.0 → 1.5，同时确认调用方及时发新 goal |
| 车停在洞里且折着 | 不该发生：abort 一定回折 | 检查 `/gimbal_fold/cmd_pos` 是否被别的节点覆盖 |

## 3. 想提高"从任意位置规划"的成功率（repair loop）

`src/tunnel_nav_core/src/planner.cpp` 的第 2–5 段（Hermite → 圆角 → 走廊 → 时间分配 → 校验）
可以包一层重试：

```cpp
for (int variant = 0; variant < 3; ++variant) {
  const double handle   = (variant == 2) ? 0.80 : 0.55;      // 更长的入洞贝塞尔
  const double corner_r = (variant == 0) ? std::max(0.6, 2.0 * params_.half_width)
                        : (variant == 1) ? 0.45 : 0.0;      // 关掉圆角
  ... 组装 → buildCorridor → buildTrajectory → 校验 ...
  if (ok) break;
}
```

单次成本 0.3–4 ms，失败才会叠加；对我们"承诺段永远从门线规划"的场景不需要，
所以默认没启用（`README.md` 的"已知限制"第 2 条）。

## 4. 换地图/换场地

1. `tools/extract_tunnels.py` 扫新地图，输出候选墙对 + 标注图；
2. 用 `tools/analyze_map.py` 看 clearance 分位，确认最窄处；
3. 把结果写进 `src/tunnel_nav_ros/config/tunnels.yaml`（`x0,y0,x1,y1,width,clearance,fold_angle`）；
4. 用 STL 复核净高（`docs/TUNNELS.md` 的脚本思路），**不要相信规则手册的名义值**；
5. 跑 `tunnel_nav_cli` 或 `plan_tunnel` 服务，把 4 条洞都规划一遍看 RViz。
