# 架构与决策记录

## 1. 为什么是"承诺式"（committed）而不是"边看边绕"

0.75 m 洞、0.66 m 车 ⇒ 单侧 4.5 cm。这个余量小于任何在线局部规划器的横向抖动：
Nav2 MPPI 在 `v=2 m/s`、控制周期 20 ms 下的采样抖动就是厘米级，加上定位延迟 100–200 ms，
"看到洞壁再修"在物理上来不及。所以把动作拆成两段：

1. **入洞前（可反悔）**：在门线（洞前 2.9 m）用现有 Nav2 把位姿收敛到"对准 + 低速"，
   这里所有条件都可检查、可放弃；
2. **入洞后（不可反悔）**：锁定一条已经过 footprint 逐点校验的轨迹，只做前馈 + 小增益横向修正，
   任何超限（横向 > 0.13 m、航向 > 0.4 rad、跟踪器报 abort）立即以 4.5 m/s² 刹停并上报，
   **不再重新规划**（洞里重规划意味着横向跳变，必撞）。

这和 TDT 的"先走廊再轨trajectory"是一个思路，区别是：走廊与轨迹在**承诺点之前**就算完并校验完，
洞里只跑一个 0.3 µs 的跟踪器。

## 2. 内核模块与数据流

```
map.yaml/pgm ──► OccupancyGrid ──► Esdf (精确 EDT)
                     │                 │
start, tunnel ──► A*(clearance-cost) ──► 接近段 ──┐
                                                  ├─► Hermite 入洞 ─► 直洞 ─► 出洞 lead
                                                  │
                              removeSpikes / smoothPath(pin=3) / roundCorners
                                                  │
                                            buildCorridor（沿弧长布盒，盒高=窗口内最小间隙）
                                                  │
                                            buildTrajectory（曲率限速 + 前后向 pass + jerk 平滑）
                                                  │
                                            footprint 逐点校验（不通过就拒绝）
                                                  │
                                            TunnelTracker（承诺段 50 Hz）
```

### 2.1 地图与 ESDF
- 按 map_server 语义读 `trinary`：`p = (255 - v*255/maxval)/255`，`occupied > 0.65`、`free < 0.25`、其余 unknown。
- **PGM 行序是自顶向下**，写入数组时必须 `y = h-1-row`，否则整张图上下镜像（我们踩过：镜像后南北两洞对称，测试"碰巧通过"，规划却跑到反方向）。
- ESDF 用 Felzenszwalb 精确距离变换（两遍一维抛物线包络），`at()` 做**双线性插值**（5 cm 栅格直接取整格会把 0.75 m 洞量化掉 1–2 cm）。

### 2.2 A*（只在接近段用）
- 8 邻接、禁止切角、代价 `1 + w·(r-d)/r`（`w=0.5, r=0.10`），可通行判据 `esdf ≥ min_clearance`。
- 三档间隙重试：`0.35 → 0.23 → 0.13`（= 半宽+余量、0.7×半宽、0.4×半宽）。先要宽路，实在没有才收窄。
- **起点钩子**：栅格搜索在起点会留一个反向尖刺（先往东北再往西南），必须 `removeSpikes` 掉，否则轨迹第一帧就 90° 转向。

### 2.3 几何整形（顺序很重要）
1. `removeSpikes`：删掉反向尖刺（角度 > 110° 的折返）；
2. `smoothPath(pin = 3)`：Laplacian 橡皮筋，**头部至少钉住 3 点**。只钉 0 点时头部会被拉成钩子，这就是我们最早 `wz` 爆到 6.76 rad/s 的根因；
3. `appendHermite(handle 0.55 m)`：从门线位姿三次贝塞尔切入洞口，保证入洞瞬间航向贴着洞轴；
4. `roundCorners(r = max(0.6, 2·half_width))`：把门线附近的折角换成切向圆弧（`t ≤ 0.45·min(邻边)`）；
5. `buildCorridor`：沿弧长每 ~0.42 m 放一个盒，`hh = 窗口内最小 esdf`，角点用**占据栅格**判（不是 esdf 阈值，否则 0.375 的地方必然判死）。

### 2.4 时间分配（profile 后端）
```
κ(s) ← 航向差分（窗口 ±max(10 cm, 3·ds)），clamp ±20
v(s) ← min(v_max, sqrt(a_lat/|κ|))
前向 pass: v[i] ≤ sqrt(v[i-1]² + 2·a_long·ds)
后向 pass: v[i] ≤ sqrt(v[i+1]² + 2·a_decel·ds)
3 轮 5 cm 滑动平均 + 重跑约束（jerk 平滑）
t(s) = ∫ ds/v，再按 dt 重采样
```
- **航向剖面与行进解耦**：全向底盘不必头朝行进方向。`yaw(s)` 从 `start.yaw` 用 smoothstep 过渡到切线方向，
  对齐长度 `yaw_align = max(lead_in+0.5, 1.6·失准角)`，`yaw_rate` 由最终 yaw 差分并 clamp 到 3 rad/s。
  否则"起点朝北、洞在东"会生成一个 180° 的发夹。
- **为什么不用 min_snap**：TDT 实测均值 1.3–3.9 ms、尾延迟 126 ms（每次 solve 新建 OSQP solver、无热启动）。
  在 2.9 m 直洞里五次多项式的收益 ≈ 0，而 126 ms 的抖动会直接吃掉门线窗口。`min_snap` 保留为可选后端
  （`MinSnapParams`），规划器发现它不可用就回退。

### 2.5 跟踪器
```
s   ← 轨迹局部投影（每周期最多倒退 5 cm，前跳 ≤ max(0.5, 3·dt·v)）   // 防跳段
e   ← (p - ref)·left - bias                                        // 横向误差
e_dot ← 低通(e 差分)
限制 ← lat_abort · max(ramp, 0.35),  ramp = s/0.6                  // 洞口附近限制更严
v_ref ← ref.v · scale，且 ≤ sqrt(2·brake·s_remaining)              // 终点必停
v_world = tangent·v_ref + left·clamp(-kp_lat·e - kd_lat·e_dot)
(vx, vy) = R(-yaw_robot)·v_world                                   // 航向误差自然被补偿
wz = ref.yaw_rate + kp_yaw·clamp(e_yaw, ±0.4)
```
- `v_world` 直接表达成底盘系速度（全向底盘），所以"头没转过来"不影响横向修正；`wz` 只做航向对齐。
- 洞口 0.6 m 内横向限制按比例收紧，避免入洞瞬间用满 4.5 cm 余量。

## 3. 状态机（tunnel_nav_node）

| 状态 | 进入条件 | 动作 | 退出条件 |
| --- | --- | --- | --- |
| IDLE | — | 停车 | 收到 action goal |
| APPROACH | goal 接受 | 用 Nav2 去门线（2.0+0.35·v_max = 2.9 m） | 距门线 < 0.30 m 且航向误差 < 0.25 rad |
| FOLDING | 到位 | 发 `/gimbal_fold/cmd_pos = fold_angle`（净高 ≥ 车高则跳过） | 折叠状态到位或 3 s 超时 |
| GATE | 折叠完成 | 规划 → 0.5 s 周期刷新 → 校验（成功率、`plan_age < 0.6 s`、车速 < 1.2 m/s、位姿未漂） | 四条同时满足 ⇒ 锁定 |
| TRANSIT | 锁定 | 50 Hz 发布 `cmd_vel`；监控横向/航向/abort | 轨迹跑完 ⇒ EXIT；超限 ⇒ 刹停 + abort |
| EXIT | 跑完 | 停车、回折 0、上报 result | 折叠回位或超时 ⇒ IDLE |
| ABORTED | 任意超限 | 停车、回折、`abort(result)` 带原因 | 新 goal |

ABORT 一定**先回折**：车停在洞里还折着，云台会顶住洞顶。

## 4. 与 Nav2 的边界

- Nav2 负责：定位（AMCL 或 point_lio）、全局路径（到门线为止）、恢复行为、代价地图。
- 本节点负责：门线收敛判定、折叠、洞内轨迹、出洞交还。
- 不引入 Nav2 插件的原因：commit 语义跨 planner/controller/BT 三层，插件化后"什么时候锁、锁哪一个"
  会散落在三个生命周期里，无法在 1–2 s 内保证一致。
- 不用 Nav2 的 `FollowPath` 跑洞内轨迹的原因：MPPI/PP 在 0.375 m 半宽里仍会为避障做横向采样，
  而洞内**唯一正确策略是不避障**（任何避障动作都是撞墙）。
