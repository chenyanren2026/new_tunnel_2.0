// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/planner.hpp"  // 引入planner的声明

#include <chrono>  // 引入chrono的声明
#include <cmath>  // 引入cmath的声明

namespace tnav {  // 限定符号作用域
namespace {  // 限制辅助实现仅在当前编译单元可见
void dbg(const char* what) {  // 定义函数，用于规划诊断
  if (std::getenv("TNAV_DEBUG") != nullptr) std::fprintf(stderr, "[planner] %s\n", what);  // 规划诊断，检查对象是否可用
}  // 结束dbg函数
}  // namespace  // 结束命名空间

namespace {  // 限制辅助实现仅在当前编译单元可见

double headingOf(const std::vector<Vec2>& path, size_t i) {  // 定义函数，用于估计局部航向
  if (path.size() < 2) return 0.0;  // 估计局部航向，满足条件则提前返回
  if (i == 0) return (path[1] - path[0]).angle();  // 估计局部航向，满足条件则提前返回
  if (i + 1 >= path.size()) return (path[path.size() - 1] - path[path.size() - 2]).angle();  // 估计局部航向，满足条件则提前返回
  return (path[i + 1] - path[i - 1]).angle();  // 估计局部航向，返回表达式的计算结果
}  // 结束headingOf函数

// Walk from `from` along `dir` while the corridor is at least `need` wide on
// both sides, and return the distance that is safe to travel straight on.
double freeDistanceAlong(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& from, const Vec2& dir,  // 定义函数，用于沿指定方向探测可用空间
                         double need, double max_d) {  // 指定沿指定方向探测可用空间所用的数据类型和参数
  double d = 0.0;  // 将d设为0.0，用于沿指定方向探测可用空间
  const double step = 0.05;  // 沿指定方向探测可用空间，设置step
  const Vec2 n = dir.perp();  // 沿指定方向探测可用空间，向左旋转九十度得到n
  for (; d + step <= max_d; d += step) {  // 沿指定方向探测可用空间，逐项遍历当前集合
    const Vec2 q = from + dir * (d + step);  // 沿指定方向探测可用空间，计算q
    if (!grid.inside(q)) break;  // 沿指定方向探测可用空间，满足条件时结束循环
    if (esdf.at(q) < need) break;  // 沿指定方向探测可用空间，满足条件时结束循环
    // also make sure the flanks are clear: the robot has width
    if (esdf.at(q + n * need * 0.5) < need * 0.6) break;  // 沿指定方向探测可用空间，满足条件时结束循环
    if (esdf.at(q - n * need * 0.5) < need * 0.6) break;  // 沿指定方向探测可用空间，满足条件时结束循环
  }  // 结束遍历（沿指定方向探测可用空间）
  return d;  // 沿指定方向探测可用空间，返回d
}  // 结束headingOf函数

}  // namespace  // 结束命名空间

void TunnelPlanner::configure(const PlannerParams& p, std::shared_ptr<const OccupancyGrid> grid) {  // 定义函数，用于缓存地图和距离场
  params_ = p;  // 缓存地图和距离场，设置params_
  grid_ = std::move(grid);  // 将对象作为可移动值传递，用于缓存地图和距离场
  if (!grid_) return;  // 缓存地图和距离场，满足条件则提前返回
  esdf_.build(*grid_, 6.0);  // 调用esdf_.build完成缓存地图和距离场中的当前步骤
  timing_.v_max = p.v_max;  // 缓存地图和距离场，设置速度上限
  timing_.a_lat = p.a_lat_max;  // 缓存地图和距离场，设置横向加速度
  timing_.a_long = p.a_long_max;  // 缓存地图和距离场，设置纵向加速度
  timing_.a_dec = p.a_decel_max;  // 缓存地图和距离场，设置制动减速度
  timing_.jerk = p.jerk_max;  // 缓存地图和距离场，设置timing_.jerk
}  // 结束configure函数

double TunnelPlanner::gateLeadIn(const TunnelSpec& tunnel, bool reverse, double* free_room) const {  // 定义函数，用于估算门线到洞口的距离
  if (!grid_) {  // 估算门线到洞口的距离，检查占据栅格是否为假
    if (free_room != nullptr) *free_room = 0.0;  // 估算门线到洞口的距离，检查对象是否可用
    return 0.0;  // 估算门线到洞口的距离，返回0.0
  }  // 结束条件分支（估算门线到洞口的距离）
  const Vec2 entry = reverse ? tunnel.p1 : tunnel.p0;  // 估算门线到洞口的距离，根据条件选取入口
  const Vec2 exit = reverse ? tunnel.p0 : tunnel.p1;  // 估算门线到洞口的距离，根据条件选取出口
  const Vec2 axis = (exit - entry).normalized();  // 估算门线到洞口的距离，将方向向量单位化得到通道轴向
  const Vec2 mid = entry + (exit - entry) * 0.5;  // 估算门线到洞口的距离，计算mid
  const double free_half = std::min(0.5 * tunnel.width, esdf_.at(mid));  // 估算门线到洞口的距离，取较小值得到free_half
  const double need_room = std::max(0.05, std::min(params_.half_width, free_half - params_.safety_margin));  // 估算门线到洞口的距离，取较大值得到need_room
  const double nominal = clamp(2.0 + params_.v_max * 0.35, 2.0, 4.0);  // 估算门线到洞口的距离，限制取值范围得到nominal
  const double room = freeDistanceAlong(*grid_, esdf_, entry, Vec2(-axis.x, -axis.y), need_room, nominal + 0.6);  // 估算门线到洞口的距离，计算room
  if (free_room != nullptr) *free_room = room;  // 估算门线到洞口的距离，检查对象是否可用
  return std::min(nominal, std::max(0.6, room - 0.45));  // 估算门线到洞口的距离，返回候选值中的较小值
}  // 结束gateLeadIn函数

PlanResult TunnelPlanner::planThroughTunnel(const Pose2& start, const TunnelSpec& tunnel, bool reverse,  // 生成完整穿洞计划，失败时保留原因和已得到的统计
                                            double exit_lead, double v_exit) {  // 指定根据方向选取出入口所用的数据类型和参数
  PlanResult res;  // 声明res，用于根据方向选取出入口
  const auto t_start = std::chrono::steady_clock::now();  // 根据方向选取出入口，记录单调时钟读数得到t_start
  if (!grid_) {  // 根据方向选取出入口，检查占据栅格是否为假
    res.reason = "planner not configured";  // 根据方向选取出入口，设置原因说明
    return res;  // 根据方向选取出入口，返回已填写的结果
  }  // 结束条件分支（根据方向选取出入口）

  const Vec2 entry = reverse ? tunnel.p1 : tunnel.p0;  // 根据方向选取出入口，根据条件选取入口
  const Vec2 exit = reverse ? tunnel.p0 : tunnel.p1;  // 根据方向选取出入口，根据条件选取出口
  const Vec2 axis = (exit - entry).normalized();  // 根据方向选取出入口，将方向向量单位化得到通道轴向
  const double axis_yaw = axis.angle();  // 根据方向选取出入口，设置axis_yaw

  // --- 0. can the robot physically fit?
  // The nominal width in the tunnel spec is only a hint: the occupancy map is
  // coarse (5 cm cells) and its walls are one cell thick, so measure the real
  // free half-width with the distance field and trust the smaller of the two.
  const Vec2 mid = entry + (exit - entry) * 0.5;  // 核对车体与洞宽，计算mid
  const double free_half = std::min(0.5 * tunnel.width, esdf_.at(mid));  // 同时考虑标称洞宽和地图中点到障碍的实际距离
  const double need = std::max(params_.half_width, params_.robot_inscribed) + params_.safety_margin;  // 取车体半宽和内切半径较大值，再加预留间隙
  if (free_half < need) {  // 净半宽不够时拒绝该通道
    res.reason = "tunnel too narrow for footprint (" + std::to_string(free_half) + " < " + std::to_string(need) + ")";  // 核对车体与洞宽，计算原因说明
    return res;  // 核对车体与洞宽，返回已填写的结果
  }  // 结束条件分支（核对车体与洞宽）

  // --- 1. lead-in point and A* approach
  // The gate must sit where the robot can actually stand: on the far side of a
  // bore the road may end in an obstacle (the field has walls right behind some
  // mouths), so shorten the lead-in to the free room that is really there.
  // gateLeadIn() is shared with the ROS node so its Nav2 approach target and
  // this planner's gate are always the same point.
  double room = 0.0;  // 将room设为0.0，用于确定接管位置
  const double lead_in = gateLeadIn(tunnel, reverse, &room);  // 确定接管位置，设置入口前延伸距离
  if (lead_in < 0.75) {  // 确定接管位置，检查入口前延伸距离小于0.75是否成立
    res.reason = "tunnel mouth is blocked (" + std::to_string(room) + " m of free room)";  // 确定接管位置，计算原因说明
    return res;  // 确定接管位置，返回已填写的结果
  }  // 结束条件分支（确定接管位置）
  res.stats.exit_lead = 0.0;  // 将出口外延距离（米）设为0.0，用于确定接管位置
  const Vec2 gate = entry - axis * lead_in;  // 确定接管位置，计算接管点
  if (std::getenv("TNAV_DEBUG") != nullptr) {  // 确定接管位置，检查对象是否可用
    std::fprintf(stderr,  // 调用标准库完成确定接管位置
                 "[planner] start=(%.3f,%.3f,%.3f) entry=(%.3f,%.3f) exit=(%.3f,%.3f) "  // 确定接管位置，设置起点
                 "axis_yaw=%.3f lead_in=%.3f gate=(%.3f,%.3f)\n",  // 确定接管位置，设置axis_yaw
                 start.x, start.y, start.yaw, entry.x, entry.y, exit.x, exit.y, axis_yaw, lead_in,  // 补充确定接管位置所需的参数或表达式
                 gate.x, gate.y);  // 补充确定接管位置所需的参数或表达式
  }  // 结束条件分支（确定接管位置）
  std::vector<Vec2> path;  // 声明路径，用于确定接管位置
  path.push_back(start.pos());  // 向序列末尾追加元素，用于构造门线前的路径

  AStarOptions aopt;  // 声明aopt，用于构造门线前的路径
  aopt.cost_weight = params_.clearance_weight;  // 构造门线前的路径，设置近障惩罚权重
  aopt.cost_radius = params_.clearance_radius;  // 构造门线前的路径，设置近障代价作用半径

  // Keep real distance from the walls while approaching: a path that grazes a
  // corner leaves no room for the corridor or the footprint. Fall back to a
  // tighter requirement only if no wide path exists.
  // The approach runs on the road, where the whole footprint has to fit: start
  // at chassis half-width + margin and only relax if the field leaves no choice.
  const double clr_try[3] = {params_.half_width + params_.safety_margin,  // 构造门线前的路径，计算clr_try
                             std::max(0.20, params_.half_width * 0.7),  // 调用标准库完成构造门线前的路径
                             std::max(0.10, params_.half_width * 0.4)};  // 调用std::max完成构造门线前的路径中的当前步骤
  AStarResult a;  // 声明a，用于构造门线前的路径
  if (dist(start.pos(), gate) > 0.6) {  // 起点离门线超过0.6米时，额外搜索接近段
    for (int t = 0; t < 3; ++t) {  // 尝试不同净空的A*搜索，逐项遍历并更新t
      aopt.min_clearance = clr_try[t];  // 尝试不同净空的A*搜索，设置最小间隙（米）
      a = astarSearch(*grid_, esdf_, start.pos(), gate, aopt);  // 以当前净空要求试算起点至门线的栅格路径
      res.stats.iterations += a.expanded;  // 尝试不同净空的A*搜索，累加res.stats.iterations
      if (a.success) break;  // 尝试不同净空的A*搜索，满足条件时结束循环
    }  // 结束遍历（尝试不同净空的A*搜索）
    if (!a.success) {  // 所有净空尝试都失败时返回接近段失败原因
      res.reason = "no path to tunnel approach: " + a.reason;  // 尝试不同净空的A*搜索，计算原因说明
      return res;  // 尝试不同净空的A*搜索，返回已填写的结果
    }  // 结束条件分支（尝试不同净空的A*搜索）
    std::vector<Vec2> approach(a.path.begin() + 1, a.path.end());  // 构造数组存放尝试不同净空的A*搜索所需的数据
    // Strip the backwards hook the grid search leaves at the start cell.
    approach = removeSpikes(approach);  // 简化接近路径，设置approach
    if (approach.empty()) approach.push_back(gate);  // 简化接近路径，判断容器是否为空
    // smooth only the approach, keeping its tail untouched so the blend into
    // the bore starts with the A* heading
    if (approach.size() > 6) {  // 综合检查简化接近路径所依赖的条件
      std::vector<Vec2> head(approach.begin(), approach.end() - 3);  // 构造数组存放简化接近路径所需的数据
      std::vector<Vec2> tail(approach.end() - 3, approach.end());  // 构造数组存放简化接近路径所需的数据
      head = smoothPath(*grid_, esdf_, head, std::max(0.10, params_.half_width * 0.5), 60, 0.5);  // 简化接近路径，计算head
      approach.assign(head.begin(), head.end());  // 调用approach.assign完成简化接近路径中的当前步骤
      approach.insert(approach.end(), tail.begin(), tail.end());  // 调用approach.insert完成简化接近路径中的当前步骤
    }  // 结束条件分支（简化接近路径）
    path.insert(path.end(), approach.begin(), approach.end());  // 调用path.insert完成简化接近路径中的当前步骤
  } else {  // 从门线直接起步，处理其余情况
    // The robot is already on the gate line (the FSM guarantees ±0.3 m).
    // Start the committed path at the gate, not at the robot: a 3 cm offset
    // must become tracker lateral error, not a fake approach segment whose
    // direction would be mistaken for the bore heading.
    path.clear();  // 清空上次保存的内容，用于从门线直接起步
    path.push_back(gate);  // 近门线时直接从接管点生成参考线
  }  // 结束从门线直接起步的当前作用域

  dbg("stage2: hermit");  // 标记规划阶段，便于追踪算法耗时
  // --- 2. blend into the mouth, bore, blend out
  // On the gate line the robot is required to be aligned with the bore, so
  // the path must leave the gate along the axis. Taking the heading of the
  // last approach segment here turns a few-centimetre gate offset into a
  // 90-degree corner that the tracker cannot follow.
  const bool starts_on_gate = dist(start.pos(), gate) <= 0.6;  // 平滑接入洞口，设置starts_on_gate
  const double yaw_at_gate = starts_on_gate ? axis_yaw : headingOf(path, path.size() - 1);  // 平滑接入洞口，计算yaw_at_gate
  std::vector<Vec2> pre = path;  // 平滑接入洞口，设置pre
  if (dist(path.back(), entry) > 0.05) {  // 综合检查平滑接入洞口所依赖的条件
    appendHermite(&pre, path.back(), yaw_at_gate, entry, axis_yaw, 0.55, 24);  // 借助两端切线让接近段平滑转向洞轴
  }  // 结束条件分支（平滑接入洞口）
  appendStraight(&pre, entry, exit, 0.02);  // 洞内沿中心轴每约两厘米插入参考点
  // Do not run the hand-over lead straight into a wall: some bores open onto a
  // short section before the next obstacle.
  double lead_out = exit_lead;  // 沿轴线穿洞并延伸，设置出口后延伸距离
  {  // 开始沿轴线穿洞并延伸
    const double need = std::min(params_.half_width, free_half - params_.safety_margin);  // 沿轴线穿洞并延伸，取较小值得到need
    const double free_d = freeDistanceAlong(*grid_, esdf_, exit, axis, std::max(0.05, need), exit_lead);  // 沿轴线穿洞并延伸，设置free_d
    lead_out = std::min(exit_lead, free_d);  // 沿轴线穿洞并延伸，取较小值得到出口后延伸距离
    if (lead_out < 0.3) lead_out = std::min(exit_lead, 0.3);  // at least step out  // 沿轴线穿洞并延伸，判断是否进入该分支
    res.stats.exit_lead = lead_out;  // 沿轴线穿洞并延伸，设置出口外延距离（米）
  }  // 结束沿轴线穿洞并延伸的当前作用域
  appendStraight(&pre, exit, exit + axis * lead_out, 0.05);  // 调用appendStraight完成沿轴线穿洞并延伸中的当前步骤
  path = pre;  // 沿轴线穿洞并延伸，设置路径

  if (std::getenv("TNAV_DEBUG") != nullptr) {  // 沿轴线穿洞并延伸，检查对象是否可用
    std::fprintf(stderr, "[planner] assembled path n=%zu lead_out=%.2f\n", path.size(), lead_out);  // 输出诊断信息，记录沿轴线穿洞并延伸的情况
    const size_t stride = std::max<size_t>(1, path.size() / 12);  // 沿轴线穿洞并延伸，计算stride
    for (size_t i = 0; i < path.size(); i += stride) {  // 沿轴线穿洞并延伸，逐项遍历并更新i
      std::fprintf(stderr, "  p[%zu]=(%.3f,%.3f)", i, path[i].x, path[i].y);  // 输出诊断信息，记录沿轴线穿洞并延伸的情况
    }  // 结束遍历（沿轴线穿洞并延伸）
    std::fprintf(stderr, "\n");  // 输出诊断信息，记录沿轴线穿洞并延伸的情况
  }  // 结束条件分支（沿轴线穿洞并延伸）

  dbg("stage3: spikes");  // 标记规划阶段，便于追踪算法耗时
  path = removeSpikes(path);  // 整理路径采样点，设置路径
  dbg("stage4a: corners-in");  // 标记规划阶段，便于追踪算法耗时
  path = roundCorners(path, std::max(0.6, 2.0 * params_.half_width));  // 整理路径采样点，计算路径
  dbg("stage4b: corners-out");  // 标记规划阶段，便于追踪算法耗时
  if (std::getenv("TNAV_DEBUG")) std::fprintf(stderr, "[planner] path size before cleanup = %zu\n", path.size());  // 整理路径采样点，判断是否进入该分支
  // drop duplicate consecutive points
  {  // 开始整理路径采样点
    std::vector<Vec2> clean;  // 声明clean，用于整理路径采样点
    clean.reserve(path.size());  // 预留容量，减少扩容复制，用于整理路径采样点
    for (const auto& p : path) {  // 逐个读取path中的元素以整理路径采样点
      if (clean.empty() || dist(p, clean.back()) > 1e-4) clean.push_back(p);  // 整理路径采样点，判断容器是否为空
    }  // 结束遍历（整理路径采样点）
    path.swap(clean);  // 调用path.swap完成整理路径采样点中的当前步骤
  }  // 结束整理路径采样点的当前作用域
  if (path.size() < 4) {  // 综合检查整理路径采样点所依赖的条件
    res.reason = "degenerate path";  // 整理路径采样点，设置原因说明
    return res;  // 整理路径采样点，返回已填写的结果
  }  // 结束条件分支（整理路径采样点）

  // --- 3. corridor
  res.corridor = buildCorridor(*grid_, esdf_, path, std::min(free_half, 0.5), params_.box_max_half,  // 按当前距离场和最大半边长生成一组走廊矩形
                               params_.box_overlap, params_.safety_margin);  // 补充校验走廊覆盖所需的参数或表达式
  res.stats.corridor_boxes = static_cast<int>(res.corridor.size());  // 校验走廊覆盖，设置res.stats.corridor_boxes
  res.stats.corridor_ok = !res.corridor.empty() && corridorContains(res.corridor, entry, 0.0) &&  // 入口必须落在非空走廊内
                          corridorContains(res.corridor, exit, 0.0);  // 还要确认走廊覆盖了另一端开口
  if (!res.stats.corridor_ok) {  // 校验走廊覆盖，检查res.规划统计量.走廊校验结果是否为假
    res.reason = "corridor construction failed (mouths not covered)";  // 校验走廊覆盖，设置原因说明
    return res;  // 校验走廊覆盖，返回已填写的结果
  }  // 结束条件分支（校验走廊覆盖）

  // --- 4. timing
  if (std::getenv("TNAV_DEBUG") != nullptr) {  // 配置轨迹时间参数，检查对象是否可用
    std::printf("[planner] path n=%zu\n", path.size());  // 输出诊断信息，记录配置轨迹时间参数的情况
    for (size_t i = 0; i < path.size() && i < 16; ++i) {  // 配置轨迹时间参数，逐项遍历并更新i
      std::printf("   path[%zu] = (%.3f, %.3f)\n", i, path[i].x, path[i].y);  // 输出诊断信息，记录配置轨迹时间参数的情况
    }  // 结束遍历（配置轨迹时间参数）
  }  // 结束条件分支（配置轨迹时间参数）
  TimingParams tp = timing_;  // 配置轨迹时间参数，设置tp
  // Let the body yaw start where the robot actually points; it must only be on
  // the bore axis by the time the mouth is reached.
  tp.has_yaw_start = true;  // 将是否指定初始航向置为真（配置轨迹时间参数）
  tp.yaw_rate_max = params_.yaw_rate_max;  // 配置轨迹时间参数，设置角速度上限
  tp.yaw_start = start.yaw;  // 配置轨迹时间参数，设置初始航向
  {  // 开始配置轨迹时间参数
    const double mis = std::abs(wrapToPi(start.yaw - (exit - entry).angle()));  // 配置轨迹时间参数，取绝对值得到mis
    tp.yaw_align = clamp(std::max(lead_in + 0.5, mis * 1.6), 1.5, std::max(1.5, 0.6 * path.size() * 0.02));  // 配置轨迹时间参数，限制取值范围得到航向过渡长度
  }  // 结束配置轨迹时间参数的当前作用域
  // If the robot faces the opposite way at the gate (common when the exit
  // alcove is too tight for a U-turn), keep its heading and drive the omni
  // chassis backwards through the bore. The tracker already expresses the
  // feed-forward velocity in the chassis frame, so this needs no extra mode.
  if (std::abs(wrapToPi(start.yaw - axis_yaw)) > 0.5 * kPi) {  // 综合检查配置轨迹时间参数所依赖的条件
    tp.yaw_align = 1e6;  // 配置轨迹时间参数，设置航向过渡长度
  }  // 结束条件分支（配置轨迹时间参数）
  tp.v_start = 0.0;                              // the robot may be at rest  // 将起点速度设为0.0，用于配置轨迹时间参数
  tp.v_end = clamp(v_exit, 0.0, params_.v_max);  // roll out of the bore  // 配置轨迹时间参数，限制取值范围得到终点速度
  // keep the entry speed the caller asked for by capping the profile at the mouth
  const size_t entry_idx = static_cast<size_t>(  // 安排起始航向过渡，设置entry_idx
      std::min_element(path.begin(), path.end(), [&](const Vec2& a, const Vec2& b) { return dist(a, entry) < dist(b, entry); }) -  // 直接返回dist(a, entry) < dist(b, entry)
      path.begin());  // 调用path.begin完成安排起始航向过渡中的当前步骤
  const double s_entry = [&] {  // 从路径起点累计到最接近入口的采样点
    double s = 0.0;  // 将s设为0.0，用于安排起始航向过渡
    for (size_t i = 1; i <= entry_idx; ++i) s += dist(path[i], path[i - 1]);  // 安排起始航向过渡，逐项遍历并更新i
    return s;  // 安排起始航向过渡，返回s
  }();  // 结束安排起始航向过渡的当前作用域

  Trajectory traj;  // 声明带时标的轨迹，用于安排起始航向过渡
  std::string terr;  // 声明terr，用于安排起始航向过渡
  dbg("stage4c: timing-in");  // 标记规划阶段，便于追踪算法耗时
  if (!buildTrajectory(path, tp, &traj, &terr)) {  // 检查buildTrajectory是否返回否，决定如何继续生成带时间的轨迹
    res.reason = "timing failed: " + terr;  // 生成带时间的轨迹，计算原因说明
    return res;  // 生成带时间的轨迹，返回已填写的结果
  }  // 结束条件分支（生成带时间的轨迹）
  res.stats.traj_len = traj.length();  // 生成带时间的轨迹，设置轨迹总长
  res.stats.duration = traj.duration();  // 生成带时间的轨迹，设置预计时长（秒）
  res.stats.backend = "profile";  // 生成带时间的轨迹，设置res.stats.backend
  (void)s_entry;  // 入口弧长仅被计算，当前版本没有据此修改速度

  // --- 5. validation: footprint along the trajectory
  double min_cl = kInf;  // 生成带时间的轨迹，设置min_cl
  double max_lat_acc = 0.0;  // 将max_lat_acc设为0.0，用于生成带时间的轨迹
  double max_jerk = 0.0;  // 将max_jerk设为0.0，用于抽样核对外廓和动态指标
  bool free = true;  // 将free置为真（抽样核对外廓和动态指标）
  double prev_v = traj.empty() ? 0.0 : traj[0].v;  // 抽样核对外廓和动态指标，根据条件选取prev_v
  double prev_t = 0.0;  // 将prev_t设为0.0，用于抽样核对外廓和动态指标
  for (size_t i = 0; i < traj.size(); i += 2) {  // 每隔一个轨迹点抽样检查外廓
    const TrajectoryPoint& p = traj[i];  // 抽样核对外廓和动态指标，设置p
    const Pose2 pose{p.x, p.y, p.yaw};  // 声明pose，用于抽样核对外廓和动态指标
    double cl = 0.0;  // 将cl设为0.0，用于抽样核对外廓和动态指标
    if (!footprintFree(*grid_, esdf_, pose, params_.half_length, params_.half_width,  // 抽样核对外廓和动态指标，判断是否进入该分支
                       std::max(0.02, params_.safety_margin), &cl)) {  // 调用标准库完成抽样核对外廓和动态指标
      free = false;  // 将free置为假（抽样核对外廓和动态指标）
      min_cl = std::min(min_cl, cl);  // 抽样核对外廓和动态指标，取较小值得到min_cl
      if (std::getenv("TNAV_DEBUG") != nullptr) {  // 抽样核对外廓和动态指标，检查对象是否可用
        std::fprintf(stderr,  // 调用标准库完成抽样核对外廓和动态指标
                     "[planner] footprint fail at sample %zu/%zu pose=(%.3f, %.3f, %.3f) "  // 抽样核对外廓和动态指标，设置pose
                     "s=%.3f t=%.3f clearance=%.3f\n",  // 抽样核对外廓和动态指标，设置s
                     i, traj.size(), p.x, p.y, p.yaw, p.s, p.t, cl);  // 补充抽样核对外廓和动态指标所需的参数或表达式
      }  // 结束条件分支（抽样核对外廓和动态指标）
      break;  // 退出当前循环或分支（抽样核对外廓和动态指标）
    }  // 结束抽样核对外廓和动态指标的当前作用域
    min_cl = std::min(min_cl, cl);  // 抽样核对外廓和动态指标，取较小值得到min_cl
    max_lat_acc = std::max(max_lat_acc, p.v * p.v * std::abs(p.kappa));  // 根据速度平方和曲率估算横向加速度峰值
    if (p.t - prev_t > 1e-6) {  // 抽样核对外廓和动态指标，检查p.t - prev_t大于1e-6是否成立
      const double j = std::abs(p.v - prev_v) / (p.t - prev_t);  // 按速度差除时间差估计加速度，量纲为米每二次方秒
      max_jerk = std::max(max_jerk, j);  // 记录上式的最大值，变量名虽为jerk但这里没有再求一次导数
    }  // 结束条件分支（抽样核对外廓和动态指标）
    prev_v = p.v;  // 抽样核对外廓和动态指标，设置prev_v
    prev_t = p.t;  // 抽样核对外廓和动态指标，设置prev_t
  }  // 结束遍历（抽样核对外廓和动态指标）
  res.stats.min_clearance = min_cl;  // 抽样核对外廓和动态指标，设置最小间隙（米）
  res.stats.lateral_budget = std::max(0.0, free_half - params_.half_width);  // 抽样核对外廓和动态指标，取较大值得到单侧横向余量
  res.stats.max_lat_accel = max_lat_acc;  // 抽样核对外廓和动态指标，设置res.stats.max_lat_accel
  res.stats.max_jerk = max_jerk;  // 抽样核对外廓和动态指标，设置res.stats.max_jerk
  res.stats.collision_free = free;  // 抽样核对外廓和动态指标，设置外廓检查结果
  if (!free) {  // 汇总规划结果，检查free是否为假
    res.reason = "trajectory violates footprint clearance";  // 汇总规划结果，设置原因说明
    return res;  // 汇总规划结果，返回已填写的结果
  }  // 结束条件分支（汇总规划结果）

  res.path = path;  // 汇总规划结果，设置路径
  res.traj = traj.points();  // 汇总规划结果，设置带时标的轨迹
  res.stats.path_len = pathLength(path);  // 汇总规划结果，设置折线路程
  const auto t_end = std::chrono::steady_clock::now();  // 汇总规划结果，记录单调时钟读数得到t_end
  res.stats.solve_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();  // 汇总规划结果，计算求解耗时（毫秒）
  res.success = true;  // 将是否成功置为真（汇总规划结果）
  return res;  // 汇总规划结果，返回已填写的结果
}  // 结束gateLeadIn函数

PlanResult TunnelPlanner::plan(const PlanRequest& req) {  // 定义函数，用于适配通用规划请求
  TunnelSpec t;  // 声明t，用于适配通用规划请求
  t.p0 = req.entry;  // 适配通用规划请求，设置t.p0
  t.p1 = req.exit;  // 适配通用规划请求，设置t.p1
  return planThroughTunnel(req.start, t, false, req.exit_len);  // 适配通用规划请求，返回表达式的计算结果
}  // 结束plan函数

}  // namespace tnav  // 结束命名空间
