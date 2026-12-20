// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Self test: map loading, ESDF, A*, corridor, planner and tracker closed loop.
#include <cmath>  // 引入cmath的声明
#include <cstdio>  // 引入cstdio的声明
#include <cstdlib>  // 引入cstdlib的声明
#include <cstring>  // 引入cstring的声明
#include <fstream>  // 引入fstream的声明
#include <string>  // 引入string的声明

#include "tunnel_nav_core/planner.hpp"  // 引入planner的声明
#include "tunnel_nav_core/tracker.hpp"  // 引入tracker的声明

namespace {  // 限制辅助实现仅在当前编译单元可见

int g_fail = 0;  // 将g_fail设为0，用于记录断言结果

void check(bool ok, const char* what) {  // 定义函数，用于记录断言结果
  std::printf("  [%s] %s\n", ok ? " ok " : "FAIL", what);  // 输出诊断信息，记录记录断言结果的情况
  if (!ok) ++g_fail;  // 记录断言结果，判断是否进入该分支
}  // 结束check函数

double simulate(const tnav::Trajectory& traj, const tnav::TrackerParams& tp, double dt, double start_offset_y,  // 定义函数，用于模拟闭环跟踪
                double noise, double* max_lat, double* dur, double* final_x) {  // 指定模拟闭环跟踪所用的数据类型和参数
  tnav::TunnelTracker tracker;  // 声明tracker，用于模拟闭环跟踪
  tracker.configure(tp);  // 调用tracker.configure完成模拟闭环跟踪中的当前步骤
  tracker.setTrajectory(traj);  // 调用tracker.setTrajectory完成模拟闭环跟踪中的当前步骤
  tnav::Pose2 pose{traj[0].x, traj[0].y + start_offset_y, traj[0].yaw};  // 声明pose，用于模拟闭环跟踪
  tracker.reset(pose);  // 调用tracker.reset完成模拟闭环跟踪中的当前步骤
  *max_lat = 0.0;  // 将*max_lat设为0.0，用于模拟闭环跟踪
  double t = 0.0;  // 将t设为0.0，用于模拟闭环跟踪
  unsigned seed = 12345;  // 模拟闭环跟踪，设置seed
  auto rnd = [&seed]() {  // 定义局部回调，用于模拟闭环跟踪
    seed = seed * 1664525u + 1013904223u;  // 模拟闭环跟踪，计算seed
    return (static_cast<double>(seed >> 8) / 16777216.0) * 2.0 - 1.0;  // 模拟闭环跟踪，返回表达式的计算结果
  };  // 结束模拟闭环跟踪的当前作用域
  tnav::Twist applied;  // 声明applied，用于模拟闭环跟踪
  const bool dbg = std::getenv("TNAV_DEBUG") != nullptr;  // 模拟闭环跟踪，设置dbg
  while (!tracker.finished() && !tracker.aborted() && t < 30.0) {  // 模拟闭环跟踪，条件成立时继续迭代
    const tnav::Twist cmd = tracker.update(pose, tnav::Twist{}, dt);  // 模拟闭环跟踪，设置cmd
    if (dbg && t < 0.22) {  // 模拟闭环跟踪，检查dbg 且 t小于0.22是否成立
      const tnav::TrajectoryPoint r = traj.atS(tracker.progress());  // 根据弧长从参考轨迹插值得到r
      std::printf("    [t=%.2f s=%.3f ref=(%.2f,%.2f,yaw=%.2f,v=%.2f) pose=(%.2f,%.2f,yaw=%.2f) e=%.3f eyaw=%.3f cmd=(%.2f,%.2f,%.2f)\n",  // 调用标准库完成模拟闭环跟踪
                  t, tracker.progress(), r.x, r.y, r.yaw, r.v, pose.x, pose.y, pose.yaw,  // 补充模拟闭环跟踪所需的参数或表达式
                  tracker.lateralError(), tracker.headingError(), cmd.vx, cmd.vy, cmd.wz);  // 调用tracker.lateralError完成模拟闭环跟踪中的当前步骤
    }  // 结束条件分支（模拟闭环跟踪）
    // first order chassis model: perfect velocity tracking with a 60 ms lag
    applied.vx += (cmd.vx - applied.vx) * std::min(1.0, dt / 0.06);  // 积分含滞后的底盘模型，累加速度的X分量
    applied.vy += (cmd.vy - applied.vy) * std::min(1.0, dt / 0.06);  // 积分含滞后的底盘模型，累加速度的Y分量
    applied.wz += (cmd.wz - applied.wz) * std::min(1.0, dt / 0.06);  // 积分含滞后的底盘模型，累加绕竖轴的角速度
    const tnav::Vec2 cf{std::cos(pose.yaw), std::sin(pose.yaw)};  // 声明cf，用于积分含滞后的底盘模型
    const tnav::Vec2 cl = cf.perp();  // 积分含滞后的底盘模型，向左旋转九十度得到cl
    pose.x += (cf.x * applied.vx + cl.x * applied.vy) * dt + noise * rnd() * dt;  // 积分含滞后的底盘模型，累加pose.x
    pose.y += (cf.y * applied.vx + cl.y * applied.vy) * dt + noise * rnd() * dt;  // 积分含滞后的底盘模型，累加pose.y
    pose.yaw += applied.wz * dt;  // 积分含滞后的底盘模型，累加平面航向角
    *max_lat = std::max(*max_lat, std::abs(tracker.lateralError()));  // 积分含滞后的底盘模型，取较大值得到max_lat
    t += dt;  // 积分含滞后的底盘模型，累加t
  }  // 结束循环（积分含滞后的底盘模型）
  applied = tnav::Twist{};  // 积分含滞后的底盘模型，设置applied
  *dur = t;  // 积分含滞后的底盘模型，设置dur
  *final_x = pose.x;  // 积分含滞后的底盘模型，设置final_x
  if (tracker.aborted()) std::printf("  [sim] aborted after %.2fs: %s\n", t, tracker.abortReason().c_str());  // 积分含滞后的底盘模型，判断是否进入该分支
  return tracker.finished() ? 1.0 : 0.0;  // 积分含滞后的底盘模型，返回按条件选出的结果
}  // 结束check函数

// Keep the test runnable with no arguments on any checkout: look for the map
// relative to the usual build locations instead of a machine-specific path.
std::string defaultMapPath() {  // 定义函数，用于查找测试地图
  if (const char* env = std::getenv("TNAV_MAP")) return env;  // 查找测试地图，满足条件则提前返回
  const char* candidates[] = {  // 查找测试地图，设置candidates
      "src/tunnel_nav_ros/maps/rmuc_2027.yaml",  // 提供查找测试地图所需的文本内容
      "../tunnel_nav_ros/maps/rmuc_2027.yaml",  // 提供查找测试地图所需的文本内容
      "maps/rmuc_2027.yaml",  // 提供查找测试地图所需的文本内容
      "rmuc_2027.yaml",  // 提供查找测试地图所需的文本内容
  };  // 结束查找测试地图的当前作用域
  for (const char* c : candidates) {  // 逐个读取candidates中的元素以查找测试地图
    std::ifstream f(c);  // 打开输入文件，准备查找测试地图
    if (f.good()) return c;  // 查找测试地图，满足条件则提前返回
  }  // 结束遍历（查找测试地图）
  return candidates[0];  // 查找测试地图，返回candidates[0]
}  // 结束defaultMapPath函数

}  // namespace  // 结束命名空间

int main(int argc, char** argv) {  // 定义函数，用于加载并核验地图
  std::setvbuf(stdout, nullptr, _IONBF, 0);  // 调用std::setvbuf完成加载并核验地图中的当前步骤
  const std::string map_yaml = argc > 1 ? argv[1] : defaultMapPath();  // 加载并核验地图，根据条件选取地图描述文件
  std::printf("== tunnel_nav core self test ==\nmap: %s\n", map_yaml.c_str());  // 输出诊断信息，记录加载并核验地图的情况

  tnav::OccupancyGrid grid;  // 声明占据栅格，用于加载并核验地图
  std::string err;  // 声明err，用于加载并核验地图
  if (!grid.load(map_yaml, &err)) {  // 检查grid.load是否返回否，决定如何继续加载并核验地图
    std::printf("FAILED to load map: %s\n", err.c_str());  // 输出诊断信息，记录加载并核验地图的情况
    return 1;  // 加载并核验地图，返回1
  }  // 结束条件分支（加载并核验地图）
  std::printf("map %dx%d res %.3f origin (%.2f, %.2f)\n", grid.w(), grid.h(), grid.resolution(), grid.originX(),  // 调用标准库完成加载并核验地图
              grid.originY());  // 调用grid.originY完成加载并核验地图中的当前步骤

  tnav::Esdf esdf;  // 声明障碍距离场，用于加载并核验地图
  esdf.build(grid, 4.0);  // 调用esdf.build完成加载并核验地图中的当前步骤

  // the central octagon is walled off in this map, so probe real open floor
  check(esdf.at(tnav::Vec2{8.0, 8.0}) > 0.3, "ESDF on the spawn area is open");  // 核验验证距离场的实际结果是否符合预期
  check(esdf.at(tnav::Vec2{5.0, 8.0}) > 0.3, "ESDF on the west road is open");  // 核验验证距离场的实际结果是否符合预期
  check(esdf.at(tnav::Vec2{14.0, 0.0}) < 0.05, "ESDF on the south wall is zero");  // 核验验证距离场的实际结果是否符合预期
  check(esdf.at(tnav::Vec2{14.0, 1.075}) > 0.34 && esdf.at(tnav::Vec2{14.0, 1.075}) < 0.42,  // 核验验证距离场的实际结果是否符合预期
        "ESDF on the south bore axis is one half-width");  // 提供验证距离场所需的文本内容

  tnav::PlannerParams pp;  // 声明pp，用于验证距离场
  pp.v_max = 2.5;  // 验证距离场，设置速度上限
  auto grid_ptr = std::make_shared<tnav::OccupancyGrid>(grid);  // 验证距离场，设置grid_ptr
  tnav::TunnelPlanner planner;  // 声明planner，用于验证距离场
  planner.configure(pp, grid_ptr);  // 调用planner.configure完成验证距离场中的当前步骤

  // south tunnel measured on rmuc_2027.pgm
  tnav::TunnelSpec tunnel;  // 声明tunnel，用于构造南侧通道
  tunnel.id = 0;  // 将隧道标识设为0，用于构造南侧通道
  tunnel.name = "south";  // 构造南侧通道，设置名称
  // walls measured at y = 0.65 and 1.45 (cell centres); free gap 0.70..1.45
  tunnel.p0 = {12.60, 1.075};  // 构造南侧通道，设置tunnel.p0
  tunnel.p1 = {15.45, 1.075};  // 构造南侧通道，设置tunnel.p1
  tunnel.width = 0.75;  // 构造南侧通道，设置通道净宽（米）
  tunnel.clearance = 0.30;  // 构造南侧通道，设置顶部净空（米）

  // --- A. plan from anywhere (road + tunnel in one call), Nav2 compatible path
  const tnav::Pose2 far_start{13.2, 4.2, -1.57};  // 声明far_start，用于测试远端接近
  const tnav::PlanResult r_far = planner.planThroughTunnel(far_start, tunnel, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于测试远端接近
  std::printf("plan(from anywhere) success=%d reason=%s solve_ms=%.2f path=%.2fm traj=%.2fm dur=%.3fs boxes=%d min_cl=%.3f\n",  // 调用标准库完成测试远端接近
              static_cast<int>(r_far.success), r_far.reason.c_str(), r_far.stats.solve_ms, r_far.stats.path_len,  // 补充测试远端接近所需的参数或表达式
              r_far.stats.traj_len, r_far.stats.duration, r_far.stats.corridor_boxes, r_far.stats.min_clearance);  // 补充测试远端接近所需的参数或表达式
  check(r_far.success, "planner produced a trajectory from a distant start");  // 核验测试远端接近的实际结果是否符合预期
  check(r_far.stats.corridor_boxes > 0, "corridor built");  // 核验测试远端接近的实际结果是否符合预期
  check(r_far.stats.duration > 0.3 && r_far.stats.duration < 20.0, "duration plausible");  // 核验测试远端接近的实际结果是否符合预期

  // --- B. the committed tunnel plan: starts on the gate line, aligned with the bore
  const tnav::Vec2 axis = tunnel.axis();  // 测试门线规划，设置通道轴向
  double south_room = 0.0;  // 将south_room设为0.0，用于测试门线规划
  const double south_lead = planner.gateLeadIn(tunnel, false, &south_room);  // 测试门线规划，设置south_lead
  std::printf("gate(south): lead_in=%.2f room=%.2f\n", south_lead, south_room);  // 输出诊断信息，记录测试门线规划的情况
  check(south_lead > 2.5, "south gate keeps the full 2.9 m lead-in");  // 核验测试门线规划的实际结果是否符合预期
  const tnav::Vec2 gate = tunnel.mouthA() - axis * south_lead;  // 测试门线规划，计算接管点
  const tnav::Pose2 gate_pose{gate.x, gate.y, axis.angle()};  // 声明gate_pose，用于测试门线规划
  const tnav::PlanResult r = planner.planThroughTunnel(gate_pose, tunnel, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于测试门线规划
  std::printf("plan(committed) success=%d reason=%s solve_ms=%.2f path=%.2fm traj=%.2fm dur=%.3fs boxes=%d min_cl=%.3f\n",  // 调用标准库完成测试门线规划
              static_cast<int>(r.success), r.reason.c_str(), r.stats.solve_ms, r.stats.path_len, r.stats.traj_len,  // 补充测试门线规划所需的参数或表达式
              r.stats.duration, r.stats.corridor_boxes, r.stats.min_clearance);  // 补充测试门线规划所需的参数或表达式
  check(r.success, "planner produced the committed tunnel trajectory");  // 核验测试门线规划的实际结果是否符合预期
  // min_clearance is the distance from the swept footprint boundary to the
  // nearest wall cell *centre* (the map has 5 cm cells and 1-cell walls), so a
  // 0.75 m bore with a 0.66 m chassis cannot do better than ~0.05: the corner of
  // the footprint passes about 4.5 cm from the wall corner at each mouth.
  check(r.stats.min_clearance > 0.04, "committed plan keeps the footprint inside the bore");  // 核验测试门线规划的实际结果是否符合预期
  check(r.stats.lateral_budget > 0.02, "there is lateral budget left inside the bore");  // 核验测试门线规划的实际结果是否符合预期
  if (!r.success) return 1;  // 测试门线规划，满足条件则提前返回

  // --- B1. a few-centimetre gate offset must stay lateral error, not become
  // a fake approach segment that turns the path 90 degrees at the mouth.
  const tnav::Pose2 gate_offset{gate.x, gate.y + 0.037, axis.angle()};  // 声明gate_offset，用于测试门线横偏
  const tnav::PlanResult r_off = planner.planThroughTunnel(gate_offset, tunnel, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于测试门线横偏
  std::printf("plan(gate+3.7cm) success=%d traj=%.3fm min_cl=%.3f\n", static_cast<int>(r_off.success),  // 调用标准库完成测试门线横偏
              r_off.stats.traj_len, r_off.stats.min_clearance);  // 补充测试门线横偏所需的参数或表达式
  check(r_off.success, "planner accepts a small gate offset");  // 核验测试门线横偏的实际结果是否符合预期
  check(std::abs(r_off.stats.traj_len - r.stats.traj_len) < 0.06,  // 核验测试门线横偏的实际结果是否符合预期
        "small gate offset does not create a detour");  // 提供测试门线横偏所需的文本内容
  check(r_off.stats.min_clearance > 0.04, "small gate offset keeps bore clearance");  // 核验测试门线横偏的实际结果是否符合预期

  // --- B2. north bore: the field only leaves ~1.5 m behind its mouth, so the
  // gate must be shortened there (a fixed 2.9 m gate sits behind a wall). The
  // ROS node uses the same gateLeadIn() for its Nav2 approach target.
  tnav::TunnelSpec north;  // 声明north，用于测试北侧短引入段
  north.id = 1;  // 将隧道标识设为1，用于测试北侧短引入段
  north.name = "north";  // 测试北侧短引入段，设置名称
  north.p0 = {12.55, 14.90};  // 测试北侧短引入段，设置north.p0
  north.p1 = {15.35, 14.90};  // 测试北侧短引入段，设置north.p1
  north.width = 0.75;  // 测试北侧短引入段，设置通道净宽（米）
  north.clearance = 0.30;  // 测试北侧短引入段，设置顶部净空（米）
  double north_room = 0.0;  // 将north_room设为0.0，用于测试北侧短引入段
  const double north_lead = planner.gateLeadIn(north, false, &north_room);  // 测试北侧短引入段，设置north_lead
  std::printf("gate(north): lead_in=%.2f room=%.2f\n", north_lead, north_room);  // 输出诊断信息，记录测试北侧短引入段的情况
  check(north_lead > 0.75 && north_lead < 2.0, "north gate is shortened to the free room behind the mouth");  // 核验测试北侧短引入段的实际结果是否符合预期
  const tnav::Vec2 north_gate = north.mouthA() - north.axis() * north_lead;  // 测试北侧短引入段，计算north_gate
  const tnav::PlanResult rn =  // 测试北侧短引入段，设置rn
      planner.planThroughTunnel(tnav::Pose2{north_gate.x, north_gate.y, north.axis().angle()}, north, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于测试北侧短引入段
  std::printf("plan(north) success=%d reason=%s path=%.2fm dur=%.3fs min_cl=%.3f\n",  // 调用标准库完成测试北侧短引入段
              static_cast<int>(rn.success), rn.reason.c_str(), rn.stats.path_len, rn.stats.duration,  // 补充测试北侧短引入段所需的参数或表达式
              rn.stats.min_clearance);  // 补充测试北侧短引入段所需的参数或表达式
  check(rn.success, "north bore plans from its measured gate");  // 核验测试北侧短引入段的实际结果是否符合预期
  check(rn.stats.min_clearance > 0.04, "north plan keeps the footprint inside the bore");  // 核验测试北侧短引入段的实际结果是否符合预期

  // --- B3. the west road is a real narrow passage but its approach mouth is
  // blocked on this map; it must be reported, not planned through a wall.
  tnav::TunnelSpec west;  // 声明west，用于测试被阻挡的入口
  west.id = 2;  // 测试被阻挡的入口，设置隧道标识
  west.name = "west_road";  // 测试被阻挡的入口，设置名称
  west.p0 = {9.55, 8.85};  // 测试被阻挡的入口，设置west.p0
  west.p1 = {9.55, 7.40};  // 测试被阻挡的入口，设置west.p1
  west.width = 0.75;  // 测试被阻挡的入口，设置通道净宽（米）
  double west_room = 0.0;  // 将west_room设为0.0，用于测试被阻挡的入口
  const double west_lead = planner.gateLeadIn(west, false, &west_room);  // 测试被阻挡的入口，设置west_lead
  std::printf("gate(west_road): lead_in=%.2f room=%.2f\n", west_lead, west_room);  // 输出诊断信息，记录测试被阻挡的入口的情况
  check(west_lead < 0.75, "west road mouth is reported blocked instead of clipped");  // 核验检查轨迹连续性的实际结果是否符合预期

  tnav::Trajectory traj(r.traj);  // 声明带时标的轨迹，用于检查轨迹连续性
  {  // 开始检查轨迹连续性
    double max_wz = 0.0, max_v = 0.0, max_step = 0.0;  // 检查轨迹连续性，设置max_wz
    for (size_t i = 0; i < traj.size(); ++i) {  // 检查轨迹连续性，逐项遍历并更新i
      max_wz = std::max(max_wz, std::abs(traj[i].yaw_rate));  // 检查轨迹连续性，取较大值得到max_wz
      max_v = std::max(max_v, traj[i].v);  // 检查轨迹连续性，取较大值得到max_v
      if (i > 0) max_step = std::max(max_step, std::abs(tnav::wrapToPi(traj[i].yaw - traj[i - 1].yaw)));  // 检查轨迹连续性，判断是否进入该分支
    }  // 结束遍历（检查轨迹连续性）
    std::printf("traj: n=%zu L=%.2fm T=%.2fs vmax=%.2f wzmax=%.2f max_dyaw=%.3f\n", traj.size(), traj.length(),  // 调用标准库完成检查轨迹连续性
                traj.duration(), max_v, max_wz, max_step);  // 调用traj.duration完成检查轨迹连续性中的当前步骤
    check(max_step < 0.12, "heading profile is free of steps");  // 核验检查轨迹连续性的实际结果是否符合预期
    check(max_wz <= 3.05, "yaw rate stays within the chassis limit");  // 核验检查轨迹连续性的实际结果是否符合预期
    if (std::getenv("TNAV_DEBUG") != nullptr) {  // 检查轨迹连续性，检查对象是否可用
      for (double sm = 0.0; sm < traj.length(); sm += 0.5) {  // 检查轨迹连续性，逐项遍历并更新sm
        const auto q = traj.atS(sm);  // 根据弧长从参考轨迹插值得到q
        std::printf("   s=%.1f (%6.2f,%6.2f) yaw=%5.2f v=%.2f\n", sm, q.x, q.y, q.yaw, q.v);  // 输出诊断信息，记录检查轨迹连续性的情况
      }  // 结束遍历（检查轨迹连续性）
    }  // 结束条件分支（检查轨迹连续性）
  }  // 结束检查轨迹连续性的当前作用域

  // --- C. closed loop tracking through the bore
  tnav::TrackerParams tp;  // 声明tp，用于验证闭环跟踪
  double max_lat = 0.0, dur = 0.0, fx = 0.0;  // 验证闭环跟踪，设置max_lat
  const double ok_run = simulate(traj, tp, 0.02, 0.0, 0.0, &max_lat, &dur, &fx);  // 验证闭环跟踪，设置ok_run
  std::printf("sim exact: finished=%d max_lat=%.4f dur=%.2fs end_x=%.2f\n", static_cast<int>(ok_run), max_lat, dur, fx);  // 输出诊断信息，记录验证闭环跟踪的情况
  check(ok_run > 0.5, "tracker completes the run");  // 核验验证闭环跟踪的实际结果是否符合预期
  check(max_lat < 0.03, "lateral error stays under 3 cm");  // 核验验证闭环跟踪的实际结果是否符合预期

  const double ok_off = simulate(traj, tp, 0.02, 0.03, 0.0, &max_lat, &dur, &fx);  // 验证闭环跟踪，设置ok_off
  std::printf("sim 3cm offset: finished=%d max_lat=%.4f dur=%.2fs\n", static_cast<int>(ok_off), max_lat, dur);  // 输出诊断信息，记录验证闭环跟踪的情况
  check(ok_off > 0.5, "tracker recovers a 3 cm entry offset");  // 核验验证闭环跟踪的实际结果是否符合预期

  const double ok_noise = simulate(traj, tp, 0.02, 0.0, 0.05, &max_lat, &dur, &fx);  // 验证闭环跟踪，设置ok_noise
  std::printf("sim noise 5cm: finished=%d max_lat=%.4f dur=%.2fs\n", static_cast<int>(ok_noise), max_lat, dur);  // 输出诊断信息，记录验证闭环跟踪的情况
  check(ok_noise > 0.5, "tracker survives odometry noise");  // 核验验证闭环跟踪的实际结果是否符合预期

  std::printf(g_fail == 0 ? "\nALL PASS\n" : "\n%d FAILURES\n", g_fail);  // 输出诊断信息，记录验证闭环跟踪的情况
  return g_fail == 0 ? 0 : 1;  // 验证闭环跟踪，返回g_fail == 0 ? 0 : 1
}  // 结束main函数
