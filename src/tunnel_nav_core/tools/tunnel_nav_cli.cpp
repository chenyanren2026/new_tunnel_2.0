// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Small CLI: plan one tunnel traversal and dump the trajectory, so the numbers in
// the design document can be reproduced without ROS.
#include <cmath>  // 引入cmath的声明
#include <cstdio>  // 引入cstdio的声明
#include <cstdlib>  // 引入cstdlib的声明
#include <cstring>  // 引入cstring的声明
#include <fstream>  // 引入fstream的声明
#include <string>  // 引入string的声明

#include "tunnel_nav_core/planner.hpp"  // 引入planner的声明
#include "tunnel_nav_core/tracker.hpp"  // 引入tracker的声明

namespace {  // 限制辅助实现仅在当前编译单元可见

std::string defaultMapPath() {  // 定义函数，用于查找地图文件
  if (const char* env = std::getenv("TNAV_MAP")) return env;  // 查找地图文件，满足条件则提前返回
  const char* candidates[] = {  // 查找地图文件，设置candidates
      "src/tunnel_nav_ros/maps/rmuc_2027.yaml",  // 提供查找地图文件所需的文本内容
      "../tunnel_nav_ros/maps/rmuc_2027.yaml",  // 提供查找地图文件所需的文本内容
      "maps/rmuc_2027.yaml",  // 提供查找地图文件所需的文本内容
      "rmuc_2027.yaml",  // 提供查找地图文件所需的文本内容
  };  // 结束查找地图文件的当前作用域
  for (const char* c : candidates) {  // 逐个读取candidates中的元素以查找地图文件
    std::ifstream f(c);  // 打开输入文件，准备查找地图文件
    if (f.good()) return c;  // 查找地图文件，满足条件则提前返回
  }  // 结束遍历（查找地图文件）
  return candidates[0];  // 查找地图文件，返回candidates[0]
}  // 结束defaultMapPath函数

}  // namespace  // 结束命名空间

int main(int argc, char** argv) {  // 定义函数，用于解析命令行选项
  std::string map = defaultMapPath();  // 解析命令行选项，设置map
  std::string out;  // 声明out，用于解析命令行选项
  double sx = 13.2, sy = 4.2, syaw = -1.5708;  // 解析命令行选项，设置sx
  double t0x = 12.60, t0y = 1.075, t1x = 15.45, t1y = 1.075;  // 解析命令行选项，设置t0x
  double width = 0.75, lead = 3.0, vmax = 2.5;  // 解析命令行选项，设置通道净宽（米）
  bool reverse = false;  // 将是否交换两端通行方向置为假（解析命令行选项）
  int sim = 0;  // 将sim设为0，用于解析命令行选项
  for (int i = 1; i < argc; ++i) {  // 解析命令行选项，逐项遍历并更新i
    const std::string k = argv[i];  // 解析命令行选项，设置k
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };  // 定义局部回调，用于解析命令行选项
    if (k == "--map") map = next();  // 解析命令行选项，判断是否进入该分支
    else if (k == "--out") out = next();  // 解析命令行选项，前一分支未命中时继续判断
    else if (k == "--start") {  // 解析命令行选项，前一分支未命中时继续判断
      sx = std::atof(next());  // 解析命令行选项，设置sx
      sy = std::atof(next());  // 解析命令行选项，设置sy
      syaw = std::atof(next());  // 解析命令行选项，设置syaw
    } else if (k == "--tunnel") {  // 解析命令行选项，前一分支未命中时继续判断
      t0x = std::atof(next());  // 解析命令行选项，设置t0x
      t0y = std::atof(next());  // 解析命令行选项，设置t0y
      t1x = std::atof(next());  // 解析命令行选项，设置t1x
      t1y = std::atof(next());  // 解析命令行选项，设置t1y
    } else if (k == "--width") width = std::atof(next());  // 解析命令行选项，前一分支未命中时继续判断
    else if (k == "--lead") lead = std::atof(next());  // 解析命令行选项，前一分支未命中时继续判断
    else if (k == "--vmax") vmax = std::atof(next());  // 解析命令行选项，前一分支未命中时继续判断
    else if (k == "--reverse") {  // 解析命令行选项，前一分支未命中时继续判断
      // accept both "--reverse" and "--reverse 1"
      if (i + 1 < argc && argv[i + 1][0] != '-') reverse = std::atof(argv[++i]) != 0.0;  // 解析命令行选项，判断是否进入该分支
      else reverse = true;  // 解析命令行选项，处理其余情况
    } else if (k == "--sim") {  // 解析命令行选项，前一分支未命中时继续判断
      sim = static_cast<int>(std::atof(next()));  // 解析命令行选项，设置sim
    }  // 结束解析命令行选项的当前作用域
  }  // 结束遍历（解析命令行选项）

  auto grid = std::make_shared<tnav::OccupancyGrid>();  // 载入地图和规划条件，设置占据栅格
  std::string err;  // 声明err，用于载入地图和规划条件
  if (!grid->load(map, &err)) {  // 检查grid->load是否返回否，决定如何继续载入地图和规划条件
    std::printf("map error: %s\n", err.c_str());  // 输出诊断信息，记录载入地图和规划条件的情况
    return 1;  // 载入地图和规划条件，返回1
  }  // 结束条件分支（载入地图和规划条件）
  tnav::PlannerParams pp;  // 声明pp，用于载入地图和规划条件
  pp.v_max = vmax;  // 载入地图和规划条件，设置速度上限
  tnav::TunnelPlanner planner;  // 声明planner，用于载入地图和规划条件
  planner.configure(pp, grid);  // 调用planner.configure完成载入地图和规划条件中的当前步骤

  tnav::TunnelSpec t;  // 声明t，用于载入地图和规划条件
  t.p0 = {t0x, t0y};  // 载入地图和规划条件，设置t.p0
  t.p1 = {t1x, t1y};  // 载入地图和规划条件，设置t.p1
  t.width = width;  // 载入地图和规划条件，设置通道净宽（米）
  const tnav::PlanResult r = planner.planThroughTunnel(tnav::Pose2{sx, sy, syaw}, t, reverse, lead);  // 生成指定通道的路径和时序轨迹，用于载入地图和规划条件
  std::printf("success      %d\n", static_cast<int>(r.success));  // 输出诊断信息，记录载入地图和规划条件的情况
  std::printf("reason       %s\n", r.reason.c_str());  // 输出诊断信息，记录载入地图和规划条件的情况
  std::printf("solve        %.2f ms\n", r.stats.solve_ms);  // 输出诊断信息，记录输出规划统计的情况
  std::printf("path length  %.3f m\n", r.stats.path_len);  // 输出诊断信息，记录输出规划统计的情况
  std::printf("traj length  %.3f m\n", r.stats.traj_len);  // 输出诊断信息，记录输出规划统计的情况
  std::printf("duration     %.3f s  (%.2f m/s mean)\n", r.stats.duration,  // 调用标准库完成输出规划统计
              r.stats.traj_len / std::max(1e-6, r.stats.duration));  // 补充输出规划统计所需的参数或表达式
  std::printf("corridor     %d boxes ok=%d\n", r.stats.corridor_boxes, static_cast<int>(r.stats.corridor_ok));  // 输出诊断信息，记录输出规划统计的情况
  std::printf("min clear    %.3f m\n", r.stats.min_clearance);  // 输出诊断信息，记录输出规划统计的情况
  std::printf("max lat acc  %.2f m/s^2\n", r.stats.max_lat_accel);  // 输出诊断信息，记录输出规划统计的情况
  std::printf("max jerk     %.2f m/s^3\n", r.stats.max_jerk);  // 输出诊断信息，记录输出规划统计的情况
  std::printf("astar expand %d\n", r.stats.iterations);  // 输出诊断信息，记录输出规划统计的情况
  if (!r.success) return 2;  // 输出规划统计，满足条件则提前返回

  tnav::Trajectory traj(r.traj);  // 声明带时标的轨迹，用于输出规划统计
  if (sim > 0) {  // 运行离线跟踪仿真，检查sim大于0是否成立
    tnav::TunnelTracker tr;  // 声明tr，用于运行离线跟踪仿真
    tr.configure(tnav::TrackerParams{});  // 调用tr.configure完成运行离线跟踪仿真中的当前步骤
    tr.setTrajectory(traj);  // 调用tr.setTrajectory完成运行离线跟踪仿真中的当前步骤
    tnav::Pose2 pose{sx, sy, syaw};  // 声明pose，用于运行离线跟踪仿真
    tr.reset(pose);  // 调用tr.reset完成运行离线跟踪仿真中的当前步骤
    const double dt = 0.02;  // 运行离线跟踪仿真，设置时间间隔
    double t = 0.0, maxe = 0.0;  // 运行离线跟踪仿真，设置t
    while (!tr.finished() && !tr.aborted() && t < 30.0) {  // 运行离线跟踪仿真，条件成立时继续迭代
      const tnav::Twist cmd = tr.update(pose, tnav::Twist{}, dt);  // 运行离线跟踪仿真，设置cmd
      const tnav::Vec2 cf{std::cos(pose.yaw), std::sin(pose.yaw)};  // 声明cf，用于运行离线跟踪仿真
      const tnav::Vec2 cl = cf.perp();  // 运行离线跟踪仿真，向左旋转九十度得到cl
      pose.x += (cf.x * cmd.vx + cl.x * cmd.vy) * dt;  // 运行离线跟踪仿真，累加pose.x
      pose.y += (cf.y * cmd.vx + cl.y * cmd.vy) * dt;  // 运行离线跟踪仿真，累加pose.y
      pose.yaw += cmd.wz * dt;  // 运行离线跟踪仿真，累加平面航向角
      maxe = std::max(maxe, std::abs(tr.lateralError()));  // 运行离线跟踪仿真，取较大值得到maxe
      t += dt;  // 运行离线跟踪仿真，累加t
    }  // 结束循环（运行离线跟踪仿真）
    std::printf("sim          finished=%d aborted=%d (%s) t=%.2fs max|e|=%.4f m end=(%.2f, %.2f)\n",  // 调用标准库完成运行离线跟踪仿真
                static_cast<int>(tr.finished()), static_cast<int>(tr.aborted()), tr.abortReason().c_str(), t, maxe,  // 补充运行离线跟踪仿真所需的参数或表达式
                pose.x, pose.y);  // 补充运行离线跟踪仿真所需的参数或表达式
  }  // 结束条件分支（运行离线跟踪仿真）

  if (!out.empty()) {  // 导出轨迹采样点，判断容器是否为空
    std::ofstream f(out);  // 打开输出文件，准备导出轨迹采样点
    f << "t,s,x,y,yaw,v,vx,vy,kappa\n";  // 补充导出轨迹采样点所需的参数或表达式
    for (const auto& p : traj.points())  // 逐个读取traj.points(中的元素以导出轨迹采样点
      f << p.t << ',' << p.s << ',' << p.x << ',' << p.y << ',' << p.yaw << ',' << p.v << ',' << p.vx << ',' << p.vy  // 补充导出轨迹采样点所需的参数或表达式
        << ',' << p.kappa << '\n';  // 补充导出轨迹采样点所需的参数或表达式
    std::printf("wrote %s (%zu samples)\n", out.c_str(), traj.size());  // 输出诊断信息，记录导出轨迹采样点的情况
  }  // 结束条件分支（导出轨迹采样点）
  return 0;  // 导出轨迹采样点，返回0
}  // 结束main函数
