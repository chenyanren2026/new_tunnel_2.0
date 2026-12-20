// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// Latency benchmark for the tunnel navigation core, on the real rmuc_2027 map.
//
// The numbers printed here drive the design:
//  * a committed plan has to be ready inside the gate window (~0.5 s), so it
//    must cost far less than that;
//  * the tracker runs at 50-100 Hz in the bore, so it must cost microseconds.
#include <algorithm>  // 引入algorithm的声明
#include <chrono>  // 引入chrono的声明
#include <cmath>  // 引入cmath的声明
#include <cstdio>  // 引入cstdio的声明
#include <cstdlib>  // 引入cstdlib的声明
#include <fstream>  // 引入fstream的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/min_snap.hpp"  // 引入min_snap的声明
#include "tunnel_nav_core/planner.hpp"  // 引入planner的声明
#include "tunnel_nav_core/tracker.hpp"  // 引入tracker的声明

namespace {  // 限制辅助实现仅在当前编译单元可见

using Clock = std::chrono::steady_clock;  // 为后续声明引入简写类型名

double msSince(Clock::time_point t0) {  // 定义函数，用于测量耗时
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();  // 测量耗时，返回表达式的计算结果
}  // 结束msSince函数

void report(std::vector<double> v, const char* name) {  // 定义函数，用于统计样本分布
  if (v.empty()) return;  // 统计样本分布，满足条件则提前返回
  std::sort(v.begin(), v.end());  // 将样本排序，用于统计样本分布
  double sum = 0.0;  // 将sum设为0.0，用于统计样本分布
  for (double x : v) sum += x;  // 逐个读取v中的元素以统计样本分布
  const size_t n = v.size();  // 记录当前元素个数，用于统计样本分布
  std::printf("%-32s mean %7.3f  p50 %7.3f  p95 %7.3f  p99 %7.3f  max %7.3f   (n=%zu)\n", name,  // 调用标准库完成统计样本分布
              sum / static_cast<double>(n), v[n / 2], v[(n * 95) / 100], v[(n * 99) / 100], v.back(), n);  // 补充统计样本分布所需的参数或表达式
}  // 结束report函数

struct Rng {  // 定义Rng，用于生成可复现的随机输入
  unsigned s{0x9e3779b9u};  // 声明s，用于生成可复现的随机输入
  double next() {  // 定义函数，用于生成可复现的随机输入
    s = s * 1664525u + 1013904223u;  // 生成可复现的随机输入，计算s
    return static_cast<double>(s >> 8) / 16777216.0;  // 生成可复现的随机输入，返回表达式的计算结果
  }  // 结束next函数
  double range(double a, double b) { return a + (b - a) * next(); }  // 直接返回a + (b - a) * next()
};  // 结束结构体定义（生成可复现的随机输入）

std::string defaultMapPath() {  // 定义函数，用于定位基准地图
  if (const char* env = std::getenv("TNAV_MAP")) return env;  // 定位基准地图，满足条件则提前返回
  const char* candidates[] = {  // 定位基准地图，设置candidates
      "src/tunnel_nav_ros/maps/rmuc_2027.yaml",  // 提供定位基准地图所需的文本内容
      "../tunnel_nav_ros/maps/rmuc_2027.yaml",  // 提供定位基准地图所需的文本内容
      "maps/rmuc_2027.yaml",  // 提供定位基准地图所需的文本内容
      "rmuc_2027.yaml",  // 提供定位基准地图所需的文本内容
  };  // 结束定位基准地图的当前作用域
  for (const char* c : candidates) {  // 逐个读取candidates中的元素以定位基准地图
    std::ifstream f(c);  // 打开输入文件，准备定位基准地图
    if (f.good()) return c;  // 定位基准地图，满足条件则提前返回
  }  // 结束遍历（定位基准地图）
  return candidates[0];  // 定位基准地图，返回candidates[0]
}  // 结束defaultMapPath函数

}  // namespace  // 结束命名空间

int main(int argc, char** argv) {  // 定义函数，用于测量地图初始化
  const std::string map_yaml = argc > 1 ? argv[1] : defaultMapPath();  // 测量地图初始化，根据条件选取地图描述文件

  tnav::OccupancyGrid grid;  // 声明占据栅格，用于测量地图初始化
  std::string err;  // 声明err，用于测量地图初始化
  if (!grid.load(map_yaml, &err)) {  // 检查grid.load是否返回否，决定如何继续测量地图初始化
    std::printf("cannot load map: %s\n", err.c_str());  // 输出诊断信息，记录测量地图初始化的情况
    return 1;  // 测量地图初始化，返回1
  }  // 结束条件分支（测量地图初始化）

  tnav::PlannerParams pp;  // 声明pp，用于测量地图初始化
  tnav::TunnelPlanner planner;  // 声明planner，用于测量地图初始化
  const Clock::time_point t0 = Clock::now();  // 读取当前时刻，用于测量地图初始化
  planner.configure(pp, std::make_shared<tnav::OccupancyGrid>(grid));  // 调用planner.configure完成测量地图初始化中的当前步骤
  std::printf("configure (map + ESDF 600x360)        %7.2f ms\n", msSince(t0));  // 输出诊断信息，记录测量地图初始化的情况

  // the south bore, measured on rmuc_2027.pgm (walls at y = 0.65 / 1.45)
  tnav::TunnelSpec south;  // 声明south，用于设置南侧通道
  south.id = 0;  // 将隧道标识设为0，用于设置南侧通道
  south.name = "south";  // 设置南侧通道，设置名称
  south.p0 = tnav::Vec2(12.60, 1.075);  // 设置南侧通道，设置south.p0
  south.p1 = tnav::Vec2(15.45, 1.075);  // 设置南侧通道，设置south.p1
  south.width = 0.75;  // 设置南侧通道，设置通道净宽（米）
  south.clearance = 0.30;  // 设置南侧通道，设置顶部净空（米）

  const tnav::Vec2 axis = south.axis();  // 设置南侧通道，设置通道轴向
  const double lead = 2.0 + pp.v_max * 0.35;  // gate distance used by the FSM  // 设置南侧通道，计算lead
  const tnav::Vec2 gate_a = south.mouthA() - axis * lead;  // 设置南侧通道，计算gate_a
  // on the far side the road is only ~2 m deep before the field wall, so the
  // reverse gate has to be closer to the mouth than the forward one
  const tnav::Vec2 gate_b = south.mouthB() + axis * 1.95;  // 设置南侧通道，计算gate_b

  // --- 1. committed plan: the pose the robot holds when it takes over
  {  // 开始测量门线规划
    std::vector<double> ms;  // 声明ms，用于测量门线规划
    int fails = 0;  // 将fails设为0，用于测量门线规划
    for (int i = 0; i < 200; ++i) {  // 测量门线规划，逐项遍历并更新i
      const bool reverse = (i % 2) == 1;  // 测量门线规划，设置是否交换两端通行方向
      const double wobble = 0.035 * ((i % 5) - 2);  // +/- 2 deg heading noise  // 测量门线规划，计算wobble
      const tnav::Pose2 start = reverse ? tnav::Pose2{gate_b.x, gate_b.y, axis.angle() + tnav::kPi + wobble}  // 测量门线规划，计算起点
                                        : tnav::Pose2{gate_a.x, gate_a.y, axis.angle() + wobble};  // 补充测量门线规划所需的参数或表达式
      const Clock::time_point a = Clock::now();  // 读取当前时刻，用于测量门线规划
      const tnav::PlanResult r = planner.planThroughTunnel(start, south, reverse, 3.0);  // 生成指定通道的路径和时序轨迹，用于测量门线规划
      ms.push_back(msSince(a));  // 向序列末尾追加元素，用于测量门线规划
      if (!r.success) {  // 测量门线规划，检查r.是否失败
        ++fails;  // 测量门线规划，递增fails
        if (fails <= 4) std::printf("  fail: %s\n", r.reason.c_str());  // 测量门线规划，判断是否进入该分支
      }  // 结束条件分支（测量门线规划）
    }  // 结束遍历（测量门线规划）
    report(ms, "committed plan [ms]");  // 调用report完成测量门线规划中的当前步骤
    std::printf("%-32s %d/200\n", "committed plan failures", fails);  // 输出诊断信息，记录测量门线规划的情况
  }  // 结束测量门线规划的当前作用域

  // --- 2. plan from a plausible approach pose anywhere around the gate
  {  // 开始测量随机起点规划
    std::vector<double> ms;  // 声明ms，用于测量随机起点规划
    int fails = 0;  // 将fails设为0，用于测量随机起点规划
    int n = 0;  // 将n设为0，用于测量随机起点规划
    Rng rng;  // 声明rng，用于测量随机起点规划
    for (int i = 0; i < 200; ++i) {  // 测量随机起点规划，逐项遍历并更新i
      const double ang = rng.range(-tnav::kPi, tnav::kPi);  // 测量随机起点规划，设置ang
      const double d = rng.range(2.0, 7.0);  // 测量随机起点规划，设置d
      const tnav::Pose2 start{gate_a.x + d * std::cos(ang), gate_a.y + d * std::sin(ang), rng.range(-tnav::kPi, tnav::kPi)};  // 声明起点，用于测量随机起点规划
      // only poses a real gate would accept: whole footprint free
      if (!planner.grid().isFree(start.pos()) || planner.esdf().at(start.pos()) < 0.42) continue;  // 测量随机起点规划，跳过不符合条件的当前项
      ++n;  // 测量随机起点规划，递增n
      const Clock::time_point a = Clock::now();  // 读取当前时刻，用于测量随机起点规划
      const tnav::PlanResult r = planner.planThroughTunnel(start, south, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于测量随机起点规划
      ms.push_back(msSince(a));  // 向序列末尾追加元素，用于测量随机起点规划
      if (!r.success) {  // 测量随机起点规划，检查r.是否失败
        ++fails;  // 测量随机起点规划，递增fails
        if (fails <= 4) std::printf("  fail-any: %s\n", r.reason.c_str());  // 测量随机起点规划，判断是否进入该分支
      }  // 结束条件分支（测量随机起点规划）
    }  // 结束遍历（测量随机起点规划）
    report(ms, "plan from anywhere [ms]");  // 调用report完成测量随机起点规划中的当前步骤
    std::printf("%-32s %d/%d\n", "from-anywhere plan failures", fails, n);  // 输出诊断信息，记录测量随机起点规划的情况
  }  // 结束测量随机起点规划的当前作用域

  // --- 3. corridor + timing only, to show where the milliseconds go
  {  // 开始分解规划开销
    std::vector<double> ms;  // 声明ms，用于分解规划开销
    tnav::TimingParams tp;  // 声明tp，用于分解规划开销
    tp.v_max = pp.v_max;  // 分解规划开销，设置速度上限
    for (int i = 0; i < 200; ++i) {  // 分解规划开销，逐项遍历并更新i
      const tnav::PlanResult r = planner.planThroughTunnel(tnav::Pose2{gate_a.x, gate_a.y, axis.angle()}, south, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于分解规划开销
      if (!r.success) continue;  // 分解规划开销，跳过不符合条件的当前项
      const Clock::time_point a = Clock::now();  // 读取当前时刻，用于分解规划开销
      tnav::Trajectory tr;  // 声明tr，用于分解规划开销
      std::string e2;  // 声明e2，用于分解规划开销
      tnav::buildTrajectory(r.path, tp, &tr, &e2);  // 调用tnav::buildTrajectory完成分解规划开销中的当前步骤
      ms.push_back(msSince(a));  // 向序列末尾追加元素，用于分解规划开销
    }  // 结束遍历（分解规划开销）
    report(ms, "timing pass only [ms]");  // 调用report完成分解规划开销中的当前步骤
  }  // 结束分解规划开销的当前作用域

  // --- 4. tracker update: runs at 50-100 Hz in the bore
  {  // 开始测量跟踪器单步耗时
    const tnav::PlanResult r = planner.planThroughTunnel(tnav::Pose2{gate_a.x, gate_a.y, axis.angle()}, south, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于测量跟踪器单步耗时
    if (r.success) {  // 测量跟踪器单步耗时，检查r.是否成功
      tnav::Trajectory traj(r.traj);  // 声明带时标的轨迹，用于测量跟踪器单步耗时
      tnav::TunnelTracker tracker;  // 声明tracker，用于测量跟踪器单步耗时
      tracker.configure(tnav::TrackerParams{});  // 调用tracker.configure完成测量跟踪器单步耗时中的当前步骤
      tracker.setTrajectory(traj);  // 调用tracker.setTrajectory完成测量跟踪器单步耗时中的当前步骤
      const tnav::Pose2 home{traj[0].x, traj[0].y, traj[0].yaw};  // 声明home，用于测量跟踪器单步耗时
      tracker.reset(home);  // 调用tracker.reset完成测量跟踪器单步耗时中的当前步骤
      std::vector<double> us;  // 声明us，用于测量跟踪器单步耗时
      us.reserve(5000);  // 预留容量，减少扩容复制，用于测量跟踪器单步耗时
      tnav::Pose2 pose = home;  // 测量跟踪器单步耗时，设置pose
      for (int i = 0; i < 5000; ++i) {  // 测量跟踪器单步耗时，逐项遍历并更新i
        const Clock::time_point a = Clock::now();  // 读取当前时刻，用于测量跟踪器单步耗时
        const tnav::Twist cmd = tracker.update(pose, tnav::Twist{}, 0.02);  // 测量跟踪器单步耗时，设置cmd
        us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - a).count());  // 向序列末尾追加元素，用于测量跟踪器单步耗时
        pose.x += cmd.vx * 0.02;  // 测量跟踪器单步耗时，累加pose.x
        pose.y += cmd.vy * 0.02;  // 测量跟踪器单步耗时，累加pose.y
        pose.yaw += cmd.wz * 0.02;  // 测量跟踪器单步耗时，累加平面航向角
        if (tracker.finished() || tracker.aborted()) {  // 综合检查测量跟踪器单步耗时所依赖的条件
          pose = home;  // 测量跟踪器单步耗时，设置pose
          tracker.reset(home);  // 调用tracker.reset完成测量跟踪器单步耗时中的当前步骤
        }  // 结束条件分支（测量跟踪器单步耗时）
      }  // 结束遍历（测量跟踪器单步耗时）
      report(us, "tracker.update [us]");  // 调用report完成测量跟踪器单步耗时中的当前步骤
      std::printf("%-32s %zu points, %.3f s, %.2f m\n", "trajectory", traj.size(), traj.duration(), traj.length());  // 输出诊断信息，记录测量跟踪器单步耗时的情况
    }  // 结束条件分支（测量跟踪器单步耗时）
  }  // 结束测量跟踪器单步耗时的当前作用域

  // --- 5. optional min-snap backend (experimental, see docs/PERFORMANCE.md)
  {  // 开始评估最小突变度算法
    const tnav::PlanResult r = planner.planThroughTunnel(tnav::Pose2{gate_a.x, gate_a.y, axis.angle()}, south, false, 3.0);  // 生成指定通道的路径和时序轨迹，用于评估最小突变度算法
    if (r.success) {  // 评估最小突变度算法，检查r.是否成功
      std::vector<double> ms;  // 声明ms，用于评估最小突变度算法
      int ok = 0;  // 将ok设为0，用于评估最小突变度算法
      std::string last;  // 声明last，用于评估最小突变度算法
      for (int i = 0; i < 30; ++i) {  // 评估最小突变度算法，逐项遍历并更新i
        tnav::Trajectory tr;  // 声明tr，用于评估最小突变度算法
        std::string e2;  // 声明e2，用于评估最小突变度算法
        const tnav::TimingParams tp;  // 声明tp，用于评估最小突变度算法
        tnav::MinSnapParams mp;  // 声明mp，用于评估最小突变度算法
        const Clock::time_point a = Clock::now();  // 读取当前时刻，用于评估最小突变度算法
        const bool good = tnav::minSnapTrajectory(r.path, tp, mp, &tr, &e2);  // 评估最小突变度算法，设置good
        ms.push_back(msSince(a));  // 向序列末尾追加元素，用于评估最小突变度算法
        if (good) ++ok;  // 评估最小突变度算法，判断是否进入该分支
        last = e2;  // 评估最小突变度算法，设置last
      }  // 结束遍历（评估最小突变度算法）
      report(ms, "min-snap solve [ms]");  // 调用report完成评估最小突变度算法中的当前步骤
      std::printf("%-32s %d/30 (%s)\n", "min-snap successes", ok, last.c_str());  // 输出诊断信息，记录评估最小突变度算法的情况
    }  // 结束条件分支（评估最小突变度算法）
  }  // 结束评估最小突变度算法的当前作用域

  return 0;  // 评估最小突变度算法，返回0
}  // 结束main函数
