// Copyright 2026 tunnel_nav authors. Apache-2.0.
// TunnelPlanner: start pose -> aligned entry -> straight bore -> aligned exit,
// with a verified safe-flight corridor and a curvature-limited time profile.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <memory>  // 引入memory的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/astar.hpp"  // 引入astar的声明
#include "tunnel_nav_core/occupancy_map.hpp"  // 引入occupancy_map的声明
#include "tunnel_nav_core/path.hpp"  // 引入path的声明
#include "tunnel_nav_core/timing.hpp"  // 引入timing的声明
#include "tunnel_nav_core/trajectory.hpp"  // 引入trajectory的声明
#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

class TunnelPlanner {  // 定义TunnelPlanner，用于穿洞规划
 public:  // 以下接口对调用者开放
  TunnelPlanner() = default;  // 调用TunnelPlanner完成穿洞规划中的当前步骤

  void configure(const PlannerParams& p, std::shared_ptr<const OccupancyGrid> grid);  // 声明接口，用于穿洞规划

  // Plans from `start` through the tunnel and `exit_lead` metres beyond the far
  // mouth (the point where the caller hands control back to the global planner).
  PlanResult planThroughTunnel(const Pose2& start, const TunnelSpec& tunnel, bool reverse = false,  // 生成指定通道的路径和时序轨迹，用于穿洞规划
                               double exit_lead = 3.0, double v_exit = 1.2);  // 穿洞规划，设置出口外延距离（米）

  // Convenience wrapper: entry/exit come from the request.
  PlanResult plan(const PlanRequest& req);  // 声明plan，用于穿洞规划

  const PlannerParams& params() const { return params_; }  // 声明params，用于穿洞规划
  const Esdf& esdf() const { return esdf_; }  // 声明障碍距离场，用于穿洞规划
  const OccupancyGrid& grid() const { return *grid_; }  // 声明占据栅格，用于穿洞规划
  bool ready() const { return static_cast<bool>(grid_); }  // 直接返回static_cast<bool>(grid_)

  // Gate distance from the entry mouth, after shortening the nominal lead-in
  // to the free room that is actually behind that mouth. The node must use the
  // same value for its Nav2 approach target, otherwise it can send the robot
  // to a point behind a wall on the north bore. `free_room`, when non-null,
  // receives the measured free distance along -axis (metres).
  double gateLeadIn(const TunnelSpec& tunnel, bool reverse, double* free_room = nullptr) const;  // 穿洞规划，设置free_room

  void setTiming(const TimingParams& tp) { timing_ = tp; }  // 穿洞规划，设置timing_
  const TimingParams& timing() const { return timing_; }  // 声明timing，用于穿洞规划

 private:  // 以下细节仅在类内部访问
  PlannerParams params_;  // 声明params_，用于穿洞规划
  TimingParams timing_;  // 声明timing_，用于穿洞规划
  std::shared_ptr<const OccupancyGrid> grid_;  // 声明占据栅格，用于穿洞规划
  Esdf esdf_;  // 声明障碍距离场，用于穿洞规划
};  // 结束类定义（穿洞规划）

}  // namespace tnav  // 结束命名空间
