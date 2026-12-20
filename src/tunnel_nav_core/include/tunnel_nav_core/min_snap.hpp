// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Optional "min_snap" backend: classical quintic minimum-snap interpolation
// (Mellinger & Kumar) solved as one dense KKT system, no OSQP.
//
// The TDT toolbox solves the same problem with OSQP + Eigen on every request
// (measured 1.3-3.9 ms mean, 126 ms tail). Here the KKT matrix is small
// (<= 150 unknowns for a 12 m path) and is factorised with a plain pivoted LU,
// which gives one deterministic solve in the low milliseconds and cannot fail to
// converge. The result is validated against the footprint and discarded in favour
// of the profile backend if it leaves the corridor.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/timing.hpp"  // 引入timing的声明
#include "tunnel_nav_core/trajectory.hpp"  // 引入trajectory的声明
#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

struct MinSnapParams {  // 定义MinSnapParams，用于多项式轨迹
  double seg_len{0.6};   // waypoint spacing  // 声明seg_len，用于多项式轨迹
  int max_segments{24};  // 声明max_segments，用于多项式轨迹
  double dt{0.01};  // 声明时间间隔，用于多项式轨迹
};  // 结束结构体定义（多项式轨迹）

bool minSnapTrajectory(const std::vector<Vec2>& path, const TimingParams& tp, const MinSnapParams& mp,  // 声明接口，用于多项式轨迹
                       Trajectory* out, std::string* err);  // 补充多项式轨迹所需的参数或表达式

// Dense A x = b, in-place, partial pivoting. Exposed for tests.
bool solveDense(std::vector<double> a, std::vector<double> b, int n, std::vector<double>* x);  // 声明接口，用于多项式轨迹

}  // namespace tnav  // 结束命名空间
