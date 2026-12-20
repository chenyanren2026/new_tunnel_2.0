// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Curvature-limited time parameterisation ("profile" backend).
//
// This is the fast, deterministic part of the tunnelling pipeline: it turns a
// collision-free path into a time-stamped, jerk-smoothed reference. It is an
// order of magnitude cheaper than an OSQP minimum-snap problem, never fails, and
// keeps the exact same path, so a tracker can rely on it in a 2.9 m tunnel.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/trajectory.hpp"  // 引入trajectory的声明
#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

struct TimingParams {  // 定义TimingParams，用于轨迹时间分配
  double v_max{2.5};  // 声明速度上限，用于轨迹时间分配
  double a_lat{4.0};     // lateral acceleration used for the curvature limit  // 声明横向加速度，用于轨迹时间分配
  double a_long{3.5};    // acceleration  // 声明纵向加速度，用于轨迹时间分配
  double a_dec{4.5};     // braking  // 声明制动减速度，用于轨迹时间分配
  double jerk{25.0};  // 声明jerk，用于轨迹时间分配
  double v_start{0.0};  // 声明起点速度，用于轨迹时间分配
  double v_end{0.0};  // 声明终点速度，用于轨迹时间分配
  double ds{0.01};  // 声明弧长间隔，用于轨迹时间分配
  double dt{0.01};  // 声明时间间隔，用于轨迹时间分配
  double v_floor{0.05};  // 声明速度下限，用于轨迹时间分配
  double yaw_rate_max{3.0};  // limit applied to the heading profile  // 声明角速度上限，用于轨迹时间分配
  // Optional independent heading profile: an omni chassis does not have to
  // point where it drives, so the plan starts at the robot's current heading
  // and blends onto the path tangent over `yaw_align` metres. Without this the
  // robot is asked for a 90 degree heading step at s = 0.
  bool has_yaw_start{false};  // 声明是否指定初始航向，用于轨迹时间分配
  double yaw_start{0.0};  // 声明初始航向，用于轨迹时间分配
  double yaw_align{3.0};  // 声明航向过渡长度，用于轨迹时间分配
};  // 结束结构体定义（轨迹时间分配）

bool buildTrajectory(const std::vector<Vec2>& path, const TimingParams& tp, Trajectory* out, std::string* err);  // 声明接口，用于轨迹时间分配

}  // namespace tnav  // 结束命名空间
