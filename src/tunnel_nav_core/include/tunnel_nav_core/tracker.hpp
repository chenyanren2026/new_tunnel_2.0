// Copyright 2026 tunnel_nav authors. Apache-2.0.
// TunnelTracker: spatially parameterised tracking with curvature feed-forward.
//
// Why not MPPI / pure pursuit inside a 0.80 m bore:
//  * pure pursuit bakes a lateral error of L^2/(2R) into every curve;
//  * MPPI evaluates thousands of rollouts per cycle and its sampling noise is
//    the same order as the 5 cm lateral budget of a 0.70 m wide robot;
//  * both react to error instead of not producing it.
// This tracker consumes the reference curvature directly (feed-forward), adds a
// PD term on the lateral error, and expresses the result as a world velocity
// that is rotated into the chassis frame, so heading error is corrected for
// free on an omni base.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/trajectory.hpp"  // 引入trajectory的声明
#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

class TunnelTracker {  // 定义TunnelTracker，用于轨迹跟踪
 public:  // 以下接口对调用者开放
  void configure(const TrackerParams& p) { p_ = p; }  // 轨迹跟踪，设置p_
  void setTrajectory(const Trajectory& traj);  // 声明接口，用于轨迹跟踪

  // Re-seeds progress by projecting the current pose on the trajectory.
  void reset(const Pose2& robot);  // 声明接口，用于轨迹跟踪

  // Main control step. `dt` <= 0 means "use the internal clock estimate".
  Twist update(const Pose2& robot, const Twist& body_vel, double dt);  // 声明update，用于轨迹跟踪

  double progress() const { return s_; }  // 直接返回进度
  double lateralError() const { return e_; }  // 直接返回e_
  double headingError() const { return e_yaw_; }  // 直接返回e_yaw_
  double remaining() const { return traj_.length() - s_; }  // 直接返回剩余路程（米）
  bool finished() const { return finished_; }  // 直接返回是否完成
  bool aborted() const { return aborted_; }  // 直接返回是否中止
  const std::string& abortReason() const { return abort_reason_; }  // 声明abortReason，用于轨迹跟踪
  const Trajectory& trajectory() const { return traj_; }  // 声明轨迹，用于轨迹跟踪
  double referenceSpeed() const { return v_ref_; }  // 直接返回v_ref_
  double timeToFinish() const { return std::max(0.0, traj_.duration() - t_traj_); }  // 直接返回std::max(0.0, traj_.duration() - t_traj_)

  // Speed override from the supervisor (e.g. slow down for a tight bore).
  void setSpeedScale(double s) { speed_scale_ = clamp(s, 0.0, 1.5); }  // 轨迹跟踪，限制取值范围得到参考速度比例
  // Constant lateral offset target, meters (calibration hook).
  void setLateralBias(double b) { lat_bias_ = b; }  // 轨迹跟踪，设置lat_bias_
  void abort(const std::string& why) {  // 声明接口，用于轨迹跟踪
    aborted_ = true;  // 将是否中止置为真（轨迹跟踪）
    abort_reason_ = why;  // 轨迹跟踪，设置中止原因
  }  // 结束abort函数

 private:  // 以下细节仅在类内部访问
  TrackerParams p_;  // 声明p_，用于轨迹跟踪
  Trajectory traj_;  // 声明带时标的轨迹，用于轨迹跟踪
  double s_{0.0};  // 声明s_，用于轨迹跟踪
  double e_{0.0};  // 声明e_，用于轨迹跟踪
  double e_prev_{0.0};  // 声明上次记录的横偏，用于轨迹跟踪
  double e_dot_{0.0};  // 声明横偏变化率，用于轨迹跟踪
  double e_yaw_{0.0};  // 声明当前航向与参考航向之差，用于轨迹跟踪
  double v_ref_{0.0};  // 声明纵向参考速度，用于轨迹跟踪
  double t_traj_{0.0};  // 声明t_traj_，用于轨迹跟踪
  double lat_bias_{0.0};  // 声明lat_bias_，用于轨迹跟踪
  double speed_scale_{1.0};  // 声明参考速度比例，用于轨迹跟踪
  bool finished_{false};  // 声明是否完成，用于轨迹跟踪
  bool aborted_{false};  // 声明是否中止，用于轨迹跟踪
  bool seeded_{false};  // 声明seeded_，用于轨迹跟踪
  std::string abort_reason_;  // 声明中止原因，用于轨迹跟踪
};  // 结束类定义（轨迹跟踪）

}  // namespace tnav  // 结束命名空间
