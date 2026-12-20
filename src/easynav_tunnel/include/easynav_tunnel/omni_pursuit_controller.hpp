// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// Holonomic (omni / mecanum / swerve) path follower for EasyNav.
//
// Why this exists.  Every controller shipped with EasyNav is differential-drive:
// RobotLimits has max_linear_vel for x and nothing for y, RegulatedPurePursuit
// publishes linear.x only, and VffController explicitly zeroes linear.y.  The
// tunnel infantry chassis is holonomic and, in the field, *needs* the lateral axis:
// the base can move toward the path while turning independently. At a bore,
// the velocity follows the centreline and the yaw controller keeps the folded
// footprint within the available width.
//
#ifndef EASYNAV_TUNNEL__OMNI_PURSUIT_CONTROLLER_HPP_  // 按编译环境选择实现
#define EASYNAV_TUNNEL__OMNI_PURSUIT_CONTROLLER_HPP_  // 按编译环境选择实现

#include <cstddef>  // 引入cstddef的声明
#include <string>  // 引入string的声明

#include "geometry_msgs/msg/point.hpp"  // 引入point的声明
#include "geometry_msgs/msg/point_stamped.hpp"  // 引入point_stamped的声明
#include "geometry_msgs/msg/pose.hpp"  // 引入pose的声明
#include "geometry_msgs/msg/twist_stamped.hpp"  // 引入twist_stamped的声明
#include "nav_msgs/msg/odometry.hpp"  // 引入odometry的声明
#include "nav_msgs/msg/path.hpp"  // 引入path的声明
#include "rclcpp/rclcpp.hpp"  // 引入rclcpp的声明
#include "std_msgs/msg/header.hpp"  // 引入header的声明

#include "easynav_tunnel/bore_mask.hpp"  // 引入bore_mask的声明
#include "easynav_core/ControllerMethodBase.hpp"  // 引入ControllerMethodBase的声明
#include "easynav_common/types/NavState.hpp"  // 引入NavState的声明

namespace easynav  // 限定符号作用域
{  // 开始全向路径跟踪

/// \brief Omni-directional pure pursuit: lateral velocity is a first-class output.
class OmniPursuitController : public ControllerMethodBase  // 定义OmniPursuitController，用于全向路径跟踪
{  // 开始全向路径跟踪
public:  // 以下接口对调用者开放
  OmniPursuitController();  // 调用OmniPursuitController完成全向路径跟踪中的当前步骤
  ~OmniPursuitController() override;  // 补充全向路径跟踪所需的参数或表达式

  /// \brief Declares and reads parameters; throws std::runtime_error when invalid.
  void on_initialize() override;  // 声明接口，用于全向路径跟踪

  /// \brief Computes the next body-frame velocity command from the NavState.
  void update_rt(NavState & nav_state) override;  // 声明接口，用于全向路径跟踪

protected:  // 以下成员也可由派生类访问
  /// \brief How the heading is chosen while following the path.
  enum class HeadingMode  // 定义class，用于全向路径跟踪
  {  // 开始全向路径跟踪
    PATH,   ///< Face along the path tangent at the carrot (default: enter bores straight).  // 补充全向路径跟踪所需的参数或表达式
    GOAL,   ///< Face the goal's yaw the whole way (for docking-style approaches).  // 补充全向路径跟踪所需的参数或表达式
    FREE,   ///< Do not correct the heading at all (wz = 0).  // 补充全向路径跟踪所需的参数或表达式
    SPIN,   ///< Rotate in open space while tracking the path.  // 补充全向路径跟踪所需的参数或表达式
  };  // 结束全向路径跟踪的当前作用域

  /// \brief Publishes a stationary command and resets the translation ramps.
  void stop(  // 声明接口，用于全向路径跟踪
    NavState & nav_state, const std_msgs::msg::Header & header, double yaw_rate = 0.0);  // 全向路径跟踪，设置航向角速度

  /// \brief Hold position, spinning only when the current pose has tunnel clearance.
  void holdPosition(NavState & nav_state, const nav_msgs::msg::Odometry & odom);  // 声明接口，用于全向路径跟踪

  /// \brief Lookahead distance for the current speed.
  double getLookAheadDistance(double linear_vel) const;  // 声明接口，用于全向路径跟踪

  /// \brief Index of the path pose closest to \p position (3D distance: two floors can overlap).
  static std::size_t findClosestPoseIndex(  // 声明接口，用于全向路径跟踪
    const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & position);  // 指定全向路径跟踪所用的数据类型和参数

  /// \brief Point at \p lookahead_dist from \p position along \p path, interpolated.
  static geometry_msgs::msg::Point getLookAheadPoint(  // 声明接口，用于全向路径跟踪
    const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & position,  // 指定全向路径跟踪所用的数据类型和参数
    std::size_t start_index, double lookahead_dist);  // 指定全向路径跟踪所用的数据类型和参数

  /// \brief Yaw (rad) of a quaternion.
  static double yawOf(const geometry_msgs::msg::Quaternion & q);  // 声明yawOf，用于全向路径跟踪

  /// \brief Wraps an angle to (-pi, pi].
  static double wrapAngle(double angle);  // 声明wrapAngle，用于全向路径跟踪

  /// \brief Ramps \p target towards \p previous at \p rate * dt.
  static double ramp(double previous, double target, double rate, double dt);  // 声明ramp，用于全向路径跟踪

  // --- lookahead ---
  double lookahead_dist_{0.55};  // 声明固定前视距离，用于全向路径跟踪
  double min_lookahead_dist_{0.30};  // 声明最小前视距离，用于全向路径跟踪
  double max_lookahead_dist_{0.90};  // 声明最大前视距离，用于全向路径跟踪
  double lookahead_time_{0.8};  // 声明前视时长，用于全向路径跟踪
  bool use_velocity_scaled_lookahead_dist_{true};  // 声明use_velocity_scaled_lookahead_dist_，用于全向路径跟踪

  // --- gains and limits ---
  double max_linear_vel_{0.5};        ///< From robot_limits.max_linear_vel.  // 声明纵向速度上限，用于全向路径跟踪
  double min_linear_vel_{-0.2};       ///< From robot_limits.min_linear_vel.  // 声明min_linear_vel_，用于全向路径跟踪
  double max_angular_vel_{1.0};       ///< From robot_limits.max_angular_vel.  // 声明角速度上限，用于全向路径跟踪
  double max_linear_acc_{0.5};        ///< From robot_limits.max_linear_acc.  // 声明max_linear_acc_，用于全向路径跟踪
  double max_linear_decel_{1.0};      ///< From robot_limits.max_linear_decel.  // 声明max_linear_decel_，用于全向路径跟踪
  double max_angular_acc_{1.0};       ///< From robot_limits.max_angular_acc.  // 声明max_angular_acc_，用于全向路径跟踪
  double max_angular_decel_{2.0};     ///< From robot_limits.max_angular_decel.  // 声明max_angular_decel_，用于全向路径跟踪
  double max_lateral_vel_{0.0};       ///< 0 = same as max_linear_vel (the smoother caps there too).  // 声明横移速度上限，用于全向路径跟踪
  double max_lateral_acc_{3.0};       ///< RobotLimits has no lateral axis: own limit.  // 声明横向加速度上限，用于全向路径跟踪
  double k_lateral_{1.8};             ///< 1/s, lateral carrot offset -> vy.  // 声明k_lateral_，用于全向路径跟踪
  double k_heading_{2.2};             ///< 1/s, heading error -> wz.  // 声明k_heading_，用于全向路径跟踪
  double spin_rate_{0.8};             ///< Signed yaw rate in rad/s in SPIN mode.  // 声明自旋角速度，用于全向路径跟踪
  bool continuous_spin_{false};       ///< Keep spinning at rest in SPIN mode.  // 声明是否持续自旋，用于全向路径跟踪
  double goal_brake_accel_{0.0};     ///< Braking deceleration in m/s²; zero uses slow_radius.  // 声明goal_brake_accel_，用于全向路径跟踪
  double slow_radius_{0.9};           ///< m, start slowing down at this distance to the goal.  // 声明slow_radius_，用于全向路径跟踪
  double min_speed_scale_{0.30};      ///< Never crawl below this fraction while approaching.  // 声明min_speed_scale_，用于全向路径跟踪
  double lateral_deadband_{0.01};     ///< m, ignore tiny lateral offsets (odometry noise).  // 声明横偏死区，用于全向路径跟踪

  // --- goal ---
  double xy_goal_tolerance_{0.10};  // 声明xy_goal_tolerance_，用于全向路径跟踪
  double yaw_goal_tolerance_{0.15};  // 声明yaw_goal_tolerance_，用于全向路径跟踪
  HeadingMode heading_mode_{HeadingMode::PATH};  // 声明航向控制模式，用于全向路径跟踪

  std::vector<easynav_tunnel::BoreSpec> bores_;  // 声明通道列表，用于全向路径跟踪
  const easynav_tunnel::BoreSpec * active_bore_{nullptr};  // 声明正在跟踪的通道，用于全向路径跟踪
  double bore_direction_{1.0};  // 声明bore_direction_，用于全向路径跟踪
  double bore_yaw_{0.0};  // 声明bore_yaw_，用于全向路径跟踪
  bool bore_sideways_{false};  // 声明bore_sideways_，用于全向路径跟踪
  double folded_half_length_{0.30};  // 声明folded_half_length_，用于全向路径跟踪
  double folded_half_width_{0.33};  // 声明folded_half_width_，用于全向路径跟踪

  // --- state ---
  geometry_msgs::msg::TwistStamped cmd_vel_;  // 声明cmd_vel_，用于全向路径跟踪
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr lookahead_point_pub_;  // 声明lookahead_point_pub_，用于全向路径跟踪
  rclcpp::Time last_update_ts_;  // 声明last_update_ts_，用于全向路径跟踪
  double last_vx_{0.0};  // 声明上次纵向速度，用于全向路径跟踪
  double last_vy_{0.0};  // 声明上次横移速度，用于全向路径跟踪
  double last_w_{0.0};  // 声明上次角速度，用于全向路径跟踪
  double last_yaw_{0.0};  // 声明上次航向，用于全向路径跟踪
};  // 结束全向路径跟踪的当前作用域

}  // namespace easynav  // 结束命名空间

#endif  // EASYNAV_TUNNEL__OMNI_PURSUIT_CONTROLLER_HPP_  // 按编译环境选择实现
