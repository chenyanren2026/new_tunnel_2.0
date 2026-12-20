// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// See omni_pursuit_controller.hpp for why EasyNav needs a holonomic controller.
#include "easynav_tunnel/omni_pursuit_controller.hpp"  // 引入omni_pursuit_controller的声明

#include <algorithm>  // 引入algorithm的声明
#include <cmath>  // 引入cmath的声明
#include <limits>  // 引入limits的声明
#include <stdexcept>  // 引入stdexcept的声明
#include <string>  // 引入string的声明

#include "ament_index_cpp/get_package_share_directory.hpp"  // 引入get_package_share_directory的声明
#include "nav_msgs/msg/odometry.hpp"  // 引入odometry的声明
#include "easynav_common/Parameters.hpp"  // 引入Parameters的声明
#include "easynav_system/GoalManager.hpp"  // 引入GoalManager的声明

namespace easynav  // 限定符号作用域
{  // 开始全向跟踪常量

namespace  // 限制辅助实现仅在当前编译单元可见
{  // 开始全向跟踪常量
constexpr double kPi = 3.14159265358979323846;  // 全向跟踪常量，设置kPi
constexpr double kBoreExitClearance = 0.48;  // 全向跟踪常量，设置kBoreExitClearance
constexpr double kBoreReadyDistance = 0.95;  // 全向跟踪常量，设置kBoreReadyDistance
constexpr double kBoreSideClearance = 0.20;  // 全向跟踪常量，设置kBoreSideClearance
constexpr double kBoreWallMargin = 0.02;  // 全向跟踪常量，设置kBoreWallMargin
constexpr double kBoreApproachDistance = 3.0;  // 全向跟踪常量，设置kBoreApproachDistance
constexpr double kBoreLookahead = 4.2;  // 全向跟踪常量，设置kBoreLookahead
}  // namespace  // 结束命名空间

OmniPursuitController::OmniPursuitController() = default;  // 调用OmniPursuitController::OmniPursuitController完成全向跟踪常量中的当前步骤
OmniPursuitController::~OmniPursuitController() = default;  // 补充全向跟踪常量所需的参数或表达式

double  // 补充全向跟踪常量所需的参数或表达式
OmniPursuitController::yawOf(const geometry_msgs::msg::Quaternion & q)  // 定义函数，用于由四元数提取航向
{  // 开始由四元数提取航向
  // atan2 of the yaw, without pulling tf2 in for four lines of arithmetic.
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);  // 由四元数提取航向，计算siny
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);  // 由四元数提取航向，计算cosy
  return std::atan2(siny, cosy);  // 由四元数提取航向，返回std::atan2(siny, cosy)
}  // 结束由四元数提取航向的当前作用域

double  // 补充由四元数提取航向所需的参数或表达式
OmniPursuitController::wrapAngle(double angle)  // 定义函数，用于将角差归一化
{  // 开始将角差归一化
  while (angle > kPi) {  // 将角差归一化，条件成立时继续迭代
    angle -= 2.0 * kPi;  // 将角差归一化，递减更新angle
  }  // 结束循环（将角差归一化）
  while (angle <= -kPi) {  // 将角差归一化，条件成立时继续迭代
    angle += 2.0 * kPi;  // 将角差归一化，累加angle
  }  // 结束循环（将角差归一化）
  return angle;  // 将角差归一化，返回angle
}  // 结束将角差归一化的当前作用域

double  // 补充将角差归一化所需的参数或表达式
OmniPursuitController::ramp(double previous, double target, double rate, double dt)  // 定义函数，用于限制单周期变化
{  // 开始限制单周期变化
  if (rate <= 0.0 || dt <= 0.0) {  // 限制单周期变化，检查rate不大于0.0 或 时间间隔不大于0.0是否成立
    return target;  // 限制单周期变化，返回target
  }  // 结束条件分支（限制单周期变化）
  const double step = rate * dt;  // 限制单周期变化，计算step
  return previous + std::clamp(target - previous, -step, step);  // 限制单周期变化，返回限制在上下界之间的值
}  // 结束限制单周期变化的当前作用域

void  // 补充限制单周期变化所需的参数或表达式
OmniPursuitController::on_initialize()  // 定义函数，用于读取跟踪参数
{  // 开始读取跟踪参数
  auto node = get_node();  // 读取跟踪参数，设置node
  const auto & plugin_name = get_plugin_name();  // 读取跟踪参数，设置plugin_name

  auto declare_and_get = [&node, &plugin_name](const std::string & name, auto & value) {  // 声明并配置读取跟踪参数所需参数
      easynav::declare_parameter_if_absent(*node, plugin_name + "." + name, value);  // 声明并配置.
      node->get_parameter(plugin_name + "." + name, value);  // 读取运行参数，用于读取跟踪参数
    };  // 结束读取跟踪参数的当前作用域

  declare_and_get("lookahead_dist", lookahead_dist_);  // 声明并配置固定前视距离
  declare_and_get("min_lookahead_dist", min_lookahead_dist_);  // 声明并配置最小前视距离
  declare_and_get("max_lookahead_dist", max_lookahead_dist_);  // 声明并配置最大前视距离
  declare_and_get("lookahead_time", lookahead_time_);  // 声明并配置前视时长
  declare_and_get("use_velocity_scaled_lookahead_dist", use_velocity_scaled_lookahead_dist_);  // 声明并配置use_velocity_scaled_lookahead_dist

  declare_and_get("max_lateral_vel", max_lateral_vel_);  // 声明并配置横移速度上限
  declare_and_get("max_lateral_acc", max_lateral_acc_);  // 声明并配置横向加速度上限
  declare_and_get("k_lateral", k_lateral_);  // 声明并配置k_lateral
  declare_and_get("k_heading", k_heading_);  // 声明并配置k_heading
  declare_and_get("spin_rate", spin_rate_);  // 声明并配置自旋角速度
  declare_and_get("continuous_spin", continuous_spin_);  // 声明并配置是否持续自旋
  declare_and_get("slow_radius", slow_radius_);  // 声明并配置slow_radius
  declare_and_get("goal_brake_accel", goal_brake_accel_);  // 声明并配置goal_brake_accel
  declare_and_get("min_speed_scale", min_speed_scale_);  // 声明并配置min_speed_scale
  declare_and_get("lateral_deadband", lateral_deadband_);  // 声明并配置横偏死区
  declare_and_get("xy_goal_tolerance", xy_goal_tolerance_);  // 声明并配置xy_goal_tolerance
  declare_and_get("yaw_goal_tolerance", yaw_goal_tolerance_);  // 声明并配置yaw_goal_tolerance

  declare_and_get("folded_half_length", folded_half_length_);  // 声明并配置folded_half_length
  declare_and_get("folded_half_width", folded_half_width_);  // 声明并配置folded_half_width
  if (!std::isfinite(folded_half_length_) || folded_half_length_ <= 0.0 ||  // 校验外廓，检查数值是否有限
    !std::isfinite(folded_half_width_) || folded_half_width_ <= 0.0)  // 合并校验外廓的判定条件
  {  // 开始校验外廓
    throw std::runtime_error("[" + plugin_name + "] invalid folded footprint dimensions");  // 抛出异常，说明校验外廓失败的原因
  }  // 结束校验外廓的当前作用域

  std::string tunnel_file;  // 声明tunnel_file，用于按配置载入隧道表
  std::string tunnel_package = "tunnel_nav_ros";  // 按配置载入隧道表，设置tunnel_package
  declare_and_get("tunnels_file", tunnel_file);  // 声明并配置tunnels_file
  declare_and_get("tunnels_package", tunnel_package);  // 声明并配置tunnels_package
  if (!tunnel_file.empty()) {  // 按配置载入隧道表，判断容器是否为空
    auto loaded = easynav_tunnel::loadBores(  // 按配置载入隧道表，设置loaded
      ament_index_cpp::get_package_share_directory(tunnel_package) + "/" + tunnel_file);  // 调用ament_index_cpp::get_package_share_directory完成按配置载入隧道表中的当前步骤
    if (!loaded.ok || loaded.bores.empty()) {  // 按配置载入隧道表，遇到无效输入时抛出异常
      throw std::runtime_error("Cannot load tunnel geometry: " + loaded.error);  // 抛出异常，说明按配置载入隧道表失败的原因
    }  // 结束条件分支（按配置载入隧道表）
    bores_ = std::move(loaded.bores);  // 将对象作为可移动值传递，用于按配置载入隧道表
  }  // 结束条件分支（按配置载入隧道表）

  std::string heading_mode = "path";  // 选择航向策略，设置航向控制模式
  declare_and_get("heading_mode", heading_mode);  // 声明并配置航向控制模式
  if (heading_mode == "path") {  // 选择航向策略，检查航向控制模式等于"路径"是否成立
    heading_mode_ = HeadingMode::PATH;  // 选择航向策略，设置航向控制模式
  } else if (heading_mode == "goal") {  // 选择航向策略，前一分支未命中时继续判断
    heading_mode_ = HeadingMode::GOAL;  // 选择航向策略，设置航向控制模式
  } else if (heading_mode == "free") {  // 选择航向策略，前一分支未命中时继续判断
    heading_mode_ = HeadingMode::FREE;  // 选择航向策略，设置航向控制模式
  } else if (heading_mode == "spin") {  // 选择航向策略，前一分支未命中时继续判断
    heading_mode_ = HeadingMode::SPIN;  // 选择航向策略，设置航向控制模式
  } else {  // 选择航向策略，处理其余情况
    throw std::runtime_error(  // 抛出异常，说明选择航向策略失败的原因
            "[" + plugin_name + "] heading_mode must be path, goal, free or spin, got '" +  // 提供选择航向策略所需的文本内容
            heading_mode + "'");  // 补充选择航向策略所需的参数或表达式
  }  // 结束选择航向策略的当前作用域
  if (!std::isfinite(spin_rate_)) {  // 选择航向策略，遇到无效输入时抛出异常
    throw std::runtime_error("[" + plugin_name + "] spin_rate must be finite");  // 抛出异常，说明选择航向策略失败的原因
  }  // 结束条件分支（选择航向策略）
  if (continuous_spin_ && heading_mode_ != HeadingMode::SPIN) {  // 选择航向策略，遇到无效输入时抛出异常
    throw std::runtime_error("[" + plugin_name + "] continuous_spin requires heading_mode: spin");  // 抛出异常，说明选择航向策略失败的原因
  }  // 结束条件分支（选择航向策略）

  // Velocity and acceleration limits come from the controller node's "robot_limits.*",
  // the same numbers the velocity smoother enforces on whatever this plugin publishes.
  const auto limits = get_robot_limits(  // 同步速度与加速度限制，设置limits
    {"max_linear_vel", "min_linear_vel", "max_angular_vel", "max_linear_accel",  // 补充同步速度与加速度限制所需的参数或表达式
      "max_linear_decel", "max_angular_accel", "max_angular_decel"});  // 提供同步速度与加速度限制所需的文本内容
  max_linear_vel_ = limits.max_linear_vel;  // 同步速度与加速度限制，设置纵向速度上限
  min_linear_vel_ = limits.min_linear_vel;  // 同步速度与加速度限制，设置min_linear_vel_
  max_angular_vel_ = limits.max_angular_vel;  // 同步速度与加速度限制，设置角速度上限
  max_linear_acc_ = limits.max_linear_acc;  // 同步速度与加速度限制，设置max_linear_acc_
  max_linear_decel_ = limits.max_linear_decel;  // 同步速度与加速度限制，设置max_linear_decel_
  max_angular_acc_ = limits.max_angular_acc;  // 同步速度与加速度限制，设置max_angular_acc_
  max_angular_decel_ = limits.max_angular_decel;  // 同步速度与加速度限制，设置max_angular_decel_

  // The lateral axis has no entry in RobotLimits (no stock controller uses it). Default to
  // the linear limit, which is exactly what the smoother clamps linear.y to anyway.
  if (max_lateral_vel_ <= 0.0) {  // 约束侧移速度，检查横移速度上限不大于0.0是否成立
    max_lateral_vel_ = max_linear_vel_;  // 约束侧移速度，设置横移速度上限
  }  // 结束条件分支（约束侧移速度）
  max_lateral_vel_ = std::min(max_lateral_vel_, max_linear_vel_);  // 约束侧移速度，取较小值得到横移速度上限

  if (lookahead_dist_ <= 0.0 || min_lookahead_dist_ <= 0.0 || max_lookahead_dist_ <  // 校验前视距离，判断是否进入该分支
    min_lookahead_dist_)  // 补充校验前视距离所需的参数或表达式
  {  // 开始校验前视距离
    throw std::runtime_error(  // 抛出异常，说明校验前视距离失败的原因
            "[" + plugin_name + "] invalid lookahead: dist " + std::to_string(lookahead_dist_) +  // 提供校验前视距离所需的文本内容
            ", min " + std::to_string(min_lookahead_dist_) + ", max " +  // 提供校验前视距离所需的文本内容
            std::to_string(max_lookahead_dist_));  // 调用std::to_string完成校验前视距离中的当前步骤
  }  // 结束校验前视距离的当前作用域

  lookahead_point_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>(  // 创建发布端，用于建立前视点可视化
    "lookahead_point", 10);  // 提供建立前视点可视化所需的文本内容
  last_update_ts_ = node->now();  // 读取当前时刻，用于建立前视点可视化

  RCLCPP_INFO(  // 输出诊断信息，记录建立前视点可视化的情况
    node->get_logger(),  // 调用get_logger完成建立前视点可视化中的当前步骤
    "[%s] omni pursuit: max vx %.2f m/s, max vy %.2f m/s, max wz %.2f rad/s, "  // 提供建立前视点可视化所需的文本内容
    "lookahead %.2f m, heading %s",  // 提供建立前视点可视化所需的文本内容
    plugin_name.c_str(), max_linear_vel_, max_lateral_vel_, max_angular_vel_,  // 调用plugin_name.c_str完成建立前视点可视化中的当前步骤
    lookahead_dist_, heading_mode.c_str());  // 补充建立前视点可视化所需的参数或表达式
}  // 结束建立前视点可视化的当前作用域

void  // 补充建立前视点可视化所需的参数或表达式
OmniPursuitController::stop(  // 定义函数，用于清除速度命令
  NavState & nav_state, const std_msgs::msg::Header & header, double yaw_rate)  // 补充清除速度命令所需的参数或表达式
{  // 开始清除速度命令
  cmd_vel_.header = header;  // 清除速度命令，设置cmd_vel_.header
  cmd_vel_.twist = geometry_msgs::msg::Twist();  // 清除速度命令，设置cmd_vel_.twist
  cmd_vel_.twist.angular.z = yaw_rate;  // 清除速度命令，设置cmd_vel_.twist.angular.z
  last_vx_ = 0.0;  // 将上次纵向速度设为0.0，用于清除速度命令
  last_vy_ = 0.0;  // 将上次横移速度设为0.0，用于清除速度命令
  last_w_ = yaw_rate;  // 清除速度命令，设置上次角速度
  last_update_ts_ = get_node()->now();  // 读取当前时刻，用于清除速度命令
  nav_state.set("cmd_vel", cmd_vel_);  // 更新共享导航状态，用于清除速度命令
}  // 结束清除速度命令的当前作用域

void  // 补充清除速度命令所需的参数或表达式
OmniPursuitController::holdPosition(NavState & nav_state, const nav_msgs::msg::Odometry & odom)  // 定义函数，用于驻留控制
{  // 开始驻留控制
  auto header = odom.header;  // 驻留控制，设置header
  header.stamp = get_node()->now();  // 读取当前时刻，用于驻留控制
  if (!continuous_spin_) {  // 驻留控制，输入不满足控制要求时停止跟踪
    stop(nav_state, header);  // 清零跟踪输出并更新共享状态
    return;  // 结束本次调用（驻留控制）
  }  // 结束条件分支（驻留控制）
  const auto & p = odom.pose.pose.position;  // 驻留控制，设置p
  const bool near_bore = std::any_of(bores_.begin(), bores_.end(), [&p](const auto & bore) {  // 驻留控制，设置near_bore
      const double dx = p.x - bore.x0;  // 驻留控制，计算横坐标差
      const double dy = p.y - bore.y0;  // 驻留控制，计算纵坐标差
      const double tx = bore.dir_x();  // 驻留控制，设置tx
      const double ty = bore.dir_y();  // 驻留控制，设置ty
      const double along = dx * tx + dy * ty;  // 驻留控制，计算along
      const double lateral = dy * tx - dx * ty;  // 驻留控制，计算lateral
      return along >= -kBoreReadyDistance && along <= bore.length() + kBoreReadyDistance &&  // 驻留控制，返回表达式的计算结果
             std::abs(lateral) <= bore.width * 0.5 + kBoreSideClearance;  // 调用std::abs完成驻留控制中的当前步骤
    });  // 结束驻留控制的当前作用域
  // The downstream smoother enforces the angular acceleration and deceleration limits.
  const double yaw_rate = near_bore ? 0.0 :  // 驻留控制，根据条件选取航向角速度
    std::clamp(spin_rate_, -max_angular_vel_, max_angular_vel_);  // 调用std::clamp完成驻留控制中的当前步骤
  stop(nav_state, header, yaw_rate);  // 停止平移，同时保留驻留策略指定的角速度
}  // 结束驻留控制的当前作用域

double  // 补充驻留控制所需的参数或表达式
OmniPursuitController::getLookAheadDistance(double linear_vel) const  // 定义函数，用于调整前视距离
{  // 开始调整前视距离
  if (!use_velocity_scaled_lookahead_dist_) {  // 调整前视距离，检查use_velocity_scaled_lookahead_dist_是否为假
    return lookahead_dist_;  // 调整前视距离，返回固定前视距离
  }  // 结束条件分支（调整前视距离）
  return std::clamp(std::fabs(linear_vel) * lookahead_time_, min_lookahead_dist_,  // 调整前视距离，返回限制在上下界之间的值
           max_lookahead_dist_);  // 补充调整前视距离所需的参数或表达式
}  // 结束调整前视距离的当前作用域

std::size_t  // 补充调整前视距离所需的参数或表达式
OmniPursuitController::findClosestPoseIndex(  // 定义函数，用于查找最近路径点
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & position)  // 指定查找最近路径点所用的数据类型和参数
{  // 开始查找最近路径点
  std::size_t closest = 0;  // 将最近路径点下标设为0，用于查找最近路径点
  double best = std::numeric_limits<double>::max();  // 查找最近路径点，设置best
  for (std::size_t i = 0; i < path.poses.size(); ++i) {  // 查找最近路径点，逐项遍历并更新i
    const auto & p = path.poses[i].pose.position;  // 查找最近路径点，设置p
    // 3D: a path on another floor can pass right over the robot.
    const double d = std::hypot(p.x - position.x, p.y - position.y, p.z - position.z);  // 查找最近路径点，计算向量长度得到d
    if (d < best) {  // 查找最近路径点，检查d小于best是否成立
      best = d;  // 查找最近路径点，设置best
      closest = i;  // 查找最近路径点，设置最近路径点下标
    }  // 结束条件分支（查找最近路径点）
  }  // 结束遍历（查找最近路径点）
  return closest;  // 查找最近路径点，返回最近路径点下标
}  // 结束查找最近路径点的当前作用域

geometry_msgs::msg::Point  // 补充查找最近路径点所需的参数或表达式
OmniPursuitController::getLookAheadPoint(  // 定义函数，用于沿路径选前视点
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & position,  // 指定沿路径选前视点所用的数据类型和参数
  std::size_t start_index, double lookahead_dist)  // 指定沿路径选前视点所用的数据类型和参数
{  // 开始沿路径选前视点
  const auto & poses = path.poses;  // 沿路径选前视点，设置poses
  geometry_msgs::msg::Point carrot = poses.back().pose.position;  // 沿路径选前视点，设置前视目标点
  const std::size_t first = std::min(start_index, poses.size() - 1);  // 沿路径选前视点，取较小值得到first

  for (std::size_t i = first + 1; i < poses.size(); ++i) {  // 沿路径选前视点，逐项遍历并更新i
    const auto & a = poses[i - 1].pose.position;  // 沿路径选前视点，计算a
    const auto & b = poses[i].pose.position;  // 沿路径选前视点，设置b
    const double d = std::hypot(b.x - position.x, b.y - position.y);  // 沿路径选前视点，计算向量长度得到d
    if (d >= lookahead_dist) {  // 沿路径选前视点，检查d不小于固定前视距离是否成立
      const double prev = std::hypot(a.x - position.x, a.y - position.y);  // 沿路径选前视点，计算向量长度得到prev
      const double span = d - prev;  // 沿路径选前视点，计算span
      const double t = span > 1e-9 ? std::clamp((lookahead_dist - prev) / span, 0.0, 1.0) : 1.0;  // 沿路径选前视点，计算t
      carrot.x = a.x + t * (b.x - a.x);  // 沿路径选前视点，计算carrot.x
      carrot.y = a.y + t * (b.y - a.y);  // 沿路径选前视点，计算carrot.y
      carrot.z = a.z + t * (b.z - a.z);  // 沿路径选前视点，计算carrot.z
      return carrot;  // 沿路径选前视点，返回前视目标点
    }  // 结束条件分支（沿路径选前视点）
  }  // 结束遍历（沿路径选前视点）
  return carrot;                       // the rest of the path is closer than the lookahead  // 沿路径选前视点，返回前视目标点
}  // 结束沿路径选前视点的当前作用域

void  // 补充沿路径选前视点所需的参数或表达式
OmniPursuitController::update_rt(NavState & nav_state)  // 从共享位姿和路径计算本周期全向速度
{  // 开始处理空闲状态
  const bool idle = nav_state.has("navigation_state") &&  // 处理空闲状态，设置idle
    nav_state.get_safe<easynav::GoalManager::State>("navigation_state") ==  // 读取共享状态的线程安全副本，用于处理空闲状态
    easynav::GoalManager::State::IDLE;  // 补充处理空闲状态所需的参数或表达式
  if (idle) {  // 处理空闲状态，检查idle是否成立
    active_bore_ = nullptr;  // 将正在跟踪的通道设为nullptr，用于处理空闲状态
  }  // 结束条件分支（处理空闲状态）

  std_msgs::msg::Header header;  // 声明header，用于处理空闲状态
  header.stamp = get_node()->now();  // 读取当前时刻，用于处理空闲状态
  if (!nav_state.has("robot_pose") || (!continuous_spin_ && idle)) {  // 没有位姿，或处于无需持续自旋的空闲状态时停止
    stop(nav_state, header);  // 清零跟踪输出并更新共享状态
    return;  // 结束本次调用（核对位姿时间和有效性）
  }  // 结束条件分支（核对位姿时间和有效性）

  const auto odom = nav_state.get_safe<nav_msgs::msg::Odometry>("robot_pose");  // 取出定位插件最近写入的位姿
  const rclcpp::Time odom_stamp(odom.header.stamp, get_node()->get_clock()->get_clock_type());  // 声明odom_stamp，用于核对位姿时间和有效性
  const double odom_age = (get_node()->now() - odom_stamp).seconds();  // 计算位姿时间戳相对节点时钟的滞后量
  const auto & robot = odom.pose.pose;  // 核对位姿时间和有效性，设置车体位姿
  const double yaw = yawOf(robot.orientation);  // 核对位姿时间和有效性，设置平面航向角
  if ((continuous_spin_ || !bores_.empty()) &&  // 持续自旋或存在隧道几何时额外核对位姿
    (odom_stamp.nanoseconds() == 0 || odom_age < -0.02 || odom_age > 0.25 ||  // 拦截零时间戳、过度超前或过期的估计
    !std::isfinite(robot.position.x) || !std::isfinite(robot.position.y) || !std::isfinite(yaw)))  // 检查位置和航向是否都为有限值
  {  // 开始核对位姿时间和有效性
    stop(nav_state, header);  // 清零跟踪输出并更新共享状态
    return;  // 结束本次调用（检查路径可用性）
  }  // 结束检查路径可用性的当前作用域

  if (idle || !nav_state.has("path")) {  // 空闲或尚无路径时按驻留策略处理
    holdPosition(nav_state, odom);  // 按驻留策略处理当前位姿
    return;  // 结束本次调用（检查路径可用性）
  }  // 结束条件分支（检查路径可用性）
  const auto & path = nav_state.get_safe<nav_msgs::msg::Path>("path");  // 取得当前路径副本以供本周期跟踪
  header.frame_id = path.header.frame_id;  // 检查路径可用性，设置参考坐标系

  if (path.poses.empty()) {  // 检查路径可用性，条件成立时转入驻留控制
    holdPosition(nav_state, odom);  // 按驻留策略处理当前位姿
    return;  // 结束本次调用（检查路径可用性）
  }  // 结束条件分支（检查路径可用性）
  for (const auto & pose : path.poses) {  // 逐个读取path.poses中的元素以检查路径可用性
    if (!std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y)) {  // 检查路径可用性，检查数值是否有限
      RCLCPP_WARN_THROTTLE(  // 输出诊断信息，记录检查路径可用性的情况
        get_node()->get_logger(), *get_node()->get_clock(), 2000,  // 调用get_node完成检查路径可用性中的当前步骤
        "[%s] non-finite path: stopping", get_plugin_name().c_str());  // 提供检查路径可用性所需的文本内容
      stop(nav_state, header);  // 清零跟踪输出并更新共享状态
      return;  // 结束本次调用（检查终点容差）
    }  // 结束条件分支（检查终点容差）
  }  // 结束遍历（检查终点容差）

  const auto & goal = path.poses.back().pose;  // 检查终点容差，设置目标
  const double goal_yaw = yawOf(goal.orientation);  // 检查终点容差，设置目标朝向

  // The strictest of this controller's tolerance and the system's: stopping earlier than
  // the system's tolerance would leave the goal unfinished.
  double xy_tol = xy_goal_tolerance_;  // 检查终点容差，设置位置容差
  double yaw_tol = yaw_goal_tolerance_;  // 检查终点容差，设置航向容差
  if (nav_state.has("goal_tolerance.position")) {  // 综合检查终点容差所依赖的条件
    xy_tol = std::min(xy_tol, nav_state.get_safe<double>("goal_tolerance.position"));  // 读取共享状态的线程安全副本，用于检查终点容差
  }  // 结束条件分支（检查终点容差）
  if (nav_state.has("goal_tolerance.yaw")) {  // 综合检查终点容差所依赖的条件
    yaw_tol = std::min(yaw_tol, nav_state.get_safe<double>("goal_tolerance.yaw"));  // 读取共享状态的线程安全副本，用于检查终点容差
  }  // 结束条件分支（检查终点容差）

  const double dist_to_goal = std::hypot(  // 检查终点容差，计算向量长度得到dist_to_goal
    goal.position.x - robot.position.x, goal.position.y - robot.position.y);  // 补充检查终点容差所需的参数或表达式
  const double yaw_error = wrapAngle(goal_yaw - yaw);  // 检查终点容差，计算航向角差

  if (dist_to_goal <= xy_tol && (continuous_spin_ || std::fabs(yaw_error) <= yaw_tol)) {  // 位置已到达时，按持续自旋设置决定是否还要检查朝向
    holdPosition(nav_state, odom);  // 按驻留策略处理当前位姿
    return;  // 结束本次调用（确定控制周期与前视点）
  }  // 结束条件分支（确定控制周期与前视点）

  double dt = (get_node()->now() - last_update_ts_).seconds();  // 确定控制周期与前视点，计算时间间隔
  if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0) {  // 确定控制周期与前视点，检查数值是否有限
    dt = 0.05;  // 确定控制周期与前视点，设置时间间隔
  }  // 结束条件分支（确定控制周期与前视点）
  last_update_ts_ = get_node()->now();  // 读取当前时刻，用于确定控制周期与前视点

  const std::size_t closest = findClosestPoseIndex(path, robot.position);  // 确定控制周期与前视点，设置最近路径点下标
  const bool spin_mode = heading_mode_ == HeadingMode::SPIN;  // 确定控制周期与前视点，设置spin_mode
  const double lookahead = getLookAheadDistance(std::hypot(last_vx_, last_vy_));  // 按上次平移速率求本轮前视距离
  const double cos_yaw = std::cos(yaw);  // 把上周期速度转入当前车体系，设置cos_yaw
  const double sin_yaw = std::sin(yaw);  // 把上周期速度转入当前车体系，设置sin_yaw
  const double yaw_change = yaw - last_yaw_;  // 计算自上次更新以来车体坐标轴转过的角度
  // Express the previous world-space command in the current body frame.
  const double prev_vx = std::cos(yaw_change) * last_vx_ + std::sin(yaw_change) * last_vy_;  // 把上一帧平移速度投影到当前车头方向
  const double prev_vy = -std::sin(yaw_change) * last_vx_ + std::cos(yaw_change) * last_vy_;  // 保留上一帧在当前车体左向的分量
  auto carrot = getLookAheadPoint(path, robot.position, closest, lookahead);  // 沿路径从最近点向前寻找追踪目标

  double tunnel_yaw = yaw;  // 把上周期速度转入当前车体系，设置tunnel_yaw
  double tunnel_speed = max_linear_vel_;  // 把上周期速度转入当前车体系，设置tunnel_speed
  bool tracking_tunnel = false;  // 将是否采用通道跟踪置为假（把上周期速度转入当前车体系）
  bool center_in_bore = false;  // 将车体中心是否在洞内置为假（把上周期速度转入当前车体系）
  double entry_speed_limit = max_linear_vel_;  // 把上周期速度转入当前车体系，设置entry_speed_limit
  double axis_x = 0.0;  // 将axis_x设为0.0，用于把上周期速度转入当前车体系
  double axis_y = 0.0;  // 将axis_y设为0.0，用于将位姿投影到隧道轴线
  double lateral_error = 0.0;  // 将有符号横向偏差（米）设为0.0，用于将位姿投影到隧道轴线
  for (const auto & bore : bores_) {  // 逐个读取bores_中的元素以将位姿投影到隧道轴线
    const double tx = bore.dir_x();  // 将位姿投影到隧道轴线，设置tx
    const double ty = bore.dir_y();  // 将位姿投影到隧道轴线，设置ty
    const double length = bore.length();  // 将位姿投影到隧道轴线，设置长度（米）
    const auto along = [&](const auto & point) {  // 定义局部回调，用于将位姿投影到隧道轴线
        return (point.x - bore.x0) * tx + (point.y - bore.y0) * ty;  // 点乘洞轴单位向量，得到距入口的有向距离
      };  // 结束将位姿投影到隧道轴线的当前作用域
    const auto cross = [&](const auto & point) {  // 定义局部回调，用于将位姿投影到隧道轴线
        return (point.y - bore.y0) * tx - (point.x - bore.x0) * ty;  // 叉积给出相对轴线的有符号横偏
      };  // 结束将位姿投影到隧道轴线的当前作用域
    const double s = along(robot.position);  // 车体中心沿通道轴离首端的有向距离
    const double lateral = cross(robot.position);  // 保留横偏符号以区分偏向左壁或右壁
    const double goal_s = along(goal.position);  // 计算终点在通道轴上的有向位置
    // Keep the exit heading when the goal is immediately outside this bore.
    // This lets an outbound-to-return mission reverse without spinning at the mouth.
    const bool goal_near_mouth = std::abs(cross(goal.position)) <= xy_tol * 0.5 &&  // 将位姿投影到隧道轴线，取绝对值得到goal_near_mouth
      ((goal_s >= -kBoreReadyDistance && goal_s < 0.0) ||  // 合并判断隧道与目标的相对位置的判定条件
      (goal_s > length && goal_s <= length + kBoreReadyDistance));  // 补充判断隧道与目标的相对位置所需的参数或表达式
    const double exit_clearance = goal_near_mouth ? kBoreReadyDistance : kBoreExitClearance;  // 判断隧道与目标的相对位置，根据条件选取exit_clearance
    if (s < -kBoreApproachDistance || s > length + kBoreApproachDistance ||  // 综合检查判断隧道与目标的相对位置所依赖的条件
      std::abs(lateral) > bore.width * 0.5 + kBoreApproachDistance)  // 调用标准库完成判断隧道与目标的相对位置
    {  // 开始判断隧道与目标的相对位置
      continue;  // 跳到下一次迭代（判断隧道与目标的相对位置）
    }  // 结束判断隧道与目标的相对位置的当前作用域
    const bool already_in_lane =  // 判断隧道与目标的相对位置，设置already_in_lane
      s >= 0.0 && s <= length && std::abs(lateral) < bore.width * 0.5;  // 补充判断隧道与目标的相对位置所需的参数或表达式
    bool route_uses_bore = false;  // 将route_uses_bore置为假（判断隧道与目标的相对位置）
    double remaining = std::hypot(  // 判定路径是否经过通道，计算向量长度得到剩余路程（米）
      path.poses[closest].pose.position.x - robot.position.x,  // 补充判定路径是否经过通道所需的参数或表达式
      path.poses[closest].pose.position.y - robot.position.y);  // 补充判定路径是否经过通道所需的参数或表达式
    for (std::size_t i = closest; i < path.poses.size() && remaining <= kBoreLookahead; ++i) {  // 判定路径是否经过通道，逐项遍历并更新i
      const auto & point = path.poses[i].pose.position;  // 判定路径是否经过通道，设置point
      const double path_s = along(point);  // 判定路径是否经过通道，设置path_s
      if (path_s > 0.0 && path_s < length && std::abs(cross(point)) < bore.width * 0.25) {  // 综合检查判定路径是否经过通道所依赖的条件
        route_uses_bore = true;  // 将route_uses_bore置为真（判定路径是否经过通道）
        break;  // 退出当前循环或分支（判定路径是否经过通道）
      }  // 结束条件分支（判定路径是否经过通道）
      if (i + 1 < path.poses.size()) {  // 判定路径是否经过通道，检查i + 1小于路径.poses.size是否成立
        const auto & next = path.poses[i + 1].pose.position;  // 判定路径是否经过通道，计算next
        remaining += std::hypot(next.x - point.x, next.y - point.y);  // 判定路径是否经过通道，累加剩余路程（米）
      }  // 结束条件分支（判定路径是否经过通道）
    }  // 结束遍历（判定路径是否经过通道）
    const bool clearing_exit = active_bore_ == &bore &&  // 判定路径是否经过通道，设置clearing_exit
      (bore_direction_ > 0.0 ? s >= length && s < length + exit_clearance :  // 补充判定路径是否经过通道所需的参数或表达式
      s <= 0.0 && s > -exit_clearance);  // 补充判定路径是否经过通道所需的参数或表达式
    if (!already_in_lane && !route_uses_bore && !clearing_exit) {  // 判定路径是否经过通道，排除该候选项，继续检查下一项
      continue;  // 跳到下一次迭代（判定路径是否经过通道）
    }  // 结束条件分支（判定路径是否经过通道）

    const bool passed_exit = active_bore_ == &bore &&  // 确定穿行方向与车身朝向，设置passed_exit
      (bore_direction_ > 0.0 ? s >= length + exit_clearance : s <= -exit_clearance);  // 补充确定穿行方向与车身朝向所需的参数或表达式
    if (active_bore_ != &bore || passed_exit) {  // 确定穿行方向与车身朝向，检查正在跟踪的通道不等于&bore 或 passed_exit是否成立
      const double axis = std::atan2(ty, tx);  // 求通道正向轴线在地图中的朝向
      // Pick the nearest heading whose folded footprint fits, using the
      // predicted stopped yaw so a spinning chassis can finish its turn.
      const double stopping_yaw = yaw + last_w_ * std::abs(last_w_) /  // 确定穿行方向与车身朝向，计算stopping_yaw
        (2.0 * std::max(max_angular_decel_, 0.1));  // 补充确定穿行方向与车身朝向所需的参数或表达式
      bore_yaw_ = std::abs(wrapAngle(axis - stopping_yaw)) <= kPi / 2 ?  // 确定穿行方向与车身朝向，取绝对值得到bore_yaw_
        axis : wrapAngle(axis + kPi);  // 声明wrapAngle，用于确定穿行方向与车身朝向
      bore_sideways_ = false;  // 将bore_sideways_置为假（确定穿行方向与车身朝向）
      const double side_a = wrapAngle(axis + kPi / 2);  // 确定穿行方向与车身朝向，计算side_a
      const double side_b = wrapAngle(axis - kPi / 2);  // 确定穿行方向与车身朝向，计算side_b
      const double side_yaw = std::abs(wrapAngle(side_a - stopping_yaw)) <=  // 确定穿行方向与车身朝向，取绝对值得到side_yaw
        std::abs(wrapAngle(side_b - stopping_yaw)) ? side_a : side_b;  // 调用std::abs完成确定穿行方向与车身朝向中的当前步骤
      if (folded_half_length_ + kBoreWallMargin < bore.width * 0.5 &&  // 综合检查确定穿行方向与车身朝向所依赖的条件
        (folded_half_width_ + kBoreWallMargin >= bore.width * 0.5 ||  // 合并确定穿行方向与车身朝向的判定条件
        std::abs(wrapAngle(side_yaw - stopping_yaw)) <  // 调用标准库完成确定穿行方向与车身朝向
        std::abs(wrapAngle(bore_yaw_ - stopping_yaw))))  // 调用标准库完成确定穿行方向与车身朝向
      {  // 开始确定穿行方向与车身朝向
        bore_yaw_ = side_yaw;  // 确定穿行方向与车身朝向，设置bore_yaw_
        bore_sideways_ = true;  // 将bore_sideways_置为真（确定穿行方向与车身朝向）
      }  // 结束确定穿行方向与车身朝向的当前作用域
      bore_direction_ = (s < 0.0 || (s <= length && along(carrot) >= s)) ? 1.0 : -1.0;  // 由当前位置和前视点在轴上的顺序判断穿行方向
      active_bore_ = &bore;  // 确定穿行方向与车身朝向，设置正在跟踪的通道
    }  // 结束条件分支（确定穿行方向与车身朝向）
    const double progress = bore_direction_ > 0.0 ? s : length - s;  // 统一正反向进度，使入口对应零
    tunnel_yaw = bore_yaw_;  // 确定穿行方向与车身朝向，设置tunnel_yaw
    tracking_tunnel = true;  // 将是否采用通道跟踪置为真（确定穿行方向与车身朝向）
    center_in_bore = std::abs(lateral) <= bore.width * 0.5 + kBoreSideClearance &&  // 确定穿行方向与车身朝向，取绝对值得到车体中心是否在洞内
      progress < length + exit_clearance;  // 补充确定穿行方向与车身朝向所需的参数或表达式
    if (!center_in_bore) {  // 确定穿行方向与车身朝向，达到结束条件时退出循环
      break;  // 退出当前循环或分支（确定穿行方向与车身朝向）
    }  // 结束条件分支（确定穿行方向与车身朝向）

    axis_x = bore_direction_ * tx;  // 确定穿行方向与车身朝向，计算axis_x
    axis_y = bore_direction_ * ty;  // 确定穿行方向与车身朝向，计算axis_y
    lateral_error = bore_direction_ * lateral;  // 确定穿行方向与车身朝向，计算有符号横向偏差（米）
    tunnel_speed = std::min(tunnel_speed, bore.speed_limit);  // 确定穿行方向与车身朝向，取较小值得到tunnel_speed
    if (progress < 0.0) {  // 估算入口投影宽度，检查进度小于0.0是否成立
      const double relative_yaw = wrapAngle(yaw - tunnel_yaw);  // 估算入口投影宽度，计算relative_yaw
      const double corner_radius = std::hypot(folded_half_length_, folded_half_width_);  // 取矩形中心到角点的距离估计旋转占用范围
      const double yaw_stop_error = relative_yaw + last_w_ * std::abs(last_w_) /  // 估算入口投影宽度，计算yaw_stop_error
        (2.0 * std::max(max_angular_decel_, 0.1));  // 补充估算入口投影宽度所需的参数或表达式
      // Check the widest projection during the rest of the turn, including angular coast.
      const double across = bore_sideways_ ? folded_half_length_ : folded_half_width_;  // 估算入口投影宽度，根据条件选取across
      const double fore_aft = bore_sideways_ ? folded_half_width_ : folded_half_length_;  // 估算入口投影宽度，根据条件选取fore_aft
      const double widest_yaw = std::min(std::atan2(fore_aft, across),  // 估算入口投影宽度，取较小值得到widest_yaw
        std::max(std::abs(relative_yaw), std::abs(yaw_stop_error)));  // 调用std::max完成估算入口投影宽度中的当前步骤
      const double half_width = across * std::cos(widest_yaw) + fore_aft * std::sin(widest_yaw);  // 将旋转后的矩形两条半边投影到通道横向并相加
      const double brake = std::max(0.1, std::min({max_linear_decel_, max_lateral_acc_, 1.5}));  // 估算入口投影宽度，取较大值得到brake
      constexpr double response_time = 0.08;  // 估算入口投影宽度，设置response_time
      const double world_prev_vx = cos_yaw * prev_vx - sin_yaw * prev_vy;  // 估算横移刹停位置，计算world_prev_vx
      const double world_prev_vy = sin_yaw * prev_vx + cos_yaw * prev_vy;  // 估算横移刹停位置，计算world_prev_vy
      const double lateral_velocity = world_prev_vy * tx - world_prev_vx * ty;  // 将上一周期的地图系速度投影到通道左法向
      const double lateral_at_stop = lateral + lateral_velocity *  // 估算横移刹停位置，计算lateral_at_stop
        (response_time + std::abs(lateral_velocity) / (2.0 * brake));  // 补充估算横移刹停位置所需的参数或表达式
      if (std::max(std::abs(lateral), std::abs(lateral_at_stop)) + half_width + kBoreWallMargin >  // 估算横移刹停位置，判断是否进入该分支
        bore.width * 0.5)  // 补充估算横移刹停位置所需的参数或表达式
      {  // 开始估算横移刹停位置
        // Allow a rolling approach up to the distance where a corner could enter.
        // Once the envelope fits, the tunnel speed limit applies immediately.
        const double room = std::max(0.0, -progress - corner_radius - kBoreWallMargin);  // 估算横移刹停位置，取较大值得到room
        entry_speed_limit = std::sqrt(  // 估算横移刹停位置，开平方得到entry_speed_limit
          brake * brake * response_time * response_time + 2.0 * brake * room) -  // 补充估算横移刹停位置所需的参数或表达式
          brake * response_time;  // 声明response_time，用于估算横移刹停位置
      }  // 结束估算横移刹停位置的当前作用域
    }  // 结束条件分支（估算横移刹停位置）

    const double carrot_s = along(carrot);  // 只保留原前视点在洞轴上的纵向坐标
    carrot.x = bore.x0 + carrot_s * tx;  // 沿洞轴重建前视点的地图横坐标
    carrot.y = bore.y0 + carrot_s * ty;  // 沿洞轴重建前视点的地图纵坐标
    break;  // 退出当前循环或分支（修正前视点）
  }  // 结束遍历（修正前视点）
  if (!tracking_tunnel) {  // 修正前视点，检查是否采用通道跟踪是否为假
    active_bore_ = nullptr;  // 将正在跟踪的通道设为nullptr，用于修正前视点
  }  // 结束条件分支（修正前视点）

  if (lookahead_point_pub_ && lookahead_point_pub_->get_subscription_count() > 0) {  // 综合检查修正前视点所依赖的条件
    geometry_msgs::msg::PointStamped msg;  // 声明msg，用于修正前视点
    msg.header = header;  // 修正前视点，设置msg.header
    msg.point = carrot;  // 修正前视点，设置msg.point
    lookahead_point_pub_->publish(msg);  // 发布当前消息，用于修正前视点
  }  // 结束条件分支（修正前视点）

  const double dx = carrot.x - robot.position.x;  // 取地图系前视点相对车体的X位移
  const double dy = carrot.y - robot.position.y;  // 取地图系前视点相对车体的Y位移
  // Apply the same gain to both components so yaw and body-axis limits
  // cannot rotate the commanded translation away from the path.
  double scale = 1.0;  // 将scale设为1.0，用于计算终点减速比例
  if (slow_radius_ > 1e-6) {  // 计算终点减速比例，检查slow_radius_大于1e-6是否成立
    scale = std::clamp(dist_to_goal / slow_radius_, min_speed_scale_, 1.0);  // 计算终点减速比例，计算scale
  }  // 结束条件分支（计算终点减速比例）
  if (dist_to_goal <= xy_tol * 2.0) {  // 计算终点减速比例，检查dist_to_goal不大于位置容差 * 2.0是否成立
    scale = std::min(scale, min_speed_scale_);  // 计算终点减速比例，取较小值得到scale
  }  // 结束条件分支（计算终点减速比例）
  double v_cap = tunnel_speed * scale;  // 计算终点减速比例，计算v_cap
  if (goal_brake_accel_ > 0.0) {  // 计算终点减速比例，检查goal_brake_accel_大于0.0是否成立
    v_cap = std::min(tunnel_speed, std::sqrt(2.0 * goal_brake_accel_ * dist_to_goal));  // 计算终点减速比例，取较小值得到v_cap
    scale = 1.0;  // 将scale设为1.0，用于计算终点减速比例
  }  // 结束条件分支（计算终点减速比例）
  const bool spinning = spin_mode && !tracking_tunnel && dist_to_goal > xy_tol;  // 只在通道跟踪以外且未到终点时使用行进自旋
  const double gain = max_linear_vel_ * scale / lookahead;  // 合成地图系平移速度，计算gain
  double world_vx = dx * gain;  // 合成地图系平移速度，计算world_vx
  double world_vy = dy * gain;  // 合成地图系平移速度，计算world_vy
  if (center_in_bore) {  // 合成地图系平移速度，检查车体中心是否在洞内是否成立
    const double forward = std::clamp(  // 合成地图系平移速度，设置forward
      world_vx * axis_x + world_vy * axis_y, -v_cap, std::min(v_cap, entry_speed_limit));  // 补充合成地图系平移速度所需的参数或表达式
    const double lateral = std::abs(lateral_error) >= lateral_deadband_ ?  // 合成地图系平移速度，取绝对值得到lateral
      -k_lateral_ * lateral_error : 0.0;  // 补充合成地图系平移速度所需的参数或表达式
    world_vx = forward * axis_x - lateral * axis_y;  // 合成地图系平移速度，计算world_vx
    world_vy = forward * axis_y + lateral * axis_x;  // 合成地图系平移速度，计算world_vy
  }  // 结束条件分支（合成地图系平移速度）
  if (spin_mode && !tracking_tunnel && dist_to_goal <= xy_tol) {  // 综合检查合成地图系平移速度所依赖的条件
    world_vx = 0.0;  // 将world_vx设为0.0，用于合成地图系平移速度
    world_vy = 0.0;  // 将world_vy设为0.0，用于合成地图系平移速度
  }  // 结束条件分支（合成地图系平移速度）

  const double vx = cos_yaw * world_vx + sin_yaw * world_vy;  // 以当前车头为基向量求纵向速度
  const double vy = -sin_yaw * world_vx + cos_yaw * world_vy;  // 以车体左向为基向量求横移速度
  const auto translation_scale = [&](double x, double y, double cap) {  // 定义局部回调，用于限制车体系平移速度
      const double x_cap = x >= 0.0 ? max_linear_vel_ : -min_linear_vel_;  // 限制车体系平移速度，根据条件选取x_cap
      return 1.0 / std::max({  // 限制车体系平移速度，返回1.0 / std::max({
        1.0, std::hypot(x, y) / std::max(cap, 1e-9),  // 补充限制车体系平移速度所需的参数或表达式
        std::abs(x) / std::max(x_cap, 1e-9), std::abs(y) / max_lateral_vel_});  // 调用std::abs完成限制车体系平移速度中的当前步骤
    };  // 结束条件分支（限制车体系平移速度）
  const double target_scale = translation_scale(vx, vy, v_cap);  // 对平移两轴使用同一比例，避免限速改变方向
  const double dvx = vx * target_scale - prev_vx;  // 计算本周期还需增加或减少的纵向速度
  const double dvy = vy * target_scale - prev_vy;  // 计算本周期还需增加或减少的横向速度
  double w_target = 0.0;  // 将w_target设为0.0，用于选择角速度目标
  if (spinning) {  // 选择角速度目标，检查spinning是否成立
    w_target = std::clamp(spin_rate_, -max_angular_vel_, max_angular_vel_);  // 选择角速度目标，设置w_target
  } else if (tracking_tunnel || heading_mode_ != HeadingMode::FREE) {  // 选择角速度目标，前一分支未命中时继续判断
    double target_yaw = goal_yaw;  // 选择角速度目标，设置期望航向
    if (heading_mode_ == HeadingMode::PATH) {  // 选择角速度目标，检查航向控制模式等于HeadingMode::PATH是否成立
      // Tangent of the segment that ends at the carrot: entering a bore needs a heading
      // that is already aligned, not one that catches up inside the walls.
      const auto & a = path.poses[std::min(closest + 1, path.poses.size() - 1)].pose.position;  // 选择角速度目标，计算a
      const auto & b = path.poses[std::min(closest + 2, path.poses.size() - 1)].pose.position;  // 选择角速度目标，计算b
      const double tx = b.x - a.x;  // 选择角速度目标，计算tx
      const double ty = b.y - a.y;  // 选择角速度目标，计算ty
      target_yaw = (std::hypot(tx, ty) > 1e-6) ? std::atan2(ty, tx) : goal_yaw;  // 选择角速度目标，根据条件选取期望航向
      if (dist_to_goal <= std::max(slow_radius_, 0.05)) {  // 综合检查选择角速度目标所依赖的条件
        target_yaw = goal_yaw;                    // land on the goal heading at the end  // 选择角速度目标，设置期望航向
      }  // 结束条件分支（选择角速度目标）
    }  // 结束条件分支（选择角速度目标）
    if (tracking_tunnel && (center_in_bore || dist_to_goal > xy_tol * 2.0)) {  // 综合检查选择角速度目标所依赖的条件
      target_yaw = tunnel_yaw;  // 选择角速度目标，设置期望航向
    }  // 结束条件分支（选择角速度目标）
    const double error = wrapAngle(target_yaw - yaw);  // 取最短有符号转角作为航向控制误差
    w_target = std::clamp(k_heading_ * error, -max_angular_vel_, max_angular_vel_);  // 选择角速度目标，计算w_target
  }  // 结束选择角速度目标的当前作用域

  // Ramp everything: the smoother downstream also limits, but doing it here keeps the
  // command continuous when the goal changes and the carrot jumps.
  const double linear_rate = std::hypot(vx * target_scale, vy * target_scale) >  // 约束速度变化，计算向量长度得到linear_rate
    std::hypot(prev_vx, prev_vy) ? max_linear_acc_ : max_linear_decel_;  // 调用std::hypot完成约束速度变化中的当前步骤
  const double change = std::hypot(dvx, dvy);  // 以速度差向量的模长衡量本周期所需变化
  const double factor = std::min(1.0, std::min(linear_rate, max_lateral_acc_) * dt /  // 约束速度变化，取较小值得到factor
    std::max(change, 1e-9));  // 调用std::max完成约束速度变化中的当前步骤
  double vx_out = prev_vx + factor * dvx;  // 约束速度变化，计算限幅后的纵向速度
  double vy_out = prev_vy + factor * dvy;  // 约束速度变化，计算限幅后的横向速度
  const double output_scale = translation_scale(vx_out, vy_out, max_linear_vel_);  // 约束速度变化，设置output_scale
  vx_out *= output_scale;  // 约束速度变化，缩放限幅后的纵向速度
  vy_out *= output_scale;  // 约束速度变化，缩放限幅后的横向速度
  const double w_rate = (std::fabs(w_target) > std::fabs(last_w_)) ?  // 约束速度变化，设置w_rate
    max_angular_acc_ : max_angular_decel_;  // 声明max_angular_decel_，用于约束速度变化
  const double w_out = ramp(last_w_, w_target, w_rate, dt);  // 按允许角加速度和周期逼近目标角速度

  last_vx_ = vx_out;  // 约束速度变化，设置上次纵向速度
  last_vy_ = vy_out;  // 约束速度变化，设置上次横移速度
  last_w_ = w_out;  // 约束速度变化，设置上次角速度
  last_yaw_ = yaw;  // 约束速度变化，设置上次航向

  cmd_vel_.header = header;  // 写回本周期速度，设置cmd_vel_.header
  cmd_vel_.twist.linear.x = vx_out;  // 填写车体纵向速度
  cmd_vel_.twist.linear.y = vy_out;  // 保留全向底盘的侧移分量
  cmd_vel_.twist.linear.z = 0.0;  // 将z设为0.0，用于写回本周期速度
  cmd_vel_.twist.angular.x = 0.0;  // 将x设为0.0，用于写回本周期速度
  cmd_vel_.twist.angular.y = 0.0;  // 将y设为0.0，用于写回本周期速度
  cmd_vel_.twist.angular.z = w_out;  // 写入最终绕竖轴的角速度
  nav_state.set("cmd_vel", cmd_vel_);  // 把速度交给EasyNav共享状态，由控制节点负责发布
}  // 结束写回本周期速度的当前作用域

}  // namespace easynav  // 结束命名空间

#include <pluginlib/class_list_macros.hpp>  // 引入class_list_macros的声明
PLUGINLIB_EXPORT_CLASS(easynav::OmniPursuitController, easynav::ControllerMethodBase)  // 向pluginlib注册实现，供配置文件按类名加载
