// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/tracker.hpp"  // 引入tracker的声明

#include <algorithm>  // 引入algorithm的声明
#include <cmath>  // 引入cmath的声明

namespace tnav {  // 限定符号作用域
namespace {  // 限制辅助实现仅在当前编译单元可见

// Path direction, independent of the heading reference. The two coincide for
// a normal forward trajectory; they deliberately differ when the planner keeps
// the chassis heading for a reverse (backwards) bore traversal.
Vec2 pathTangent(const Trajectory& traj, double s) {  // 定义函数，用于估计路径切向
  const double ds = 0.05;  // 估计路径切向，设置弧长间隔
  const TrajectoryPoint a = traj.atS(std::max(0.0, s - ds));  // 估计路径切向，计算a
  const TrajectoryPoint b = traj.atS(std::min(traj.length(), s + ds));  // 估计路径切向，计算b
  Vec2 d{b.x - a.x, b.y - a.y};  // 声明d，用于估计路径切向
  if (d.norm() < 1e-6) {  // 综合检查估计路径切向所依赖的条件
    const TrajectoryPoint r = traj.atS(s);  // 根据弧长从参考轨迹插值得到r
    return Vec2{std::cos(r.yaw), std::sin(r.yaw)};  // 估计路径切向，返回表达式的计算结果
  }  // 结束条件分支（估计路径切向）
  return d.normalized();  // 估计路径切向，返回d.normalized()
}  // 结束pathTangent函数

}  // namespace  // 结束命名空间

void TunnelTracker::setTrajectory(const Trajectory& traj) {  // 定义函数，用于装入轨迹并清空旧状态
  traj_ = traj;  // 装入轨迹并清空旧状态，设置带时标的轨迹
  s_ = 0.0;  // 记录沿参考轨迹的进度（米）
  e_ = 0.0;  // 记录当前有符号横偏
  e_prev_ = 0.0;  // 将上次记录的横偏设为0.0，用于装入轨迹并清空旧状态
  e_dot_ = 0.0;  // 将横偏变化率设为0.0，用于装入轨迹并清空旧状态
  e_yaw_ = 0.0;  // 将当前航向与参考航向之差设为0.0，用于装入轨迹并清空旧状态
  v_ref_ = 0.0;  // 将纵向参考速度设为0.0，用于装入轨迹并清空旧状态
  t_traj_ = 0.0;  // 记录跟踪累计用时（秒）
  finished_ = false;  // 将是否完成置为假（装入轨迹并清空旧状态）
  aborted_ = false;  // 将是否中止置为假（装入轨迹并清空旧状态）
  seeded_ = false;  // 将seeded_置为假（装入轨迹并清空旧状态）
  abort_reason_.clear();  // 清空上次保存的内容，用于装入轨迹并清空旧状态
}  // 结束setTrajectory函数

void TunnelTracker::reset(const Pose2& robot) {  // 定义函数，用于用当前位姿初始化误差
  if (traj_.empty()) return;  // 用当前位姿初始化误差，满足条件则提前返回
  s_ = traj_.projectS(robot.pos(), 0.0, traj_.length());  // 记录沿参考轨迹的进度（米）
  const TrajectoryPoint ref = traj_.atS(s_);  // 记录当前弧长对应的参考采样点
  const Vec2 left = pathTangent(traj_, s_).perp();  // 用当前位姿初始化误差，向左旋转九十度得到左法向量
  e_ = (robot.pos() - Vec2{ref.x, ref.y}).dot(left) - lat_bias_;  // 用当前位姿初始化误差，计算e_
  e_prev_ = e_;  // 用当前位姿初始化误差，设置上次记录的横偏
  e_dot_ = 0.0;  // 将横偏变化率设为0.0，用于用当前位姿初始化误差
  e_yaw_ = wrapToPi(robot.yaw - ref.yaw);  // 用当前位姿初始化误差，归一化角差得到当前航向与参考航向之差
  seeded_ = true;  // 将seeded_置为真（用当前位姿初始化误差）
  finished_ = false;  // 将是否完成置为假（用当前位姿初始化误差）
  aborted_ = false;  // 将是否中止置为假（用当前位姿初始化误差）
}  // 结束reset函数

Twist TunnelTracker::update(const Pose2& robot, const Twist& body_vel, double dt) {  // 定义函数，用于检查跟踪输入
  Twist cmd;  // 声明cmd，用于检查跟踪输入
  if (traj_.empty()) {  // 检查跟踪输入，判断容器是否为空
    aborted_ = true;  // 将是否中止置为真（检查跟踪输入）
    abort_reason_ = "no trajectory";  // 检查跟踪输入，设置中止原因
    return cmd;  // 检查跟踪输入，返回本周期速度
  }  // 结束条件分支（检查跟踪输入）
  if (dt <= 1e-4) dt = 0.02;  // 检查跟踪输入，判断是否进入该分支

  // 1. progress: local projection around the previous estimate keeps this O(1)
  const double s_proj = traj_.projectS(robot.pos(), s_, std::max(1.2, 2.0 * dt * std::max(1.0, v_ref_)));  // 投影到轨迹并更新进度，计算s_proj
  if (!seeded_) {  // 投影到轨迹并更新进度，检查seeded_是否为假
    reset(robot);  // 首次跟踪先对齐实际位置，本周期保留零命令
    return cmd;  // 投影到轨迹并更新进度，返回本周期速度
  }  // 结束条件分支（投影到轨迹并更新进度）
  // never move backwards by more than a few centimetres per cycle
  const double s_next = clamp(s_proj, s_ - 0.05, s_ + std::max(0.5, 3.0 * dt * std::max(1.0, v_ref_)));  // 投影到轨迹并更新进度，限制取值范围得到s_next
  s_ = std::max(s_, s_next);  // 进度取较大值，避免投影噪声导致倒退

  // 2. reference frame at the current progress
  const TrajectoryPoint ref = traj_.atS(s_);  // 记录当前弧长对应的参考采样点
  const Vec2 ref_pos{ref.x, ref.y};  // 声明ref_pos，用于建立切向和左法向
  const Vec2 tangent = pathTangent(traj_, s_);  // 建立切向和左法向，设置单位切向量
  const Vec2 left = tangent.perp();  // 建立切向和左法向，向左旋转九十度得到左法向量

  // 3. errors
  const Vec2 dp = robot.pos() - ref_pos;  // 估计横向偏差及变化率，计算dp
  const double e_new = dp.dot(left) - lat_bias_;  // 把位置差投到左法向并扣除横偏基准
  const double e_dot_raw = (e_new - e_prev_) / dt;  // 估计横向偏差及变化率，计算e_dot_raw
  e_dot_ = 0.7 * e_dot_ + 0.3 * e_dot_raw;  // light low pass, the tunnel wall is 5 cm away  // 保留七成历史估计并加入三成新差分，减小噪声影响
  e_prev_ = e_;  // 估计横向偏差及变化率，设置上次记录的横偏
  e_ = e_new;  // 记录当前有符号横偏
  e_yaw_ = wrapToPi(robot.yaw - ref.yaw);  // 估计横向偏差及变化率，归一化角差得到当前航向与参考航向之差

  // 4. abort conditions: the bore is only 5 cm wider than the robot per side
  const double ramp = clamp(s_ / 0.6, 0.0, 1.0);  // allow a large error while approaching  // 检查横向偏差，限制取值范围得到ramp
  // The gate handover is tight (Nav2 stops within 0.10 m), so the mouth limit
  // must not reject a nominally parked robot. 0.95 keeps 12.35 cm per side at
  // the mouth, still inside the 12 cm physical clearance of the 0.66 m folded
  // robot in a 0.90 m bore.
  const double lat_limit = p_.lat_abort * std::max(ramp, 0.95);  // 检查横向偏差，计算lat_limit
  if (std::abs(e_) > lat_limit) {  // 综合检查横向偏差所依赖的条件
    aborted_ = true;  // 将是否中止置为真（检查横向偏差）
    abort_reason_ = "lateral error " + std::to_string(e_) + " > " + std::to_string(lat_limit);  // 检查横向偏差，计算中止原因
    return cmd;  // 检查横向偏差，返回本周期速度
  }  // 结束条件分支（检查横向偏差）
  // The gate can hand over with a few tenths of a radian of yaw error (Nav2
  // may not be able to rotate fully in the exit alcove). Allow that error on
  // the gate->mouth approach, then tighten to 0.35 rad by the time the robot
  // is committed to the bore.
  const double yaw_limit = 0.35 + 0.35 * (1.0 - clamp(s_ / 1.2, 0.0, 1.0));  // 检查航向误差，计算yaw_limit
  if (std::abs(e_yaw_) > yaw_limit) {  // 综合检查航向误差所依赖的条件
    aborted_ = true;  // 将是否中止置为真（检查航向误差）
    abort_reason_ = "heading error " + std::to_string(e_yaw_) + " > " + std::to_string(yaw_limit);  // 检查航向误差，计算中止原因
    return cmd;  // 检查航向误差，返回本周期速度
  }  // 结束条件分支（检查航向误差）

  // 5. longitudinal speed from the profile (already curvature limited)
  v_ref_ = ref.v * speed_scale_;  // 按剩余距离约束速度，计算纵向参考速度
  const double s_rem = traj_.length() - s_;  // 按剩余距离约束速度，计算剩余弧长
  v_ref_ = std::min(v_ref_, std::sqrt(std::max(0.0, 2.0 * p_.brake_decel * s_rem)) + 0.05);  // 以剩余路程能消耗的动能为依据限制参考速度
  v_ref_ = clamp(v_ref_, 0.0, p_.max_long_cmd);  // 按剩余距离约束速度，限制取值范围得到纵向参考速度

  // 6. feed-forward world velocity along the path tangent, plus lateral PD
  const double v_lat = clamp(-p_.kp_lat * e_ - p_.kd_lat * e_dot_, -p_.max_lat_cmd, p_.max_lat_cmd);  // 按偏差和变化率反向纠偏，再限制最大横移速度
  const Vec2 v_world = tangent * v_ref_ + left * v_lat;  // 切向前馈与法向反馈相加，仍在地图系

  // 7. express in the chassis frame: this is what makes yaw error harmless
  const Vec2 cf{std::cos(robot.yaw), std::sin(robot.yaw)};  // 声明cf，用于转到车体坐标系
  const Vec2 cl = cf.perp();  // 转到车体坐标系，向左旋转九十度得到cl
  cmd.vx = v_world.dot(cf);  // 在车头方向取投影，给出车体纵向命令
  cmd.vy = v_world.dot(cl);  // 在车体左向取投影，给出全向底盘侧移命令

  // 8. keep the heading on the tangent (a rotated footprint will not fit the bore)
  const double wz_ff = ref.yaw_rate;  // 计算航向负反馈，设置参考航向角速度
  // e_yaw_ = robot - reference, so the correction must be negative: with the
  // opposite sign this loop is positive feedback and the robot spins into the
  // wall within a tenth of a second.
  const double wz_fb = -p_.kp_yaw * clamp(e_yaw_, -0.4, 0.4);  // 误差定义为实际角减参考角，故反馈带负号
  cmd.wz = clamp(wz_ff + wz_fb, -p_.max_yaw_rate, p_.max_yaw_rate);  // 合并参考角速度与反馈后限幅

  // 9. time bookkeeping + finish test
  t_traj_ += dt;  // 判断跟踪终点，累加t_traj_
  if (s_rem < 0.03) {  // 判断跟踪终点，检查剩余弧长小于0.03是否成立
    finished_ = true;  // 将是否完成置为真（判断跟踪终点）
    cmd.vx = cmd.vy = cmd.wz = 0.0;  // 判断跟踪终点，设置速度的X分量
  }  // 结束条件分支（判断跟踪终点）
  (void)body_vel;  // 保留接口参数，当前控制律没有使用实测速度
  return cmd;  // 判断跟踪终点，返回本周期速度
}  // 结束update函数

}  // namespace tnav  // 结束命名空间
