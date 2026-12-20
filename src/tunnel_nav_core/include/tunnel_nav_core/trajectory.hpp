// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Time and arc-length parameterised reference trajectory.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

class Trajectory {  // 定义Trajectory，用于管理轨迹采样点
 public:  // 以下接口对调用者开放
  Trajectory() = default;  // 调用Trajectory完成管理轨迹采样点中的当前步骤
  explicit Trajectory(std::vector<TrajectoryPoint> pts) : pts_(std::move(pts)) {  // 声明接口，用于管理轨迹采样点
    if (!pts_.empty()) {  // 管理轨迹采样点，判断容器是否为空
      length_ = pts_.back().s;  // 管理轨迹采样点，设置长度（米）
      duration_ = pts_.back().t;  // 管理轨迹采样点，设置预计时长（秒）
    }  // 结束条件分支（管理轨迹采样点）
  }  // 结束Trajectory函数

  bool empty() const { return pts_.empty(); }  // 直接返回pts_.empty()
  size_t size() const { return pts_.size(); }  // 声明size，用于管理轨迹采样点
  const TrajectoryPoint& operator[](size_t i) const { return pts_[i]; }  // 补充管理轨迹采样点所需的参数或表达式
  const std::vector<TrajectoryPoint>& points() const { return pts_; }  // 声明points，用于管理轨迹采样点
  double length() const { return length_; }  // 直接返回长度（米）
  double duration() const { return duration_; }  // 直接返回预计时长（秒）
  double startTime() const { return pts_.empty() ? 0.0 : pts_.front().t; }  // 直接返回pts_.empty() ? 0.0 : pts_.front().t

  size_t indexAtS(double s) const {  // 声明接口，用于管理轨迹采样点
    if (pts_.empty()) return 0;  // 轨迹插值，满足条件则提前返回
    size_t lo = 0, hi = pts_.size() - 1;  // 轨迹插值，计算lo
    if (s <= pts_.front().s) return 0;  // 轨迹插值，满足条件则提前返回
    if (s >= pts_.back().s) return hi;  // 轨迹插值，满足条件则提前返回
    while (hi - lo > 1) {  // 轨迹插值，条件成立时继续迭代
      const size_t mid = (lo + hi) / 2;  // 轨迹插值，计算mid
      if (pts_[mid].s <= s) lo = mid; else hi = mid;  // 轨迹插值，判断是否进入该分支
    }  // 结束循环（轨迹插值）
    return lo;  // 轨迹插值，返回lo
  }  // 结束indexAtS函数

  size_t indexAtT(double t) const {  // 声明接口，用于轨迹插值
    if (pts_.empty()) return 0;  // 轨迹插值，满足条件则提前返回
    size_t lo = 0, hi = pts_.size() - 1;  // 轨迹插值，计算lo
    if (t <= pts_.front().t) return 0;  // 轨迹插值，满足条件则提前返回
    if (t >= pts_.back().t) return hi;  // 轨迹插值，满足条件则提前返回
    while (hi - lo > 1) {  // 轨迹插值，条件成立时继续迭代
      const size_t mid = (lo + hi) / 2;  // 轨迹插值，计算mid
      if (pts_[mid].t <= t) lo = mid; else hi = mid;  // 轨迹插值，判断是否进入该分支
    }  // 结束循环（轨迹插值）
    return lo;  // 轨迹插值，返回lo
  }  // 结束indexAtT函数

  // Linear interpolation in arc length. Clamps outside the trajectory.
  TrajectoryPoint atS(double s) const {  // 声明接口，用于轨迹插值
    if (pts_.empty()) return {};  // 轨迹插值，满足条件则提前返回
    const size_t i = indexAtS(s);  // 轨迹插值，设置i
    if (i + 1 >= pts_.size()) return pts_.back();  // 轨迹插值，满足条件则提前返回
    const TrajectoryPoint& a = pts_[i];  // 轨迹插值，设置a
    const TrajectoryPoint& b = pts_[i + 1];  // 轨迹插值，计算b
    const double ds = b.s - a.s;  // 轨迹插值，计算弧长间隔
    const double u = ds > 1e-9 ? clamp((s - a.s) / ds, 0.0, 1.0) : 0.0;  // 轨迹插值，计算u
    TrajectoryPoint p;  // 声明p，用于轨迹插值
    p.t = a.t + (b.t - a.t) * u;  // 轨迹插值，计算p.t
    p.s = s;  // 轨迹插值，设置p.s
    p.x = a.x + (b.x - a.x) * u;  // 轨迹插值，计算p.x
    p.y = a.y + (b.y - a.y) * u;  // 轨迹插值，计算p.y
    p.yaw = a.yaw + wrapToPi(b.yaw - a.yaw) * u;  // 轨迹插值，计算平面航向角
    p.vx = a.vx + (b.vx - a.vx) * u;  // 轨迹插值，计算速度的X分量
    p.vy = a.vy + (b.vy - a.vy) * u;  // 轨迹插值，计算速度的Y分量
    p.ax = a.ax + (b.ax - a.ax) * u;  // 轨迹插值，计算p.ax
    p.ay = a.ay + (b.ay - a.ay) * u;  // 轨迹插值，计算p.ay
    p.v = a.v + (b.v - a.v) * u;  // 轨迹插值，计算p.v
    p.kappa = a.kappa + (b.kappa - a.kappa) * u;  // 轨迹插值，计算有符号曲率
    p.yaw_rate = a.yaw_rate + (b.yaw_rate - a.yaw_rate) * u;  // 轨迹插值，计算航向角速度
    return p;  // 轨迹插值，返回p
  }  // 结束atS函数

  TrajectoryPoint atTime(double t) const {  // 声明接口，用于轨迹插值
    if (pts_.empty()) return {};  // 轨迹插值，满足条件则提前返回
    const size_t i = indexAtT(t);  // 轨迹插值，设置i
    if (i + 1 >= pts_.size()) return pts_.back();  // 轨迹插值，满足条件则提前返回
    const TrajectoryPoint& a = pts_[i];  // 轨迹插值，设置a
    const TrajectoryPoint& b = pts_[i + 1];  // 轨迹插值，计算b
    const double dt = b.t - a.t;  // 轨迹插值，计算时间间隔
    const double u = dt > 1e-9 ? clamp((t - a.t) / dt, 0.0, 1.0) : 0.0;  // 轨迹插值，计算u
    TrajectoryPoint p;  // 声明p，用于轨迹插值
    p.t = t;  // 轨迹插值，设置p.t
    p.s = a.s + (b.s - a.s) * u;  // 轨迹插值，计算p.s
    p.x = a.x + (b.x - a.x) * u;  // 轨迹插值，计算p.x
    p.y = a.y + (b.y - a.y) * u;  // 轨迹插值，计算p.y
    p.yaw = a.yaw + wrapToPi(b.yaw - a.yaw) * u;  // 轨迹插值，计算平面航向角
    p.vx = a.vx + (b.vx - a.vx) * u;  // 轨迹插值，计算速度的X分量
    p.vy = a.vy + (b.vy - a.vy) * u;  // 轨迹插值，计算速度的Y分量
    p.ax = a.ax + (b.ax - a.ax) * u;  // 轨迹插值，计算p.ax
    p.ay = a.ay + (b.ay - a.ay) * u;  // 轨迹插值，计算p.ay
    p.v = a.v + (b.v - a.v) * u;  // 轨迹插值，计算p.v
    p.kappa = a.kappa + (b.kappa - a.kappa) * u;  // 轨迹插值，计算有符号曲率
    p.yaw_rate = a.yaw_rate + (b.yaw_rate - a.yaw_rate) * u;  // 轨迹插值，计算航向角速度
    return p;  // 轨迹插值，返回p
  }  // 结束atTime函数

  // Progress along the trajectory for a point, by local search around a hint.
  double projectS(const Vec2& p, double hint_s, double window = 1.5) const {  // 声明接口，用于在局部窗口内投影
    if (pts_.empty()) return 0.0;  // 在局部窗口内投影，满足条件则提前返回
    const size_t i0 = indexAtS(hint_s);  // 从上次进度定位搜索中心
    const size_t lo = (hint_s - window <= 0.0) ? 0 : indexAtS(hint_s - window);  // 将搜索下界限制在轨迹起点之后
    const size_t hi = (hint_s + window >= length_) ? pts_.size() - 1 : std::min(pts_.size() - 1, indexAtS(hint_s + window) + 1);  // 将上界限制在轨迹末端以内并覆盖相邻样本
    double best = 1e18, best_s = pts_[i0].s;  // 以提示位置初始化结果，首次比较允许任何有限距离胜出
    for (size_t i = lo; i <= hi; ++i) {  // 在局部窗口内投影，逐项遍历并更新i
      const double d = sqr(pts_[i].x - p.x) + sqr(pts_[i].y - p.y);  // 用距离平方排序，省去对每个候选开平方
      if (d < best) {  // 只保存比当前最优点更近的采样点
        best = d;  // 更新最短距离平方
        best_s = pts_[i].s;  // 记录最近采样点在轨迹上的弧长
      }  // 结束条件分支（在局部窗口内投影）
    }  // 结束遍历（在局部窗口内投影）
    return best_s;  // 返回最近采样点弧长，单位为米
  }  // 结束在局部窗口内投影的当前作用域

 private:  // 以下细节仅在类内部访问
  std::vector<TrajectoryPoint> pts_;  // 声明pts_，用于在局部窗口内投影
  double length_{0.0};  // 声明长度（米），用于在局部窗口内投影
  double duration_{0.0};  // 声明预计时长（秒），用于在局部窗口内投影
};  // 结束类定义（在局部窗口内投影）

}  // namespace tnav  // 结束命名空间
