// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/timing.hpp"  // 引入timing的声明

#include <cmath>  // 引入cmath的声明

#include "tunnel_nav_core/path.hpp"  // 引入path的声明

namespace tnav {  // 限定符号作用域
namespace {  // 限制辅助实现仅在当前编译单元可见

// moving average of v over +/- half points, endpoints pinned
void smoothVector(std::vector<double>* v, int half) {  // 定义函数，用于窗口平滑
  if (v->size() < 3 || half < 1) return;  // 窗口平滑，满足条件则提前返回
  const std::vector<double> src = *v;  // 窗口平滑，设置src
  const int n = static_cast<int>(src.size());  // 窗口平滑，设置n
  for (int i = 0; i < n; ++i) {  // 窗口平滑，逐项遍历并更新i
    const int lo = std::max(1, i - half);  // 窗口平滑，取较大值得到lo
    const int hi = std::min(n - 2, i + half);  // 窗口平滑，取较小值得到hi
    if (hi <= lo) {  // 窗口平滑，检查hi不大于lo是否成立
      (*v)[static_cast<size_t>(i)] = src[static_cast<size_t>(i)];  // 补充窗口平滑所需的参数或表达式
      continue;  // 跳到下一次迭代（窗口平滑）
    }  // 结束条件分支（窗口平滑）
    double sum = 0.0;  // 将sum设为0.0，用于窗口平滑
    for (int j = lo; j <= hi; ++j) sum += src[static_cast<size_t>(j)];  // 窗口平滑，逐项遍历并更新j
    (*v)[static_cast<size_t>(i)] = sum / static_cast<double>(hi - lo + 1);  // 补充窗口平滑所需的参数或表达式
  }  // 结束遍历（窗口平滑）
  (*v)[0] = std::min(src[0], (*v)[0]);  // 补充窗口平滑所需的参数或表达式
  (*v)[static_cast<size_t>(n - 1)] = std::min(src[static_cast<size_t>(n - 1)], (*v)[static_cast<size_t>(n - 1)]);  // 补充窗口平滑所需的参数或表达式
}  // 结束smoothVector函数

}  // namespace  // 结束命名空间

namespace {  // 限制辅助实现仅在当前编译单元可见

// Direction from path[i] to the first sample at least `look` metres ahead
// (falls back to looking backwards near the end of the path).
Vec2 lookaheadYaw(const std::vector<Vec2>& path, const std::vector<double>& arc, size_t j, double look) {  // 定义函数，用于寻找前方参考方向
  size_t k = j;  // 寻找前方参考方向，设置k
  while (k + 1 < path.size() && arc[k] - arc[j] < look) ++k;  // 寻找前方参考方向，条件成立时继续迭代
  Vec2 d = path[k] - path[j];  // 寻找前方参考方向，计算d
  if (d.norm() < 1e-6 && j > 0) {  // 综合检查寻找前方参考方向所依赖的条件
    size_t k0 = j;  // 寻找前方参考方向，设置k0
    while (k0 > 0 && arc[j] - arc[k0] < look) --k0;  // 寻找前方参考方向，条件成立时继续迭代
    d = path[j] - path[k0];  // 寻找前方参考方向，计算d
    if (d.norm() < 1e-6) d = path[j] - path[j - 1];  // 寻找前方参考方向，判断是否进入该分支
  }  // 结束条件分支（寻找前方参考方向）
  return d;  // 寻找前方参考方向，返回d
}  // 结束lookaheadYaw函数

}  // namespace  // 结束命名空间

bool buildTrajectory(const std::vector<Vec2>& path_in, const TimingParams& tp, Trajectory* out, std::string* err) {  // 根据路径曲率和运动约束生成带时标的轨迹
  if (path_in.size() < 2) {  // 综合检查按弧长重采样所依赖的条件
    if (err) *err = "path too short";  // 按弧长重采样，判断是否进入该分支
    return false;  // 按弧长重采样，返回否
  }  // 结束条件分支（按弧长重采样）
  if (std::getenv("TNAV_DEBUG")) std::fprintf(stderr, "[timing] start in=%zu\n", path_in.size());  // 按弧长重采样，判断是否进入该分支
  const std::vector<Vec2> path = resamplePath(path_in, tp.ds);  // 按弧长重采样，设置路径
  const int n = static_cast<int>(path.size());  // 按弧长重采样，设置n
  if (n < 3) {  // 按弧长重采样，检查n小于3是否成立
    if (err) *err = "path too short after resampling";  // 按弧长重采样，判断是否进入该分支
    return false;  // 按弧长重采样，返回否
  }  // 结束条件分支（按弧长重采样）

  if (std::getenv("TNAV_DEBUG")) std::fprintf(stderr, "[timing] resampled n=%d\n", n);  // 按弧长重采样，判断是否进入该分支
  std::vector<double> k = smoothCurvature(path, 0.15);  // 抑制曲率异常值，设置k
  // clamp absurd curvature values from the circle fit
  for (auto& kk : k) kk = clamp(kk, -20.0, 20.0);  // 逐个读取k中的元素以抑制曲率异常值

  if (std::getenv("TNAV_DEBUG")) std::fprintf(stderr, "[timing] curvature done\n");  // 抑制曲率异常值，判断是否进入该分支
  std::vector<double> v(static_cast<size_t>(n), tp.v_max);  // 构造数组存放求各点速度上限所需的数据
  for (int i = 0; i < n; ++i) {  // 求各点速度上限，逐项遍历并更新i
    const double ak = std::abs(k[static_cast<size_t>(i)]);  // 求各点速度上限，取绝对值得到ak
    double lim = tp.v_max;  // 求各点速度上限，设置lim
    if (ak > 1e-3) lim = std::min(lim, std::sqrt(tp.a_lat / ak));  // 由横向加速度等于速度平方乘曲率绝对值反推弯道限速
    v[static_cast<size_t>(i)] = std::max(lim, tp.v_floor);  // 求各点速度上限，取较大值得到v
  }  // 结束遍历（求各点速度上限）
  v[0] = std::max(tp.v_floor, std::min(v[0], std::max(tp.v_start, tp.v_floor)));  // 求各点速度上限，取较大值得到v
  v[static_cast<size_t>(n - 1)] = std::max(tp.v_floor, std::min(v[static_cast<size_t>(n - 1)], std::max(tp.v_end, tp.v_floor)));  // 求各点速度上限，取较大值得到v

  // forward (acceleration) pass
  for (int i = 1; i < n; ++i) {  // 正向约束加速，逐项遍历并更新i
    const double acc = 2.0 * tp.a_long * tp.ds;  // 正向约束加速，计算acc
    v[static_cast<size_t>(i)] = std::min(v[static_cast<size_t>(i)], std::sqrt(sqr(v[static_cast<size_t>(i - 1)]) + acc));  // 根据上一点速度和这一段可用加速度限制当前速度
  }  // 结束遍历（正向约束加速）
  // backward (braking) pass
  for (int i = n - 2; i >= 0; --i) {  // 反向约束制动，逐项遍历并更新i
    const double dec = 2.0 * tp.a_dec * tp.ds;  // 反向约束制动，计算dec
    v[static_cast<size_t>(i)] = std::min(v[static_cast<size_t>(i)], std::sqrt(sqr(v[static_cast<size_t>(i + 1)]) + dec));  // 从下一点可接受的速度反推当前点的制动上限
  }  // 结束遍历（反向约束制动）
  // jerk shaping: smooth the profile, then restore the terminal constraints
  const int half = std::max(1, static_cast<int>(std::round(0.05 / tp.ds)));  // 平滑速度并恢复边界条件，取较大值得到half
  for (int it = 0; it < 3; ++it) {  // 平滑速度并恢复边界条件，逐项遍历并更新it
    smoothVector(&v, half);  // 调用smoothVector完成平滑速度并恢复边界条件中的当前步骤
    v[0] = std::max(tp.v_floor, std::min(v[0], std::max(tp.v_start, tp.v_floor)));  // 平滑速度并恢复边界条件，取较大值得到v
    v[static_cast<size_t>(n - 1)] =  // 平滑速度并恢复边界条件，设置v
        std::max(tp.v_floor, std::min(v[static_cast<size_t>(n - 1)], std::max(tp.v_end, tp.v_floor)));  // 调用std::max完成平滑速度并恢复边界条件中的当前步骤
    for (int i = 1; i < n; ++i) {  // 平滑速度并恢复边界条件，逐项遍历并更新i
      const double acc = 2.0 * tp.a_long * tp.ds;  // 平滑速度并恢复边界条件，计算acc
      v[static_cast<size_t>(i)] = std::min(v[static_cast<size_t>(i)], std::sqrt(sqr(v[static_cast<size_t>(i - 1)]) + acc));  // 平滑速度并恢复边界条件，取较小值得到v
    }  // 结束遍历（平滑速度并恢复边界条件）
    for (int i = n - 2; i >= 0; --i) {  // 平滑速度并恢复边界条件，逐项遍历并更新i
      const double dec = 2.0 * tp.a_dec * tp.ds;  // 平滑速度并恢复边界条件，计算dec
      v[static_cast<size_t>(i)] = std::min(v[static_cast<size_t>(i)], std::sqrt(sqr(v[static_cast<size_t>(i + 1)]) + dec));  // 平滑速度并恢复边界条件，取较小值得到v
    }  // 结束遍历（平滑速度并恢复边界条件）
  }  // 结束遍历（平滑速度并恢复边界条件）

  if (std::getenv("TNAV_DEBUG")) std::fprintf(stderr, "[timing] profile done\n");  // 平滑速度并恢复边界条件，判断是否进入该分支
  // integrate time
  std::vector<double> s(static_cast<size_t>(n), 0.0);  // 构造数组存放积分各段耗时所需的数据
  std::vector<double> t(static_cast<size_t>(n), 0.0);  // 构造数组存放积分各段耗时所需的数据
  for (int i = 0; i < n; ++i) s[static_cast<size_t>(i)] = static_cast<double>(i) * tp.ds;  // 积分各段耗时，逐项遍历并更新i
  double clock = 0.0;  // 将clock设为0.0，用于积分各段耗时
  for (int i = 1; i < n; ++i) {  // 积分各段耗时，逐项遍历并更新i
    const double vm = 0.5 * (v[static_cast<size_t>(i)] + v[static_cast<size_t>(i - 1)]);  // 积分各段耗时，计算vm
    clock += tp.ds / std::max(vm, tp.v_floor);  // 积分各段耗时，累加clock
    t[static_cast<size_t>(i)] = clock;  // 积分各段耗时，设置t
  }  // 结束遍历（积分各段耗时）

  if (std::getenv("TNAV_DEBUG")) std::fprintf(stderr, "[timing] integrated clock=%.3f\n", clock);  // 积分各段耗时，判断是否进入该分支
  // resample at a fixed time step
  std::vector<TrajectoryPoint> pts;  // 声明pts，用于按固定周期重新采样
  const double total = clock;  // 按固定周期重新采样，设置total
  if (total <= 1e-6) {  // 按固定周期重新采样，检查total不大于1e-6是否成立
    if (err) *err = "zero duration";  // 按固定周期重新采样，判断是否进入该分支
    return false;  // 按固定周期重新采样，返回否
  }  // 结束条件分支（按固定周期重新采样）
  const int steps = std::max(2, static_cast<int>(std::ceil(total / tp.dt)));  // 按固定周期重新采样，取较大值得到steps
  pts.reserve(static_cast<size_t>(steps) + 2);  // 预留容量，减少扩容复制，用于按固定周期重新采样
  const std::vector<double>& arc = s;   // arc length per resampled sample  // 按固定周期重新采样，设置arc
  const double look = 0.10;             // heading lookahead (m)  // 按固定周期重新采样，设置look
  size_t j = 0;  // 将j设为0，用于按固定周期重新采样
  for (int i = 0; i <= steps; ++i) {  // 按固定周期重新采样，逐项遍历并更新i
    const double ti = total * static_cast<double>(i) / static_cast<double>(steps);  // 按固定周期重新采样，计算ti
    while (j + 2 < s.size() && t[j + 1] < ti) ++j;  // 向前找到包含目标时刻的区间
    const double dt = t[j + 1] - t[j];  // 按固定周期重新采样，计算时间间隔
    const double u = dt > 1e-9 ? clamp((ti - t[j]) / dt, 0.0, 1.0) : 0.0;  // 时间跨度太小时用左端点，否则将时间比例限制在零到一
    TrajectoryPoint p;  // 声明p，用于按固定周期重新采样
    p.t = ti;  // 按固定周期重新采样，设置p.t
    p.s = s[j] + (s[j + 1] - s[j]) * u;  // 按固定周期重新采样，计算p.s
    p.x = path[j].x + (path[j + 1].x - path[j].x) * u;  // 按固定周期重新采样，计算p.x
    p.y = path[j].y + (path[j + 1].y - path[j].y) * u;  // 按固定周期重新采样，计算p.y
    // Heading from a forward-looking chord, not from the immediate segment.
    // A path assembled from an A* grid plus Hermite blends has 2 cm wiggles at
    // the joins; taken literally they turn into 90 degree heading steps. A
    // 10 cm lookahead is far below the corridor width, so nothing is lost.
    const Vec2 tang = lookaheadYaw(path, arc, j, look);  // 用前方一段弦的方向消除短线段抖动
    p.yaw = tang.norm() > 1e-9 ? tang.angle() : (pts.empty() ? 0.0 : pts.back().yaw);  // 按固定周期重新采样，根据条件选取平面航向角
    p.kappa = k[j] + (k[j + 1] - k[j]) * u;  // 按固定周期重新采样，计算有符号曲率
    p.v = v[j] + (v[j + 1] - v[j]) * u;  // 按固定周期重新采样，计算p.v
    pts.push_back(p);  // 向序列末尾追加元素，用于按固定周期重新采样
  }  // 结束遍历（按固定周期重新采样）
  // Optional blend from the robot's current heading onto the path tangent.
  // offset(s) = offset0 * (1 - smoothstep(s / align)), so yaw(0) is exactly the
  // commanded start heading and yaw(s) is the tangent once the blend is over.
  if (tp.has_yaw_start && pts.size() > 2) {  // 综合检查平滑衔接初始航向所依赖的条件
    const double offset0 = wrapToPi(tp.yaw_start - pts.front().yaw);  // 平滑衔接初始航向，归一化角差得到offset0
    const double align = std::max(1e-3, tp.yaw_align);  // 平滑衔接初始航向，取较大值得到align
    for (size_t i = 0; i < pts.size(); ++i) {  // 平滑衔接初始航向，逐项遍历并更新i
      const double w = clamp(pts[i].s / align, 0.0, 1.0);  // 平滑衔接初始航向，限制取值范围得到w
      const double sm = w * w * (3.0 - 2.0 * w);  // 平滑衔接初始航向，计算sm
      pts[i].yaw += offset0 * (1.0 - sm);  // 平滑衔接初始航向，累加平面航向角
    }  // 结束遍历（平滑衔接初始航向）
  }  // 结束条件分支（平滑衔接初始航向）
  // consistent headings (unwrap) and world-frame velocities / accelerations
  for (size_t i = 1; i < pts.size(); ++i) pts[i].yaw = pts[i - 1].yaw + wrapToPi(pts[i].yaw - pts[i - 1].yaw);  // 累加最短角差，消除正负π交界处的跳变
  for (size_t i = 0; i < pts.size(); ++i) {  // 展开航向并计算速度，逐项遍历并更新i
    TrajectoryPoint& p = pts[i];  // 展开航向并计算速度，设置p
    p.vx = p.v * std::cos(p.yaw);  // 按轨迹航向分解速度的地图X分量
    p.vy = p.v * std::sin(p.yaw);  // 按轨迹航向分解速度的地图Y分量
    // yaw rate from the profile itself, not v*kappa: the heading blend adds a
    // term the curvature does not know about.
    if (i > 0 && i + 1 < pts.size()) {  // 展开航向并计算速度，检查i大于0 且 i + 1小于pts.size是否成立
      const double dt2 = pts[i + 1].t - pts[i - 1].t;  // 展开航向并计算速度，计算dt2
      p.yaw_rate = dt2 > 1e-9 ? (pts[i + 1].yaw - pts[i - 1].yaw) / dt2 : 0.0;  // 用前后两个样本的航向差估计角速度
    } else if (pts.size() > 1) {  // 展开航向并计算速度，前一分支未命中时继续判断
      const size_t a = i == 0 ? 0 : i - 1;  // 展开航向并计算速度，计算a
      const double dt2 = pts[i].t - pts[a].t;  // 展开航向并计算速度，计算dt2
      p.yaw_rate = dt2 > 1e-9 ? (pts[i].yaw - pts[a].yaw) / dt2 : 0.0;  // 展开航向并计算速度，计算航向角速度
    }  // 结束条件分支
    p.yaw_rate = clamp(p.yaw_rate, -tp.yaw_rate_max, tp.yaw_rate_max);  // 将航向变化率限制到允许范围
  }  // 结束遍历（展开航向并计算速度）
  for (size_t i = 0; i < pts.size(); ++i) {  // 计算轨迹导数，逐项遍历并更新i
    const size_t a = i > 0 ? i - 1 : i;  // 计算轨迹导数，计算a
    const size_t b = i + 1 < pts.size() ? i + 1 : i;  // 计算轨迹导数，计算b
    const double dt = std::max(1e-6, pts[b].t - pts[a].t);  // 计算轨迹导数，取较大值得到时间间隔
    pts[i].ax = (pts[b].vx - pts[a].vx) / dt;  // 计算轨迹导数，计算.ax
    pts[i].ay = (pts[b].vy - pts[a].vy) / dt;  // 计算轨迹导数，计算.ay
  }  // 结束遍历（计算轨迹导数）
  if (!pts.empty()) pts.back().v = std::min(pts.back().v, std::max(tp.v_end, tp.v_floor));  // 约束末端速度，判断容器是否为空
  *out = Trajectory(std::move(pts));  // 将对象作为可移动值传递，用于约束末端速度
  return true;  // 约束末端速度，返回是
}  // 结束buildTrajectory函数

}  // namespace tnav  // 结束命名空间
