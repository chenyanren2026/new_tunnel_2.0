// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/path.hpp"  // 引入path的声明

#include <cmath>  // 引入cmath的声明
#include <cstdio>  // 引入cstdio的声明
#include <cstdlib>  // 引入cstdlib的声明

namespace tnav {  // 限定符号作用域

double pathLength(const std::vector<Vec2>& path) {  // 定义函数，用于累计折线长度
  double len = 0.0;  // 将len设为0.0，用于累计折线长度
  for (size_t i = 1; i < path.size(); ++i) len += dist(path[i], path[i - 1]);  // 累计折线长度，逐项遍历并更新i
  return len;  // 累计折线长度，返回len
}  // 结束pathLength函数

bool segmentFree(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& a, const Vec2& b, double radius,  // 定义函数，用于检查线段净空
                 double* min_clearance) {  // 补充检查线段净空所需的参数或表达式
  const double len = dist(a, b);  // 检查线段净空，设置len
  const int n = std::max(1, static_cast<int>(std::ceil(len / (0.5 * grid.resolution()))));  // 按半格分辨率沿线段取样，短线段也至少分一段
  double worst = kInf;  // 检查线段净空，设置worst
  for (int i = 0; i <= n; ++i) {  // 检查线段净空，逐项遍历并更新i
    const Vec2 p = a + (b - a) * (static_cast<double>(i) / static_cast<double>(n));  // 检查线段净空，计算p
    if (!grid.inside(p)) {  // 检查grid.inside是否返回否，决定如何继续检查线段净空
      if (min_clearance) *min_clearance = 0.0;  // 检查线段净空，判断是否进入该分支
      return false;  // 检查线段净空，返回否
    }  // 结束条件分支（检查线段净空）
    const double c = esdf.at(p);  // 向距离场查询当前位置到最近障碍的距离
    worst = std::min(worst, c);  // 检查线段净空，取较小值得到worst
    if (c < radius) {  // 检查线段净空，检查c小于radius是否成立
      if (min_clearance) *min_clearance = worst;  // 检查线段净空，判断是否进入该分支
      return false;  // 检查线段净空，返回否
    }  // 结束条件分支（检查线段净空）
  }  // 结束遍历（检查线段净空）
  if (min_clearance) *min_clearance = worst;  // 检查线段净空，判断是否进入该分支
  return true;  // 检查线段净空，返回是
}  // 结束pathLength函数

bool footprintFree(const OccupancyGrid& grid, const Esdf& esdf, const Pose2& pose, double half_len,  // 定义函数，用于检查车体九个采样点
                   double half_width, double margin, double* min_clearance) {  // 指定检查车体九个采样点所用的数据类型和参数
  double worst = kInf;  // 检查车体九个采样点，设置worst
  const Vec2 fwd = pose.dir();  // 由车体航向构造纵向单位向量
  const Vec2 left = fwd.perp();  // 将纵向旋转九十度得到横向单位向量
  // boundary samples + centre
  static const double kU[9] = {0.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 0.0, 0.0};  // 给出车体中心、四角和边中点的纵向系数
  static const double kV[9] = {0.0, 1.0, 1.0, -1.0, -1.0, 0.0, 0.0, 1.0, -1.0};  // 给出同一组检查点对应的横向系数
  for (int i = 0; i < 9; ++i) {  // 检查车体九个采样点，逐项遍历并更新i
    const Vec2 p = pose.pos() + fwd * (kU[i] * half_len) + left * (kV[i] * half_width);  // 将车体局部采样点旋转和平移到地图系
    if (!grid.inside(p)) {  // 检查grid.inside是否返回否，决定如何继续检查车体九个采样点
      if (min_clearance) *min_clearance = 0.0;  // 检查车体九个采样点，判断是否进入该分支
      return false;  // 检查车体九个采样点，返回否
    }  // 结束条件分支（检查车体九个采样点）
    const double c = esdf.at(p);  // 查询当前外廓采样点到障碍的距离
    worst = std::min(worst, c);  // 检查车体九个采样点，取较小值得到worst
    if (c < margin) {  // 检查车体九个采样点，检查c小于预留间隙是否成立
      if (min_clearance) *min_clearance = worst;  // 检查车体九个采样点，判断是否进入该分支
      return false;  // 检查车体九个采样点，返回否
    }  // 结束条件分支（检查车体九个采样点）
  }  // 结束遍历（检查车体九个采样点）
  if (min_clearance) *min_clearance = worst;  // 检查车体九个采样点，判断是否进入该分支
  return true;  // 检查车体九个采样点，返回是
}  // 结束pathLength函数

std::vector<Vec2> shortcutPath(const OccupancyGrid& grid, const Esdf& esdf, const std::vector<Vec2>& path,  // 定义函数，用于寻找可直连的远点
                               double radius, double max_heading_change) {  // 指定寻找可直连的远点所用的数据类型和参数
  if (path.size() < 3) return path;  // 寻找可直连的远点，满足条件则提前返回
  std::vector<Vec2> out;  // 声明out，用于寻找可直连的远点
  out.push_back(path.front());  // 向序列末尾追加元素，用于寻找可直连的远点
  size_t i = 0;  // 将i设为0，用于寻找可直连的远点
  Vec2 heading{1.0, 0.0};  // 声明heading，用于寻找可直连的远点
  bool has_heading = false;  // 将has_heading置为假（寻找可直连的远点）
  while (i + 1 < path.size()) {  // 寻找可直连的远点，条件成立时继续迭代
    size_t best = i + 1;  // 寻找可直连的远点，计算best
    for (size_t j = path.size() - 1; j > i + 1; --j) {  // 寻找可直连的远点，逐项遍历并更新j
      const Vec2 d = path[j] - path[i];  // 寻找可直连的远点，计算d
      if (d.norm() < 1e-3) continue;  // 寻找可直连的远点，跳过不符合条件的当前项
      if (has_heading) {  // 寻找可直连的远点，检查has_heading是否成立
        const double ang = std::abs(wrapToPi(d.angle() - heading.angle()));  // 寻找可直连的远点，取绝对值得到ang
        if (ang > max_heading_change) continue;  // 寻找可直连的远点，跳过不符合条件的当前项
      }  // 结束条件分支（寻找可直连的远点）
      if (segmentFree(grid, esdf, path[i], path[j], radius)) {  // 综合检查寻找可直连的远点所依赖的条件
        best = j;  // 寻找可直连的远点，设置best
        break;  // 退出当前循环或分支（寻找可直连的远点）
      }  // 结束条件分支（寻找可直连的远点）
    }  // 结束遍历（寻找可直连的远点）
    const Vec2 d = path[best] - path[i];  // 寻找可直连的远点，计算d
    if (d.norm() > 1e-3) heading = d.normalized();  // 寻找可直连的远点，判断是否进入该分支
    has_heading = true;  // 将has_heading置为真（寻找可直连的远点）
    out.push_back(path[best]);  // 向序列末尾追加元素，用于寻找可直连的远点
    i = best;  // 寻找可直连的远点，设置i
  }  // 结束循环（寻找可直连的远点）
  return out;  // 寻找可直连的远点，返回输出数据
}  // 结束pathLength函数

std::vector<Vec2> roundCorners(const std::vector<Vec2>& path, double radius, double min_angle_deg,  // 定义函数，用于圆弧替换尖角
                              double step_deg) {  // 指定圆弧替换尖角所用的数据类型和参数
  if (path.size() < 3 || radius <= 0.0) return path;  // 圆弧替换尖角，满足条件则提前返回
  std::vector<Vec2> out;  // 声明out，用于圆弧替换尖角
  out.push_back(path.front());  // 向序列末尾追加元素，用于圆弧替换尖角
  for (size_t i = 1; i + 1 < path.size(); ++i) {  // 圆弧替换尖角，逐项遍历并更新i
    const Vec2 a = path[i] - path[i - 1];  // 圆弧替换尖角，计算a
    const Vec2 b = path[i + 1] - path[i];  // 圆弧替换尖角，计算b
    const double la = a.norm(), lb = b.norm();  // 圆弧替换尖角，设置la
    if (la < 1e-6 || lb < 1e-6) continue;  // 圆弧替换尖角，跳过不符合条件的当前项
    const double turn = std::abs(wrapToPi(b.angle() - a.angle()));  // 圆弧替换尖角，取绝对值得到turn
    if (turn < min_angle_deg * kPi / 180.0) {  // 圆弧替换尖角，检查turn小于min_angle_deg * kPi / 180.0是否成立
      out.push_back(path[i]);  // 向序列末尾追加元素，用于圆弧替换尖角
      continue;  // 跳到下一次迭代（圆弧替换尖角）
    }  // 结束条件分支（圆弧替换尖角）
    // tangent length for an arc that stays inside both neighbouring segments
    double t = radius * std::tan(std::min(turn, 3.0) * 0.5);  // 圆弧替换尖角，计算t
    t = std::min(t, 0.45 * std::min(la, lb));  // 圆弧替换尖角，取较小值得到t
    if (t < 0.01) {  // 圆弧替换尖角，检查t小于0.01是否成立
      out.push_back(path[i]);  // 向序列末尾追加元素，用于圆弧替换尖角
      continue;  // 跳到下一次迭代（圆弧替换尖角）
    }  // 结束条件分支（圆弧替换尖角）
    const Vec2 ta = path[i] - a * (t / la);  // 圆弧替换尖角，计算ta
    const Vec2 tb = path[i] + b * (t / lb);  // 圆弧替换尖角，计算tb
    const double r_eff = t / std::tan(std::min(turn, 3.0) * 0.5);  // 圆弧替换尖角，计算r_eff
    // sample the arc: interpolate around the corner circle
    const Vec2 ca = ta - a.normalized() * r_eff * 0.0;  // keep the code explicit below  // 插值圆弧，将方向向量单位化得到ca
    (void)ca;  // 补充插值圆弧所需的参数或表达式
    const Vec2 n_a = -a.perp().normalized();  // normal pointing into the turn  // 插值圆弧，将方向向量单位化得到n_a
    const double sign = wrapToPi(b.angle() - a.angle()) >= 0.0 ? 1.0 : -1.0;  // 插值圆弧，归一化角差得到sign
    const Vec2 centre = ta + Vec2(-a.normalized().y, a.normalized().x) * (sign * r_eff);  // 插值圆弧，将方向向量单位化得到centre
    const double ang_a = (ta - centre).angle();  // 插值圆弧，计算ang_a
    const double ang_b = (tb - centre).angle();  // 插值圆弧，计算ang_b
    double d = wrapToPi(ang_b - ang_a);  // 插值圆弧，归一化角差得到d
    const int steps = std::max(2, static_cast<int>(std::abs(d) / (step_deg * kPi / 180.0)));  // 插值圆弧，取较大值得到steps
    for (int k = 1; k <= steps; ++k) {  // 插值圆弧，逐项遍历并更新k
      const double ang = ang_a + d * static_cast<double>(k) / static_cast<double>(steps);  // 插值圆弧，计算ang
      out.push_back(centre + Vec2(std::cos(ang), std::sin(ang)) * r_eff);  // 向序列末尾追加元素，用于插值圆弧
    }  // 结束遍历（插值圆弧）
    out.push_back(tb);  // 向序列末尾追加元素，用于插值圆弧
    (void)n_a;  // 补充插值圆弧所需的参数或表达式
  }  // 结束遍历（插值圆弧）
  out.push_back(path.back());  // 向序列末尾追加元素，用于插值圆弧
  return resamplePath(out, 0.02);  // 插值圆弧，返回resamplePath(out, 0.02)
}  // 结束pathLength函数

std::vector<Vec2> removeSpikes(const std::vector<Vec2>& path, double min_angle) {  // 定义函数，用于剔除异常折返
  std::vector<Vec2> cur = path;  // 剔除异常折返，设置cur
  for (int it = 0; it < 200 && cur.size() > 2; ++it) {  // 剔除异常折返，逐项遍历并更新it
    int worst = -1;  // 剔除异常折返，设置worst
    double worst_angle = min_angle;  // 剔除异常折返，设置worst_angle
    for (size_t i = 1; i + 1 < cur.size(); ++i) {  // 剔除异常折返，逐项遍历并更新i
      const Vec2 a = cur[i] - cur[i - 1];  // 剔除异常折返，计算a
      const Vec2 b = cur[i + 1] - cur[i];  // 剔除异常折返，计算b
      if (a.norm() < 1e-9 || b.norm() < 1e-9) {  // 综合检查剔除异常折返所依赖的条件
        worst = static_cast<int>(i);  // 剔除异常折返，设置worst
        worst_angle = 10.0;  // 剔除异常折返，设置worst_angle
        break;  // 退出当前循环或分支（剔除异常折返）
      }  // 结束条件分支（剔除异常折返）
      const double ang = std::abs(wrapToPi(b.angle() - a.angle()));  // 剔除异常折返，取绝对值得到ang
      if (ang > worst_angle) {  // 剔除异常折返，检查ang大于worst_angle是否成立
        worst_angle = ang;  // 剔除异常折返，设置worst_angle
        worst = static_cast<int>(i);  // 剔除异常折返，设置worst
      }  // 结束条件分支（剔除异常折返）
    }  // 结束遍历（剔除异常折返）
    if (worst <= 0) break;  // 剔除异常折返，满足条件时结束循环
    cur.erase(cur.begin() + worst);  // 调用cur.erase完成剔除异常折返中的当前步骤
  }  // 结束遍历（剔除异常折返）
  return cur;  // 剔除异常折返，返回cur
}  // 结束removeSpikes函数

std::vector<Vec2> resamplePath(const std::vector<Vec2>& path, double step) {  // 定义函数，用于按距离重采样
  if (path.size() < 2 || step <= 0.0) return path;  // 按距离重采样，满足条件则提前返回
  std::vector<Vec2> out;  // 声明out，用于按距离重采样
  out.push_back(path.front());  // 向序列末尾追加元素，用于按距离重采样
  double carry = 0.0;  // 将carry设为0.0，用于按距离重采样
  for (size_t i = 1; i < path.size(); ++i) {  // 按距离重采样，逐项遍历并更新i
    Vec2 a = path[i - 1];  // 按距离重采样，计算a
    const Vec2 b = path[i];  // 按距离重采样，设置b
    double seg = dist(a, b);  // 按距离重采样，设置seg
    while (carry + seg >= step) {  // 按距离重采样，条件成立时继续迭代
      const double t = (step - carry) / seg;  // 按距离重采样，计算t
      a = a + (b - a) * t;  // 按距离重采样，计算a
      out.push_back(a);  // 向序列末尾追加元素，用于按距离重采样
      seg = dist(a, b);  // 按距离重采样，设置seg
      carry = 0.0;  // 将carry设为0.0，用于按距离重采样
    }  // 结束循环（按距离重采样）
    carry += seg;  // 按距离重采样，累加carry
  }  // 结束遍历（按距离重采样）
  if (dist(out.back(), path.back()) > 1e-6) out.push_back(path.back());  // 按距离重采样，判断是否进入该分支
  return out;  // 按距离重采样，返回输出数据
}  // 结束resamplePath函数

std::vector<double> pathArcLength(const std::vector<Vec2>& path) {  // 定义函数，用于累计路径弧长
  std::vector<double> s(path.size(), 0.0);  // 构造数组存放累计路径弧长所需的数据
  for (size_t i = 1; i < path.size(); ++i) s[i] = s[i - 1] + dist(path[i], path[i - 1]);  // 累计路径弧长，逐项遍历并更新i
  return s;  // 累计路径弧长，返回s
}  // 结束pathArcLength函数

std::vector<double> pathCurvature(const std::vector<Vec2>& path) {  // 定义函数，用于三点估计曲率
  std::vector<double> k(path.size(), 0.0);  // 构造数组存放三点估计曲率所需的数据
  for (size_t i = 1; i + 1 < path.size(); ++i) {  // 三点估计曲率，逐项遍历并更新i
    const Vec2 a = path[i] - path[i - 1];  // 三点估计曲率，计算a
    const Vec2 b = path[i + 1] - path[i];  // 三点估计曲率，计算b
    const double cross = a.cross(b);  // 三点估计曲率，设置cross
    const double denom = a.norm() * b.norm() * (path[i + 1] - path[i - 1]).norm();  // 三点估计曲率，计算denom
    if (denom > 1e-12) k[i] = 2.0 * cross / denom;  // 三点估计曲率，判断是否进入该分支
  }  // 结束遍历（三点估计曲率）
  if (path.size() > 1) {  // 综合检查三点估计曲率所依赖的条件
    k.front() = k.size() > 1 ? k[1] : 0.0;  // 调用k.front完成三点估计曲率中的当前步骤
    k.back() = k[k.size() - 2];  // 调用k.back完成三点估计曲率中的当前步骤
  }  // 结束条件分支（三点估计曲率）
  return k;  // 三点估计曲率，返回k
}  // 结束pathCurvature函数

void appendHermite(std::vector<Vec2>* path, const Vec2& p0, double yaw0, const Vec2& p1, double yaw1, double k,  // 定义函数，用于按两端切向拼接曲线
                   int samples) {  // 指定按两端切向拼接曲线所用的数据类型和参数
  const double d = dist(p0, p1);  // 按两端切向拼接曲线，设置d
  if (d < 1e-6 || samples < 1) return;  // 按两端切向拼接曲线，满足条件则提前返回
  const Vec2 t0 = Vec2{std::cos(yaw0), std::sin(yaw0)} * (k * d / 3.0);  // 按两端切向拼接曲线，计算t0
  const Vec2 t1 = Vec2{std::cos(yaw1), std::sin(yaw1)} * (k * d / 3.0);  // 按两端切向拼接曲线，计算t1
  const Vec2 c1 = p0 + t0;  // 按两端切向拼接曲线，计算c1
  const Vec2 c2 = p1 - t1;  // 按两端切向拼接曲线，计算c2
  for (int i = 1; i <= samples; ++i) {  // 按两端切向拼接曲线，逐项遍历并更新i
    const double t = static_cast<double>(i) / static_cast<double>(samples);  // 按两端切向拼接曲线，计算t
    const double mt = 1.0 - t;  // 按两端切向拼接曲线，计算mt
    const Vec2 p = p0 * (mt * mt * mt) + c1 * (3.0 * mt * mt * t) + c2 * (3.0 * mt * t * t) + p1 * (t * t * t);  // 按两端切向拼接曲线，计算p
    if (dist(p, path->back()) > 1e-6) path->push_back(p);  // 按两端切向拼接曲线，判断是否进入该分支
  }  // 结束遍历（按两端切向拼接曲线）
}  // 结束pathCurvature函数

void appendStraight(std::vector<Vec2>* path, const Vec2& p0, const Vec2& p1, double step) {  // 定义函数，用于等距插入直线点
  const double d = dist(p0, p1);  // 等距插入直线点，设置d
  if (d < 1e-6) return;  // 等距插入直线点，满足条件则提前返回
  const int n = std::max(1, static_cast<int>(std::ceil(d / std::max(step, 1e-3))));  // 等距插入直线点，取较大值得到n
  for (int i = 1; i <= n; ++i) {  // 等距插入直线点，逐项遍历并更新i
    const Vec2 p = p0 + (p1 - p0) * (static_cast<double>(i) / static_cast<double>(n));  // 等距插入直线点，计算p
    if (dist(p, path->back()) > 1e-6) path->push_back(p);  // 等距插入直线点，判断是否进入该分支
  }  // 结束遍历（等距插入直线点）
}  // 结束appendStraight函数

std::vector<Vec2> smoothPath(const OccupancyGrid& grid, const Esdf& esdf, const std::vector<Vec2>& path,  // 定义函数，用于约束路径平滑
                             double radius, int iterations, double alpha) {  // 指定约束路径平滑所用的数据类型和参数
  if (path.size() < 3) return path;  // 约束路径平滑，满足条件则提前返回
  std::vector<Vec2> cur = resamplePath(path, 0.05);  // 约束路径平滑，设置cur
  if (cur.size() < 3) return path;  // 约束路径平滑，满足条件则提前返回
  const size_t n = cur.size();  // 记录当前元素个数，用于约束路径平滑
  // Pin the first and last few samples: a Laplacian smoother with only the
  // very first point anchored pulls the head towards the interior and folds it
  // back over itself, which produced a 90 degree kink 3 cm into the plan.
  const size_t pin = std::min<size_t>(3, n / 4);  // 约束路径平滑，计算pin
  for (int it = 0; it < iterations; ++it) {  // 约束路径平滑，逐项遍历并更新it
    std::vector<Vec2> next = cur;  // 约束路径平滑，设置next
    for (size_t i = pin; i + pin < n; ++i) {  // 约束路径平滑，逐项遍历并更新i
      const Vec2 mid = (cur[i - 1] + cur[i + 1]) * 0.5;  // 约束路径平滑，计算mid
      const Vec2 cand = cur[i] + (mid - cur[i]) * alpha;  // 约束路径平滑，计算cand
      if (!grid.inside(cand)) continue;  // 约束路径平滑，跳过不符合条件的当前项
      if (esdf.at(cand) < radius) continue;  // 约束路径平滑，跳过不符合条件的当前项
      // do not cut corners into walls: the two half segments must stay free too
      if (!segmentFree(grid, esdf, cur[i - 1], cand, radius)) continue;  // 约束路径平滑，跳过不符合条件的当前项
      if (!segmentFree(grid, esdf, cand, cur[i + 1], radius)) continue;  // 约束路径平滑，跳过不符合条件的当前项
      next[i] = cand;  // 约束路径平滑，设置next
    }  // 结束遍历（约束路径平滑）
    cur.swap(next);  // 调用cur.swap完成约束路径平滑中的当前步骤
  }  // 结束遍历（约束路径平滑）
  return resamplePath(cur, 0.02);  // 约束路径平滑，返回resamplePath(cur, 0.02)
}  // 结束appendStraight函数

std::vector<double> smoothCurvature(const std::vector<Vec2>& path, double window) {  // 定义函数，用于平滑局部曲率
  // Curvature from the change of heading along the path. A circle fit (Kasa) is
  // numerically hopeless on the near-straight sections that make up most of a
  // road plan: it reports radii of a few centimetres on what is really a 30 m
  // straight, and the resulting yaw-rate feed-forward throws the robot into the
  // wall. Heading differencing cannot do that.
  const size_t n = path.size();  // 记录当前元素个数，用于平滑局部曲率
  std::vector<double> k(n, 0.0);  // 构造数组存放平滑局部曲率所需的数据
  if (n < 3) return k;  // 平滑局部曲率，满足条件则提前返回
  const std::vector<double> arc = pathArcLength(path);  // 平滑局部曲率，设置arc

  std::vector<double> h(n, 0.0);  // 构造数组存放平滑局部曲率所需的数据
  for (size_t i = 0; i + 1 < n; ++i) h[i] = (path[i + 1] - path[i]).angle();  // 平滑局部曲率，逐项遍历并更新i
  h[n - 1] = h[n - 2];  // 平滑局部曲率，计算h
  for (size_t i = 1; i < n; ++i) h[i] = h[i - 1] + wrapToPi(h[i] - h[i - 1]);  // 平滑局部曲率，逐项遍历并更新i

  const double half = std::max(window, 3.0 * (arc.back() / static_cast<double>(n)));  // 平滑局部曲率，取较大值得到half

  std::vector<double> hs(n, 0.0);  // 构造数组存放平滑局部曲率所需的数据
  for (size_t i = 0; i < n; ++i) {  // 平滑局部曲率，逐项遍历并更新i
    size_t lo = i, hi = i;  // 平滑局部曲率，设置lo
    while (lo > 0 && arc[i] - arc[lo] < half) --lo;  // 平滑局部曲率，条件成立时继续迭代
    while (hi + 1 < n && arc[hi] - arc[i] < half) ++hi;  // 平滑局部曲率，条件成立时继续迭代
    if (hi - lo < 2) {  // 平滑局部曲率，检查hi - lo小于2是否成立
      hs[i] = h[i];  // 平滑局部曲率，设置hs
      continue;  // 跳到下一次迭代（平滑局部曲率）
    }  // 结束条件分支（平滑局部曲率）
    double sum = 0.0;  // 将sum设为0.0，用于平滑局部曲率
    for (size_t j = lo; j <= hi; ++j) sum += h[j];  // 平滑局部曲率，逐项遍历并更新j
    hs[i] = sum / static_cast<double>(hi - lo + 1);  // 平滑局部曲率，计算hs
  }  // 结束遍历（平滑局部曲率）

  for (size_t i = 0; i < n; ++i) {  // 平滑局部曲率，逐项遍历并更新i
    const size_t a = i > 0 ? i - 1 : i;  // 平滑局部曲率，计算a
    const size_t b = i + 1 < n ? i + 1 : i;  // 平滑局部曲率，计算b
    const double ds = arc[b] - arc[a];  // 平滑局部曲率，计算弧长间隔
    if (ds > 1e-6) k[i] = (hs[b] - hs[a]) / ds;  // 平滑局部曲率，判断是否进入该分支
  }  // 结束遍历（平滑局部曲率）
  return k;  // 平滑局部曲率，返回k
}  // 结束smoothCurvature函数

std::vector<Box2> buildCorridor(const OccupancyGrid& grid, const Esdf& esdf, const std::vector<Vec2>& path,  // 定义函数，用于沿路径构造走廊
                                double max_half_width, double max_half_len, double overlap, double margin) {  // 指定沿路径构造走廊所用的数据类型和参数
  std::vector<Box2> corridor;  // 声明走廊矩形集合，用于沿路径构造走廊
  if (path.size() < 2) return corridor;  // 沿路径构造走廊，满足条件则提前返回
  overlap = clamp(overlap, 0.0, 0.9);  // 沿路径构造走廊，限制取值范围得到overlap
  const double spacing = std::max(0.02, 2.0 * max_half_len * (1.0 - overlap));  // 沿路径构造走廊，取较大值得到spacing
  const std::vector<double> s = pathArcLength(path);  // 沿路径构造走廊，设置s
  const double total = s.back();  // 沿路径构造走廊，设置total
  if (total < 1e-3) return corridor;  // 沿路径构造走廊，满足条件则提前返回

  auto poseAt = [&](double sa, Vec2* pos, double* yaw) {  // 定义局部回调，用于沿路径构造走廊
    if (sa <= 0.0) {  // 沿路径构造走廊，检查sa不大于0.0是否成立
      *pos = path.front();  // 沿路径构造走廊，设置pos
      *yaw = (path[1] - path[0]).angle();  // 沿路径构造走廊，计算平面航向角
      return;  // 结束本次调用（沿路径构造走廊）
    }  // 结束条件分支（沿路径构造走廊）
    if (sa >= total) {  // 沿路径构造走廊，检查sa不小于total是否成立
      *pos = path.back();  // 沿路径构造走廊，设置pos
      *yaw = (path.back() - path[path.size() - 2]).angle();  // 沿路径构造走廊，计算平面航向角
      return;  // 结束本次调用（沿路径构造走廊）
    }  // 结束条件分支（沿路径构造走廊）
    size_t i = 1;  // 将i设为1，用于沿路径构造走廊
    while (i < path.size() && s[i] < sa) ++i;  // 沿路径构造走廊，条件成立时继续迭代
    const double t = (sa - s[i - 1]) / std::max(1e-9, s[i] - s[i - 1]);  // 沿路径构造走廊，计算t
    *pos = path[i - 1] + (path[i] - path[i - 1]) * t;  // 沿路径构造走廊，计算pos
    *yaw = (path[i] - path[i - 1]).angle();  // 沿路径构造走廊，计算平面航向角
  };  // 结束沿路径构造走廊的当前作用域

  Vec2 start_pos;  // 声明start_pos，用于沿路径构造走廊
  double start_yaw = 0.0;  // 将start_yaw设为0.0，用于沿路径构造走廊
  poseAt(0.0, &start_pos, &start_yaw);  // 调用poseAt完成沿路径构造走廊中的当前步骤
  for (double sa = 0.0;; sa += spacing) {  // 沿路径构造走廊，逐项遍历并更新sa
    // `sa` runs past the end of the path on the last iteration (sd saturates at
    // total); every `continue` below must therefore check at_end, otherwise the
    // near-duplicate shortcut spins on the final box forever.
    const bool at_end = sa >= total;  // 沿路径构造走廊，设置at_end
    const double sd = std::min(sa, total);  // 沿路径构造走廊，取较小值得到sd
    Vec2 c;  // 声明c，用于沿路径构造走廊
    double yaw;  // 声明平面航向角，用于沿路径构造走廊
    poseAt(sd, &c, &yaw);  // 调用poseAt完成沿路径构造走廊中的当前步骤
    // lateral half extent = smallest clearance in this box's longitudinal window
    double hh = max_half_width;  // 沿路径构造走廊，设置hh
    for (double o = -max_half_len; o <= max_half_len + 1e-9; o += 0.05) {  // 沿路径构造走廊，逐项遍历并更新o
      Vec2 q;  // 声明q，用于沿路径构造走廊
      double qy;  // 声明qy，用于沿路径构造走廊
      poseAt(clamp(sd + o, 0.0, total), &q, &qy);  // 调用poseAt完成沿路径构造走廊中的当前步骤
      hh = std::min(hh, esdf.at(q) - margin);  // 沿路径构造走廊，取较小值得到hh
      if (hh <= 0.02) break;  // 沿路径构造走廊，满足条件时结束循环
    }  // 结束遍历（沿路径构造走廊）
    hh = clamp(hh, 0.0, max_half_width);  // 沿路径构造走廊，限制取值范围得到hh
    double hw = max_half_len;  // 沿路径构造走廊，设置hw
    Box2 box;  // 声明box，用于沿路径构造走廊
    box.c = c;  // 沿路径构造走廊，设置box.c
    box.theta = yaw;  // 沿路径构造走廊，设置box.theta
    // verify the box is free; shrink if the corners poke into a wall
    for (int attempt = 0; attempt < 6 && hh > 0.02; ++attempt) {  // 沿路径构造走廊，逐项遍历并更新attempt
      box.hw = hw;  // 沿路径构造走廊，设置box.hw
      box.hh = hh;  // 沿路径构造走廊，设置box.hh
      bool ok = true;  // 将ok置为真（沿路径构造走廊）
      for (int u = -1; u <= 1 && ok; ++u) {  // 沿路径构造走廊，逐项遍历并更新u
        for (int v = -1; v <= 1 && ok; ++v) {  // 沿路径构造走廊，逐项遍历并更新v
          const Vec2 p = box.toWorld({u * (hw - 1e-3), v * (hh - 1e-3)});  // 沿路径构造走廊，计算p
          // Occupancy test, not an esdf threshold: the sampling distance field is
          // measured to cell centres, so a point a few millimetres inside the
          // free cell next to a wall already reads ~one cell of clearance. What
          // matters here is that the corridor box does not overlap wall cells.
          if (!grid.inside(p) || grid.isOccupied(p)) ok = false;  // 沿路径构造走廊，判断是否进入该分支
        }  // 结束遍历（沿路径构造走廊）
      }  // 结束遍历（沿路径构造走廊）
      if (ok) break;  // 沿路径构造走廊，满足条件时结束循环
      hh *= 0.8;  // 沿路径构造走廊，缩放hh
      hw *= 0.95;  // 沿路径构造走廊，缩放hw
    }  // 结束遍历（沿路径构造走廊）
    if (box.hh <= 0.02 || box.hw <= 0.02) {  // 沿路径构造走廊，检查box.hh不大于0.02 或 box.hw不大于0.02是否成立
      if (std::getenv("TNAV_DEBUG") != nullptr) {  // 沿路径构造走廊，检查对象是否可用
        std::fprintf(stderr, "[corridor] stop s=%.2f c=(%.3f,%.3f) th=%.2f hh=%.3f hw=%.3f esdf=%.3f npts=%zu\n",  // 调用标准库完成沿路径构造走廊
                     sd, c.x, c.y, yaw, box.hh, box.hw, esdf.at(c), path.size());  // 补充沿路径构造走廊所需的参数或表达式
      }  // 结束条件分支（沿路径构造走廊）
      if (!corridor.empty()) break;  // 沿路径构造走廊，满足条件时结束循环
      if (at_end) break;  // 沿路径构造走廊，满足条件时结束循环
      continue;  // 跳到下一次迭代（沿路径构造走廊）
    }  // 结束条件分支（沿路径构造走廊）
    // avoid degenerate near-duplicate boxes
    if (!corridor.empty()) {  // 沿路径构造走廊，判断容器是否为空
      Box2& last = corridor.back();  // 沿路径构造走廊，设置last
      if (dist(last.c, box.c) < 0.5 * spacing) {  // 综合检查沿路径构造走廊所依赖的条件
        last.hh = std::min(last.hh, box.hh);  // 沿路径构造走廊，取较小值得到last.hh
        if (at_end) break;  // 沿路径构造走廊，满足条件时结束循环
        continue;  // 跳到下一次迭代（沿路径构造走廊）
      }  // 结束条件分支（沿路径构造走廊）
    }  // 结束条件分支（沿路径构造走廊）
    corridor.push_back(box);  // 向序列末尾追加元素，用于沿路径构造走廊
    if (at_end) break;  // 沿路径构造走廊，满足条件时结束循环
  }  // 结束遍历（沿路径构造走廊）
  return corridor;  // 沿路径构造走廊，返回走廊矩形集合
}  // 结束smoothCurvature函数

bool corridorContains(const std::vector<Box2>& corridor, const Vec2& p, double margin) {  // 定义函数，用于判断走廊覆盖
  for (const auto& b : corridor)  // 逐个读取corridor中的元素以判断走廊覆盖
    if (b.contains(p, margin)) return true;  // 判断走廊覆盖，条件成立则返回是
  return false;  // 判断走廊覆盖，返回否
}  // 结束corridorContains函数

double corridorMargin(const std::vector<Box2>& corridor, const Vec2& p) {  // 定义函数，用于计算走廊余量
  double best = -1e9;  // 计算走廊余量，设置best
  for (const auto& b : corridor) best = std::max(best, b.depth(p));  // 逐个读取corridor中的元素以计算走廊余量
  return best;  // 计算走廊余量，返回best
}  // 结束corridorMargin函数

}  // namespace tnav  // 结束命名空间
