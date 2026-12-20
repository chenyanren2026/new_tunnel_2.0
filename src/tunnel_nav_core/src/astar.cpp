// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/astar.hpp"  // 引入astar的声明

#include <chrono>  // 引入chrono的声明
#include <cmath>  // 引入cmath的声明
#include <queue>  // 引入queue的声明

namespace tnav {  // 限定符号作用域
namespace {  // 限制辅助实现仅在当前编译单元可见

struct Node {  // 定义Node，用于候选栅格排序
  float f{0}, g{0};  // 候选格同时记录估计总代价与累计代价
  int idx{-1};  // 保存按行展开的栅格下标
};  // 结束结构体定义（候选栅格排序）

struct NodeCmp {  // 定义NodeCmp，用于候选栅格排序
  bool operator()(const Node& a, const Node& b) const { return a.f > b.f; }  // 让优先队列先取出估计总代价最小的候选格
};  // 结束结构体定义（候选栅格排序）

}  // namespace  // 结束命名空间

bool snapToFree(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& p, double min_clearance, double max_r,  // 定义函数，用于查找有足够净空的最近落点
                Vec2* out) {  // 补充查找有足够净空的最近落点所需的参数或表达式
  if (grid.isFree(p) && esdf.at(p) >= min_clearance) {  // 原点已可通行且离墙足够远时直接采用
    *out = p;  // 查找有足够净空的最近落点，设置out
    return true;  // 查找有足够净空的最近落点，返回是
  }  // 结束条件分支（查找有足够净空的最近落点）
  int ix, iy;  // 为落点所在的列号和行号预留空间
  grid.worldToCell(p, &ix, &iy);  // 把地图坐标换算为栅格下标，用于查找有足够净空的最近落点
  const int r = std::max(1, static_cast<int>(std::ceil(max_r / grid.resolution())));  // 将米制搜索范围向上取整为格数
  double best = 1e18;  // 先把最短距离设为大数，使首个有效格能成为候选
  bool found = false;  // 将found置为假（查找有足够净空的最近落点）
  for (int dy = -r; dy <= r; ++dy) {  // 查找有足够净空的最近落点，逐项遍历并更新dy
    for (int dx = -r; dx <= r; ++dx) {  // 查找有足够净空的最近落点，逐项遍历并更新dx
      const int x = ix + dx, y = iy + dy;  // 查找有足够净空的最近落点，计算x
      if (x < 0 || y < 0 || x >= grid.w() || y >= grid.h()) continue;  // 查找有足够净空的最近落点，跳过不符合条件的当前项
      if (grid.at(x, y) != 0) continue;  // 查找有足够净空的最近落点，跳过不符合条件的当前项
      const Vec2 c = grid.cellCenter(x, y);  // 查找有足够净空的最近落点，设置c
      if (esdf.at(c) < min_clearance) continue;  // 查找有足够净空的最近落点，跳过不符合条件的当前项
      const double d = dist(c, p);  // 比较候选格心和原始落点之间的实际距离
      if (d < best) {  // 查找有足够净空的最近落点，检查d小于best是否成立
        best = d;  // 查找有足够净空的最近落点，设置best
        *out = c;  // 查找有足够净空的最近落点，设置out
        found = true;  // 将found置为真（查找有足够净空的最近落点）
      }  // 结束条件分支（查找有足够净空的最近落点）
    }  // 结束遍历（查找有足够净空的最近落点）
  }  // 结束遍历（查找有足够净空的最近落点）
  return found;  // 查找有足够净空的最近落点，返回是否找到可用项
}  // 结束结构体定义（查找有足够净空的最近落点）

AStarResult astarSearch(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& start, const Vec2& goal,  // 定义函数，用于校正起终点
                        const AStarOptions& opt) {  // 指定校正起终点所用的数据类型和参数
  const auto t0 = std::chrono::steady_clock::now();  // 校正起终点，记录单调时钟读数得到t0
  AStarResult res;  // 声明res，用于校正起终点

  Vec2 s, g;  // 声明g，用于校正起终点
  if (!snapToFree(grid, esdf, start, opt.min_clearance, 2.0, &s) ||  // 检查snapToFree是否返回否，决定如何继续校正起终点
      !snapToFree(grid, esdf, goal, opt.min_clearance, 2.0, &g)) {  // 合并校正起终点的判定条件
    res.reason = "start or goal not traversable";  // 校正起终点，设置原因说明
    return res;  // 校正起终点，返回已填写的结果
  }  // 结束遍历（校正起终点）

  const int W = grid.w();  // 定位起终栅格，设置W
  const int H = grid.h();  // 定位起终栅格，设置H
  int sx, sy, gx, gy;  // 声明gy，用于定位起终栅格
  grid.worldToCell(s, &sx, &sy);  // 把地图坐标换算为栅格下标，用于定位起终栅格
  grid.worldToCell(g, &gx, &gy);  // 把地图坐标换算为栅格下标，用于定位起终栅格
  if (sx == gx && sy == gy) {  // 定位起终栅格，检查sx等于gx 且 sy等于gy是否成立
    res.success = true;  // 将是否成功置为真（定位起终栅格）
    res.reason = "same cell";  // 定位起终栅格，设置原因说明
    res.path = {s, g};  // 定位起终栅格，设置路径
    return res;  // 定位起终栅格，返回已填写的结果
  }  // 结束条件分支（定位起终栅格）

  std::vector<float> gscore(static_cast<size_t>(W) * static_cast<size_t>(H), std::numeric_limits<float>::max());  // 各格初始代价为浮点最大值，表示尚未到达
  std::vector<int> parent(static_cast<size_t>(W) * static_cast<size_t>(H), -1);  // 前驱初值为负，回溯时用它识别链尾
  std::vector<uint8_t> closed(static_cast<size_t>(W) * static_cast<size_t>(H), 0);  // 每格用一个字节记录是否已经扩展

  auto index = [W](int x, int y) { return y * W + x; };  // 按行主序将二维坐标压成数组下标
  auto heuristic = [&](int x, int y) {  // 定义局部回调，用于估算到终点的直线距离
    const double dx = static_cast<double>(x - gx) * grid.resolution();  // 估算到终点的直线距离，计算横坐标差
    const double dy = static_cast<double>(y - gy) * grid.resolution();  // 估算到终点的直线距离，计算纵坐标差
    return static_cast<float>(std::hypot(dx, dy));  // 以米为单位估算剩余路程
  };  // 结束估算到终点的直线距离的当前作用域
  auto passable = [&](int x, int y) {  // 定义局部回调，用于判定邻格能否通过
    const int8_t c = grid.at(x, y);  // 判定邻格能否通过，设置c
    if (c == 1) return false;  // 判定邻格能否通过，条件成立则返回否
    if (c == -1 && !opt.allow_unknown) return false;  // 判定邻格能否通过，条件成立则返回否
    return esdf.atCell(x, y) >= opt.min_clearance;  // 判定邻格能否通过，返回表达式的计算结果
  };  // 结束判定邻格能否通过的当前作用域
  auto costFactor = [&](int x, int y) {  // 定义局部回调，用于给靠墙栅格增加代价
    if (opt.cost_weight <= 0.0) return 1.0;  // 给靠墙栅格增加代价，满足条件则提前返回
    const double cl = esdf.atCell(x, y);  // 给靠墙栅格增加代价，设置cl
    if (cl >= opt.cost_radius) return 1.0;  // 给靠墙栅格增加代价，满足条件则提前返回
    return 1.0 + opt.cost_weight * (opt.cost_radius - cl) / opt.cost_radius;  // 距障碍越近，每米行驶代价越高
  };  // 结束给靠墙栅格增加代价的当前作用域

  std::priority_queue<Node, std::vector<Node>, NodeCmp> open;  // 声明open，用于初始化开放队列
  const int si = index(sx, sy);  // 初始化开放队列，设置si
  gscore[static_cast<size_t>(si)] = 0.0f;  // 将gscore[static_cast<size_t>(si)]设为0.0f，用于初始化开放队列
  open.push({heuristic(sx, sy), 0.0f, si});  // 调用open.push完成初始化开放队列中的当前步骤

  static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};  // 初始化开放队列，设置kDx
  static const int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};  // 初始化开放队列，设置kDy

  bool found = false;  // 将found置为假（初始化开放队列）
  int expanded = 0;  // 将已扩展栅格数设为0，用于初始化开放队列
  while (!open.empty()) {  // 按最小总代价扩展，条件成立时继续迭代
    const Node cur = open.top();  // 读取当前估计总代价最小的格子
    open.pop();  // 将已取出的候选从开放队列移除
    if (closed[static_cast<size_t>(cur.idx)]) continue;  // 按最小总代价扩展，跳过不符合条件的当前项
    closed[static_cast<size_t>(cur.idx)] = 1;  // 将idx)]设为1，用于按最小总代价扩展
    ++expanded;  // 按最小总代价扩展，递增expanded
    const int cx = cur.idx % W;  // 按最小总代价扩展，设置cx
    const int cy = cur.idx / W;  // 按最小总代价扩展，计算cy
    if (cx == gx && cy == gy) {  // 按最小总代价扩展，检查cx等于gx 且 cy等于gy是否成立
      found = true;  // 将found置为真（按最小总代价扩展）
      break;  // 退出当前循环或分支（按最小总代价扩展）
    }  // 结束条件分支（按最小总代价扩展）
    if (expanded > opt.max_expand) {  // 按最小总代价扩展，检查已扩展栅格数大于opt.最大扩展数量是否成立
      res.reason = "expansion budget exhausted";  // 按最小总代价扩展，设置原因说明
      break;  // 退出当前循环或分支（按最小总代价扩展）
    }  // 结束条件分支（按最小总代价扩展）
    for (int k = 0; k < 8; ++k) {  // 检查八邻域，逐项遍历并更新k
      const int nx = cx + kDx[k];  // 检查八邻域，计算nx
      const int ny = cy + kDy[k];  // 检查八邻域，计算ny
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;  // 检查八邻域，跳过不符合条件的当前项
      const int ni = index(nx, ny);  // 检查八邻域，设置ni
      if (closed[static_cast<size_t>(ni)]) continue;  // 检查八邻域，跳过不符合条件的当前项
      if (!passable(nx, ny)) continue;  // 检查八邻域，跳过不符合条件的当前项
      if (k >= 4) {  // no corner cutting  // 仅斜向移动时检查两侧格
        if (!passable(cx + kDx[k], cy) || !passable(cx, cy + kDy[k])) continue;  // 任一侧被挡就放弃斜穿，避免从墙角切过
      }  // 结束条件分支（检查八邻域）
      const double step = (k >= 4 ? std::sqrt(2.0) : 1.0) * grid.resolution();  // 斜向一步为分辨率的根号二倍
      const double f = 0.5 * (costFactor(cx, cy) + costFactor(nx, ny));  // 取边两端代价的均值作为路程倍率
      const float ng = cur.g + static_cast<float>(step * f);  // 将本步加权距离加到已走代价
      if (ng < gscore[static_cast<size_t>(ni)]) {  // 只有找到更低代价才修改前驱
        gscore[static_cast<size_t>(ni)] = ng;  // 松弛邻格代价，设置起点累计代价
        parent[static_cast<size_t>(ni)] = cur.idx;  // 记录更短路径的前驱，供终点回溯
        open.push({ng + static_cast<float>(opt.heuristic_weight * heuristic(nx, ny)), ng, ni});  // 把累计代价和加权启发值之和作为队列排序依据
      }  // 结束条件分支（松弛邻格代价）
    }  // 结束遍历（松弛邻格代价）
  }  // 结束循环（松弛邻格代价）

  const auto t1 = std::chrono::steady_clock::now();  // 统计搜索开销，记录单调时钟读数得到t1
  res.ms = std::chrono::duration<double, std::milli>(t1 - t0).count();  // 统计搜索开销，计算res.ms
  res.expanded = expanded;  // 统计搜索开销，设置已扩展栅格数
  if (!found) {  // 统计搜索开销，检查found是否为假
    if (res.reason.empty()) res.reason = "no path";  // 统计搜索开销，判断容器是否为空
    return res;  // 统计搜索开销，返回已填写的结果
  }  // 结束条件分支（统计搜索开销）

  std::vector<int> cells;  // 声明cells，用于从终点回溯前驱
  for (int i = index(gx, gy); i >= 0; i = parent[static_cast<size_t>(i)]) {  // 从终点回溯前驱，逐项遍历并更新i
    cells.push_back(i);  // 向序列末尾追加元素，用于从终点回溯前驱
    if (i == si) break;  // 从终点回溯前驱，满足条件时结束循环
  }  // 结束遍历（从终点回溯前驱）
  std::reverse(cells.begin(), cells.end());  // 逆转序列顺序，用于从终点回溯前驱
  res.path.reserve(cells.size() + 2);  // 预留容量，减少扩容复制，用于将栅格还原为地图路径
  res.path.push_back(s);  // 向序列末尾追加元素，用于将栅格还原为地图路径
  for (int i : cells) {  // 逐个读取cells中的元素以将栅格还原为地图路径
    const Vec2 c = grid.cellCenter(i % W, i / W);  // 将栅格还原为地图路径，计算c
    if (res.path.empty() || dist(c, res.path.back()) > 1e-6) res.path.push_back(c);  // 将栅格还原为地图路径，判断容器是否为空
  }  // 结束遍历（将栅格还原为地图路径）
  if (dist(res.path.back(), g) > 1e-6) res.path.push_back(g);  // 将栅格还原为地图路径，判断是否进入该分支
  for (size_t i = 1; i < res.path.size(); ++i) res.length += dist(res.path[i], res.path[i - 1]);  // 将栅格还原为地图路径，逐项遍历并更新i
  res.success = true;  // 将是否成功置为真（将栅格还原为地图路径）
  return res;  // 将栅格还原为地图路径，返回已填写的结果
}  // 结束结构体定义（将栅格还原为地图路径）

}  // namespace tnav  // 结束命名空间
