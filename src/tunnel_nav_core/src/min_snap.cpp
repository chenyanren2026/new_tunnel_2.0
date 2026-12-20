// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/min_snap.hpp"  // 引入min_snap的声明

#include <cmath>  // 引入cmath的声明

#include "tunnel_nav_core/path.hpp"  // 引入path的声明

namespace tnav {  // 限定符号作用域
namespace {  // 限制辅助实现仅在当前编译单元可见

// power basis t^k, k = 0..5
inline void basis(double t, double* b) {  // 定义函数，用于计算五次多项式基
  b[0] = 1.0;  // 将b[0]设为1.0，用于计算五次多项式基
  b[1] = t;  // 计算五次多项式基，设置b
  b[2] = t * t;  // 计算五次多项式基，计算b
  b[3] = b[2] * t;  // 计算五次多项式基，计算b
  b[4] = b[3] * t;  // 计算五次多项式基，计算b
  b[5] = b[4] * t;  // 计算五次多项式基，计算b
}  // 结束basis函数

inline void derivBasis(double t, int order, double* b) {  // 定义函数，用于计算指定阶导数
  double p[6];  // 指定计算指定阶导数所用的数据类型和参数
  basis(t, p);  // 调用basis完成计算指定阶导数中的当前步骤
  for (int k = 0; k < 6; ++k) {  // 计算指定阶导数，逐项遍历并更新k
    double v = 0.0;  // 将v设为0.0，用于计算指定阶导数
    if (k >= order) {  // 计算指定阶导数，检查k不小于order是否成立
      double f = 1.0;  // 将f设为1.0，用于计算指定阶导数
      for (int i = 0; i < order; ++i) f *= static_cast<double>(k - i);  // 计算指定阶导数，逐项遍历并更新i
      double tk = 1.0;  // 将tk设为1.0，用于计算指定阶导数
      for (int i = 0; i < k - order; ++i) tk *= t;  // 计算指定阶导数，逐项遍历并更新i
      v = f * tk;  // 计算指定阶导数，计算v
    }  // 结束条件分支（计算指定阶导数）
    b[k] = v;  // 计算指定阶导数，设置b
  }  // 结束遍历（计算指定阶导数）
}  // 结束derivBasis函数

// 6x6 snap cost of one quintic segment: J = c^T Q c, Q_ij = int f''''_i f''''_j dt
void segmentSnapCost(double T, double* Q) {  // 定义函数，用于积分四阶导数的平方
  // f'''' = 24 c4 + 120 c5 t  => only coefficients 4 and 5 contribute
  for (int i = 0; i < 36; ++i) Q[i] = 0.0;  // 积分四阶导数的平方，逐项遍历并更新i
  Q[4 * 6 + 4] = 576.0 * T;  // 积分四阶导数的平方，计算Q
  Q[4 * 6 + 5] = 2880.0 * T * T;  // symmetric entries filled below  // 积分四阶导数的平方，计算Q
  Q[5 * 6 + 4] = 2880.0 * T * T;  // 积分四阶导数的平方，计算Q
  Q[5 * 6 + 5] = 14400.0 * T * T * T;  // 积分四阶导数的平方，计算Q
}  // 结束segmentSnapCost函数

}  // namespace  // 结束命名空间

bool solveDense(std::vector<double> a, std::vector<double> b, int n, std::vector<double>* x) {  // 定义函数，用于选主元消元
  a.resize(static_cast<size_t>(n) * static_cast<size_t>(n));  // 调整容器元素个数，用于选主元消元
  b.resize(static_cast<size_t>(n));  // 调整容器元素个数，用于选主元消元
  for (int col = 0; col < n; ++col) {  // 选主元消元，逐项遍历并更新col
    int piv = col;  // 选主元消元，设置piv
    double best = std::abs(a[static_cast<size_t>(col) * static_cast<size_t>(n) + static_cast<size_t>(col)]);  // 选主元消元，取绝对值得到best
    for (int r = col + 1; r < n; ++r) {  // 选主元消元，逐项遍历并更新r
      const double v = std::abs(a[static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(col)]);  // 选主元消元，取绝对值得到v
      if (v > best) {  // 选主元消元，检查v大于best是否成立
        best = v;  // 选主元消元，设置best
        piv = r;  // 选主元消元，设置piv
      }  // 结束条件分支（选主元消元）
    }  // 结束遍历（选主元消元）
    if (best < 1e-12) return false;  // 选主元消元，条件成立则返回否
    if (piv != col) {  // 选主元消元，检查piv不等于col是否成立
      for (int c = 0; c < n; ++c)  // 选主元消元，逐项遍历并更新c
        std::swap(a[static_cast<size_t>(piv) * static_cast<size_t>(n) + static_cast<size_t>(c)],  // 按主元位置交换两行对应的矩阵元素
                  a[static_cast<size_t>(col) * static_cast<size_t>(n) + static_cast<size_t>(c)]);  // 补充选主元消元所需的参数或表达式
      std::swap(b[static_cast<size_t>(piv)], b[static_cast<size_t>(col)]);  // 交换两个值，用于选主元消元
    }  // 结束条件分支（选主元消元）
    const double d = a[static_cast<size_t>(col) * static_cast<size_t>(n) + static_cast<size_t>(col)];  // 选主元消元，计算d
    for (int r = col + 1; r < n; ++r) {  // 选主元消元，逐项遍历并更新r
      const double f = a[static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(col)] / d;  // 选主元消元，计算f
      if (f == 0.0) continue;  // 选主元消元，跳过不符合条件的当前项
      for (int c = col; c < n; ++c)  // 选主元消元，逐项遍历并更新c
        a[static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(c)] -=  // 选主元消元，递减更新a
            f * a[static_cast<size_t>(col) * static_cast<size_t>(n) + static_cast<size_t>(c)];  // 补充选主元消元所需的参数或表达式
      b[static_cast<size_t>(r)] -= f * b[static_cast<size_t>(col)];  // 选主元消元，递减更新b
    }  // 结束遍历（选主元消元）
  }  // 结束遍历（选主元消元）
  x->resize(static_cast<size_t>(n));  // 调整容器元素个数，用于选主元消元
  for (int r = n - 1; r >= 0; --r) {  // 回代求解，逐项遍历并更新r
    double acc = b[static_cast<size_t>(r)];  // 回代求解，设置acc
    for (int c = r + 1; c < n; ++c)  // 回代求解，逐项遍历并更新c
      acc -= a[static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(c)] * (*x)[static_cast<size_t>(c)];  // 回代求解，递减更新acc
    (*x)[static_cast<size_t>(r)] = acc / a[static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(r)];  // 补充回代求解所需的参数或表达式
  }  // 结束遍历（回代求解）
  return true;  // 回代求解，返回是
}  // 结束solveDense函数

bool minSnapTrajectory(const std::vector<Vec2>& path, const TimingParams& tp, const MinSnapParams& mp,  // 定义函数，用于选择轨迹节点
                       Trajectory* out, std::string* err) {  // 补充选择轨迹节点所需的参数或表达式
  if (path.size() < 2) {  // 综合检查选择轨迹节点所依赖的条件
    if (err) *err = "path too short";  // 选择轨迹节点，判断是否进入该分支
    return false;  // 选择轨迹节点，返回否
  }  // 结束条件分支（选择轨迹节点）
  // --- waypoints
  std::vector<Vec2> wp = resamplePath(path, mp.seg_len);  // 选择轨迹节点，设置wp
  if (wp.size() < 3) {  // 综合检查选择轨迹节点所依赖的条件
    if (err) *err = "not enough waypoints";  // 选择轨迹节点，判断是否进入该分支
    return false;  // 选择轨迹节点，返回否
  }  // 结束条件分支（选择轨迹节点）
  // limit segment count
  while (static_cast<int>(wp.size()) - 1 > mp.max_segments) {  // 选择轨迹节点，条件成立时继续迭代
    std::vector<Vec2> reduced;  // 声明reduced，用于选择轨迹节点
    for (size_t i = 0; i < wp.size(); i += 2) reduced.push_back(wp[i]);  // 选择轨迹节点，逐项遍历并更新i
    if ((wp.size() - 1) % 2 != 0) reduced.push_back(wp.back());  // 选择轨迹节点，判断是否进入该分支
    wp.swap(reduced);  // 调用wp.swap完成选择轨迹节点中的当前步骤
  }  // 结束循环（选择轨迹节点）
  const int M = static_cast<int>(wp.size()) - 1;  // 选择轨迹节点，计算M
  if (M < 1) {  // 选择轨迹节点，检查M小于1是否成立
    if (err) *err = "no segments";  // 选择轨迹节点，判断是否进入该分支
    return false;  // 选择轨迹节点，返回否
  }  // 结束条件分支（选择轨迹节点）

  // --- segment durations from a curvature-limited speed estimate
  std::vector<double> seg_len(static_cast<size_t>(M)), T(static_cast<size_t>(M));  // 构造数组存放估算各段时长所需的数据
  const std::vector<double> k = smoothCurvature(wp, 0.5);  // 估算各段时长，设置k
  double total_time = 0.0;  // 将total_time设为0.0，用于估算各段时长
  for (int j = 0; j < M; ++j) {  // 估算各段时长，逐项遍历并更新j
    seg_len[static_cast<size_t>(j)] = dist(wp[static_cast<size_t>(j)], wp[static_cast<size_t>(j) + 1]);  // 估算各段时长，计算seg_len
    const double kk = std::max(std::abs(k[static_cast<size_t>(j)]), std::abs(k[static_cast<size_t>(j) + 1]));  // 估算各段时长，取较大值得到kk
    double v = std::min(tp.v_max, tp.v_max);  // 估算各段时长，取较小值得到v
    if (kk > 1e-3) v = std::min(v, std::sqrt(tp.a_lat / kk));  // 估算各段时长，判断是否进入该分支
    v = std::max(v, 0.3);  // 估算各段时长，取较大值得到v
    T[static_cast<size_t>(j)] = std::max(0.05, seg_len[static_cast<size_t>(j)] / v);  // 估算各段时长，取较大值得到T
    total_time += T[static_cast<size_t>(j)];  // 估算各段时长，累加total_time
  }  // 结束遍历（估算各段时长）
  // respect the acceleration budget by stretching uniformly if needed
  const double mean_a = tp.v_max / std::max(1e-3, total_time / std::max(1, M));  // 按加速度放大时长，计算mean_a
  if (mean_a > tp.a_long) {  // 按加速度放大时长，检查mean_a大于tp.纵向加速度是否成立
    const double scale = mean_a / tp.a_long;  // 按加速度放大时长，计算scale
    for (auto& tt : T) tt *= scale;  // 逐个读取T中的元素以按加速度放大时长
    total_time *= scale;  // 按加速度放大时长，缩放total_time
  }  // 结束条件分支（按加速度放大时长）

  // --- KKT system: unknowns [c (6M) | lambda (ncon)]
  const int ncon = (M + 1) + 3 * (M - 1);  // 分配KKT矩阵，计算ncon
  const int nx = 6 * M;  // 分配KKT矩阵，计算nx
  const int n = nx + ncon;  // 分配KKT矩阵，计算n
  std::vector<double> A(static_cast<size_t>(n) * static_cast<size_t>(n), 0.0);  // 构造数组存放分配KKT矩阵所需的数据
  std::vector<double> rhs(static_cast<size_t>(n), 0.0);  // 构造数组存放分配KKT矩阵所需的数据

  auto at = [n](std::vector<double>& m, int r, int c) -> double& {  // 分配KKT矩阵，设置at
    return m[static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(c)];  // 分配KKT矩阵，返回表达式的计算结果
  };  // 结束分配KKT矩阵的当前作用域

  // objective (2Q is the gradient matrix; KKT uses Q)
  for (int j = 0; j < M; ++j) {  // 填充平滑代价，逐项遍历并更新j
    double Q[36];  // 指定填充平滑代价所用的数据类型和参数
    segmentSnapCost(T[static_cast<size_t>(j)], Q);  // 调用segmentSnapCost完成填充平滑代价中的当前步骤
    for (int a = 0; a < 6; ++a)  // 填充平滑代价，逐项遍历并更新a
      for (int b = 0; b < 6; ++b) at(A, 6 * j + a, 6 * j + b) += Q[a * 6 + b];  // 填充平滑代价，逐项遍历并更新b
  }  // 结束遍历（填充平滑代价）

  // constraints
  std::vector<double> row(static_cast<size_t>(nx), 0.0);  // 构造数组存放施加节点位置约束所需的数据
  int crow = 0;  // 将crow设为0，用于施加节点位置约束
  // position at every knot
  for (int kk = 0; kk <= M; ++kk) {  // 施加节点位置约束，逐项遍历并更新kk
    std::fill(row.begin(), row.end(), 0.0);  // 调用std::fill完成施加节点位置约束中的当前步骤
    if (kk < M) {  // 施加节点位置约束，检查kk小于M是否成立
      double b[6];  // 指定施加节点位置约束所用的数据类型和参数
      basis(0.0, b);  // 调用basis完成施加节点位置约束中的当前步骤
      for (int c = 0; c < 6; ++c) row[static_cast<size_t>(6 * kk + c)] = b[c];  // 施加节点位置约束，逐项遍历并更新c
    }  // 结束条件分支（施加节点位置约束）
    if (kk > 0) {  // 施加节点位置约束，检查kk大于0是否成立
      double b[6];  // 指定施加节点位置约束所用的数据类型和参数
      basis(T[static_cast<size_t>(kk - 1)], b);  // 调用basis完成施加节点位置约束中的当前步骤
      for (int c = 0; c < 6; ++c) row[static_cast<size_t>(6 * (kk - 1) + c)] += b[c];  // 施加节点位置约束，逐项遍历并更新c
    }  // 结束条件分支（施加节点位置约束）
    for (int c = 0; c < nx; ++c) {  // 施加节点位置约束，逐项遍历并更新c
      if (row[static_cast<size_t>(c)] == 0.0) continue;  // 施加节点位置约束，跳过不符合条件的当前项
      at(A, nx + crow, c) = row[static_cast<size_t>(c)];  // 调用at完成施加节点位置约束中的当前步骤
      at(A, c, nx + crow) = row[static_cast<size_t>(c)];  // 调用at完成施加节点位置约束中的当前步骤
    }  // 结束遍历（施加节点位置约束）
    rhs[static_cast<size_t>(nx + crow)] = (kk == 0) ? wp[0].x : (kk == M ? wp.back().x : wp[static_cast<size_t>(kk)].x);  // 施加节点位置约束，根据条件选取crow)]
    ++crow;  // 施加节点位置约束，递增crow
  }  // 结束遍历（施加节点位置约束）
  // continuity of velocity / acceleration / jerk at interior knots
  for (int kk = 1; kk < M; ++kk) {  // 衔接相邻段前三阶导数，逐项遍历并更新kk
    for (int ord = 1; ord <= 3; ++ord) {  // 衔接相邻段前三阶导数，逐项遍历并更新ord
      std::fill(row.begin(), row.end(), 0.0);  // 调用std::fill完成衔接相邻段前三阶导数中的当前步骤
      double b[6];  // 指定衔接相邻段前三阶导数所用的数据类型和参数
      derivBasis(T[static_cast<size_t>(kk - 1)], ord, b);  // 调用derivBasis完成衔接相邻段前三阶导数中的当前步骤
      for (int c = 0; c < 6; ++c) row[static_cast<size_t>(6 * (kk - 1) + c)] += b[c];  // 衔接相邻段前三阶导数，逐项遍历并更新c
      derivBasis(0.0, ord, b);  // 调用derivBasis完成衔接相邻段前三阶导数中的当前步骤
      for (int c = 0; c < 6; ++c) row[static_cast<size_t>(6 * kk + c)] -= b[c];  // 衔接相邻段前三阶导数，逐项遍历并更新c
      for (int c = 0; c < nx; ++c) {  // 衔接相邻段前三阶导数，逐项遍历并更新c
        if (row[static_cast<size_t>(c)] == 0.0) continue;  // 衔接相邻段前三阶导数，跳过不符合条件的当前项
        at(A, nx + crow, c) = row[static_cast<size_t>(c)];  // 调用at完成衔接相邻段前三阶导数中的当前步骤
        at(A, c, nx + crow) = row[static_cast<size_t>(c)];  // 调用at完成衔接相邻段前三阶导数中的当前步骤
      }  // 结束遍历（衔接相邻段前三阶导数）
      rhs[static_cast<size_t>(nx + crow)] = 0.0;  // 将crow)]设为0.0，用于衔接相邻段前三阶导数
      ++crow;  // 衔接相邻段前三阶导数，递增crow
    }  // 结束遍历（衔接相邻段前三阶导数）
  }  // 结束遍历（衔接相邻段前三阶导数）
  if (crow != ncon) {  // 求解横坐标系数，检查crow不等于ncon是否成立
    if (err) *err = "constraint count mismatch";  // 求解横坐标系数，判断是否进入该分支
    return false;  // 求解横坐标系数，返回否
  }  // 结束条件分支（求解横坐标系数）

  std::vector<double> sol;  // 声明sol，用于求解横坐标系数
  std::vector<double> rhs_x = rhs;  // 求解横坐标系数，设置rhs_x
  if (!solveDense(A, rhs_x, n, &sol)) {  // 检查solveDense是否返回否，决定如何继续求解横坐标系数
    if (err) *err = "kkt singular";  // 求解横坐标系数，判断是否进入该分支
    return false;  // 求解横坐标系数，返回否
  }  // 结束条件分支（求解横坐标系数）
  // solve for y: same matrix, different rhs
  rhs.assign(static_cast<size_t>(n), 0.0);  // 调用rhs.assign完成复用矩阵求纵坐标系数中的当前步骤
  for (int kk = 0; kk <= M; ++kk) {  // 复用矩阵求纵坐标系数，逐项遍历并更新kk
    const int id = kk == 0 ? 0 : kk;  // 复用矩阵求纵坐标系数，根据条件选取隧道标识
    rhs[static_cast<size_t>(nx + id)] = (kk == 0) ? wp[0].y : (kk == M ? wp.back().y : wp[static_cast<size_t>(kk)].y);  // 复用矩阵求纵坐标系数，根据条件选取id)]
  }  // 结束遍历（复用矩阵求纵坐标系数）
  std::vector<double> sol_y;  // 声明sol_y，用于复用矩阵求纵坐标系数
  if (!solveDense(A, rhs, n, &sol_y)) {  // 检查solveDense是否返回否，决定如何继续复用矩阵求纵坐标系数
    if (err) *err = "kkt singular (y)";  // 复用矩阵求纵坐标系数，判断是否进入该分支
    return false;  // 复用矩阵求纵坐标系数，返回否
  }  // 结束条件分支（复用矩阵求纵坐标系数）

  // --- sample at fixed dt
  const int steps = std::max(2, static_cast<int>(std::ceil(total_time / mp.dt)));  // 按时间采样多项式，取较大值得到steps
  std::vector<TrajectoryPoint> pts;  // 声明pts，用于按时间采样多项式
  pts.reserve(static_cast<size_t>(steps) + 1);  // 预留容量，减少扩容复制，用于按时间采样多项式
  double t_accum = 0.0;  // 将t_accum设为0.0，用于按时间采样多项式
  for (int j = 0; j < M; ++j) {  // 按时间采样多项式，逐项遍历并更新j
    const double Tj = T[static_cast<size_t>(j)];  // 按时间采样多项式，设置Tj
    const int sub = std::max(1, static_cast<int>(std::ceil(Tj / mp.dt)));  // 按时间采样多项式，取较大值得到sub
    for (int i = 0; i < sub; ++i) {  // 按时间采样多项式，逐项遍历并更新i
      const double tau = Tj * static_cast<double>(i) / static_cast<double>(sub);  // 按时间采样多项式，计算tau
      double b[6], d1[6];  // 指定按时间采样多项式所用的数据类型和参数
      basis(tau, b);  // 调用basis完成按时间采样多项式中的当前步骤
      derivBasis(tau, 1, d1);  // 调用derivBasis完成按时间采样多项式中的当前步骤
      TrajectoryPoint p;  // 声明p，用于按时间采样多项式
      p.t = t_accum + tau;  // 按时间采样多项式，计算p.t
      for (int c = 0; c < 6; ++c) {  // 按时间采样多项式，逐项遍历并更新c
        p.x += sol[static_cast<size_t>(6 * j + c)] * b[c];  // 按时间采样多项式，累加p.x
        p.y += sol_y[static_cast<size_t>(6 * j + c)] * b[c];  // 按时间采样多项式，累加p.y
        p.vx += sol[static_cast<size_t>(6 * j + c)] * d1[c];  // 按时间采样多项式，累加速度的X分量
        p.vy += sol_y[static_cast<size_t>(6 * j + c)] * d1[c];  // 按时间采样多项式，累加速度的Y分量
      }  // 结束遍历（按时间采样多项式）
      p.v = std::hypot(p.vx, p.vy);  // 按时间采样多项式，计算向量长度得到p.v
      p.yaw = p.v > 1e-3 ? std::atan2(p.vy, p.vx) : (pts.empty() ? 0.0 : pts.back().yaw);  // 按时间采样多项式，根据条件选取平面航向角
      pts.push_back(p);  // 向序列末尾追加元素，用于按时间采样多项式
    }  // 结束遍历（按时间采样多项式）
    t_accum += Tj;  // 按时间采样多项式，累加t_accum
  }  // 结束遍历（按时间采样多项式）
  {  // 开始按时间采样多项式
    TrajectoryPoint p;  // 声明p，用于按时间采样多项式
    p.t = t_accum;  // 按时间采样多项式，设置p.t
    p.x = wp.back().x;  // 按时间采样多项式，设置p.x
    p.y = wp.back().y;  // 按时间采样多项式，设置p.y
    p.yaw = pts.empty() ? 0.0 : pts.back().yaw;  // 按时间采样多项式，根据条件选取平面航向角
    pts.push_back(p);  // 向序列末尾追加元素，用于按时间采样多项式
  }  // 结束按时间采样多项式的当前作用域
  for (size_t i = 1; i < pts.size(); ++i) pts[i].yaw = pts[i - 1].yaw + wrapToPi(pts[i].yaw - pts[i - 1].yaw);  // 处理航向跨界，逐项遍历并更新i
  double s = 0.0;  // 将s设为0.0，用于处理航向跨界
  for (size_t i = 0; i < pts.size(); ++i) {  // 处理航向跨界，逐项遍历并更新i
    if (i > 0) s += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);  // 处理航向跨界，判断是否进入该分支
    pts[i].s = s;  // 处理航向跨界，设置.s
    const size_t a = i > 0 ? i - 1 : i;  // 处理航向跨界，计算a
    const size_t b2 = i + 1 < pts.size() ? i + 1 : i;  // 处理航向跨界，计算b2
    const double ddt = std::max(1e-6, pts[b2].t - pts[a].t);  // 处理航向跨界，取较大值得到ddt
    pts[i].ax = (pts[b2].vx - pts[a].vx) / ddt;  // 处理航向跨界，计算.ax
    pts[i].ay = (pts[b2].vy - pts[a].vy) / ddt;  // 处理航向跨界，计算.ay
    pts[i].yaw_rate = pts[i].v * pts[i].kappa;  // 处理航向跨界，计算航向角速度
  }  // 结束遍历（处理航向跨界）
  *out = Trajectory(std::move(pts));  // 将对象作为可移动值传递，用于处理航向跨界
  return true;  // 处理航向跨界，返回是
}  // 结束solveDense函数

}  // namespace tnav  // 结束命名空间
